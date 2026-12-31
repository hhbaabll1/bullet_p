"""Derive a separate D6O client and FP32 worker after the pinned parameter fixes."""
from pathlib import Path
import sys,subprocess,re,shutil,difflib
S=Path(__file__).resolve().parent
A=S.parent
w=Path(sys.argv[1])
assert __debug__ and w.is_relative_to(A/'build') and w==w.resolve() and not w.exists()
for k in ['parameters-v2','motion-v2']:
    subprocess.run(['sha256sum','--quiet','-c','SOURCE.sha256'],cwd=A/k,check=True)
subprocess.run([sys.executable,'-B',A/'parameters-v2/overlay.py',w],check=True)
diff=[]
def edit(path,*patches):
    p=w/path
    old=t=p.read_text()
    for src,dest in patches:
        assert t.count(src)==1,(path,src,t.count(src))
        t=t.replace(src,dest)
    diff.extend(difflib.unified_diff(old.splitlines(True),t.splitlines(True),'before/'+path,'after/'+path))
    p.write_text(t)
(w/'include/d6oc').mkdir()
shutil.copy2(S/'cache.h',w/'include/d6oc/cache.h')
edit('src/protocol.hpp',('#include <d6x/original.h>','#include <d6x/original.h>\n#include <d6oc/cache.h>'),
     ('PreviewParameters,SetParameters };','PreviewParameters,SetParameters,CacheRead,CacheDiscard };'))
edit('src/client.cpp',('if(id!=D6U_EXT_PARAMETERS &&','if(id!=D6OC_EXT_CACHE && id!=D6U_EXT_PARAMETERS &&'),
     ('if(size!=(id==D6U_EXT_PARAMETERS?', 'if(size!=(id==D6OC_EXT_CACHE?sizeof(D6OCCacheV2):id==D6U_EXT_PARAMETERS?'),
     ('    if(id==D6U_EXT_PARAMETERS){','''    if(id==D6OC_EXT_CACHE){
        const D6OCCacheV2 cache{version,size,sizeof(D6OCHistoryV2),get<CacheRead>,removeObject<CacheDiscard>};
        std::memcpy(out,&cache,size);return D6_OK;
    }
    if(id==D6U_EXT_PARAMETERS){'''))
edit('src/joints.hpp',('class Joint {',(S/'fault.inc').read_text()+'\nclass Joint {'),
     ('            auto d=std::make_unique<Drive>(ctx,a,b,mapDrive(j.desc));','''#ifdef D6OC_SEED_TEST
            auto d=std::make_unique<TestDrive>(ctx,a,b,mapDrive(j.desc));
#else
            auto d=std::make_unique<Drive>(ctx,a,b,mapDrive(j.desc));
#endif'''),
     ('        Drive::ImpulseCacheReport report;','''        cacheReport(d,out);
    }
    static void cacheReport(const Drive& d,D6OResult& out) {
        Drive::ImpulseCacheReport report;'''),
     ('    void read(D6OResult& out,bool fresh) {',(S/'history.inc').read_text()+'    void read(D6OResult& out,bool fresh) {'))
edit('src/worker.cpp',
    ('''        for(auto& kv:valid)kv.second=false;
        for(auto& kv:samples)kv.second.current=false;''','''        auto invalidateViews=[this]() noexcept {
            for(auto& kv:valid)kv.second=false;
            for(auto& kv:samples)kv.second.current=false;
        };'''),
    ('        s.requested=world.stepSimulation(d.dt,d.max_substeps,d.fixed_dt);','''        try {
            s.requested=world.stepSimulation(d.dt,d.max_substeps,d.fixed_dt);
        } catch(...) {
            invalidateViews();
            throw;
        }
        // A zero-step call can clear forces or accumulate time. It does not
        // replace committed row diagnostics or the sampled integration speeds.
        if(ctx.completedFeedbackSubsteps!=t)invalidateViews();'''),
    ('int main(){','''#ifdef D6OC_FIXTURES
void certifyBasis(const wire::Command&,wire::Reply&);
#endif
int main(){'''),
    ('try { r.rc=scene.run(c,r); }','''try {
#ifdef D6OC_FIXTURES
            if(c.op==wire::CacheRead && !c.id)certifyBasis(c,r);
            else
#endif
            r.rc=scene.run(c,r);
        }'''),
    ('        case PreviewParameters:', '''        case CacheRead:
            r.put(joint(id).committed(ctx.completedFeedbackSubsteps,desc.flags,valid.count(id)&&valid.at(id)));
            break;
        case CacheDiscard:
            joint(id).discardHistory();valid.at(id)=false;break;
        case PreviewParameters:'''),
    ('        case Control:joint(id).control(cmd.action,cmd.seed);valid.at(id)=false;break;', '''        case Control:{
            auto& j=joint(id);
            const bool same=j.config.kind==D6O_D6 &&
                ((cmd.action==D6O_ENABLE && j.raw().isEnabled()) ||
                 (cmd.action==D6O_DISABLE && !j.raw().isEnabled()));
            j.control(cmd.action,cmd.seed);
            if(!same)valid.at(id)=false;
            break;
        }'''))
edit('CMakeLists.txt',('src/protocol.hpp include/d6u/parameters.h)','src/protocol.hpp include/d6u/parameters.h include/d6oc/cache.h)'))
p=w/'CMakeLists.txt'
c=p.read_text()
if sys.argv[2]=='simd':
    for line in (A/'motion-v2/simd.sha256').read_text().splitlines():
        digest,name=line.split()
        c,n=re.subn(r'archive\('+re.escape(name)+r' [0-9a-f]{64}\)',f'archive({name} {digest})',c)
        assert n==1
    c+='\ntarget_compile_options(original INTERFACE -includeimmintrin.h -msse4.1 -DBT_USE_SSE -DBT_ALLOW_SSE4 -mxsave -mfma)\n'
p.write_text(c+'\ninclude("${D6_ADAPTER_ROOT}/cache-boundary-v2/extra.cmake")\n')
Path(str(w)+'.cache.patch').write_text(''.join(diff))
