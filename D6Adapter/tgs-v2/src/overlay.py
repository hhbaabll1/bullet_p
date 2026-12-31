"""Extend the pinned Step 13 build copies. Keep original repositories read-only."""
from pathlib import Path
import difflib,sys,shutil
w=Path(sys.argv[1]).resolve()
root=w/'overlay/src/BulletDynamics'
inc=root/'ConstraintSolver'
o=w/'mapping/base/overlay'
src=Path(__file__).parent
assert (w/'interleaved.patch').is_file() and not (w/'tgs.patch').exists()
diff=[]
def sub(s,k,v,n=1):
    if s.count(k)!=n:raise ValueError('anchor: '+k+' count='+str(s.count(k)))
    return s.replace(k,v)
def edit(f,fn):
    old=f.read_text()
    new=fn(old)
    if old==new:raise ValueError(str(f))
    name=f.relative_to(w).as_posix()
    diff.extend(difflib.unified_diff(old.splitlines(True),new.splitlines(True),'a/'+name,'b/'+name))
    f.write_text(new)
def insert(s,k,text):return sub(s,k,text+k)
def between(s,a,b):
    i=s.index(a)
    return s[i:s.index(b,i)]
def part(name):return (src/(name+'.inc')).read_text()
# No new V2 fields or handle types. The build-local scope is bound only
# during automatic seed preparation, including every CPU task batch.
edit(inc/'btBackendPreparation.h',lambda s:insert(s,'struct btPrepared1D {',part('domain')))
shutil.copyfile(inc/'btBackendPreparation.h',w/'runtime/include/BulletDynamics/ConstraintSolver/btBackendPreparation.h')
edit(o/'v1/src/state.hpp',lambda s:insert(s,'        std::vector<uintptr_t> nativePeers;',
    '        btTwo::LayoutRef tgsLayout;\n'))
def history(s):
    s=insert(s,'    const bool enabled=c.options.flags&D6C_CACHE;', '''    bool tgsPolicy=false;
    if(tgs){
        auto* scope=btTwo::TgsWindow::top();
        if(!scope || scope->world!=world || !scope->layout)
            throw std::runtime_error("missing TGS cache scope");
        scope->check(c.tgsLayout,peersChanged,tgsPolicy);
    }else c.tgsLayout.reset();
''')
    return sub(s,'    else if(c.signature!=signature || c.solverMode!=mode',
                 '    else if(tgsPolicy || c.signature!=signature || c.solverMode!=mode')
edit(o/'v1/src/advanced.cpp',history)
def dynamics(s):
    s=insert(s,'namespace btBackendDetail {', 'unsigned btTwo::tgsHistoryVersion(){return 0x00020000u;}\n')
    s=insert(s,'    std::vector<std::unique_ptr<TgsBatch>> cpuWatches;',part('group'))
    s=insert(s,'        cpuWatches.emplace_back(new TgsBatch(', '        btTwo::TgsWindow window(this,tgsLayout);\n')
    return insert(s,'            cpuWatches.resize(owners.size());','            btTwo::TgsWindow window(this,tgsLayout);\n')
edit(root/'Dynamics/btPhysXTgsDynamicsWorld.cpp',dynamics)
def host(s):
    s='#include <d6g/host.h>\n'+s
    s=sub(s,'if(btCacheVersion()!=D6C_ABI_V2)', 'if(btCacheVersion()!=D6C_ABI_V2 || d6g_tgs_history_version()!=D6G_TGS_HISTORY_V2)')
    return s+'\nextern "C" uint32_t d6g_tgs_history_version(void){return btTwo::tgsHistoryVersion();}\n'
edit(o/'v2/src/host.cpp',host)
edit(o/'prepared.cpp',lambda s:'#include <d6g/host.h>\n'+insert(s,'    OK(host.destroy(world,joint));',part('example')))
(w/'tgs.patch').write_text(''.join(diff))
