"""Drive the original six-DOF fixture unchanged except for the API and measurement."""
from pathlib import Path
import subprocess as sp, json,hashlib,struct,io,csv,itertools,sys,difflib,concurrent.futures as cf
if not __debug__:raise RuntimeError('assertions required')
a=Path('/home/ai/wangky/physics/D6Adapter')
sys.path.insert(0,str(a/'response-v2'))
import fp5matrix
m,_=fp5matrix.helpers()
w,r=map(Path,sys.argv[1:3]);tag=sys.argv[3] if len(sys.argv)>3 else 'large'
build=w/tag;out=r/tag;out.mkdir();build.mkdir()
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
frozen=json.loads((m.L/'inputs.json').read_text())
direct=m.D/'matrix_direct';src=m.B/'pressure/source/matrix.cpp'
inputs={f:frozen[str(f)] for f in (direct,src)}
m.verify(inputs)
sdk=w/'final/install'
provider=sdk/'lib/libD6Build.so.2'
inputs[provider]=sha(provider)
d=build/'direct';d.mkdir()
def reference(pair):
    i,(chain,scale,sl,mode,n)=pair
    target=d/(str(i)+'.raw');side=d/(str(i)+'.bin')
    z=sp.run([direct,'0','-','-',str(n),str(chain),str(sl),str(scale),str(mode),'1',target],
             capture_output=True,check=True,text=True,timeout=120)
    lines=list(csv.DictReader(io.StringIO(z.stdout)))
    stride=(25*n+13)*8
    assert len(lines)==40 and target.stat().st_size==40*stride
    with target.open('rb') as data,side.open('xb') as log:
        for j,row in enumerate(lines):
            assert int(row['frame'])==j+1
            log.write(struct.pack('4i',*(int(row[k]) for k in ('ready','pseeds','vseeds','nonzero'))))
            log.write(data.read(stride))
    return (i,n,chain,sl,scale,mode,sha(target),sha(side))
layouts=itertools.product((0,1),(0,1),(0,1),range(4),(1,8,32,64,128,256))
with cf.ThreadPoolExecutor(4) as pool:
    cases=list(pool.map(reference,enumerate(layouts)))
with (out/'reference.csv').open('x') as f:
    c=csv.writer(f);c.writerow(['id','n','chain','improved','scaled','mode','sha','joined']);c.writerows(cases)
old=src.read_text()
x=old[:old.index('void benchmark(')]
for k,v in [
 ('#include <d6t/host.h>','#include <d6z/host.h>'),
 ('struct Case{','unsigned rowPolicy=0,spatialMode=0;\nstruct Case{'),
 ('    D6CHostV2 cache{};','    D6CHostV2 cache{}; D6WHostV2 warm{}; D6JHostV2 rows{}; D6VHostV2 motion{}; D6ZHostV2 spatial{};'),
 ('            REQUIRE_FP(phases.scalar_bytes', '''            SUCCESS(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
            SUCCESS(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm,&warm));
            SUCCESS(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof motion,&motion));
            SUCCESS(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));
            REQUIRE_FP(phases.scalar_bytes'''),
 ('a.k.create(a.session,w,&h,sizeof h,0,&id)','a.rows.create(a.session,w,&h,sizeof h,0,rowPolicy,&id)'),
 ('a.cache.configure(','a.warm.configure('),
 ('}else SUCCESS(a.phases.step(w,&opt,sizeof opt,&tick,sizeof tick));','''}else if(!spatialMode)SUCCESS(a.motion.step(w,&opt,sizeof opt,&tick,sizeof tick));
        else SUCCESS(a.spatial.step(w,&opt,sizeof opt,&tick,sizeof tick,spatialMode));'''),
 ('                    count(p,r);','''                    REQUIRE_FP(p.capture==D6_REUSE_READY);
                    D6WTraceV2 cut{};SUCCESS(a.warm.read(w,id,&cut,sizeof cut));
                    r.ready+=int(p.admission)==D6_REUSE_READY;
                    for(int k=0;k<6;++k){
                        if(p.position_seed_rows&(1u<<k)){++r.p;r.nz+=cut.seed[0][k]!=0;}
                        if(p.velocity_seed_rows&(1u<<k)){++r.v;r.nz+=cut.seed[1][k]!=0;}
                    }''')]:
    assert x.count(k)==1,k
    x=x.replace(k,v)
x+=(Path(__file__).parent/'measure.inc').read_text()
(out/'driver.patch').write_text(''.join(difflib.unified_diff(old.splitlines(True),x.splitlines(True),'a/matrix.cpp','b/matrix.cpp')))
client=build/'matrix.cpp';client.write_text(x)
def run(cmd):
    cmd=list(map(str,cmd))
    if '-c' in cmd:cmd[cmd.index(str(src))]=str(client)
    with (out/'commands.jsonl').open('a') as log:
        print(json.dumps(cmd),file=log)
    sp.run(cmd,check=True,cwd=build)
app=m.build(sdk,build,run,'double',inputs)
def execute(pair):
    p,k=pair
    dest=out/(['default','relative64','grid32'][k]+'-'+['unused','source32','mixed64','host64'][p]+'.csv')
    run([app,provider,dest,p,k,d])
    print(dest.name,flush=True)
with cf.ThreadPoolExecutor(7) as pool:
    list(pool.map(execute,[(1,0),*itertools.product((2,3),(0,1,2))]))
m.verify(inputs)
with (out/'inputs.sha256').open('x') as f:
    for k,v in inputs.items():print(v,k,sep='  ',file=f)
