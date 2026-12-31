"""Long continuations of the frozen driver. Both solve independently for 320 frames."""
from pathlib import Path
import os,csv,sys,hashlib,struct,math,json,shlex,subprocess as sp,io
if not __debug__:raise SystemExit('assertions required')
A,S,W,R=[Path(os.environ[k]) for k in ('A','S','W','R')]
sys.path.insert(0,str(A/'response-v2'))
import fp5matrix
m,_=fp5matrix.helpers()
dest=R/'long'
tmp=W/'long'
for d in (tmp,dest):d.mkdir()
frozen=json.loads((m.L/'inputs.json').read_text())
src=m.B/'pressure/source/matrix.cpp'
cmds=m.D/'compile_commands.json'
link=m.D/'CMakeFiles/matrix_direct.dir/link.txt'
inputs={p:frozen[str(p)] for p in (src,cmds)}
m.verify(inputs)
sdk=W/'release/install'
def build(cmd):
    cmd=list(map(str,cmd))
    if '-c' in cmd and str(src) in cmd:cmd[cmd.index(str(src))]=str(tmp/'host.cpp')
    with (dest/'commands.jsonl').open('a') as f:print(json.dumps(cmd),file=f)
    sp.run(cmd,check=True,cwd=tmp)
def change(x):
    assert x.count('frame<40;')==1 and x.count('frame==39')==1
    return x.replace('frame<40;','frame<320;').replace('frame==39','frame==319')
direct=tmp/'direct.cpp'
direct.write_text(change(src.read_text()))
rec,=[v for v in json.loads(cmds.read_text()) if 'matrix_direct.dir/' in v['command']]
cmd=shlex.split(rec['command'])
assert '-DORIGINAL_DIRECT=1' in cmd and '-c' in cmd and cmd[-1]==str(src)
obj=cmd[cmd.index('-o')+1]
cmd[cmd.index(obj)]='direct.o';cmd[-1]=str(direct)
build(cmd)
l=[v for v in shlex.split(link.read_text()) if not v.startswith('-Wl,--dependency-file')]
l[l.index(obj)]='direct.o';l[l.index('-o')+1]='original'
for file in [link]+[Path(v) for v in l if v.endswith('.a')]:
    inputs[file]=hashlib.sha256(file.read_bytes()).hexdigest()
build(l)
# Execute only the definitions before main() from the very same grid driver.
module={'__name__':'long_driver'}
exec(compile((W/'island32-source32.py').read_text(),str(W/'island32-source32.py'),'exec'),module)
(tmp/'host.cpp').write_text(change(module['prepare_client'](src.read_text())))
app=m.build(sdk,tmp,build,'double',inputs)
raw=R/'raw'
with (R/'island32/source32-grid/trials.csv').open() as f:cases=list(csv.DictReader(f))
headers=['case','joints','topology','scaled','mode','frames','dynamic_positions','max_xyz','max_linear','max_angular','max_impulse','seed_mismatch','prefix','original_sha','host_sha']
with (dest/'trials.csv').open('x') as log:
    wr=csv.writer(log);wr.writerow(headers)
    for i in (20,23,42,47,52,54,59,82,90,95,96,97):
        c=cases[i];n=int(c['joints'])
        par=[str(n),str(int(c['topology']=='chain')),str(int(c['preprocessing']=='improved-slerp')),c['scaled'],str(m.MODES.index(c['mode'])),'1']
        traces=[];seeds=[];dig=[]
        stride=25*n+13
        for tag,exe,lib in [('reference',tmp/'original','-'),('test',app,sdk/'lib/libD6Build.so.2')]:
            p=tmp/(tag+'.bin')
            result=sp.run([exe,'0',lib,'-',*par,p],cwd=tmp,check=True,capture_output=True,text=True,env=dict(os.environ,D6W_LOG=str(tmp/'seeds.csv')))
            rows=list(csv.reader(io.StringIO(result.stdout)))[1:]
            buf=p.read_bytes()
            assert len(rows)==320 and len(buf)==320*8*stride
            assert buf[:40*8*stride]==(raw/(tag+str(i)+'.bin')).read_bytes()
            traces.append(memoryview(buf).cast('d'))
            seeds.append([r[3:7] for r in rows])
            dig.append(hashlib.sha256(buf).hexdigest())
        a,b=traces
        assert all(map(math.isfinite,a)) and all(map(math.isfinite,b))
        peak=[0.]*4
        for frame in range(320):
            base=frame*stride
            for j in range(n):
                ix=base+(j+1)*13
                for z in range(9):peak[z%3]=max(peak[z%3],abs(a[ix+z]-b[ix+z]))
            off=base+(n+1)*13
            peak[3]=max(peak[3],max(abs(a[k]-b[k]) for k in range(off,base+stride)))
        bad=sum(x!=y for x,y in zip(*seeds))
        wr.writerow([i,n,c['topology'],c['scaled'],c['mode'],320,n*960,*peak,bad,'exact',*dig])
        log.flush();print(i,n,peak,bad,flush=True)
m.verify(inputs)
(dest/'inputs.json').write_text(json.dumps({str(k):v for k,v in inputs.items()},indent=2))
