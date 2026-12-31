"""Step 21.1-3. Diagnostic-only clocks. Same executable selects all four SI levels."""
import subprocess as sp, os,sys,csv,hashlib,shlex,statistics as st,random,concurrent.futures,json
from pathlib import Path
from generate import once
S=Path(__file__).resolve().parent
A,J,O,V,R=[Path(os.environ[k]) for k in ('A','J','O','V21','R21')]
D=J/'profile';E=O/'profile'
D.mkdir(exist_ok=True);E.mkdir(exist_ok=True)
C=A/'build/step01-20261215-122702-3tByYx'
unit='btSequentialImpulseConstraintSolver.cpp'
rel='src/BulletDynamics/ConstraintSolver'
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def timing(t):
    start=t.index('btScalar btSequentialImpulseConstraintSolver::solveGroup(')
    keys=['solveGroupCacheFriendly'+k+'(' for k in ('Setup','Iterations','Finish')]
    for i,name in enumerate(keys):
        pos=t.index('\n\t'+name,start)
        end=t.index(';\n',pos)+1
        t=t[:end]+f' pgsMark({i+1});'+t[end:]
        if not i:t=t[:pos]+'\n\tpgsMark(0);'+t[pos:]
    return 'extern void pgsMark(int);\n'+t
t=(S/'fixture.cpp').read_text()
t=once(t,'namespace {',r"""
int pgsLevel;
unsigned long long pgsHits,phase[3],calls;
static long long before;
void pgsMark(int i){
    auto now=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if(i)phase[i-1]+=now-before;
    else ++calls;
    before=now;
}
namespace {""")
t=once(t,'const auto start=Clock::now();','if(frame==Warm){calls=pgsHits=0;for(auto& n:phase)n=0;}\n        const auto start=Clock::now();')
t=once(t,'std::puts("");','std::printf(",%llu,%llu,%llu,%llu,%llu\\n",phase[0],phase[1],phase[2],calls,pgsHits);')
t=once(t,'REQUIRE(argc==5);','REQUIRE(argc==5);pgsLevel=std::stoi(argv[1]);')
(D/'probe.cpp').write_text(t)
stock=(C/'input/bullet_p'/rel/unit)
orig=A.parent/'bullet_p'/rel/unit
assert orig.read_text()==stock.read_text()
src=J/'release'/unit
for name,path in [('stock',stock),('pick',src),('previous',V/'release'/unit)]:
    (D/(name+'.cpp')).write_text(timing(path.read_text()))
def build(p):
    d=D/p;d.mkdir(exist_ok=True)
    b=C/('host-'+p)/'src'
    i=J/'release/install'
    a=i/'host/lib'/p
    fl=['c++','-std=c++17','-O3','-DNDEBUG','-ffp-contract=off','-pthread']
    if p=='double':fl+=['-DBT_USE_DOUBLE_PRECISION','-DD6_HOST_BYTES=8']
    else:fl+=['-DD6_HOST_BYTES=4']
    cmd=[]
    def run(x):
        x=[str(s) for s in x];cmd.append(shlex.join(x))
        sp.run(x,check=True)
    obj=d/'fixture.o'
    run(fl+['-isystem',i/'include','-isystem',i/'host/include','-isystem',A.parent/'bullet_p/src','-c',D/'probe.cpp','-o',obj])
    cc=shlex.split((O/'build-release'/(p+'-'+unit+'.o.cmd')).read_text())
    old=shlex.split((R/'build-release'/(p+'-'+unit+'.o.cmd')).read_text())
    def flags(x):return [v for v in x[:x.index('-o')] if not v.startswith('-I')]
    assert flags(cc)==flags(old)
    for name in ('stock','previous','pick'):
        libs=[a/'libBulletDynamics.a',a/'libBulletCollision.a',A.parent/f'bullet_p/build/native-complex-20261215/{p}/src/LinearMath/libLinearMath.a']
        opts=cc[:cc.index('-o')]+['-DD6_PGS_PROFILE']
        if name=='stock':
            libs=[b/k/('lib'+k+'.a') for k in ('BulletDynamics','BulletCollision','LinearMath')]
            opts=flags(cc)+['-I'+str(C/'input/bullet_p/src'),'-I'+str(stock.parent),'-I'+str(C/'input/bullet_p/src/BulletDynamics/PhysXGeometry/upstream/physx/include')]
        si=d/(name+'.o')
        run(opts+['-c',D/(name+'.cpp'),'-o',si])
        run(fl+[obj,si,*libs,'-ldl','-o',d/name])
    (E/(p+'.commands')).write_text('\n'.join(cmd)+'\n')
    (E/(p+'.sha256')).write_text(''.join(digest(f)+'  '+f.name+'\n' for f in sorted(d.iterdir()) if f.is_file()))
with concurrent.futures.ThreadPoolExecutor(2) as pool:list(pool.map(build,('float','double')))
print('profile built',flush=True)
if '--build-only' in sys.argv:sys.exit(0)

labels=['stock','previous','dispatch','guard','joint-loop','scalar']
rng=random.Random(2144)
with (E/'raw.csv').open('w') as raw,(E/'phases.csv').open('w') as summary:
    w=csv.writer(raw);q=csv.writer(summary)
    hdr=['setup_ns','iterations_ns','finish_ns','outside_ns','frame_ns']
    w.writerow(['precision','mode','block','slot','sample','signature','groups','hits',*hdr])
    q.writerow(['precision','mode',*hdr])
    for p in ('float','double'):
        vals={k:[] for k in labels};sig=None
        for block in range(12):
            order=list(labels);rng.shuffle(order)
            for slot,name in enumerate(order+order[::-1]):
                level=labels.index(name)-2
                exe=D/p/(name if level<0 else 'pick')
                lines=sp.check_output(['taskset','-c','2',exe,str(level),'1','0','19'],text=True).splitlines()
                assert len(lines)==19
                obs=[]
                for fields in csv.reader(lines):
                    if sig is None:sig=fields[1:11]
                    assert fields[1:11]==sig
                    v=[int(x) for x in fields[12:]]
                    assert len(v)==37 and v[35]>0 and v[36]==(v[35] if level>0 else 0),(name,v)
                    frame=sum(v[:32])
                    z=[u/32 for u in [*v[32:35],frame-sum(v[32:35]),frame]]
                    obs.append(z)
                    w.writerow([p,name,block,slot,fields[0],fields[1],*v[35:],*z])
                vals[name].append([st.median(col) for col in zip(*obs)])
        for name,v in vals.items():
            row=[p,name,*[round(st.median(col),2) for col in zip(*v)]]
            q.writerow(row);print(*row,flush=True)
