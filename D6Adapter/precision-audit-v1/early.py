"""Probe X integration before cache capture vs after the completed world step."""
from common import *
import collections,difflib,struct,gzip
U=W/'early';D=R/'early';U.mkdir();D.mkdir()
L=R/'large';obs=W/'large';box=B/'pressure/bin';cm=box/'new'
f=B/'tree/overlay/src/BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.cpp'
log=(D/'commands.log').open('x')
def call(args,**kw):
    print(shlex.join(list(map(str,args))),file=log,flush=True)
    return sp.run(args,cwd=U,check=True,**kw)
def output(src,q,n):
    (U/n).write_text(q)
    (D/(n+'.diff')).write_text(''.join(difflib.unified_diff(src.read_text().splitlines(True),q.splitlines(True),str(src),n)))
base=r'''
#include <cstdio>
#include <cstdlib>
extern int fpMask,fpFrame;
extern FILE *fpLog;
extern void* fpAddresses[257];
'''
q=base+f.read_text()
a='            try {integrateTransforms(dt);}'
q=sub(q,a,r'''            if(fpLog || (fpMask&2)){
                for(const auto& kv:paired->motion){
                    auto* b=kv.first;
                    const double v=b->getLinearVelocity().x();
                    if(fpMask&2){
                        volatile float narrowed=float(v);
                        auto vel=b->getLinearVelocity();vel.setX(btScalar(narrowed));b->setLinearVelocity(vel);
                    }
                    if(fpLog){
                        int id=0;while(id<=256 && fpAddresses[id]!=b)++id;
                        if(id>256)std::abort();
                        std::fprintf(fpLog,"%d,%d,pre,%.17g,%.17g,%.17g\n",fpFrame,id,double(b->getCenterOfMassPosition().x()),v,double(b->getLinearVelocity().x()));
                    }
                }
            }
'''+a)
q=sub(q,'            restore(true);',r'''            if(fpLog || (fpMask&1)){
                for(const auto& kv:paired->motion){
                    auto* b=kv.first;
                    auto& p=b->getWorldTransform().getOrigin();
                    const double x=p.x();
                    if(fpMask&1){
                        volatile float narrowed=float(x);p.setX(btScalar(narrowed));
                    }
                    if(fpLog){
                        int id=0;while(id<=256 && fpAddresses[id]!=b)++id;
                        if(id>256)std::abort();
                        std::fprintf(fpLog,"%d,%d,post,%.17g,%.17g,%.17g\n",fpFrame,id,x,double(p.x()),double(kv.second.finalLinear.x()));
                    }
                }
            }
            restore(true);''')
output(f,q,'world.cpp')
driver=obs/'matrix.cpp'
s=base+r'''
int fpMask=0,fpFrame=0;
void* fpAddresses[257];
FILE* fpLog=nullptr;
unsigned long poseReject=0,readyCases=0,otherCases=0;
'''+driver.read_text()
s=sub(s,'        Run world(r,z);',r'''        Run world(r,z);
        fpMask=std::atoi(std::getenv("FP_MASK"));
        if(std::getenv("FP_LOG"))fpLog=std::fopen("pos.csv","w");
        for(int i=0;i<=z.n;i++)fpAddresses[i]=world.bodies[i].get();''')
s=sub(s,'            world.step();','            fpFrame=frame+1;\n            world.step();')
s=sub(s,'        if(int(p.admission)==D6_REUSE_READY)++r.ready;',r'''        if(int(p.admission)==D6_REUSE_READY){++r.ready;++readyCases;}
        else if(int(p.admission)==D6_REUSE_EXTERNAL_POSE_CHANGED)++poseReject;
        else ++otherCases;''')
s=sub(s,'        world.close();',r'''        world.close();
        if(fpLog)std::fclose(fpLog);
        std::fprintf(stderr,"admissions %lu %lu %lu\n",poseReject,readyCases,otherCases);''')
output(driver,s,'runner.cpp')
for p in ['double','float']:
    k='matrix_'+p
    flags=B/('tree/CMakeFiles/extension_'+p+'.dir/flags.make')
    opts=sum([shlex.split(x.split('=',1)[1]) for x in flags.read_text().splitlines() if x.startswith('CXX_')],[])
    call(['c++',*opts,'-iquote',f.parent,'-c','world.cpp','-o',p+'.o'])
    z,=[x for x in json.loads((cm/'compile_commands.json').read_text()) if '/'+k+'.dir/' in x['command']]
    args=shlex.split(z['command']);obj=args[args.index('-o')+1]
    args[args.index(obj)]='runner.o';args[args.index(z['file'])]='runner.cpp'
    call(args)
    link=[a for a in shlex.split((cm/('CMakeFiles/'+k+'.dir/link.txt')).read_text()) if not a.startswith('-Wl,--dependency-file')]
    i=link.index(obj);link[i:i+1]=['runner.o',p+'.o']
    link[link.index('-o')+1]=k
    call(link)
    print('compiled',p,flush=True)
provider=(box/'new.provider').read_text().strip()
meta=read(L/'trials.csv')
hashes={(x['trial'],x['engine']):x for x in read(L/'traces.csv')}
fixed=(P/'fixed/run.py').read_text()
exec('def errors'+fixed.split('def errors',1)[1].split('return [pos,rot,vel,spin,imp,first]',1)[0]+'return [pos,rot,vel,spin,imp,first]')
def fp(x):return struct.unpack('f',struct.pack('f',x))[0]
out=[]
sites=[]
def trial(t,engine):
    n=int(t['joints']);i=t['trial'];offset=float(t['shift'])
    env=dict(os.environ,FP_MASK={'add': '1','delta':'2','both':'3'}.get(engine,'0'),D6FP_SHIFT=str(offset))
    for k in ('D6FP_PROJECT','FP_LOG'):env.pop(k,None)
    if engine=='late':env['D6FP_PROJECT']='1'
    track=int(t['case']) in [20,32,51,55,80,83,87] or t['pressure']=='1' or (n==1 and offset in [0,256] and t['scaled']=='0')
    if track and engine!='direct':env['FP_LOG']='1'
    e=engine if engine in ['direct','float'] else 'double'
    exe=(obs if e=='direct' else U)/('matrix_'+e)
    args=[exe,'0','-' if e=='direct' else provider,'-',str(n),str(int(t['topology']=='chain')),str(int(t['preprocessing']=='improved-slerp')),t['scaled'],str(['plain','observe','warm','restart'].index(t['mode'])),'1','x.bin']
    z=call(args,env=env,capture_output=True)
    data=(U/'x.bin').read_bytes()
    entries=list(csv.reader(io.StringIO(z.stdout.decode())))[1:]
    seeds=[r[3:7] for r in entries]
    assert len(data)==40*(25*n+13)*8 and len(entries)==40
    if engine in ('direct','float','double','late'):
        h=hashes[i,'project' if engine=='late' else e]
        assert sha(data)==h['trace_sha'] and sha(str(seeds).encode())==h['seed_sha'],(i,engine)
    rejects,ready,other=(map(int,re.search(rb'admissions (\d+) (\d+) (\d+)',z.stderr).groups()) if e!='direct' else (0,0,0))
    if 'FP_LOG' in env:
        a={(int(f),int(b),s):list(map(float,w)) for f,b,s,*w in csv.reader((U/'pos.csv').open())}
        assert len(a)==2*n*40
        for (k,b,p),w in a.items():
            if p!='pre':continue
            x,v,used=w
            exact=x+used/128
            actual,posted,v1=a[k,b,'post']
            assert (fp(exact) if e=='float' else exact)==actual
            if b in [1,n] or (k<=3 and b>n-3):
                sites.append(dict(trial=i,engine=engine,frame=k,body=b,x=x,position_velocity=v,used=used,unrounded_sum=exact,integrated=actual,committed=posted,final_velocity=v1))
    return data,seeds,(rejects,ready,other)
for x in meta:
    n=int(x['joints'])
    if x['grid']=='0' and x['pressure']=='0' and n not in [1,128]:continue
    ref,initial,_=trial(x,'direct')
    for eng in ['float','double','late','delta','add','both']:
        data,seed,(rejects,ready,other)=trial(x,eng)
        err=errors(ref,data,n)
        out.append(dict(**x,engine=eng,pose_rejects=rejects,admitted=ready,other=other,seeds_equal=int(seed==initial),physical=int(not err[-1]),sha=sha(data),**dict(zip('dx dangle dv domega dimpulse first_off'.split(),err))))
    if int(x['trial'])%25==0:print('trial',x['trial'],flush=True)
table(D/'comparison.csv',out)
table(D/'integration.csv',sites)
def group(a):
    return {e:dict(total=len(rows),outside=sum(not r['physical'] for r in rows),seed_drift=sum(not r['seeds_equal'] for r in rows),external_pose_rejected=sum(r['pose_rejects'] for r in rows),peak_dx=max(r['dx'] for r in rows),peak_dv=max(r['dv'] for r in rows)) for e in sorted(set(r['engine'] for r in a)) if (rows:=[r for r in a if r['engine']==e])}
r={k:group([x for x in out if x[k]=='1']) for k in ['grid','pressure','control']}
dump(D/'summary.json',r)
print(json.dumps(r['grid']))
