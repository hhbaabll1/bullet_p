"""Factorial interventions on copies. Real position snapshot, final velocity and integration."""
from common import *
import difflib
U=W/'stage';D=R/'stage';U.mkdir();D.mkdir()
tr=R/'trace';ob=W/'trace'
log=(D/'commands.log').open('x')
def run(args,**kw):
    print(shlex.join(list(map(str,args))),file=log,flush=True)
    return sp.run(args,cwd=U,check=True,**kw)
def patch(f,out,s):
    (U/out).write_text(s)
    (D/(out+'.diff')).write_text(''.join(difflib.unified_diff(f.read_text().splitlines(True),s.splitlines(True),str(f),out)))
def compileFlags(p):return sum([shlex.split(l.split('=',1)[1]) for l in p.read_text().splitlines() if l.startswith('CXX_')],[])
f=T/'tree/overlay/src/BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.cpp'
s='#include <cstdio>\n#include <cstring>\nextern int fp_control,fp_frame;\nextern const char* fp_test;\nextern void* fp_body0;\n'+f.read_text()
a='            try {integrateTransforms(dt);}'
s=sub(s,a,r'''            const bool track=fp_frame>0 && (!std::strcmp(fp_test,"lock_x_pair")||!std::strcmp(fp_test,"limit_pair"));
            static FILE* fp_io=nullptr;
            if(track){
                if(!fp_io)fp_io=std::fopen("state.csv","w");
                if(!fp_io)std::abort();
                for(auto& kv:paired->motion){
                    auto* b=kv.first;auto& m=kv.second;
                    std::fprintf(fp_io,"%s,%d,%d,pre,%.17g,%.17g,%.17g,%.17g\n",fp_test,fp_frame,b==fp_body0?0:1,
                        double(b->getCenterOfMassPosition().x()),double(m.linear.x()),double(m.finalLinear.x()),double(dt));
                    if(fp_control&256){
                        volatile float v=float(m.linear.x());
                        auto v0=m.linear;v0.setX(btScalar(v));b->setLinearVelocity(v0);
                    }
                }
            }
            try {integrateTransforms(dt);}''')
s=sub(s,'            restore(true);',r'''            if(track)for(auto& kv:paired->motion){
                auto* b=kv.first;auto& m=kv.second;
                auto& p=b->getWorldTransform().getOrigin();
                const double orig=p.x();
                if(fp_control&64){volatile float x=float(orig);p.setX(btScalar(x));}
                if(fp_control&128){volatile float v=float(m.finalLinear.x());m.finalLinear.setX(btScalar(v));}
                std::fprintf(fp_io,"%s,%d,%d,post,%.17g,%.17g,%.17g,%.17g\n",fp_test,fp_frame,b==fp_body0?0:1,
                      orig,double(p.x()),double(m.finalLinear.x()),double(b->getLinearVelocity().x()));
            }
            restore(true);''')
patch(f,'stage.cpp',s)
run(['c++',*compileFlags(T/'tree/CMakeFiles/extension_double.dir/flags.make'),'-iquote',f.parent,'-c','stage.cpp','-o','stage.o'])
m=ob/'double_main.cpp'
s='void* fp_body0=nullptr;\n'+m.read_text()
s=sub(s,'fp_test=name;','fp_body0=static_cast<void*>(&a);fp_test=name;')
# Partial forced input sync is separately labelled. No sync in free-running trials.
states=list(csv.reader((S/'numeric/source.csv').open()))
fixture=[]
for engine,c,frame,b,x,q,w,v,o in states:
    if c in ('lock_x_pair','limit_pair') and int(frame)<32:
        fixture.append('if(frame==%d&&!std::strcmp(name,"%s"))sync(%s,%s,%s);'%(int(frame)+1,c,'ab'[int(b)],x,v))
s=sub(s,'    std::fprintf(fp_state,"%s,%d",name,frame);',r'''    auto sync=[](btRigidBody& u,double x,double v){
       if(fp_control&512)u.getWorldTransform().getOrigin().setX(x);
       if(fp_control&1024){auto vel=u.getLinearVelocity();vel.setX(v);u.setLinearVelocity(vel);}
    };
    '''+'\n    '.join(fixture)+'\n    std::fprintf(fp_state,"%s,%d",name,frame);')
patch(m,'stage_main.cpp',s)
cmd,=[x for x in json.loads((T/'numeric/compile_commands.json').read_text()) if '/live_double.dir/' in x['command']]
args=shlex.split(cmd['command']);obj=args[args.index('-o')+1]
args[args.index(obj)]='main.o';args[args.index(cmd['file'])]='stage_main.cpp'
run(args)
args=[a for a in shlex.split((T/'numeric/CMakeFiles/live_double.dir/link.txt').read_text()) if not a.startswith('-Wl,--dependency-file')]
i=args.index(obj);args[i:i+1]=['main.o',ob/'double_kernel.o','stage.o']
args[args.index('-o')+1]='stage'
run(args)
def phase(p):
    return {tuple(x[:3]):list(map(float,x[3:])) for x in csv.reader(p.open()) if x[0] in ('lock_x_pair','limit_pair')}
base=phase(tr/'source.phase.csv')
results=[];timeline=[]
modes=[0,15,31,32,63]+[k|q for k in (0,63) for q in (64,128,192,256,320,384,448)]+[512,1024,1536]
for mode in modes:
    out=D/('m%d.phase.csv'%mode)
    a=run([U/'stage',plug,out],env=dict(os.environ,D6DIAG=str(mode)),capture_output=True)
    if not mode:
        assert a.stdout==(S/'numeric/double.csv').read_bytes()
        assert out.read_bytes()==(S/'numeric/double.phase.csv').read_bytes()
    if mode in (15,31,32,63):assert out.read_bytes()==(tr/('round%d.phase.csv'%mode)).read_bytes()
    data={tuple(x[:4]):list(map(float,x[4:])) for x in csv.reader((U/'state.csv').open())}
    actual={(c,t,b):[float(x),float(v)] for e,c,t,b,x,_,_,v,_ in csv.reader(io.StringIO(a.stdout.decode())) if e=='v2_phase'}
    assert len(data)==256
    for (c,t,b,point),vals in data.items():
        if point!='pre':continue
        x,position,final,dt=vals
        unrounded,after,written,used=data[c,t,b,'post']
        assert unrounded==x+dt*used and actual[c,t,b]==[after,written]
        timeline.append(dict(mask=mode,scene=c,frame=t,body=b,x_in=x,snapshot=position,integrated_velocity=used,final_velocity=final,dt=dt,x_integrated=unrounded,x_out=after,v_out=written))
    q=phase(out);assert q.keys()==base.keys()
    for c in ('lock_x_pair','limit_pair'):
        mismatch=[0]*6;exact=[0]*6;delta=0
        for key,ref in base.items():
            if key[0]!=c:continue
            for i,(v,x) in enumerate(zip(q[key],ref)):
                diff=abs(v-x)
                mismatch[i]+=int(diff>(2e-5*abs(x)+1e-32 if i<2 else 2e-5 if i<4 else 0.))
                exact[i]+=int(diff!=0)
                if i<2:delta=max(diff,delta)
        g=[abs(a-b) for _,z,t,k,x,_,_,v,_ in states if z==c for a,b in zip(actual[c,t,k],[float(x),float(v)])]
        results.append(dict(scene=c,mask=mode,sync=mode>>9,row_mask=mode&63,post_x=int(bool(mode&64)),post_v=int(bool(mode&128)),snapshot=int(bool(mode&256)),position_rhs=mismatch[0],velocity_rhs=mismatch[1],other=sum(mismatch[2:]),max_rhs=delta,nonidentical=sum(exact),state_dx=max(g[0::2]),state_dv=max(g[1::2])))
table(D/'interventions.csv',results)
table(D/'timeline.csv',timeline)
assert all(not x['position_rhs']+x['velocity_rhs']+x['other'] for x in results if x['mask']==1536)
dump(D/'summary.json',{str(k):[sum(x['position_rhs']+x['velocity_rhs'] for x in results if x['mask']==k and x['scene']==s) for s in ['lock_x_pair','limit_pair']] for k in modes})
print((D/'summary.json').read_text())
