"""Build three isolated copies of the active SI kernel. Never install in either source tree."""
from common import *
import difflib
root=Path(__file__).resolve().parent
D=R/'trace';D.mkdir()
U=W/'trace';U.mkdir()
log=(D/'commands.log').open('x')
def call(args,**kw):
    print(shlex.join(list(map(str,args))),file=log,flush=True)
    return sp.run(args,check=True,cwd=U,**kw)
def flags(f):
    return sum([shlex.split(l.split('=',1)[1]) for l in f.read_text().splitlines() if l.startswith('CXX_')],[])
def save(f,q,p):
    p.write_text(q)
    (D/(p.name+'.diff')).write_text(''.join(difflib.unified_diff(f.read_text().splitlines(True),q.splitlines(True),str(f),p.name)))
common=r'''
#include <cstdio>
#include <cstdlib>
#include <cstring>
extern const char* fp_test;
extern int fp_frame,fp_calls,fp_rows,fp_control;
extern FILE *fp_rows_out,*fp_state;
'''
driver=common+r'''
const char* fp_test="";
int fp_frame=0,fp_calls=0,fp_rows=0,fp_control=0;
FILE *fp_rows_out=nullptr,*fp_state=nullptr;
static void fp_begin(const char* name,int frame,int n,btRigidBody& a,btRigidBody& b){
    fp_test=name;fp_frame=frame;fp_calls=0;fp_rows=n;
    if(!fp_rows_out){
        fp_rows_out=std::fopen("steps.csv","w");
        fp_state=std::fopen("inputs.csv","w");
        if(!fp_rows_out||!fp_state)std::abort();
        const auto var=std::getenv("D6DIAG");
        fp_control=var?std::atoi(var):0;
    }
    std::fprintf(fp_state,"%s,%d",name,frame);
    for(auto* u:{&a,&b}){
        const auto p=u->getCenterOfMassPosition();const auto v=u->getLinearVelocity();
        auto q=u->getOrientation();
        std::fprintf(fp_state,",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g",double(p.x()),double(v.x()),double(q.x()),double(q.w()),double(u->getAngularVelocity().x()),double(u->getInvMass()),double(u->getInvInertiaDiagLocal().x()));
    }
    std::fprintf(fp_state,"\n");
}
static void fp_row(int i,double ja,double jb,double aa,double ab,double g,double target,double lo,double hi,int flags,int hint){
    std::fprintf(fp_state,"%s,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d,%d\n",fp_test,fp_frame,i,ja,jb,aa,ab,g,target,lo,hi,flags,hint);
}
'''
def mainfile(f,p):
    s=f.read_text()
    def inject(s,t,b):
        return sub(s,t,b+'\n'+t)
    if p=='source':
        s=inject(s,'namespace {',driver)
        s=inject(s,'            ensure(world.stepSimulation','            fp_begin(c.name,frame,count,a,b);')
        s=inject(s,'                const auto& z=joint.diagnostics[k];',r'''                const auto& u=joint.getSourceRows().rows[k];
                fp_row(k,u.linear0.x,u.linear1.x,u.angular0.x,u.angular1.x,u.geometricError,u.velocityTarget,u.minImpulse,u.maxImpulse,int(u.flags),int(u.solveHint));''')
    else:
        s=inject(s,'namespace {',driver)
        s=inject(s,'            OK(phases.step',r'''            fp_begin(c.name,frame,int(n),a,b);''')
        s=inject(s,'        sample(c,0,a);',r'''        if(r==TwoPhase)for(unsigned k=0;k<n;k++){
            const auto& u=rows.rows[k];
            fp_row(int(k),u.linear0.x,u.linear1.x,u.angular0.x,u.angular1.x,u.geometric_error,u.velocity_target,u.min_impulse,u.max_impulse,int(u.flags),int(u.solve_hint));
        }''')
    return s
def edit(s,name):
    a=s.index('static btScalar gResolveSingleConstraintRowGeneric_'+name+'(')
    b=s.index('\n}',a)
    x=s[a:b]
    x=sub(x,'btScalar deltaImpulse = c.m_rhs - btScalar(c.m_appliedImpulse) * c.m_cfm;',r'''const btScalar previous=btScalar(c.m_appliedImpulse);
    const int seq=fp_calls++;
    const bool pairCase=fp_frame>0 && (!std::strcmp(fp_test,"limit_pair")||!std::strcmp(fp_test,"lock_x_pair"));
    const int mode=pairCase?fp_control:0;
    auto q=[&](btScalar f,int op){
        if((mode>0 && (mode & op)) || (mode<0 && ((-mode)&op) && seq==fp_rows && fp_frame==(fp_rows==1?1:9))){
            volatile float t=static_cast<float>(f);
            return btScalar(t);
        }
        return f;
    };
    const auto a0=bodyA.internalGetDeltaLinearVelocity().x(),b0=bodyB.internalGetDeltaLinearVelocity().x();
    const auto wa=bodyA.internalGetDeltaAngularVelocity().x(),wb=bodyB.internalGetDeltaAngularVelocity().x();
    const btScalar begin=c.m_rhs-previous*c.m_cfm;
    btScalar deltaImpulse=begin;''')
    x=sub(x,'deltaImpulse -= deltaVel1Dotn * c.m_jacDiagABInv;',r'''const btScalar mulA=q(deltaVel1Dotn*c.m_jacDiagABInv,1);
    const btScalar subA=q(deltaImpulse-mulA,2);
    deltaImpulse=subA;''')
    x=sub(x,'deltaImpulse -= deltaVel2Dotn * c.m_jacDiagABInv;',r'''const btScalar mulB=q(deltaVel2Dotn*c.m_jacDiagABInv,4);
    deltaImpulse=q(deltaImpulse-mulB,8);
    const btScalar raw=deltaImpulse;''')
    x=sub(x,'const btScalar sum = btScalar(c.m_appliedImpulse) + deltaImpulse;','const btScalar sum=q(previous+deltaImpulse,16);')
    x=sub(x,'return deltaImpulse * (1. / c.m_jacDiagABInv);',r'''if(mode>0 && (mode&32)){
        auto& da=bodyA.internalGetDeltaLinearVelocity();auto& db=bodyB.internalGetDeltaLinearVelocity();
        da.setX(q(da.x(),32));db.setX(q(db.x(),32));
    }
    if(fp_rows_out && fp_frame>0 && fp_rows>0){
        const double v[]={double(c.m_contactNormal1.x()),double(c.m_contactNormal2.x()),double(c.m_relpos1CrossNormal.x()),double(c.m_relpos2CrossNormal.x()),
          double(bodyA.internalGetInvMass().x()),double(bodyB.internalGetInvMass().x()),double(c.m_jacDiagABInv),double(c.m_rhs),double(c.m_cfm),
          double(c.m_lowerLimit),double(c.m_upperLimit),double(a0),double(b0),double(wa),double(wb),double(previous),double(begin),
          double(deltaVel1Dotn),double(deltaVel2Dotn),double(mulA),double(subA),double(mulB),double(raw),double(sum),
          double(c.m_appliedImpulse),double(deltaImpulse),double(btScalar(c.m_appliedImpulse)-previous),
          double(bodyA.internalGetDeltaLinearVelocity().x()),double(bodyB.internalGetDeltaLinearVelocity().x()),
          double(bodyA.internalGetDeltaAngularVelocity().x()),double(bodyB.internalGetDeltaAngularVelocity().x())};
        std::fprintf(fp_rows_out,"%s,%d,%d,%d,%d,%s",fp_test,fp_frame,seq,seq/fp_rows+1,seq%fp_rows,"KERNEL");
        for(double z:v)std::fprintf(fp_rows_out,",%.17g",z);
        std::fprintf(fp_rows_out,"\n");
    }
    return deltaImpulse * (1. / c.m_jacDiagABInv);'''.replace('KERNEL',name))
    return s[:a]+x+s[b:]

headers='case frame seq sweep row kernel ja jb aa ab invA invB invDiag rhs cfm lower upper dva dvb dwa dwb previous begin dotA dotB mulA subA mulB raw candidate stored applied storedDelta newA newB newWA newWB'.split()
inputs='case frame xa va qxa qwa wa invMa invIa xb vb qxb qwb wb invMb invIb'.split()
rawhead='case frame row ja jb aa ab geometry target lo hi flags hint'.split()
for p in ('source','float','double'):
    src=p=='source'
    kroot=F/'input/D6/bullet/bullet3-master/src' if src else T/'tree/overlay/src'
    k=kroot/'BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.cpp'
    flagsmake=F/'d6/bullet3/src/BulletDynamics/CMakeFiles/BulletDynamics.dir/flags.make' if src else T/('tree/CMakeFiles/extension_'+p+'.dir/flags.make')
    driverfile=T/'numeric/direct.cpp' if src else A/'acceptance-v2/numeric/live.cpp'
    q=edit(k.read_text(),'scalar_reference')
    if not src:q=edit(q,'extension')
    kc=U/(p+'_kernel.cpp');mc=U/(p+'_main.cpp')
    save(k,common+q,kc)
    save(driverfile,mainfile(driverfile,p),mc)
    ko=kc.with_suffix('.o');mo=mc.with_suffix('.o')
    call(['c++',*flags(flagsmake),'-iquote',k.parent,'-c',kc,'-o',ko])
    exe=U/(p+'.probe')
    if src:
        d=A.parent/'D6'
        args=['c++','-std=c++11','-DNDEBUG','-Wall','-Wextra','-O3','-ffp-contract=off','-I',A/'tests','-isystem',d/'bullet/PhysX D6','-isystem',d/'physx/include','-isystem',d/'bullet/bullet3-master/src','-c',mc,'-o',mo]
        link=['c++',mo,ko,F/'d6/bridge/libPhysXPrepBridge.a',*[F/'d6/bullet3/src'/n/('lib'+n+'.a') for n in ('BulletDynamics','BulletCollision','LinearMath')],'-pthread','-o',exe]
    else:
        rec,=[q for q in json.loads((T/'numeric/compile_commands.json').read_text()) if '/live_'+p+'.dir/' in q['command']]
        args=shlex.split(rec['command'])
        obj=args[args.index('-o')+1]
        args[args.index(obj)]=mo;args[args.index(rec['file'])]=mc
        link=[a for a in shlex.split((T/('numeric/CMakeFiles/live_'+p+'.dir/link.txt')).read_text()) if not a.startswith('-Wl,--dependency-file')]
        i=link.index(obj);link[i:i+1]=[mo,ko];link[link.index('-o')+1]=exe
    call(args);call(link)
    print('linked',p,flush=True)
    for control in ([0,-1,-2,-3,1,2,3,4,8,16,32,15,31,63] if p=='double' else [0]):
        prefix=p if not control else 'round'+str(control)
        out=U/(prefix+'.phase.csv')
        a=call([exe]+([] if src else [plug,out]),capture_output=True,env=dict(os.environ,D6DIAG=str(control)))
        phase=a.stderr if src else out.read_bytes()
        if not control:
            assert phase==(S/'numeric'/(p+'.phase.csv')).read_bytes(),p+' phase'
            assert a.stdout==(S/'numeric'/(p+'.csv')).read_bytes(),p+' states'
        (D/(prefix+'.phase.csv')).write_bytes(phase)
        (D/(prefix+'.state.csv')).write_bytes(a.stdout)
        steps=list(csv.reader((U/'steps.csv').open()))
        states=list(csv.reader((U/'inputs.csv').open()))
        print(prefix,len(steps),len(states),flush=True)
        assert all(len(x)==len(headers) for x in steps)
        if not control:
            for h,rows,name in [(headers,steps,'ops'),(inputs,[r for r in states if len(r)==len(inputs)],'inputs'),(rawhead,[r for r in states if len(r)==len(rawhead)],'raw')]:
                with (D/(prefix+'.'+name+'.csv')).open('x',newline='') as f:
                    w=csv.writer(f);w.writerow(h);w.writerows(rows)
        assert len(steps)==448*5 and len(states)==448+12*32
print('trace complete')
