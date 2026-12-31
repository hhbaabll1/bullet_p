#include <d6x/host.hpp>
#include <d6t/host.h>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btGeneric6DofSpring2Constraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h>
#include "cost_common.hpp"
#include "trial.hpp"

namespace trial {
static_assert(cost::joints==n&&cost::pre==pre&&cost::frames==frames&&cost::repeats==repeats&&cost::dt==dt,"protocol");
using H=D6XHandle;
D6XApiV2 api{};D6XHostV2 host{};D6KHostV2 prepared{};D6CHostV2 cache{};D6THostV2 phases{};
H m=0,normal=0,advanced=0;
#define OK(x) do{auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::string(#x)+" "+std::to_string(rc_));}while(0)
struct Driver{
    btDefaultCollisionConfiguration conf;
    btCollisionDispatcher dispatch{&conf};
    btDbvtBroadphase broad;
    btSphereShape shape{.125f};
    std::unique_ptr<btRigidBody> owned[n+1];
    btRigidBody* bodies[n+1]{};
    std::unique_ptr<btTypedConstraint> native[n];
    btJointFeedback feedback[n]{};
    d6x::World sim{&dispatch,&broad,&conf};
    H w=0,id[n+1]{},j[n]{};
    D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,dt};
    D6TOptionsV2 options{};
    bool tgs,plain,warm,phase,restart,external,bullet;
    int steps=0;
    Driver(const char* name,int k){
        const std::string s(name);
        tgs=s.find("tgs")!=s.npos;
        plain=s=="si";
        restart=s=="phase_restart";
        warm=restart||s.find("warm")!=s.npos;
        phase=s.find("phase")==0;
        bullet=s=="bullet";
        external=!bullet&&s.find("builtin")!=0;
        if(external)OK(sim.bind(w));
        cost::init(sim);
        sim.getSolverInfo().m_numIterations=phase?2*k:k;
        if(tgs)sim.setTgsIterations(k,1);
        expect(sim.getTgsStatus().isOk(),"TGS budget");
        options={D6T_ABI_V2,sizeof options,unsigned(k),unsigned(k),0,0};
        if(warm)options.flags|=D6T_WARM;
        if(restart)options.flags|=D6T_RESTART;
        for(int i=0;i<=n;++i){
            owned[i].reset(new btRigidBody(i?1:0,nullptr,&shape,i?btVector3(1,1,1):btVector3(0,0,0)));
            bodies[i]=owned[i].get();
            cost::add(sim,bodies[i],i);
            if(external)OK(sim.track(*bodies[i],id[i]));
        }
        const auto I=btTransform::getIdentity();
        for(int i=0;i<n;++i){
            auto& a=*bodies[i];auto& b=*bodies[i+1];
            if(external){
                D6InputV1 in{};OK(api.defaults(plain?normal:advanced,&in,sizeof in));
                D6XJointV2 q{};q.version=D6X_ABI_V2;q.size=sizeof q;q.id=i+1;q.backend=tgs?D6X_TGS:D6X_PGS;
                q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
                q.frame_space[0]=q.frame_space[1]=D6X_FRAME_COM;
                q.bodies[0]=id[i];q.bodies[1]=id[i+1];
                q.desc=in.desc;q.desc.axis[0].motion=D6_LOCKED;q.desc.preprocessing=D6_PRE_LEGACY;
                if(plain)OK(host.create(normal,w,&q,sizeof q,j+i));
                else OK(prepared.create(advanced,w,&q,sizeof q,0,j+i));
                if(warm){
                    D6COptionsV2 c{D6C_ABI_V2,sizeof c,D6C_SNAPSHOT|D6C_CACHE|D6C_APPLY,0};
                    OK(cache.configure(w,j[i],&c,sizeof c));
                }
            }else if(bullet){
                auto* z=new btGeneric6DofSpring2Constraint(a,b,I,I);native[i].reset(z);
                z->setLimit(0,0,0);for(int u=1;u<6;++u)z->setLimit(u,1,-1);
                z->enableFeedback(true);z->setJointFeedback(&feedback[i]);
                OK(d6::addBulletPGS(sim,*z,true));
            }else{
                auto* z=new btPhysXD6Constraint(a,b,I,I);native[i].reset(z);
                btPhysXD6Parameters p;
                for(int u=0;u<6;++u)p.m_motion[u]=u?BT_CONSTRAINT_FREE:BT_CONSTRAINT_LOCKED;
                expect(z->setParameters(p).isOk(),"builtin settings");
                if(tgs)OK(d6::addPhysXTGS(sim,*z,true));
                else{sim.addConstraint(z,true);expect(sim.setConstraintBackend(z,BT_CONSTRAINT_BACKEND_BULLET).isOk(),"built-in SI");}
            }
        }
    }
    ~Driver(){
        for(int i=n-1;i>=0;--i){
            if(!external)sim.removeConstraint(native[i].get());
            else if(host.destroy(w,j[i]))std::abort();
        }
        for(int i=n;i>=0;--i){
            if(external&&sim.untrack(id[i]))std::abort();
            sim.removeRigidBody(bodies[i]);
        }
        if(external&&sim.unbind())std::abort();
    }
    void tick(int i){
        bodies[n]->applyCentralForce(btVector3(load(i),0,0));
        if(!external)steps+=sim.stepSimulation(dt,1,dt);
        else if(phase)OK(phases.step(w,&options,sizeof options,&step,sizeof step));
        else OK(host.step(w,&step,sizeof step));
    }
    void sample(Metrics& a){trial::bodies(*this,a);}
    void verify(){
        expect(sim.lastStatus()==D6_OK&&sim.getTgsStatus().isOk()&&(external||steps==pre+frames),"world");
        expect(sim.getNumConstraints()==n&&!dispatch.getNumManifolds()&&sim.getTgsPreparedRowCount()==(tgs?n:0)
           &&!sim.getInterleavedIterationCount()&&!sim.getBulletPreparedContactRowCount(),"island routing");
        for(int i=0;i<n;++i){
            auto* q=sim.getConstraint(i);
            expect(q&&q->isEnabled()&&sim.getConstraintBackend(q)==(tgs?BT_CONSTRAINT_BACKEND_PHYSX_TGS:BT_CONSTRAINT_BACKEND_BULLET),"backend");
            if(!external){
                btTypedConstraint::btConstraintInfo1 info{};q->getInfo1(&info);
                expect(q==native[i].get()&&info.m_numConstraintRows==1,"native row");
                continue;
            }
            D6XJointInfoV2 info{};OK(host.info(w,j[i],&info,sizeof info));
            expect(info.feedback_valid&&!info.broken&&info.batch_valid&&info.completed==pre+frames&&info.prepare_calls==pre+frames,"V2 accounting");
            D6BatchV1 rows{};OK(host.rows(w,j[i],D6X_LAST_BATCH,&rows,sizeof rows,D6PREP_MAX_ROWS));
            expect(rows.count==1&&rows.rows[0].kind==D6_ROW_LINEAR_LOCK&&rows.rows[0].axis==0,"V2 X lock");
            if(phase){
                D6TTraceV2 t{};OK(phases.read(w,j[i],&t,sizeof t));
                expect(t.count==1&&t.completed==pre+frames&&t.flags==options.flags&&
                    t.position_iterations==options.position_iterations&&t.velocity_iterations==options.velocity_iterations,"phase budget");
            }
            if(warm){
                D6CReportV2 c{};OK(cache.report(w,j[i],&c,sizeof c));
                expect(c.capture==D6_REUSE_READY&&c.admission==D6_REUSE_READY&&c.active_count==1,"cache eligibility");
                expect(c.position_seed_rows==unsigned(tgs||phase)&&c.velocity_seed_rows==unsigned((!phase&&!tgs)||restart),"seed masks");
            }
        }
    }
};
}
int main(int argc,char** argv)try{
    using namespace trial;
    if(argc!=4)return 2;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    expect(api.host_scalar_bytes==sizeof(btScalar),"host scalar bytes");
    OK(api.open(argv[3],std::strlen(argv[3]),&m));OK(api.acquire(m,0,&normal));OK(api.acquire(m,D6X_ADVANCED,&advanced));
    OK(api.extension(advanced,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(advanced,D6K_EXT_HOST,D6K_ABI_V2,sizeof prepared,&prepared));
    OK(api.extension(advanced,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(api.extension(advanced,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    run<Driver>(argv[1],std::atoi(argv[2]));
    OK(api.release(normal));OK(api.release(advanced));OK(api.close(m));return 0;
}catch(const std::exception& e){std::fprintf(stderr,"cost %s %s: %s\n",argv[1],argv[2],e.what());return 1;}
