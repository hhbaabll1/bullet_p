// Same twelve courses as the frozen SDK. Both bodies, initial momenta and
// solver budgets are defined before any reference trace is read.
#include <d6x/host.hpp>
#include <d6t/host.h>
#include <btBulletDynamicsCommon.h>
#include "final_cases.hpp"
#include <cstring>
#include <string>
namespace {
using H = D6XHandle;
using namespace finalcase;
D6XApiV2 api{};
D6XHostV2 host{};
D6KHostV2 prepared{};
D6THostV2 phases{};
H module=0,advanced=0,normal=0;
FILE *stages=nullptr;
const char* test="";
const char* solver="";
int frame=0;
#define CHECK(x) do { if(!(x)) throw std::runtime_error(#x); } while(0)
#define OK(x) do { auto rc_=(x); if(rc_!=D6_OK)throw std::runtime_error(std::string(#x)+" status "+std::to_string(rc_)); } while(0)
enum Route { SI, Advanced, TGS, TwoPhase };
const char* engine[]={"v2_si","v2_pgs","v2_tgs","v2_phase"};

void sample(const Case& c, int index, const btRigidBody& b){
    const auto p=b.getCenterOfMassPosition(), v=b.getLinearVelocity(), w=b.getAngularVelocity();
    const auto q=b.getOrientation();
    for (btScalar x:{p.y(),p.z(),q.y(),q.z(),v.y(),v.z(),w.y(),w.z()})
        CHECK(std::abs(double(x))<=1e-6);
    emit(solver,c,frame,index,p.x(),q.x(),q.w(),v.x(),w.x());
}
D6DescV1 setup(H session,Mode m){
    D6InputV1 x{};OK(api.defaults(session,&x,sizeof x));
    auto& d=x.desc;
    auto& a=d.axis[0];
    d.limits_are_forces=1;
    if(m==LockX)a.motion=D6_LOCKED;
    if(m==LockTwist)d.angular_locked=1;
    if(m==LimitX){
        a.motion=D6_LIMITED;
        a.lower=-.0625f;a.upper=.0625f;
        a.limit.bounce_threshold=2;
        d.linear_intervals_enabled=1;
    }
    if(m==DriveX){a.drive={0,128,16,0,0};a.target_velocity=8;}
    if(m==DriveTwist){d.twist={0,128,16,0,0};d.angular_velocity.x=8;}
    return d;
}
void run(const Case& c,Route r) {
    solver=engine[r];test=c.name;frame=0;
    const bool tgs=r==TGS;
    const unsigned n=c.mode==Free?0:c.mode==LimitX?2:1;
    H session=r==SI?normal:advanced;
    btDefaultCollisionConfiguration conf;
    btCollisionDispatcher dispatcher(&conf);
    btDbvtBroadphase broad;
    btSphereShape sphere(.125f);
    const btVector3 unit(1,1,1),zero(0,0,0);
    btRigidBody a(c.massA,nullptr,&sphere,c.massA?unit:zero),b(c.massB,nullptr,&sphere,unit);
    d6x::World sim(&dispatcher,&broad,&conf);
    H w=0,j=0;
    OK(sim.bind(w));
    sim.setGravity(zero);
    auto& si=sim.getSolverInfo();
    CHECK(std::abs(double(si.m_erp)-.2)<1e-7);
    si.m_splitImpulse=false;
    si.m_solverMode&=~(SOLVER_RANDMIZE_ORDER|SOLVER_USE_WARMSTARTING);
    si.m_numIterations=r==TwoPhase?5:4;
    sim.setTgsIterations(4,1);
    CHECK(sim.getTgsStatus().isOk());
    D6XJointV2 d{};
    d.version=D6X_ABI_V2;d.size=sizeof d;d.id=1;d.backend=tgs?D6X_TGS:D6X_PGS;
    d.actor_in_com[0]=d.actor_in_com[1]=d6::identityPose();
    d.frame_space[0]=d.frame_space[1]=D6X_FRAME_COM;
    d.desc=setup(session,c.mode);
    auto add=[&](btRigidBody& body,float vx,float wx,H& key){
        body.setFlags(0);body.setDamping(0,0);
        body.setCenterOfMassTransform(btTransform::getIdentity());
        if(body.getInvMass()){
            body.setActivationState(DISABLE_DEACTIVATION);
            body.setLinearVelocity(btVector3(vx,0,0));
            body.setAngularVelocity(btVector3(wx,0,0));
        }else CHECK(vx==0 && wx==0);
        sim.addRigidBody(&body,0,0);
        OK(sim.track(body,key));
    };
    add(a,c.vxA,c.wxA,d.bodies[0]);add(b,c.vxB,c.wxB,d.bodies[1]);
    if(r==SI)OK(host.create(session,w,&d,sizeof d,&j));
    else OK(prepared.create(session,w,&d,sizeof d,0,&j));
    D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,dt};
    const D6TOptionsV2 opts{D6T_ABI_V2,sizeof opts,4,1,0,0};
    for(frame=1;frame<=steps;++frame){
        if(r==TwoPhase){
            OK(phases.step(w,&opts,sizeof opts,&step,sizeof step));
            if(n){
                D6TTraceV2 tr{};
                OK(phases.read(w,j,&tr,sizeof tr));
                CHECK(tr.position_iterations==4 && tr.velocity_iterations==1 && !tr.flags);
                CHECK(tr.count==n && tr.completed==unsigned(frame) && tr.integrated==(c.massA?3u:2u));
                for(unsigned k=0;k<n;++k){
                    const auto& z=tr.rows[k];
                    std::fprintf(stages,"%s,%d,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                        c.name,frame,k,z.position_rhs,z.velocity_rhs,z.position_total,z.velocity_total,z.lower,z.upper);
                }
            }
        }else OK(host.step(w,&step,sizeof step));
        CHECK(sim.lastStatus()==D6_OK && sim.getTgsStatus().isOk());
        CHECK(sim.getNumConstraints()==1 && !dispatcher.getNumManifolds());
        auto* q=sim.getConstraint(0);
        CHECK(q && q->isEnabled() && sim.getConstraintBackend(q)==
              (tgs?BT_CONSTRAINT_BACKEND_PHYSX_TGS:BT_CONSTRAINT_BACKEND_BULLET));
        CHECK(sim.getTgsPreparedRowCount()==int(tgs?n:0) &&
              (!tgs || !sim.getBulletPreparedJointRowCount()) &&
              !sim.getBulletPreparedContactRowCount() && !sim.getInterleavedIterationCount());
        D6XJointInfoV2 info{};OK(host.info(w,j,&info,sizeof info));
        CHECK(info.backend==d.backend && !info.broken && info.feedback_valid && info.batch_valid);
        CHECK(info.completed==unsigned(frame) && info.prepare_calls==unsigned(frame));
        D6BatchV1 rows{};OK(host.rows(w,j,D6X_LAST_BATCH,&rows,sizeof rows,D6PREP_MAX_ROWS));
        CHECK(rows.count==n);
        sample(c,0,a);sample(c,1,b);
    }
    OK(host.destroy(w,j));
    CHECK(!sim.getNumConstraints());
    OK(sim.untrack(d.bodies[1]));OK(sim.untrack(d.bodies[0]));
    sim.removeRigidBody(&b);sim.removeRigidBody(&a);
    OK(sim.unbind());
}
}
int main(int argc,char** argv) try {
    CHECK(argc==3);
    stages=std::fopen(argv[2],"wx");CHECK(stages);
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    CHECK(api.host_scalar_bytes==sizeof(btScalar));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,0,&normal));
    OK(api.acquire(module,D6X_ADVANCED,&advanced));
    OK(api.extension(advanced,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(advanced,D6K_EXT_HOST,D6K_ABI_V2,sizeof prepared,&prepared));
    OK(api.extension(advanced,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    for(auto r:{SI,Advanced,TGS,TwoPhase})for(const auto& c:finalcase::cases)run(c,r);
    OK(api.release(normal));OK(api.release(advanced));
    OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(stages) && !std::fclose(stages) && !std::ferror(stdout));
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"V2 trajectory %s/%s frame %d %s\n",solver,test,frame,e.what());
    return 1;
}
