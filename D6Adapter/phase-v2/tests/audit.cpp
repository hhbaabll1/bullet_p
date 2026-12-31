// Independently observe actual phase boundary velocities via the generic hook.
// Verify that rejecting a post-tick cannot commit a staged break.
#include <d6t/host.h>
#include "world_fixture.hpp"
namespace {
D6THostV2 t{};
D6CHostV2 c{};
int posts=0,failAt=0;
void post(btDynamicsWorld*,btScalar){
    if(++posts==failAt)throw std::runtime_error("post-tick rejected");
}
struct Watch:btSolverHooks {
    int n[3]{},ends[3]{},phases=0;
    bool reject=false;
    double first[3]{},last[3]{},delta[3]{};
    btSolverRowKey identify(const btTypedConstraint&,int i) override {return {7,unsigned(i)+1};}
    bool batch(const btSolverEvent& e,const btSolverBatch& b) override {
        if(e.kind==BT_HOOK_PHASE)++phases;
        if(e.kind!=BT_HOOK_BEFORE && e.kind!=BT_HOOK_AFTER)return true;
        if(e.phase<1 || e.phase>2 || e.backend!=BT_HOOK_SI || b.size()!=1)return false;
        btSolverRowSample r;
        if(!b.read(0,r))return false;
        if(e.kind==BT_HOOK_BEFORE){
            if(e.iteration!=n[e.phase]++)return false;
            if(e.iteration==0){
                first[e.phase]=r.impulse;
                delta[e.phase]=r.deltaVelocity[1].x();
            }else if(r.impulse!=last[e.phase])return false;
            if(reject && e.phase==BT_HOOK_VELOCITY)return false;
        }else{
            ++ends[e.phase];last[e.phase]=r.impulse;
        }
        return true;
    }
};
struct Call {
    H world;
    D6TOptionsV2 o{D6T_ABI_V2,sizeof o,3,2,D6T_RESTART|D6T_WARM,0};
    D6XStepV2 tick=step;
    static int drive(void* x){
        auto& a=*static_cast<Call*>(x);
        return t.step(a.world,&a.o,sizeof a.o,&a.tick,sizeof a.tick)==D6_OK?1:-1;
    }
};
void boundaries(){
    Case f;
    f.sim.getSolverInfo().m_numIterations=1;
    f.sim.getSolverInfo().m_leastSquaresResidualThreshold=1e10f;
    auto pose=f.body.getCenterOfMassTransform();
    pose.getOrigin().setX(.03125f);f.body.setCenterOfMassTransform(pose);
    f.body.setInterpolationWorldTransform(pose);
    f.sim.setInternalTickCallback(post);
    f.create();
    D6COptionsV2 opts{D6C_ABI_V2,sizeof opts,7,0};
    OK(c.configure(f.w,f.j,&opts,sizeof opts));
    Call driver{f.w};
    D6TTraceV2 trace{};
    D6CReportV2 rep{};
    auto none=[&](){
        CHECK(t.read(f.w,f.j,&trace,sizeof trace)==D6X_NO_SAMPLE);
        CHECK(c.report(f.w,f.j,&rep,sizeof rep)==D6X_NO_SAMPLE);
    };
    for(int i=0;i<7;++i){
        if(i==3)driver.o.flags=D6T_WARM;
        Watch w;w.reject=(i==5);
        f.body.setLinearVelocity(btVector3(.25f,0,0));
        int rc=btRunWithSolverHooks(f.sim,w,Call::drive,&driver);
        if(w.reject){
            CHECK(rc<0);none();continue;
        }
        CHECK(rc==1 && w.phases==2 && w.n[1]==3 && w.ends[1]==3 && w.n[2]==2 && w.ends[2]==2);
        OK(t.read(f.w,f.j,&trace,sizeof trace));OK(c.report(f.w,f.j,&rep,sizeof rep));
        CHECK(trace.integrated==2 && trace.count==1 && f.sim.getSolverInfo().m_numIterations==1);
        const auto& row=trace.rows[0];
        CHECK(w.first[1]==row.position_initial && w.first[2]==row.velocity_initial);
        CHECK(w.last[1]==row.position_total && w.last[2]==row.velocity_total);
        CHECK(w.delta[1]==-w.first[1] && w.delta[2]==-w.first[2]);
        if(i==1){
            CHECK(w.first[1]!=w.first[2] && w.first[1] && w.first[2]);
            CHECK(rep.velocity_seed_rows==1 && rep.position_seed_rows==1);
        }
        if(i==3 || i==6)CHECK(!rep.position_seed_rows);
        if(i>=3)CHECK(w.first[2]==w.last[1] && !rep.velocity_seed_rows);
        std::fprintf(out,"%d,%u,%u,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",i,trace.flags,
            trace.velocity_seed_rows,rep.admission,w.first[1],w.last[1],w.first[2],w.last[2],w.delta[1],w.delta[2]);
    }
    OK(h.thresholds(f.w,f.j,.01,1e6));
    failAt=posts+1;
    f.body.setLinearVelocity(btVector3(.25f,0,0));
    CHECK(Call::drive(&driver)<0);none();
    D6XJointInfoV2 info{};OK(h.info(f.w,f.j,&info,sizeof info));
    CHECK(!info.broken && info.enabled && !info.feedback_valid && info.completed==6);
    failAt=0;
    f.body.setLinearVelocity(btVector3(.25f,0,0));CHECK(Call::drive(&driver)==1);
    OK(t.read(f.w,f.j,&trace,sizeof trace));CHECK(trace.broken);
    f.close();
}
void velocityOnly(){
    Case f;
    auto pose=btTransform::getIdentity();pose.getOrigin().setX(-step.dt*.25);
    f.body.setCenterOfMassTransform(pose);f.body.setInterpolationWorldTransform(pose);
    f.body.setLinearVelocity(btVector3(.25,0,0));f.create();
    D6COptionsV2 options{D6C_ABI_V2,sizeof options,7,0};
    OK(c.configure(f.w,f.j,&options,sizeof options));Call call{f.w};
    CHECK(Call::drive(&call)==1);CHECK(Call::drive(&call)==1);
    D6TTraceV2 trace{};D6CReportV2 report{};D6XJointInfoV2 info{};
    OK(t.read(f.w,f.j,&trace,sizeof trace));OK(c.report(f.w,f.j,&report,sizeof report));
    OK(h.info(f.w,f.j,&info,sizeof info));
    CHECK(trace.rows[0].position_initial==0 && trace.rows[0].velocity_initial==.25);
    CHECK(report.nonzero_seed_rows==1 && info.seeded==1 && info.max_seed==.25);
    f.close();
}
void endpoints(bool kinematic){
    Case f;
    btDefaultMotionState motion;
    btRigidBody b(kinematic?0:1,&motion,&f.shape,kinematic?zero:btVector3(1,1,1));
    b.setFlags(0);
    if(kinematic)b.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
    b.setActivationState(DISABLE_DEACTIVATION);
    f.sim.addRigidBody(&b,1,0);H id=0;OK(f.sim.track(b,id));
    f.d.frame_space[0]=D6X_FRAME_COM;f.d.bodies[0]=id;
    f.create();
    f.body.setLinearVelocity(btVector3(.25,0,0));
    Call call{f.w};call.o.flags=D6T_RESTART;
    if(kinematic){
        CHECK(Call::drive(&call)<0);
        motion.m_graphicsWorldTrans.setOrigin(btVector3(step.dt,0,0));
        call.o.flags|=D6T_KINEMATIC;
    }
    const int oldBatch=f.sim.getSolverInfo().m_minimumSolverBatchSize;
    CHECK(Call::drive(&call)==1);
    CHECK(f.sim.getSolverInfo().m_minimumSolverBatchSize==oldBatch);
    D6TTraceV2 tr{};OK(t.read(f.w,f.j,&tr,sizeof tr));
    CHECK(tr.integrated==(kinematic?2u:3u));
    CHECK(b.getLinearVelocity().x()==(kinematic?1:.125));
    CHECK(f.body.getLinearVelocity().x()==b.getLinearVelocity().x());
    OK(h.destroy(f.w,f.j));OK(f.sim.untrack(id));OK(f.sim.untrack(f.a));
    f.sim.removeRigidBody(&b);f.sim.removeRigidBody(&f.body);OK(f.sim.unbind());
}
void alter(btDynamicsWorld* w,btScalar){
    auto* b=btRigidBody::upcast(w->getCollisionObjectArray()[0]);
    b->setLinearFactor(btVector3(.5,1,1));
}
void guardAndBreak(){
    Case f;f.create();Call driver{f.w};driver.o.flags=D6T_RESTART;
    f.sim.setInternalTickCallback(alter,nullptr,true);
    CHECK(Call::drive(&driver)<0);
    f.sim.setInternalTickCallback(nullptr,nullptr,true);
    f.body.setLinearFactor(btVector3(1,1,1));
    f.body.setLinearVelocity(btVector3(.25,0,0));
    OK(h.thresholds(f.w,f.j,1,1e6));
    driver.tick.substeps=3;CHECK(Call::drive(&driver)==1);
    D6TTraceV2 trace{};OK(t.read(f.w,f.j,&trace,sizeof trace));
    CHECK(trace.completed==1 && trace.broken && trace.rows[0].velocity_total==.25);
    OK(h.control(f.w,f.j,D6X_REPAIR));
    CHECK(t.read(f.w,f.j,&trace,sizeof trace)==D6X_NO_SAMPLE);
    OK(h.control(f.w,f.j,D6X_ENABLE));
    auto d=f.d;d.desc.axis[0].motion=D6_FREE;OK(h.update(f.w,f.j,&d,sizeof d));
    driver.tick.substeps=1;CHECK(Call::drive(&driver)==1);
    OK(t.read(f.w,f.j,&trace,sizeof trace));CHECK(trace.count==0 && !trace.broken);
    f.close();
}
void lateFailure(){
    Case f;f.create();f.sim.setInternalTickCallback(post);
    Call driver{f.w};driver.o.flags=D6T_RESTART;
    driver.tick.substeps=3;failAt=posts+2;
    CHECK(Call::drive(&driver)<0 && posts==failAt);
    D6XJointInfoV2 info{};OK(h.info(f.w,f.j,&info,sizeof info));CHECK(info.completed==1);
    D6TTraceV2 r{};CHECK(t.read(f.w,f.j,&r,sizeof r)==D6X_NO_SAMPLE);
    failAt=0;driver.tick.substeps=1;
    CHECK(Call::drive(&driver)==1);OK(t.read(f.w,f.j,&r,sizeof r));CHECK(r.completed==2);
    OK(h.step(f.w,&step,sizeof step));CHECK(t.read(f.w,f.j,&r,sizeof r)==D6X_NO_SAMPLE);
    f.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"frame,flags,velocity_seed,admission,p_initial,p_total,v_initial,v_total,p_delta,v_delta\n");
    H m=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));OK(api.open(argv[1],std::strlen(argv[1]),&m));
    OK(api.acquire(m,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof c,&c));
    CHECK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof t-1,&t)==D6_BUFFER_SIZE);
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof t,&t));
    CHECK(t.scalar_bytes==sizeof(btScalar) && t.options_bytes==sizeof(D6TOptionsV2) && t.trace_bytes==sizeof(D6TTraceV2));
    boundaries();lateFailure();velocityOnly();endpoints(false);endpoints(true);guardAndBreak();
    OK(api.release(session));OK(api.close(m));OK(api.can_unload());
    CHECK(!std::ferror(out) && std::fclose(out)==0);
    std::printf("PHASE AUDIT PASS observed=6 velocity_abort=1 post_abort=2 velocity_only=1 endpoints=2 latch=1 empty=1\n");return 0;
}catch(const std::exception& e){std::fprintf(stderr,"phase audit: %s\n",e.what());return 1;}
