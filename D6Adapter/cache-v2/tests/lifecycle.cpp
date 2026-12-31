#include <d6c/host.h>
#include "world_fixture.hpp"
namespace {
D6CHostV2 c{};
struct Duplicate final:btSolverHooks {
    int requests=0;
    btSolverRowKey identify(const btTypedConstraint&,int i) override {return {1,unsigned(i+1)};}
    bool batch(const btSolverEvent& e,const btSolverBatch& b) override {
        if(e.kind!=BT_HOOK_PREPARED)return true;
        ++requests;return b.seed(0,0);
    }
};
unsigned checks=0;
const char* last="init";
// One dynamic body, two SI joints, one TGS joint. Signed initial totals
// have to be kept separate. The scaled SI policy applies to its whole group.
void group(){
    last="group";
    Case f;f.sim.setTgsIterations(2,1);
    f.create();H ids[3]{f.j,0,0};
    for(int i=1;i<=2;++i){
        auto d=f.d;d.id+=i;d.desc.axis[0].motion=D6_FREE;
        d.desc.axis[i].motion=D6_LOCKED;
        if(i==1)d.desc.mass_scale.linear1=.5f;
        if(i==2)d.backend=D6X_TGS;
        OK(k.create(session,f.w,&d,sizeof d,0,&ids[i]));
    }
    for(int i=0;i<3;++i){
        D6COptionsV2 policy{D6C_ABI_V2,sizeof policy,7,i==1?unsigned(D6_REUSE_ALLOW_SCALED):0u};
        OK(c.configure(f.w,ids[i],&policy,sizeof policy));
    }
    for(int n=0;n<5;++n){
        if(n==2){
            D6COptionsV2 policy{D6C_ABI_V2,sizeof policy,7,D6_REUSE_ALLOW_SCALED};
            OK(c.configure(f.w,f.j,&policy,sizeof policy));
        }
        if(n==4)OK(c.clear(f.w,ids[1]));
        f.body.setLinearVelocity(btVector3(.125,-.25,.5));
        OK(h.step(f.w,&step,sizeof step));
        for(int i=0;i<3;++i){
            D6CReportV2 d{};OK(c.report(f.w,ids[i],&d,sizeof d));
            CHECK(d.context.owner==ids[i] && d.route==unsigned(i==2?D6X_ROUTE_3B:D6X_ROUTE_3A));
            CHECK(d.capture==D6_REUSE_READY && !d.velocity_seed_rows);
            bool active=n>0 && (i||n>=3) && !(n==4 && i==1);
            if(!i && n==1)CHECK(d.admission==D6_REUSE_SOLVER_POLICY_CHANGED);
            CHECK(d.nonzero_seed_rows==unsigned(active));
            const double wanted[3]={.125,-.5,.5};
            CHECK(std::abs(d.seed[0]-(active?wanted[i]:0))<2e-5);
        }
    }
    OK(h.destroy(f.w,ids[2]));OK(h.destroy(f.w,ids[1]));f.close();
}
void anchor(unsigned backend){
    last="anchor";
    Case f;
    f.floor.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
    f.floor.setActivationState(DISABLE_DEACTIVATION);
    f.sim.addRigidBody(&f.floor,1,0);H id=0;OK(f.sim.track(f.floor,id));
    f.d.frame_space[0]=D6X_FRAME_COM;f.d.bodies[0]=id;f.d.backend=backend;
    f.create();
    for(int n=0;n<4;++n){
        D6COptionsV2 o{D6C_ABI_V2,sizeof o,7,n>1?unsigned(D6_REUSE_KINEMATIC_ANCHORS):0u};
        OK(c.configure(f.w,f.j,&o,sizeof o));
        f.body.setLinearVelocity(btVector3(.125,0,0));OK(h.step(f.w,&step,sizeof step));
        D6CReportV2 d{};OK(c.report(f.w,f.j,&d,sizeof d));
        CHECK(d.capture==D6_REUSE_READY && d.nonzero_seed_rows==unsigned(n==3));
        if(n==1)CHECK(d.admission==D6_REUSE_SOLVER_POLICY_CHANGED);
    }
    OK(h.destroy(f.w,f.j));OK(f.sim.untrack(id));OK(f.sim.untrack(f.a));
    f.sim.removeRigidBody(&f.body);f.sim.removeRigidBody(&f.floor);OK(f.sim.unbind());
}
void run(unsigned route){
    Case f(true);
    f.sim.setTgsIterations(2,1);
    f.d.backend=route;
    f.create();
    H& j=f.j;
    const H initial=j;
    const H w=f.w;
    D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,7,0};
    D6CReportV2 d{};
    D6CSnapshotV2 s{};
    D6CacheV1 history{};
    auto configure=[&](){OK(c.configure(w,j,&opt,sizeof opt));};
    auto noSample=[&](){
        CHECK(c.report(w,j,&d,sizeof d)==D6X_NO_SAMPLE);
        CHECK(c.snapshot(w,j,&s,sizeof s)==D6X_NO_SAMPLE);
        CHECK(h.impulses(w,j,D6X_READ_REUSABLE,&history,sizeof history)==D6X_NO_SAMPLE);
    };
    auto go=[&](const char* name,bool warm=false,int reason=-1,D6XStepV2 tick=step){
        last=name;
        f.body.setLinearVelocity(btVector3(.125f,0,0));
        OK(h.step(w,&tick,sizeof tick));
        OK(c.report(w,j,&d,sizeof d));OK(c.snapshot(w,j,&s,sizeof s));
        ++checks;
        std::fprintf(out,"%u,%s,%llu,%llu,%llu,%u,%d,%d,%u,%u,%u,%.17g\n",route,name,
            (unsigned long long)(d.context.owner==initial?1:2),(unsigned long long)d.context.epoch,
            (unsigned long long)d.context.substep,d.had_history,d.admission,d.capture,
            d.nonzero_seed_rows,d.active_count,s.map.phases,d.seed[0]);
        std::fflush(out);
        CHECK(d.context.owner==j && s.context.owner==j);
        CHECK((d.admission==D6_REUSE_READY)==warm);
        if(reason>=0)CHECK(int(d.admission)==reason);
        CHECK(bool(d.position_seed_rows|d.velocity_seed_rows)==warm);
        CHECK(d.capture==(d.active_count?D6_REUSE_READY:D6_REUSE_NO_HISTORY));
        if(d.active_count){
            OK(h.impulses(w,j,D6X_READ_REUSABLE,&history,sizeof history));
            CHECK(history.context.substep==d.context.substep && history.context.owner==j);
        }
    };
    noSample();
    CHECK(c.configure(w,j,&opt,sizeof opt-1)==D6_BUFFER_SIZE);
    auto bad=opt;bad.version=0;CHECK(c.configure(w,j,&bad,sizeof bad)==D6_ABI_MISMATCH);
    bad=opt;bad.flags=D6C_APPLY;CHECK(c.configure(w,j,&bad,sizeof bad)==D6_INVALID);
    for(unsigned bit:{unsigned(D6_REUSE_RESTART_VELOCITY),unsigned(D6_REUSE_SINGLE_STAGE),
                       unsigned(D6_REUSE_WARM_START),unsigned(D6_REUSE_STORED_DELTA),1u<<30}){
        bad=opt;bad.reuse_flags=bit;CHECK(c.configure(w,j,&bad,sizeof bad)==D6_INVALID);
    }
    configure();go("cold");configure();go("same-policy",true);CHECK(d.nonzero_seed_rows==1);
    CHECK(c.report(w,j,&d,sizeof d-1)==D6_BUFFER_SIZE);
    CHECK(c.snapshot(w,j,&s,sizeof s-1)==D6_BUFFER_SIZE);
    OK(c.clear(w,j));noSample();go("clear");go("ready",true);
    auto shortDt=step;shortDt.dt/=2;
    go("dt",false,D6_REUSE_TIME_STEP_CHANGED,shortDt);
    go("dt-reset",false,D6_REUSE_TIME_STEP_CHANGED);
    f.body.setMassProps(2,btVector3(1,1,1));f.body.updateInertiaTensor();
    go("mass",false,D6_REUSE_MASS_CHANGED);
    f.body.setMassProps(2,btVector3(1,1,2));f.body.updateInertiaTensor();
    go("inertia",false,D6_REUSE_MASS_CHANGED);
    auto t=f.body.getCenterOfMassTransform();t.getOrigin().setY(.01f);
    f.body.setCenterOfMassTransform(t);
    go("teleport",false,D6_REUSE_EXTERNAL_POSE_CHANGED);
    f.sim.getSolverInfo().m_solverMode^=SOLVER_RANDMIZE_ORDER;
    go("mode",false,D6_REUSE_SOLVER_POLICY_CHANGED);
    opt.reuse_flags=D6_REUSE_CONTACTS;configure();noSample();go("policy-change");
    opt.reuse_flags=0;configure();go("policy-reset");
    D6XJointV2 scaled{};OK(h.get(w,j,&scaled,sizeof scaled));scaled.desc.mass_scale.linear1=.5f;
    OK(h.update(w,j,&scaled,sizeof scaled));go("scale-cold");
    go("scale-denied",false,D6_REUSE_SOLVER_POLICY_CHANGED);
    opt.reuse_flags=D6_REUSE_ALLOW_SCALED;configure();go("scale-new-policy");go("scale-permitted",true);
    CHECK(d.nonzero_seed_rows==1);
    scaled.desc.mass_scale.linear1=1;OK(h.update(w,j,&scaled,sizeof scaled));
    opt.reuse_flags=0;configure();go("scale-reset");
    OK(h.control(w,j,D6X_DISABLE));noSample();OK(h.step(w,&step,sizeof step));noSample();
    OK(h.control(w,j,D6X_ENABLE));go("enabled");
    OK(h.control(w,j,D6X_SLEEP));noSample();OK(h.control(w,j,D6X_WAKE));go("wake");
    OK(h.reroute(w,j,route==D6X_PGS?D6X_TGS:D6X_PGS));noSample();go("reroute");go("rerouted-ready",true);
    OK(h.reroute(w,j,route));noSample();go("route-reset");
    OK(r.set_stored(w,1));noSample();go("stored");go("stored-ready",true);
    D6XJointV2 desc{};OK(h.get(w,j,&desc,sizeof desc));
    desc.desc.axis[0].motion=D6_FREE;OK(h.update(w,j,&desc,sizeof desc));noSample();go("empty");
    CHECK(!s.map.active_count && !s.map.phases && !d.active_count && !d.route && !d.context.position_iterations);
    desc.desc.axis[0].motion=D6_LOCKED;OK(h.update(w,j,&desc,sizeof desc));go("nonempty");
    btRigidBody other(1,nullptr,&f.shape,btVector3(1,1,1));other.setFlags(0);
    f.sim.addRigidBody(&other,1,0);H second=0;OK(f.sim.track(other,second));
    OK(h.get(w,j,&desc,sizeof desc));desc.bodies[1]=second;
    OK(h.rebind(w,j,&desc,sizeof desc));noSample();go("new-end");
    desc.bodies[1]=f.a;OK(h.rebind(w,j,&desc,sizeof desc));noSample();
    OK(f.sim.untrack(second));f.sim.removeRigidBody(&other);go("original-end");
    OK(h.thresholds(w,j,.001,.001));noSample();
    f.body.setLinearVelocity(btVector3(1,0,0));OK(h.step(w,&step,sizeof step));
    D6XJointInfoV2 info{};OK(h.info(w,j,&info,sizeof info));CHECK(info.broken);noSample();
    OK(h.control(w,j,D6X_REPAIR));OK(h.thresholds(w,j,1e8,1e8));OK(h.control(w,j,D6X_ENABLE));
    go("repair");
    opt.flags=D6C_SNAPSHOT;configure();OK(h.step(w,&step,sizeof step));
    OK(c.snapshot(w,j,&s,sizeof s));CHECK(c.report(w,j,&d,sizeof d)==D6X_NO_SAMPLE);
    CHECK(h.impulses(w,j,D6X_READ_REUSABLE,&history,sizeof history)==D6X_NO_SAMPLE);
    opt.flags=D6C_CACHE;configure();OK(h.step(w,&step,sizeof step));
    OK(c.report(w,j,&d,sizeof d));CHECK(c.snapshot(w,j,&s,sizeof s)==D6X_NO_SAMPLE);
    CHECK(!d.had_history);OK(h.impulses(w,j,D6X_READ_REUSABLE,&history,sizeof history));
    opt.flags=0;configure();OK(h.step(w,&step,sizeof step));noSample();
    opt.flags=7;configure();go("reactivate");
    auto multi=step;multi.substeps=3;auto before=d.context.substep;
    go("substeps",true,-1,multi);CHECK(d.context.substep==before+3);
    Duplicate conflict;
    CHECK(btStepWithSolverHooks(f.sim,conflict,step.dt,0,step.dt)<0);
    CHECK(conflict.requests==1);noSample();
    go("after-abort");go("recovered",true);
    H old=j;OK(h.destroy(w,j));CHECK(c.clear(w,old)==D6X_STALE);f.create();CHECK(old!=j);
    configure();go("recreated");CHECK(!d.had_history);
    f.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"backend,case,owner_generation,epoch,substep,history,admission,capture,seed_mask,active,phases,seed0\n");
    H m=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));OK(api.open(argv[1],std::strlen(argv[1]),&m));
    OK(api.acquire(m,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    CHECK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof c-1,&c)==D6_BUFFER_SIZE);
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof c,&c));
    CHECK(c.scalar_bytes==sizeof(btScalar) && c.report_bytes==sizeof(D6CReportV2) &&
          c.options_bytes==sizeof(D6COptionsV2) && c.snapshot_bytes==sizeof(D6CSnapshotV2));
    run(D6X_PGS);run(D6X_TGS);anchor(D6X_PGS);anchor(D6X_TGS);group();
    OK(api.release(session));OK(api.close(m));OK(api.can_unload());
    CHECK(!std::ferror(out) && std::fclose(out)==0);
    std::printf("LIFECYCLE PASS samples=%u backends=2 conflicts=2 anchor=8 shared=15\n",checks);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"%s: %s\n",last,e.what());return 1;}
