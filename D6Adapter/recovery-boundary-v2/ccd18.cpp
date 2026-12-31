// A public request fails after real TGS writeback, inside sweep-CCD contact
// modification. No mocked sweep, low-level solver call or fabricated history.
#define main prior_routing18
#include "routing.cpp"
#undef main
#include <d6l/host.h>
#include <d6lr/host.h>

namespace {
D6LHostV2 life18{};
unsigned policy18=0,failAt18=0;
bool snap18=false;
const char* stage18="open";

struct Witness18 : btPhysXContactSceneCallbacks, btPhysXConstraintBreakListener {
    Rig* f=nullptr;
    bool inject=false,valid=true; unsigned exception=0;
    unsigned edits=0,blocked=0,events=0,breaks=0;
    bool sawBreak=false;
    double integratedX=0;
    unsigned int filterPair(const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,bool) override {
        return BT_PHYSX_SCENE_CONTACT_DEFAULT|BT_PHYSX_SCENE_DETECT_CCD|BT_PHYSX_SCENE_MODIFY|
            BT_PHYSX_SCENE_NOTIFY_FOUND|BT_PHYSX_SCENE_NOTIFY_CCD;
    }
    void modifyCcdContact(const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,btPhysXContactPoint& p) override {
        ++edits;if(exception==1)throw std::runtime_error("CCD modifier");
        if(!inject)return;
        integratedX=f->body.getCenterOfMassPosition().x();
        sawBreak=f->sim.getConstraint(0)->isPhysXBroken();
        // Only public entry points. None should be able to mutate a busy world.
        blocked+=h.step(f->w,&step,sizeof step)==D6_BUSY;
        blocked+=h.control(f->w,f->j,D6X_DISABLE)==D6_BUSY;
        blocked+=h.update(f->w,f->j,&f->d,sizeof f->d)==D6_BUSY;
        blocked+=h.rebind(f->w,f->j,&f->d,sizeof f->d)==D6_BUSY;
        blocked+=life18.capacity(f->w,f->j,0)==D6_BUSY;
        p.m_normal=zero; // deliberately rejected by Scene::Sweep::prepare
    }
    void onSceneEvents(const btPhysXContactSceneEvent* e,int count) override {
        for(int i=0;i<count;++i)if(e[i].m_ccdContact>=0)++events;
        if(events && exception==2)throw std::runtime_error("CCD report");
    }
    void onConstraintBreak(const btPhysXConstraintBreak* e,int count) override {
        for(int i=0;i<count;++i){
            valid&=e[i].constraint==f->sim.getConstraint(0) && e[i].feedback.m_broken;
            ++breaks;if(exception==3)throw std::runtime_error("constraint break");
        }
    }
};

struct Trial18 {
    Witness18 cb;
    btBoxShape slab{btVector3(.05f,4,4)};
    btRigidBody wall{0,nullptr,&slab,zero};
    Rig f;
    explicit Trial18(unsigned flight):f(-X*btScalar(flight),8,2){
        auto& route=f.sim.getContactRouting();
        btPhysXContactSceneParameters scene;
        scene.m_enableCcd=true;scene.m_ccdPairFlags=BT_PHYSX_SCENE_DETECT_CCD;
        CHECK(route.setSceneContactGeneration(true,scene).isOk());
        CHECK(route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk());
        f.sim.addRigidBody(&wall);
        btPhysXContactSceneShapeSettings cfg;
        auto& mat=cfg.m_material.m_values;
        mat.m_staticFriction=mat.m_dynamicFriction=mat.m_restitution=0;
        for(auto* b:{&f.body,&wall})CHECK(route.setSceneShapeSettings(*b,cfg).isOk());
        btPhysXCcdBodySettings ccd;ccd.m_enableCcd=true;
        CHECK(route.setSceneCcdBodySettings(f.body,ccd).isOk());
        // One metre per step on X. The saturated D6 and external payload act
        // on Y, independently of the time of impact on the vertical wall.
        f.body.setLinearVelocity(X*128);
        if(mixed)f.follower.setLinearVelocity(X*128);
        f.d.desc.preprocessing=D6_PRE_LEGACY;
        f.d.desc.axis[1].drive={0,128,8,0,1};
        f.d.desc.axis[1].target_velocity=16;
        // btVector3's default constructor leaves components unspecified.
        f.feedback.m_appliedForceBodyA=Y*3;f.feedback.m_appliedForceBodyB=-Y*3;
        f.feedback.m_appliedTorqueBodyA=X*2;f.feedback.m_appliedTorqueBodyB=-X*2;
        f.start();
        if(snap18)OK(h.thresholds(f.w,f.j,4,2048));
        OK(life18.capacity(f.w,f.j,2));
        D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,D6C_SNAPSHOT|D6C_CACHE|D6C_APPLY,D6_REUSE_ALLOW_MOVING};
        OK(history.configure(f.w,f.j,&opt,sizeof opt));
        cb.f=&f;route.setSceneCallbacks(&cb);
        CHECK(f.sim.getConstraintLifecycle().setBreakListener(&cb).isOk());
    }
    void stop(){
        OK(d6r_protect(f.w,0));
        f.sim.getContactRouting().setSceneCallbacks(nullptr);
        CHECK(f.sim.getConstraintLifecycle().setBreakListener(nullptr).isOk());
        f.stop(wall);
    }
    void load(){
        f.body.applyCentralForce(Y*8);
        f.body.applyTorque(Y*2);
        f.body.setHitFraction(.375f);
        f.body.setInterpolationLinearVelocity(btVector3(3,4,5));
        f.body.setInterpolationAngularVelocity(btVector3(6,7,8));
    }
    D6Status run(unsigned n){
        auto q=step;q.substeps=n;return h.step(f.w,&q,sizeof q);
    }
    D6XJointInfoV2 info(){
        D6XJointInfoV2 v{};OK(h.info(f.w,f.j,&v,sizeof v));return v;
    }
    unsigned read(D6LSampleV2 (&rows)[2]){
        uint32_t n=0;OK(life18.history(f.w,f.j,rows,sizeof rows[0],2,&n));return n;
    }
    void cold(){
        D6CReportV2 c{};OK(history.report(f.w,f.j,&c,sizeof c));
        CHECK(c.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2));
        CHECK(!c.had_history && !c.nonzero_seed_rows && !c.position_seed_rows && !c.velocity_seed_rows);
    }
};

void sameBody18(const btRigidBody& a,const btRigidBody& b){
    CHECK(a.getCenterOfMassTransform()==b.getCenterOfMassTransform());
    CHECK(a.getCenterOfMassRotation()==b.getCenterOfMassRotation());
    CHECK(a.getInterpolationWorldTransform()==b.getInterpolationWorldTransform());
    CHECK(a.getLinearVelocity()==b.getLinearVelocity() && a.getAngularVelocity()==b.getAngularVelocity());
    CHECK(a.getInterpolationLinearVelocity()==b.getInterpolationLinearVelocity());
    CHECK(a.getInterpolationAngularVelocity()==b.getInterpolationAngularVelocity());
    CHECK(a.getPushVelocity()==b.getPushVelocity() && a.getTurnVelocity()==b.getTurnVelocity());
    CHECK(a.getTotalForce()==b.getTotalForce() && a.getTotalTorque()==b.getTotalTorque());
    CHECK(a.getActivationState()==b.getActivationState() && a.getDeactivationTime()==b.getDeactivationTime());
    CHECK(a.getHitFraction()==b.getHitFraction());
}

void match18(Trial18& a,Trial18& b,unsigned completed,bool broken){
    sameBody18(a.f.body,b.f.body);
    if(mixed){
        sameBody18(a.f.follower,b.f.follower);
        CHECK(a.f.link.internalGetAppliedImpulse()==b.f.link.internalGetAppliedImpulse());
        CHECK(a.f.feedback.m_appliedForceBodyA==b.f.feedback.m_appliedForceBodyA);
        CHECK(a.f.feedback.m_appliedForceBodyB==b.f.feedback.m_appliedForceBodyB);
    }
    const auto x=a.info(),y=b.info();
    CHECK(x.completed==completed && x.completed==y.completed && x.prepare_calls==y.prepare_calls);
    CHECK(x.revision==y.revision && x.enabled==y.enabled && x.broken==y.broken && bool(x.broken)==broken);
    D6LSampleV2 u[2]{},v[2]{};
    const unsigned used=a.read(u);CHECK(used==b.read(v) && used==std::min(2u,completed));
    for(unsigned i=0;i<used;++i){
        CHECK(u[i].sequence==completed-used+i+1 && u[i].sequence==v[i].sequence);
        CHECK(u[i].revision==v[i].revision && u[i].dt==step.dt && u[i].dt==v[i].dt);
        CHECK(u[i].backend==D6X_TGS && u[i].backend==v[i].backend);
        CHECK(u[i].broken==v[i].broken && bool(u[i].broken)==(broken && i+1==used));
        NEAR(u[i].force[1][1],8);
        for(int j=0;j<3;++j){
            CHECK(u[i].host_linear_impulse[j]==v[i].host_linear_impulse[j]);
            CHECK(u[i].host_angular_impulse[j]==v[i].host_angular_impulse[j]);
            for(int e=0;e<2;++e){
                CHECK(u[i].force[e][j]==v[i].force[e][j] && u[i].torque[e][j]==v[i].torque[e][j]);
                CHECK(u[i].linear_impulse[e][j]==v[i].linear_impulse[e][j]);
                CHECK(u[i].angular_impulse[e][j]==v[i].angular_impulse[e][j]);
            }
        }
    }
}

void sample18(Trial18& a,D6Status status,unsigned done,unsigned undo,double toi,double impulse){
    auto& f=a.f;
    D6LStatsV2 stats{};OK(life18.stats(f.w,&stats,sizeof stats));
    D6LSampleV2 data[2]{};const auto used=a.read(data);
    const auto info=a.info();const auto& cb=a.cb;
    std::fprintf(out,"%zu,%s,%d,%u,%u,%u,%s,%d,%llu,%llu,%llu,%u,%u,%u,%u,%u,%u,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
        sizeof(btScalar),mixed?"3B":"2",native,policy18,failAt18,unsigned(snap18),stage18,int(status),
        (unsigned long long)stats.committed,(unsigned long long)stats.rolled_back,(unsigned long long)stats.failed,
        used,info.feedback_valid,info.broken,cb.edits,cb.blocked,cb.events,cb.breaks,unsigned(cb.sawBreak),
        cb.integratedX,double(f.body.getCenterOfMassPosition().x()),double(f.body.getLinearVelocity().x()),
        double(f.body.getTotalForce().y()),double(f.body.getTotalTorque().y()),toi,impulse);
    std::fflush(out);
    CHECK(stats.committed==done && stats.rolled_back==undo && stats.failed==0);
}

void check18(){
    // Pre-fill the two-entry ring before a third-substep failure. Whole-call
    // recovery must undo two actual overwrites, not just its last sample.
    const unsigned prefix=failAt18==1?0:2;
    const unsigned flight=prefix+failAt18;
    const unsigned kept=policy18==1?failAt18-1:0;
    const unsigned undone=failAt18-kept;
    stage18="setup";
    Trial18 a(flight),ref(flight);
    OK(d6r_protect(a.f.w,policy18));
    if(prefix){
        OK(a.run(prefix));OK(ref.run(prefix));match18(a,ref,prefix,false);
        D6CReportV2 c{};OK(history.report(a.f.w,a.f.j,&c,sizeof c));
        CHECK(c.position_seed_rows==1 && c.nonzero_seed_rows==1 && !c.velocity_seed_rows);
    }
    a.load();ref.load();if(kept)OK(ref.run(kept));
    stage18="abort";a.cb.inject=true;
    const auto rc=a.run(failAt18+1); // the remaining step must never run
    auto& route=a.f.sim.getContactRouting();
    sample18(a,rc,prefix+kept,undone,0,0);
    CHECK(rc!=D6_OK && a.cb.edits==1 && a.cb.blocked==5);
    CHECK(a.cb.sawBreak==snap18 && a.cb.integratedX>-.55);
    CHECK(!a.cb.events && !a.cb.breaks && !a.f.sim.getConstraintLifecycle().getBreakEvents().size());
    CHECK(!route.getSceneCcdContacts().size());
    match18(a,ref,prefix+kept,false);
    D6CReportV2 noSample{};
    CHECK(history.report(a.f.w,a.f.j,&noSample,sizeof noSample)==D6X_NO_SAMPLE);
    CHECK(!a.info().feedback_valid && !a.info().batch_valid);
    if(!kept)CHECK(a.f.body.getTotalForce()==Y*8 && a.f.body.getTotalTorque()==Y*2);
    stage18="retry";a.cb.inject=false;
    OK(history.clear(ref.f.w,ref.f.j));
    // Expose the first new substep so that cold admission can be checked.
    OK(a.run(1));OK(ref.run(1));
    if(!snap18){a.cold();ref.cold();}
    if(undone>1){
        CHECK(!a.cb.events && a.cb.edits==1);
        OK(a.run(undone-1));OK(ref.run(undone-1));
    }
    CHECK(a.f.sim.getTgsStatus().isOk() && route.getStatus().isOk());
    CHECK(!route.getSceneFallbackPairCount() && !a.f.sim.getBulletPreparedContactRowCount());
    CHECK(a.f.sim.getBulletPreparedJointRowCount()==3*mixed && a.f.sim.getTgsPreparedRowCount()==1);
    CHECK(a.f.sim.getInterleavedIterationCount()==10*mixed);
    CHECK(!route.getPreparedNormalRowCount() && route.getSceneNarrowPhaseStatistics().m_ccdSweeps>0);
    const auto& impacts=route.getSceneCcdContacts();
    const auto& oracle=ref.f.sim.getContactRouting().getSceneCcdContacts();
    CHECK(impacts.size()==1 && oracle.size()==1);
    const auto& hit=impacts[0];
    CHECK(hit.m_responded && hit.m_clipped && hit.m_normalImpulse>0 && hit.m_fraction>0 && hit.m_fraction<1);
    CHECK(hit.m_pairId==oracle[0].m_pairId && hit.m_shapes[0].m_id==oracle[0].m_shapes[0].m_id);
    CHECK(hit.m_normalImpulse==oracle[0].m_normalImpulse && hit.m_fraction==oracle[0].m_fraction);
    sample18(a,D6_OK,flight,undone,hit.m_fraction,hit.m_normalImpulse);
    CHECK(a.cb.valid && a.cb.edits==2 && a.cb.events==1 && a.cb.breaks==unsigned(snap18));
    CHECK(a.f.sim.getConstraintLifecycle().getBreakEvents().size()==int(snap18));
    CHECK(a.info().feedback_valid==unsigned(!snap18));
    CHECK(a.f.body.getTotalForce()==zero && a.f.body.getTotalTorque()==zero);
    checkValue(a.f.body.getCenterOfMassPosition().x(),-.55,__LINE__,.002);
    checkValue(a.f.body.getLinearVelocity().x(),0,__LINE__,.002);
    if(mixed)CHECK(a.f.reaction().length()>1e-6);
    match18(a,ref,flight,snap18);
    if(snap18){
        CHECK(h.control(a.f.w,a.f.j,D6X_ENABLE)==D6_BUSY);
        OK(h.control(a.f.w,a.f.j,D6X_REPAIR));OK(h.control(a.f.w,a.f.j,D6X_ENABLE));
        CHECK(!a.info().broken && a.info().enabled);
    }
    a.stop();ref.stop();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"bytes,route,native,policy,fail_at,break_case,stage,status,committed,rolled_back,failed,history,feedback,broken,edits,busy,events,breaks,saw_break,integrated_x,x,vx,force_y,torque_y,toi,impulse\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof history,&history));
    OK(api.extension(session,D6L_EXT_HOST,D6L_ABI_V2,sizeof life18,&life18));
    for(mixed=0;mixed<2;++mixed)for(native=0;native<2;++native)for(policy18=1;policy18<=2;++policy18){
        failAt18=1;snap18=false;check18();snap18=true;check18();
        failAt18=3;snap18=false;check18();
    }
    for(mixed=0;mixed!=2;++mixed)for(native=0;native!=2;++native)for(policy18=1;policy18<=2;++policy18)
    for(unsigned where=1;where<=3;++where){
        failAt18=1;snap18=where==3;
        Trial18 a(1),ref(1);
        OK(d6r_protect(a.f.w,policy18));
        a.load();ref.load();a.cb.exception=where;
        stage18=where==1?"throw_modify":where==2?"throw_report":"throw_break";
        auto rc=a.run(1);
        CHECK(rc!=D6_OK && a.cb.edits==1 && a.cb.events==unsigned(where==2) && a.cb.breaks==unsigned(where==3));
        CHECK(!a.f.sim.getConstraintLifecycle().busy() && !a.f.sim.getConstraintLifecycle().getBreakEvents().size());
        CHECK(!a.f.sim.getContactRouting().getSceneCcdContacts().size());
        match18(a,ref,0,false);sample18(a,rc,0,1,0,0);
        a.cb.exception=0;
        OK(a.run(1));OK(ref.run(1));
        match18(a,ref,1,snap18);
        CHECK(a.cb.edits==2 && a.cb.events==1+unsigned(where==2) && a.cb.breaks==2*unsigned(where==3));
        const auto& impacts=a.f.sim.getContactRouting().getSceneCcdContacts();
        CHECK(impacts.size()==1 && impacts[0].m_responded);
        CHECK(impacts[0].m_pairId==ref.f.sim.getContactRouting().getSceneCcdContacts()[0].m_pairId);
        stage18="retry_callback";sample18(a,D6_OK,1,1,impacts[0].m_fraction,impacts[0].m_normalImpulse);
        a.stop();ref.stop();
    }
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"route=%s native=%d policy=%u fail_at=%u snap=%d stage=%s %s\n",
        mixed?"3B":"2",native,policy18,failAt18,int(snap18),stage18,e.what());return 1;
}
