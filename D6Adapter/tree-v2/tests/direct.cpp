#include "tree_fixture.hpp"
namespace {
enum class Pair { World, Rigid, Reversed, Same, Cross, Scaled };
void direct(Pair pair,const char* name) {
    test=name;
    Scene f;
    const bool same=pair==Pair::Same,cross=pair==Pair::Cross,world=pair==Pair::World;
    f.add(f.tree,same?3:2,3);
    auto& w=f.w;
    ArticulationEndpoint a(f.tree,1),b;
    if (same) b={f.tree,2};
    else if (cross) { f.add(f.other,2,0); b={f.other,1}; }
    else if (!world) {
        w.addRigidBody(&f.body,1,0);
        b=Endpoint(&f.body);
        if (pair==Pair::Reversed) std::swap(a,b);
    }
    const int objects=w.getNumCollisionObjects();
    auto p=f.lockX();
    if (pair==Pair::Scaled) OK(p.setMassScale({1,1,2,1}));
    H j=0;
    OK(w.create(12,a,b,p,tgs,j));
    CHECK(j && w.getNumCollisionObjects()==objects && w.getNumTgsConstraints()==1 && !w.getNumConstraints());
    CHECK(w.reroute(j,pgs)==D6_UNSUPPORTED && w.update(j,p,pgs)==D6_UNSUPPORTED);
    OK(w.capacity(j,2));
    f.run();
    JointInfo out;
    OK(w.info(j,out));
    CHECK(out.backend==tgs && out.revision==1 && out.feedbackValid && !out.broken);
    CHECK(out.prepareCalls==1 && out.completed==1);
    // J=3/(1/2 + scale/2). A world endpoint has zero inverse mass.
    const btScalar expected=world?0:(pair==Pair::Scaled?2:btScalar(1.5));
    const auto& t=f.tree.getState();
    if (!world) near(same?t.m_jointVelocity[1]:cross?f.other.getState().m_jointVelocity[0]:
                     f.body.getLinearVelocity().x(),expected);
    near(t.m_jointPosition[0],expected*dt);
    near(out.forceA.x(),-out.forceB.x());
    const auto signedJ=(pair==Pair::Reversed?2:-2)*(3-expected);
    f.report("lock",t.m_jointVelocity[0],expected,out.forceA.x()*dt,signedJ);
    std::vector<ImpulseSample> history;
    OK(w.history(j,history));
    CHECK(history.size()==1 && history[0].backend==tgs && history[0].sequence==1);
    near(history[0].linearImpulseA.x(),signedJ);
    near(history[0].linearImpulseB.x(),-signedJ);
    const auto rows=f.replay(j,1);
    CHECK(rows.rows[0].axis==0 && rows.rows[0].kind==D6_ROW_LINEAR_LOCK);
    near(rows.mass_scale.linear1,pair==Pair::Scaled?2:1);

    // Removing a tree externally releases the host connector. Reusing its
    // stable id must not let the old handle address the replacement.
    CHECK(w.removeArticulation(f.tree).isOk());
    CHECK(!w.getNumTgsConstraints() && !w.getConstraintLifecycle().find(12));
    CHECK(w.info(j,out)==D6X_STALE && w.destroy(j)==D6X_STALE);
    if (cross) {
        H replacement=0;
        OK(w.create(12,{f.other,1},{},p,tgs,replacement));
        CHECK(replacement!=j && w.enable(j,false)==D6X_STALE);
        OK(w.info(replacement,out));
        CHECK(out.enabled && !out.completed);
        OK(w.destroy(replacement));
        CHECK(w.removeArticulation(f.other).isOk());
    }
    if (f.body.isInWorld()) w.removeRigidBody(&f.body);
}

void angular() {
    test="twist";
    Scene f; f.add(f.tree,2,0,true);
    auto& w=f.w;
    Parameters p;
    OK(w.defaults(p));
    p.useForceLimits(true);
    p.useExtendedLimits(true);
    OK(p.setDrive(Drive::Twist,{0,100,32,0,1}));
    OK(p.setTarget(identityPose(),{0,0,0},{8,0,0}));
    H j=0;
    OK(w.create(8,{}, {f.tree,1},p,tgs,j));
    OK(w.capacity(j,3));
    f.run(1,4);
    JointInfo out;
    OK(w.info(j,out));
    CHECK(out.prepareCalls==4 && out.completed==4 && out.feedbackValid);
    // The angular target acts on J0*w0 - J1*w1.
    const auto rows=f.replay(j,1);
    near(rows.rows[0].velocity_target,8);near(rows.rows[0].angular1.x,1);
    f.report("world_A",f.tree.getState().m_jointVelocity[0],-32*dt*4/4,out.torqueB.x()*dt,-32*dt);
    std::vector<ImpulseSample> samples;
    OK(w.history(j,samples));
    CHECK(samples.size()==3);
    for (unsigned i=0;i<3;++i) {
        CHECK(samples[i].sequence==i+2 && samples[i].dt==dt && !samples[i].broken);
        near(samples[i].angularImpulseB.x(),-32*dt);
    }
    // The host break test uses side A's solver-space angular impulse.
    near(out.hostAngularImpulse.x(),0);
    CHECK(w.thresholds(j,BT_LARGE_FLOAT,5)==D6_UNSUPPORTED);
    const auto old=j;
    OK(w.destroy(old));
    OK(w.create(8,{f.tree,1},{},p,tgs,j));
    CHECK(j!=old && w.repair(old)==D6X_STALE);
    OK(w.capacity(j,2));
    OK(w.thresholds(j,BT_LARGE_FLOAT,5));
    const auto before=f.tree.getState().m_jointVelocity[0];
    f.run();
    OK(w.info(j,out));
    CHECK(out.broken && out.completed==1);
    OK(w.history(j,samples));
    CHECK(samples.size()==1 && samples[0].broken);
    near(samples[0].torqueA.x(),32);
    f.report("break",f.tree.getState().m_jointVelocity[0]-before,32*dt/4,
             samples[0].hostAngularImpulse.x(),32*dt);
    f.run(0);
    OK(w.history(j,samples));
    CHECK(samples.size()==1 && samples[0].broken);
    OK(w.repair(j));
    OK(w.thresholds(j,BT_LARGE_FLOAT,BT_LARGE_FLOAT));
    OK(w.enable(j,true));
    CHECK(w.setArticulationLinkMassProperties(f.tree,1,2,one*8,I,true).isOk());
    const auto repaired=f.tree.getState().m_jointVelocity[0];
    f.run();
    OK(w.info(j,out));
    CHECK(!out.broken && out.feedbackValid && out.completed==2);
    OK(w.history(j,samples));
    CHECK(samples.size()==2 && samples[0].broken && !samples[1].broken && samples[1].sequence==2);
    f.report("repair_inertia8",f.tree.getState().m_jointVelocity[0]-repaired,32*dt/8,out.torqueA.x()*dt,32*dt);
    OK(w.destroy(j));
    CHECK(w.removeArticulation(f.tree).isOk());
}

void guards() {
    test="lifecycle";
    Scene f; f.add(f.tree,2,0,false,btScalar(.25));
    auto& w=f.w;
    auto p=f.lockX();
    OK(p.setFrame(0,FrameSpace::Actor,identityPose()));
    const ArticulationEndpoint a(f.tree,1);
    H j=0,bad=0;
    CHECK(w.create(1,a,{},p,pgs,bad)==D6_UNSUPPORTED);
    CHECK(w.create(1,{f.other,1},{},p,tgs,bad)==D6_INVALID);
    CHECK(w.create(1,{f.tree,-1},{},p,tgs,bad)==D6_INVALID);
    CHECK(w.create(1,{f.tree,2},{},p,tgs,bad)==D6_INVALID);
    CHECK(w.create(1,a,a,p,tgs,bad)==D6_INVALID);
    CHECK(w.create(1,Endpoint(w.getArticulationJointEndpoint(f.tree,1)),{},p,tgs,bad)==D6_INVALID);
    CHECK(!bad && !w.getNumTgsConstraints() && !w.getConstraintLifecycle().getNbConstraints());
    OK(w.create(1,a,{},p,tgs,j));
    CHECK(w.create(1,a,{},p,tgs,bad)==D6_DUPLICATE_ID);
    D6Pose pos;
    OK(w.frame(j,0,FrameSpace::Com,pos));near(pos.p.x,-.25);
    btTransform offset=I;offset.setOrigin(X*btScalar(.5));
    CHECK(w.setArticulationLinkMassProperties(f.tree,1,4,one,offset,true).isOk());
    OK(w.frame(j,0,FrameSpace::Com,pos));near(pos.p.x,-.5);
    OK(w.frame(j,0,FrameSpace::World,pos));near(pos.p.x,0);
    CHECK(w.sleep(j)==D6_UNSUPPORTED);
    CHECK(f.tree.setRuntimeSettings(btPhysXRuntimeSettings()).isOk());
    OK(w.capacity(j,4));
    f.run();
    near(f.tree.getState().m_jointVelocity[0],0);
    f.replay(j,1);
    OK(w.sleep(j));CHECK(f.tree.isSleeping());
    f.run(0);
    JointInfo out;
    OK(w.info(j,out));
    CHECK(!out.feedbackValid && !out.hasLastBatch && out.completed==1);
    std::vector<ImpulseSample> samples;
    OK(w.history(j,samples));CHECK(samples.size()==1);
    OK(w.wake(j));CHECK(!f.tree.isSleeping());
    OK(p.setMotion(Axis::X,Motion::Free));
    OK(w.update(j,p,tgs));
    f.run(0);
    f.replay(j,0);
    // Apply a saturated drive to measure the updated mass independently
    // of the frame queries. With the link on side A the force is negative.
    p.useForceLimits(true);
    OK(p.setDrive(Drive::X,{0,128,16,0,1}));
    OK(p.setTarget(identityPose(),{8,0,0},{0,0,0}));
    OK(w.update(j,p,tgs));
    f.run();
    OK(w.info(j,out));
    CHECK(out.feedbackValid);
    f.replay(j,1);
    f.report("mass4",f.tree.getState().m_jointVelocity[0],-16*dt/4,out.forceA.x()*dt,-16*dt);
    OK(w.destroy(j));
    CHECK(!w.getNumTgsConstraints() && w.removeArticulation(f.tree).isOk());
}
}

int main(int argc,char** argv) try {
    CHECK(argc==3);
    csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"session,case,stage,speed_or_delta,expected_speed_or_delta,impulse,expected_impulse,extended_rows,rigid_rows,bullet_rows\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    for (bool advanced:{false,true}) {
        mode=advanced?"advanced_raw":"standard";
        OK(api.acquire(module,advanced?unsigned(D6X_ADVANCED):0u,&session));
        direct(Pair::World,"link_world");direct(Pair::Rigid,"link_rigid");
        direct(Pair::Reversed,"rigid_link");direct(Pair::Same,"same_tree");
        direct(Pair::Cross,"cross_tree");direct(Pair::Scaled,"scaled");
        angular();guards();
        OK(api.release(session));
    }
    OK(api.close(module));OK(api.can_unload());
    CHECK(records==20 && replays==20);
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::printf("TREE DIRECT PASS sessions=2 pairs=12 impulses=%u source_replays=%u\n",records,replays);
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"tree direct %s %s %s\n",mode,test,e.what());
    return 1;
}
