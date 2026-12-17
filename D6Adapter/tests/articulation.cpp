#include <d6adapter/joint.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cstdio>
#include <stdexcept>

#define CHECK(x) do { if (!(x)) {std::fprintf(stderr,"%s:%d ",__func__,__LINE__);throw std::runtime_error(#x);} } while (0)
namespace {
using namespace d6;
const btVector3 X(1,0,0),one(1,1,1),zero(0,0,0);
const btTransform I=btTransform::getIdentity();
const btScalar dt=btScalar(1)/128;
bool near(btScalar a,btScalar b,btScalar eps=btScalar(4e-5)) { return btFabs(a-b)<eps; }
struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase bp;
    btPhysXArticulationConstraintSolver solver;
    btSphereShape sphere{btScalar(.1)};
    btRigidBody a{2,nullptr,&sphere,one}, b{2,nullptr,&sphere,one};
    btPhysXArticulation tree,other;
    btPhysXArticulationDynamicsWorld w{&dispatcher,&bp,solver,&config};
    Scene() { w.setGravity(zero); w.getSolverInfo().m_numIterations=9; }
    void add(btPhysXArticulation& t,int n,btScalar speed,bool turn=false,btScalar com=0) {
        btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
        links.resize(n);
        for (int i=1;i<n;++i) {
            auto& l=links[i];
            l.m_parentIndex=0;
            l.m_jointType=turn?BT_CONSTRAINT_ART_REVOLUTE:BT_CONSTRAINT_ART_PRISMATIC;
            l.m_motion[turn?BT_CONSTRAINT_TWIST:BT_CONSTRAINT_X]=BT_CONSTRAINT_FREE;
            l.m_mass=2; l.m_inertia=one*4;
            l.m_comLocalPose.setOrigin(X*com);
        }
        CHECK(t.initialize(&t==&tree?8:9,true,links).isOk());
        auto state=t.getState();
        state.m_jointVelocity[0]=speed;
        CHECK(t.setState(state).isOk());
        btPhysXArticulationTgsInput input;
        input.m_linkCfmScales.resize(n,0); // closed-form impulse check
        CHECK(w.addArticulation(t,input).isOk());
    }
    void step(int n=1) {
        CHECK(w.stepSimulation(n*dt,n,dt)==n);
        const auto& status=w.getArticulationStatus();
        if (!status.isOk()) std::fprintf(stderr,"host: %d %s\n",status.m_code,status.m_message);
        CHECK(status.isOk());
        CHECK(!w.getBulletContactRowCount());
    }
};
Parameters lock(const Session& s) {
    Parameters p;
    CHECK(Parameters::defaults(s,p)==D6_OK && p.setMotion(Axis::X,Motion::Locked)==D6_OK);
    return p;
}
// The external D6 acts only on ordinary rigids. A Bullet P2P drives a
// second mass, and the host Fixed constraint transmits the load to the tree.
void coexist(const Session& s,Backend route,bool connected) {
    Scene f;
    f.add(f.tree,2,0);
    auto& w=f.w;
    w.addRigidBody(&f.a,1,0);
    w.addRigidBody(&f.b,1,0);
    btPoint2PointConstraint bullet(f.a,f.b,zero,zero);
    w.addConstraint(&bullet);
    auto* view=w.getArticulationJointEndpoint(f.tree,1);
    CHECK(view);
    btPhysXFixedConstraint fixed(*view,f.b,I,I);
    if (connected) CHECK(w.addTgsConstraint(fixed).isOk());
    Parameters p;
    CHECK(Parameters::defaults(s,p)==D6_OK);
    CHECK(p.setDrive(Drive::X,{0,128,16,0,1})==D6_OK);
    p.useForceLimits(true);
    CHECK(p.setTarget(identityPose(),{8,0,0},{0,0,0})==D6_OK);
    Joint j;
    CHECK(j.createArticulation(s,w,17,{},Endpoint(&f.a),p,route)==D6_OK);
    JointInfo out;
    for (int i=0;i<2;++i) {
        if (i) {
            route=route==Backend::PGS?Backend::TGS:Backend::PGS;
            CHECK(j.setBackend(route)==D6_OK);
        }
        const bool pgs=route==Backend::PGS;
        f.step();
        CHECK(j.info(out)==D6_OK && out.backend==route && out.feedbackValid);
        const auto v=f.tree.getState().m_jointVelocity[0];
        const auto u=f.a.getLinearVelocity().x(),z=f.b.getLinearVelocity().x();
        std::printf("coexist %s connected=%d pgs=%d rigid=%d ext=%d sweeps=%d v=%.8g,%.8g,%.8g F=%.7g\n",
            pgs?"PGS":"TGS",int(connected),w.getBulletJointRowCount(),w.getPreparedRigidJointRowCount(),
            w.getPreparedExtendedJointRowCount(),w.getTgsSweepCount(),double(u),double(z),double(v),double(out.forceB.x()));
        if (connected || !pgs) CHECK(w.getTgsSweepCount()>=5);
        CHECK(out.prepareCalls==unsigned(i+1) && near(out.forceB.x(),16));
        CHECK(w.getBulletJointRowCount()==(pgs?4:3));
        CHECK(w.getPreparedRigidJointRowCount()==(pgs?0:1));
        CHECK(w.getPreparedExtendedJointRowCount()==(connected?6:0));
        CHECK(near(2*(u+z+v),(i+1)*16*dt) && u>0 && z>0);
        CHECK(connected?v>0:v==0);
    }
    CHECK(j.destroy()==D6_OK);
    if (connected) w.removeConstraint(&fixed);
    w.removeConstraint(&bullet);
    w.removeRigidBody(&f.b); w.removeRigidBody(&f.a);
    CHECK(w.removeArticulation(f.tree).isOk());
}
enum class Pair { World, Rigid, Reversed, Same, Cross, Scaled };
void direct(const Session& s,Pair pair,const char* name) {
    Scene f;
    const bool same=pair==Pair::Same,cross=pair==Pair::Cross,world=pair==Pair::World;
    f.add(f.tree,same?3:2,3);
    auto& w=f.w;
    ArticulationEndpoint a(f.tree,1),b;
    if (same) b={f.tree,2};
    else if (cross) { f.add(f.other,2,0); b={f.other,1}; }
    else if (!world) {
        w.addRigidBody(&f.a,1,0); b=Endpoint(&f.a);
        if (pair==Pair::Reversed) std::swap(a,b);
    }
    const int objects=w.getNumCollisionObjects();
    auto p=lock(s);
    if (pair==Pair::Scaled) CHECK(p.setMassScale({1,1,2,1})==D6_OK);
    Joint j;
    CHECK(j.createArticulation(s,w,12,a,b,p)==D6_OK);
    CHECK(w.getNumCollisionObjects()==objects && w.getNumTgsConstraints()==1 && !w.getNumConstraints());
    CHECK(j.setBackend(Backend::PGS)==D6_UNSUPPORTED && j.rebind({},Endpoint(&f.a))==D6_UNSUPPORTED);
    CHECK(j.setHistoryCapacity(8)==D6_UNSUPPORTED);
    f.step();
    JointInfo out;
    CHECK(j.info(out)==D6_OK && out.backend==Backend::TGS && out.revision==1);
    CHECK(out.feedbackValid && out.prepareCalls==1 && !out.broken);
    const btScalar expected=world?0:(pair==Pair::Scaled?2:btScalar(1.5));
    const auto& t=f.tree.getState();
    const auto v=t.m_jointVelocity[0];
    const auto u=same?t.m_jointVelocity[1]:cross?f.other.getState().m_jointVelocity[0]:f.a.getLinearVelocity().x();
    const auto impulse=btFabs(out.forceA.x()*dt);
    std::printf("direct %s ext=%d v=%.9g u=%.9g J=%.9g\n",name,w.getPreparedExtendedJointRowCount(),
                double(v),double(u),double(impulse));
    CHECK(w.getPreparedExtendedJointRowCount()==1 && !w.getBulletJointRowCount() && !w.getPreparedRigidJointRowCount());
    CHECK(near(v,expected) && near(t.m_jointPosition[0],expected*dt) && near(u,expected));
    CHECK(near(impulse,2*(3-expected)) && near(out.forceA.x(),-out.forceB.x()));
    D6InputV1 input; D6BatchV1 rows;
    CHECK(j.lastPrepared(input,rows)==D6_OK && rows.count==1 && rows.rows[0].axis==0);
    CHECK(w.removeArticulation(f.tree).isOk());
    CHECK(!j.alive() && !w.getNumTgsConstraints() && !w.getConstraintLifecycle().find(12));
    CHECK(j.info(out)==D6_NO_JOINT && j.destroy()==D6_NO_JOINT);
    if (cross) CHECK(w.removeArticulation(f.other).isOk());
    if (f.a.isInWorld()) w.removeRigidBody(&f.a);
}
void angular(const Session& s) {
    Scene f; f.add(f.tree,2,0,true);
    auto& w=f.w;
    Parameters p;
    CHECK(Parameters::defaults(s,p)==D6_OK);
    p.useForceLimits(true);
    p.useExtendedLimits(true);
    CHECK(p.setDrive(Drive::Twist,{0,100,32,0,1})==D6_OK);
    CHECK(p.setTarget(identityPose(),{0,0,0},{8,0,0})==D6_OK);
    Joint j;
    CHECK(j.createArticulation(s,w,8,{}, {f.tree,1},p)==D6_OK);
    f.step(4);
    JointInfo out;
    CHECK(j.info(out)==D6_OK && out.prepareCalls==4 && out.feedbackValid);
    const auto v=f.tree.getState().m_jointVelocity[0];
    std::printf("direct twist v=%.8g torque=%.8g\n",double(v),double(out.torqueB.x()));
    // PhysXD6DrivePrep passes +angularVelocity.x to J0*w0 - J1*w1.
    D6InputV1 input; D6BatchV1 rows;
    CHECK(j.lastPrepared(input,rows)==D6_OK && rows.count==1);
    CHECK(near(rows.rows[0].velocity_target,8) && near(rows.rows[0].angular1.x,1));
    CHECK(near(v,-32*dt*4/4) && near(out.torqueB.x(),-32) && w.getPreparedExtendedJointRowCount()==1);
    CHECK(near(out.hostAngularImpulse.x(),0) && j.setBreakForce(BT_LARGE_FLOAT,5)==D6_UNSUPPORTED);
    std::printf("twist world-A impulse=%.8g\n",double(out.hostAngularImpulse.x()));
    CHECK(j.destroy()==D6_OK);
    CHECK(j.createArticulation(s,w,8,{f.tree,1},{},p)==D6_OK);
    CHECK(j.setBreakForce(BT_LARGE_FLOAT,5)==D6_OK);
    f.step();
    CHECK(j.info(out)==D6_OK);
    const auto& feedback=w.getConstraintLifecycle().find(8)->getPhysXTgsFeedback();
    std::printf("twist link-A impulse=%.8g torque=%.7g broken=%d\n",double(feedback.m_angularImpulse.x()),double(feedback.m_torqueA.x()),int(out.broken));
    CHECK(near(feedback.m_angularImpulse.x(),32*dt) && near(feedback.m_torqueA.x(),32));
    CHECK(out.broken);
    f.step(); CHECK(!w.getPreparedExtendedJointRowCount());
    CHECK(j.repair()==D6_OK && j.setEnabled(true)==D6_OK);
    CHECK(j.setBreakForce(BT_LARGE_FLOAT,BT_LARGE_FLOAT)==D6_OK);
    f.step();
    CHECK(j.info(out)==D6_OK && !out.broken && out.feedbackValid && w.getPreparedExtendedJointRowCount()==1);
    CHECK(j.destroy()==D6_OK && w.removeArticulation(f.tree).isOk());
}
void guards(const Session& s,const Session& advanced) {
    Scene f; f.add(f.tree,2,0,false,btScalar(.25));
    auto& w=f.w;
    Joint j,bad;
    auto p=lock(s);
    CHECK(p.setFrame(0,FrameSpace::Actor,identityPose())==D6_OK);
    const ArticulationEndpoint a(f.tree,1);
    CHECK(j.createArticulation(advanced,w,1,a,{},p)==D6_UNSUPPORTED);
    CHECK(j.createArticulation(s,w,1,a,{},p,Backend::PGS)==D6_UNSUPPORTED);
    CHECK(j.createArticulation(s,w,1,{f.other,1},{},p)==D6_INVALID);
    CHECK(j.createArticulation(s,w,1,{f.tree,-1},{},p)==D6_INVALID);
    CHECK(j.createArticulation(s,w,1,{f.tree,2},{},p)==D6_INVALID);
    CHECK(j.createArticulation(s,w,1,a,a,p)==D6_INVALID);
    CHECK(j.createArticulation(s,w,1,Endpoint(w.getArticulationJointEndpoint(f.tree,1)),{},p)==D6_INVALID);
    CHECK(!j.alive() && !w.getNumTgsConstraints() && !w.getConstraintLifecycle().getNbConstraints());
    CHECK(j.createArticulation(s,w,1,a,{},p)==D6_OK);
    CHECK(bad.createArticulation(s,w,1,a,{},p)==D6_DUPLICATE_ID);
    CHECK(Joint::collectRetired(w,1)==D6_BUSY);
    D6Pose pos;
    CHECK(j.frame(0,FrameSpace::Com,pos)==D6_OK && near(pos.p.x,-.25));
    btTransform offset=I; offset.setOrigin(X*btScalar(.5));
    CHECK(w.setArticulationLinkMassProperties(f.tree,1,4,one,offset,true).isOk());
    CHECK(j.frame(0,FrameSpace::Com,pos)==D6_OK && near(pos.p.x,-.5));
    CHECK(j.frame(0,FrameSpace::World,pos)==D6_OK && near(pos.p.x,0));
    CHECK(j.sleep()==D6_UNSUPPORTED);
    CHECK(f.tree.setRuntimeSettings(btPhysXRuntimeSettings()).isOk());
    CHECK(j.sleep()==D6_OK && f.tree.isSleeping());
    CHECK(j.wake()==D6_OK && !f.tree.isSleeping());
    f.step();
    CHECK(near(f.tree.getState().m_jointVelocity[0],0));
    CHECK(p.setMotion(Axis::X,Motion::Free)==D6_OK);
    CHECK(j.update(p)==D6_OK);
    f.step(); CHECK(!w.getPreparedExtendedJointRowCount());
    CHECK(j.destroy()==D6_OK && !w.getNumTgsConstraints());
    CHECK(w.removeArticulation(f.tree).isOk());
}
}
int main(int argc,char** argv) try {
    if (argc!=2) return 2;
    Module m; Session s,adv;
    CHECK(m.open(argv[1])==D6_OK && m.acquire(s)==D6_OK && m.acquireAdvanced(adv)==D6_OK);
    for (bool connected:{false,true}) for (auto b:{Backend::PGS,Backend::TGS}) coexist(s,b,connected);
    direct(s,Pair::World,"world"); direct(s,Pair::Rigid,"rigid"); direct(s,Pair::Reversed,"reverse");
    direct(s,Pair::Same,"same"); direct(s,Pair::Cross,"cross"); direct(s,Pair::Scaled,"scaled");
    angular(s); guards(s,adv);
    s.reset(); adv.reset(); CHECK(m.close()==D6_OK);
    std::puts("ARTICULATION PASS coexist=4 link_pairs=6 twist=1 lifecycle=1 link_pgs=rejected");
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
