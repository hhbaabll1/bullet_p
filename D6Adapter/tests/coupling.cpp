// Direct coordinate references to two registered external D6s. The two host
// couplings use nonvirtual D6 accessors, so the base-class frames matter.
#include <d6adapter/world.hpp>
#include <d6adapter/joint.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <typeinfo>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#x); } } while (0)
#include "coupling_config.hpp"
namespace {
using d6::Axis;
using d6::Backend;
using d6::Joint;
using d6::JointInfo;
using d6::Parameters;
using d6::Session;
const btScalar dt=btScalar(1)/128;
const btVector3 X(1,0,0),zero(0,0,0);

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatch{&config};
    btDbvtBroadphase broad;
    btSphereShape shape{btScalar(.1)};
    btRigidBody a{1,nullptr,&shape,btVector3(1,1,1)},b{1,nullptr,&shape,btVector3(1,1,1)};
    d6::World world{&dispatch,&broad,&config};
    Scene() {
        world.setGravity(zero);
        world.setTgsIterations(8,2);
        world.getSolverInfo().m_numIterations=16;
        for (auto* body:{&a,&b}) {
            body->setActivationState(DISABLE_DEACTIVATION);
            world.addRigidBody(body,1,0);
        }
    }
};

// A borrowed host coupling must leave the world before either referenced D6.
struct Registration {
    d6::World& world;
    btPhysXCouplingConstraint& joint;
    Registration(d6::World& w,btPhysXCouplingConstraint& j):world(w),joint(j) {
        world.addConstraint(&joint,true);
    }
    ~Registration() { world.removeConstraint(&joint); }
};

using coupling_config::configure;

bool near(btScalar a,btScalar b) { return btFabs(a-b)<btScalar(2e-5); }
btScalar error(btPhysXCouplingConstraint& coupling) {
    btPhysXTgsJointRows rows;
    CHECK(coupling.getPhysXTgsJointRows(rows) && rows.m_rows.size()==1);
    return rows.m_rows[0].m_geometricError;
}

void geometry(Scene& s,btPhysXCouplingConstraint& joint,bool rack,
              Joint& first,Joint& second,const Parameters& pa,const Parameters& pb) {
    // With both body references on side B, native phase tracking yields
    // r*angleA + angleB for Gear and angleA - r*xB for Rack (direction +1).
    const btScalar expected=rack?btScalar(.10):btScalar(.625);
    CHECK(near(error(joint),0));
    s.a.setCenterOfMassPose(zero,btQuaternion(X,btScalar(.25)));
    s.b.setCenterOfMassPose(rack?X*btScalar(.075):zero,btQuaternion(X,rack?0:btScalar(.125)));
    CHECK(near(error(joint),expected));
    CHECK(near(error(joint),expected)); // repeated reads cannot double the travel
    s.a.setCenterOfMassPose(zero,btQuaternion::getIdentity());
    s.b.setCenterOfMassPose(zero,btQuaternion::getIdentity());
    CHECK(near(error(joint),0));

    // Hold both bodies still. Change only D6 local frames through the public API.
    Parameters changedA=pa,changedB=pb;
    D6Pose a=d6::identityPose(),b=d6::identityPose();
    a.q={std::sin(.125f),0,0,std::cos(.125f)};
    if (rack) b.p.x=.075f;
    else b.q={std::sin(.0625f),0,0,std::cos(.0625f)};
    CHECK(changedA.setFrame(1,d6::FrameSpace::Com,a)==D6_OK);
    CHECK(changedB.setFrame(1,d6::FrameSpace::Com,b)==D6_OK);
    CHECK(first.update(changedA)==D6_OK && second.update(changedB)==D6_OK);
    CHECK(near(error(joint),expected));
    CHECK(first.update(pa)==D6_OK && second.update(pb)==D6_OK);
    CHECK(near(error(joint),0));
}

void snapshot(const Session& session,Joint& j,Backend route,unsigned calls,
              uint64_t id,unsigned locked,bool driven) {
    JointInfo info;
    CHECK(j.info(info)==D6_OK && info.backend==route && info.id==id);
    CHECK(info.prepareCalls==calls && info.lastStatus==D6_OK && !info.broken);
    CHECK(info.hasLastBatch);
    D6InputV1 input;
    D6BatchV1 actual,reference;
    CHECK(j.lastPrepared(input,actual)==D6_OK);
    CHECK(actual.locked==locked && actual.limited==0 && actual.count==(driven?6u:5u));
    CHECK(session.prepare(input,reference)==D6_OK && std::memcmp(&actual,&reference,sizeof(actual))==0);
    if (driven) {
        const auto& motor=actual.rows[0];
        CHECK(motor.kind==D6_ROW_ANGULAR_DRIVE && motor.axis==3);
        CHECK(motor.max_impulse==4 && motor.min_impulse==-4 && (motor.flags&D6_DRIVE_LIMIT));
        CHECK(motor.mod0==1024 && motor.mod1==16 && (motor.flags&D6_OUTPUT_FORCE));
        CHECK(near(btFabs(info.torque.x()),4));
    }
}

void exercise(const Session& session,bool rack,Backend start) {
    Scene s;
    auto& w=s.world;
    const auto identity=btTransform::getIdentity();
    const auto pa=configure(session,Axis::Twist,true);
    const auto pb=configure(session,rack?Axis::X:Axis::Twist,false);
    Joint first,second,custom;
    CHECK(first.createReferenced(session,w,701,nullptr,&s.a,pa,start)==D6_OK);
    CHECK(second.createReferenced(session,w,702,nullptr,&s.b,pb,start)==D6_OK);
    auto* a=first.coordinate();
    auto* b=second.coordinate();
    CHECK(a && b && a!=b && w.getNumConstraints()==2);
    CHECK(a->getConstraintType()==PHYSX_D6_CONSTRAINT_TYPE && b->getConstraintType()==PHYSX_D6_CONSTRAINT_TYPE);
    CHECK(typeid(*a)!=typeid(btPhysXD6Constraint) && typeid(*b)!=typeid(btPhysXD6Constraint));
    CHECK((w.getConstraint(0)==a && w.getConstraint(1)==b) ||
          (w.getConstraint(0)==b && w.getConstraint(1)==a));

    btPhysXGearConstraint gear(s.a,s.b,identity,identity);
    btPhysXRackAndPinionConstraint pinion(s.a,s.b,identity,identity);
    btPhysXCouplingConstraint& coupling=rack?static_cast<btPhysXCouplingConstraint&>(pinion):gear;
    CHECK(coupling.setRatio(2).isOk());
    const auto bind=[&](btTypedConstraint* left,btTypedConstraint* right) {
        return rack?pinion.setJoints(left,right,left?701:0,right?702:0).isOk()
                   :gear.setHinges(left,right,left?701:0,right?702:0).isOk();
    };
    CHECK(bind(a,b));
    // A connector-only constraint cannot be presented to the host as a D6.
    CHECK(custom.create(session,w,703,nullptr,&s.a,pa,start)==D6_OK);
    auto* ordinary=w.getConstraintLifecycle().find(703);
    CHECK(ordinary && !custom.coordinate() && !bind(ordinary,b) && !bind(a,ordinary));
    CHECK(custom.destroy()==D6_OK && w.getNumConstraints()==2);
    CHECK(coupling.getReference(0)==a && coupling.getReference(1)==b);
    geometry(s,coupling,rack,first,second,pa,pb);
    CHECK(bind(a,b)); // fresh phase at the restored neutral position
    {
        Registration registration(w,coupling);
        CHECK(w.getNumConstraints()==3);
        CHECK(first.destroy()==D6_BUSY && second.destroy()==D6_BUSY);
        for (unsigned pass=0;pass<2;++pass) {
            const auto route=!pass?start:(start==Backend::PGS?Backend::TGS:Backend::PGS);
            const auto host=route==Backend::PGS?BT_CONSTRAINT_BACKEND_BULLET:BT_CONSTRAINT_BACKEND_PHYSX_TGS;
            if (pass) {
                CHECK(first.setBackend(route)==D6_OK && second.setBackend(route)==D6_OK);
            }
            CHECK(w.setConstraintBackend(&coupling,host).isOk());
            CHECK(first.coordinate()==a && second.coordinate()==b && w.getNumConstraints()==3);
            CHECK(coupling.getReference(0)==a && coupling.getReference(1)==b);
            CHECK(w.getConstraintBackend(a)==host && w.getConstraintBackend(b)==host);
            CHECK(w.stepSimulation(0,3,dt)==0 && w.getTgsStatus().isOk());
            JointInfo left,right;
            CHECK(first.info(left)==D6_OK && second.info(right)==D6_OK);
            CHECK(left.prepareCalls==pass*3 && right.prepareCalls==pass*3);
            const btScalar before=s.a.getAngularVelocity().x();
            CHECK(w.stepSimulation(3*dt,3,dt)==3 && w.getTgsStatus().isOk());
            CHECK(coupling.getStatus().isOk() && a->getStatus().isOk() && b->getStatus().isOk());
            snapshot(session,first,route,(pass+1)*3,701,55,true);
            snapshot(session,second,route,(pass+1)*3,702,rack?62:55,false);
            CHECK(w.getTgsPreparedRowCount()==(route==Backend::TGS?12:0));
            // No applied body load. Only the first external Twist drive powers
            // the system. A fully locked built-in D6 cannot pass this check.
            CHECK(s.a.getAngularVelocity().x()>before+btScalar(1e-4));
            const btScalar follower=rack?s.b.getLinearVelocity().x():-s.b.getAngularVelocity().x();
            CHECK(follower>btScalar(1e-4));
            CHECK(btFabs(coupling.getPhysXTgsFeedback().m_angularImpulse.x())>btScalar(1e-6));
            std::printf("coupling=%s backend=%s pass=%u calls=%llu driver=%.8g follower=%.8g\n",
                        rack?"RackAndPinion":"Gear",route==Backend::PGS?"PGS":"TGS",
                        pass+1,static_cast<unsigned long long>(left.prepareCalls+3),
                        double(s.a.getAngularVelocity().x()),double(follower));
        }
    }
    CHECK(bind(nullptr,nullptr));
    CHECK(first.destroy()==D6_OK && second.destroy()==D6_OK);
    CHECK(!first.coordinate() && !second.coordinate() && w.getNumConstraints()==0);
    CHECK(w.stepSimulation(dt,0)==1 && w.getTgsStatus().isOk());

    // Reuse both IDs. Removing the body or its typed D6 must detach the
    // still-registered borrowed coupling and clear both reference pointers.
    CHECK(first.createReferenced(session,w,701,nullptr,&s.a,pa,start)==D6_OK);
    CHECK(second.createReferenced(session,w,702,nullptr,&s.b,pb,start)==D6_OK);
    CHECK(bind(first.coordinate(),second.coordinate()));
    w.addConstraint(&coupling,true);
    CHECK(w.getNumConstraints()==3);
    if (start==Backend::PGS) w.removeRigidBody(&s.a);
    else w.removeConstraint(first.coordinate());
    CHECK(!first.alive() && second.alive() && w.getNumConstraints()==1);
    CHECK(!coupling.getReference(0) && !coupling.getReference(1));
    CHECK(second.destroy()==D6_OK && w.getNumConstraints()==0);
}
}

int main(int argc,char** argv) try {
    d6::Module module;
    Session session;
    CHECK(argc==2 && module.open(argv[1])==D6_OK && module.acquire(session)==D6_OK);
    for (bool rack:{false,true})
        for (auto route:{Backend::PGS,Backend::TGS}) exercise(session,rack,route);
    session.reset();
    CHECK(module.close()==D6_OK);
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"%s\n",e.what());
    return 1;
}
