// Nine TGS-only combinations. The application's default route stays Bullet.
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h>
#include <BulletDynamics/Dynamics/btPhysXContactRouting.h>
#include "tgs_joints.hpp"
#include "tgs_settings.hpp"
#include <cstdio>

namespace {
const btVector3 zero(0,0,0),unit(1,1,1);
const btScalar dt=btScalar(1)/128;

void check(D6Status status) {
    if (status!=D6_OK) throw std::runtime_error(d6::statusMessage(status));
}

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape ball{.5f};
    btBoxShape floor{btVector3(8,.5f,8)};
    btRigidBody a,b;
    d6::World w{&dispatcher,&broad,&config};

    explicit Scene(bool ground=false)
        :a(1,nullptr,&ball,ground?zero:unit),
         b(ground?0:1,nullptr,ground?static_cast<btCollisionShape*>(&floor):&ball,ground?zero:unit) {
        w.setGravity(zero);
        w.setTgsIterations(8,2);
        w.setDefaultConstraintBackend(BT_CONSTRAINT_BACKEND_BULLET);
        if (ground) {
            a.setCenterOfMassPose(btVector3(0,.5f,0),btQuaternion::getIdentity());
            b.setCenterOfMassPose(btVector3(0,-.5f,0),btQuaternion::getIdentity());
        }
        w.addRigidBody(&a,1,ground?1:0);
        w.addRigidBody(&b,1,ground?1:0);
    }
    ~Scene() { w.removeRigidBody(&b); w.removeRigidBody(&a); }

    d6::JointInfo step(d6::Joint& drive,int expectedRows) {
        for (int i=0;i<w.getNumConstraints();++i)
            if (w.getConstraintBackend(w.getConstraint(i))!=BT_CONSTRAINT_BACKEND_PHYSX_TGS)
                throw std::runtime_error("incorrect joint route");
        const auto& routing=w.getContactRouting();
        if (w.stepSimulation(dt,0)!=1 || w.lastStatus()!=D6_OK || !w.getTgsStatus().isOk() ||
            !routing.getStatus().isOk() || routing.getSceneFallbackPairCount() ||
            w.getBulletPreparedJointRowCount() || w.getBulletPreparedContactRowCount() ||
            w.getInterleavedIterationCount() || w.getTgsPreparedRowCount()!=expectedRows)
            throw std::runtime_error("TGS solve failed or unexpectedly entered SI");
        d6::JointInfo info;
        check(drive.info(info));
        if (!info.feedbackValid || info.backend!=d6::Backend::TGS || info.prepareCalls!=1)
            throw std::runtime_error("missing external D6 feedback");
        return info;
    }
};

// Keep caller-owned constraints alive until removed, even on a failed step.
struct Registration {
    d6::World& w;
    btTypedConstraint& c;
    Registration(d6::World& world,btTypedConstraint& joint):w(world),c(joint) {
        check(d6::addPhysXTGS(w,c,true));
    }
    ~Registration() { w.removeConstraint(&c); }
};

void ordinary(const d6::Session& session,migrated::Kind kind) {
    const char* names[]={"Distance","Fixed","Revolute","Prismatic","Spherical","BuiltinD6"};
    const int rows[]={2,7,6,6,4,2};
    Scene s;
    if (kind==migrated::Distance)
        s.b.setCenterOfMassPose(btVector3(0,1,0),btQuaternion::getIdentity());
    auto joint=migrated::make(kind,s.a,s.b);
    d6::Parameters p;
    check(d6::Parameters::defaults(session,p));
    p.useForceLimits(true);
    check(p.setDrive(d6::Drive::Y,{0,128,16,0,1}));
    check(p.setTarget(d6::identityPose(),{0,8,0},{0,0,0}));
    d6::Joint motor;
    check(motor.create(session,s.w,601,nullptr,&s.a,p,d6::Backend::TGS));
    Registration registration(s.w,*joint);
    const auto info=s.step(motor,rows[kind]);
    const auto fy=joint->getPhysXTgsFeedback().m_forceB.y();
    if (!(info.forceB.y()>0 && fy>0 && s.b.getLinearVelocity().y()>0))
        throw std::runtime_error("no transmitted force");
    std::printf("physx_tgs %s rows=%d driveFy=%.8g followerFy=%.8g vy=%.8g\n",
                names[kind],s.w.getTgsPreparedRowCount(),double(info.forceB.y()),double(fy),
                double(s.b.getLinearVelocity().y()));
}

void coupled(const d6::Session& session,bool rack) {
    Scene s;
    d6::Joint motor,follower;
    const auto pa=migrated::shaft(session,d6::Axis::Twist,true);
    const auto pb=migrated::shaft(session,rack?d6::Axis::X:d6::Axis::Twist,false);
    check(motor.createReferenced(session,s.w,701,nullptr,&s.a,pa,d6::Backend::TGS));
    check(follower.createReferenced(session,s.w,702,nullptr,&s.b,pb,d6::Backend::TGS));
    const auto id=btTransform::getIdentity();
    btPhysXGearConstraint gear(s.a,s.b,id,id);
    btPhysXRackAndPinionConstraint pinion(s.a,s.b,id,id);
    btPhysXCouplingConstraint& link=rack?static_cast<btPhysXCouplingConstraint&>(pinion):gear;
    auto* a=motor.coordinate();
    auto* b=follower.coordinate();
    if (!a || !b || !link.setRatio(2).isOk() ||
        !(rack?pinion.setJoints(a,b,701,702):gear.setHinges(a,b,701,702)).isOk())
        throw std::runtime_error("cannot bind D6 coordinates");
    Registration registration(s.w,link);
    const auto info=s.step(motor,12);
    const auto speed=rack?s.b.getLinearVelocity().x():s.b.getAngularVelocity().x();
    const auto reaction=link.getPhysXTgsFeedback().m_torqueA.x();
    if (!(info.torqueB.x()>0 && reaction<0 && (rack?speed:-speed)>0))
        throw std::runtime_error("no transmitted torque");
    std::printf("physx_tgs %s rows=%d driveTorque=%.8g reactionTorque=%.8g %s=%.8g\n",
                rack?"RackAndPinion":"Gear",s.w.getTgsPreparedRowCount(),double(info.torqueB.x()),
                double(reaction),rack?"vx":"omega",double(speed));
}

void contact(const d6::Session& session) {
    Scene s(true);
    migrated::patch(s.w,s.a,s.b,.5f);
    d6::Parameters p;
    check(d6::Parameters::defaults(session,p));
    auto anchor=d6::identityPose();
    anchor.p.y=.5f;
    check(p.setFrame(0,d6::FrameSpace::World,anchor));
    p.useForceLimits(true);
    check(p.setDrive(d6::Drive::X,{0,128,512,0,1}));
    check(p.setDrive(d6::Drive::Y,{0,128,16,0,1}));
    check(p.setTarget(d6::identityPose(),{2,-2,0},{0,0,0}));
    d6::Joint motor;
    check(motor.create(session,s.w,601,nullptr,&s.a,p,d6::Backend::TGS));
    const auto info=s.step(motor,2);
    auto& route=s.w.getContactRouting();
    if (route.getPairBackend(s.a,s.b)!=BT_CONSTRAINT_BACKEND_PHYSX_TGS ||
        route.getSceneNarrowPhaseStatistics().m_pcmPairs!=1 || s.dispatcher.getNumManifolds()!=1)
        throw std::runtime_error("missing TGS PCM manifold");
    const auto& m=*s.dispatcher.getManifoldByIndexInternal(0);
    const auto* normal=route.getNormalImpulses(m);
    const auto* friction=route.getFrictionImpulses(m);
    if (!normal || normal->size()!=1 || !friction || !friction->size() ||
        !(info.forceB.y()<0 && (*normal)[0].m_impulse>0 && (*friction)[0].getWorldImpulse().length()>0))
        throw std::runtime_error("missing normal or PATCH friction");
    std::printf("physx_tgs ContactFriction rows=%d normals=%d friction=%d Jn=%.8g Jt=%.8g vx=%.8g\n",
                s.w.getTgsPreparedRowCount(),route.getPreparedNormalRowCount(),route.getPreparedFrictionRowCount(),
                double((*normal)[0].m_impulse),double((*friction)[0].getWorldImpulse().length()),
                double(s.a.getLinearVelocity().x()));
}
}

int main(int argc,char** argv) try {
    if (argc!=2) { std::fprintf(stderr,"Usage: tgs_example /absolute/path/libD6Prep.so\n"); return 2; }
    d6::Module module;
    d6::Session session;
    check(module.open(argv[1]));
    check(module.acquire(session));
    for (int i=0;i<=migrated::BuiltinD6;++i) ordinary(session,migrated::Kind(i));
    coupled(session,false);
    coupled(session,true);
    contact(session);
    session.reset();
    check(module.close());
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
