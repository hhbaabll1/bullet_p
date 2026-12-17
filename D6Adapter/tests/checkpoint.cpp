// Continue a live reference and a cold-restored world side by side.
#include <d6adapter/checkpoint.hpp>
#include <btBulletDynamicsCommon.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>
#include <unistd.h>

namespace {
using namespace d6;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#x); } } while (0)
const btVector3 X(1,0,0),zero(0,0,0),unit(1,1,1);
const btScalar dt=btScalar(1)/128;
const uint64_t motorId=(1ULL<<40)+601,bodyA=(1ULL<<33)+81,bodyB=(1ULL<<34)+81;
enum Trial { Positive,Negative,Disabled,Asleep,Broken };
const char* const labels[]={"positive","negative","disabled","asleep","broken"};

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape sphere{.1f};
    btRigidBody a{1,nullptr,&sphere,unit},b{1,nullptr,&sphere,unit};
    World world{&dispatcher,&broad,&config};
    Scene() {
        world.setGravity(zero);
        world.setTgsIterations(8,2);
        world.getSolverInfo().m_numIterations=16;
        a.setCenterOfMassPose(-X,btQuaternion::getIdentity());
        b.setCenterOfMassPose(X,btQuaternion::getIdentity());
        // Use normal collision masks. Separation keeps contact impulses out
        // of the test while both directions of the pair filter remain testable.
        world.addRigidBody(&a);
        world.addRigidBody(&b);
    }
    void step(int n=1) {
        CHECK(world.stepSimulation(dt*n,n?n:1,dt)==n);
        CHECK(world.getTgsStatus().isOk() && world.lastStatus()==D6_OK);
        CHECK(!dispatcher.getNumManifolds());
    }
    void collision(bool typed,bool allowed) {
        CHECK(a.checkCollideWith(&b)==allowed && b.checkCollideWith(&a)==allowed);
        const int refs=typed && !allowed?1:0;
        CHECK(a.getNumConstraintRefs()==refs && b.getNumConstraintRefs()==refs);
        if (refs) CHECK(a.getConstraintRef(0)==world.getConstraint(0) &&
                        b.getConstraintRef(0)==world.getConstraint(0));
    }
    ~Scene() {
        world.removeRigidBody(&b);
        world.removeRigidBody(&a);
    }
};

JointInfo info(const Joint& j) {
    JointInfo result;
    CHECK(j.info(result)==D6_OK && result.lastStatus==D6_OK && result.id==motorId);
    return result;
}
void checkCold(const Joint& j) {
    const auto i=info(j);
    CHECK(!i.hasLastBatch && !i.feedbackValid);
    D6InputV1 input;
    D6BatchV1 batch;
    btPhysXTgsJointRows rows;
    CHECK(j.lastPrepared(input,batch)==D6_NO_SAMPLE && j.lastRows(rows)==D6_NO_SAMPLE);
}
bool near(const btVector3& a,const btVector3& b) {
    return (a-b).length()<btScalar(2e-5);
}
void compare(const btRigidBody& a,const btRigidBody& b) {
    CHECK(near(a.getCenterOfMassPosition(),b.getCenterOfMassPosition()));
    CHECK(near(a.getLinearVelocity(),b.getLinearVelocity()));
    CHECK(near(a.getAngularVelocity(),b.getAngularVelocity()));
    for (int i=0;i<3;++i)
        CHECK(near(a.getCenterOfMassTransform().getBasis()[i],b.getCenterOfMassTransform().getBasis()[i]));
}
void compare(const Joint& original,const Joint& copy,bool cold) {
    const auto a=info(original),b=info(copy);
    CHECK(a.revision==b.revision && a.backend==b.backend && a.completed==b.completed);
    CHECK(a.enabled==b.enabled && a.broken==b.broken && a.sleeping==b.sleeping);
    CHECK(a.breakForce==b.breakForce && a.breakTorque==b.breakTorque);
    if (!cold) {
        CHECK(a.feedbackValid && b.feedbackValid && a.hasLastBatch && b.hasLastBatch);
        CHECK(near(a.forceB,b.forceB) && near(a.torqueB,b.torqueB));
        CHECK(btFabs(b.forceB.x()-16)<btScalar(2e-4));
    }
    std::vector<ImpulseSample> x,y;
    CHECK(original.history(x)==D6_OK && copy.history(y)==D6_OK);
    CHECK(x.size()==3 && y.size()==3);
    for (unsigned k=0;k<3;++k) {
        const auto& s=x[k]; const auto& t=y[k];
        CHECK(t.sequence==b.completed-2+k && s.sequence==t.sequence);
        CHECK(s.revision==t.revision && s.backend==t.backend && s.dt==t.dt && s.dt==dt && s.broken==t.broken);
        const auto same=[cold](const btVector3& v,const btVector3& w) {
            return cold?(v.x()==w.x() && v.y()==w.y() && v.z()==w.z()):near(v,w);
        };
        CHECK(same(s.forceA,t.forceA) && same(s.forceB,t.forceB));
        CHECK(same(s.torqueA,t.torqueA) && same(s.torqueB,t.torqueB));
        CHECK(same(s.linearImpulseA,t.linearImpulseA) && same(s.linearImpulseB,t.linearImpulseB));
        CHECK(same(s.angularImpulseA,t.angularImpulseA) && same(s.angularImpulseB,t.angularImpulseB));
        CHECK(same(s.hostLinearImpulse,t.hostLinearImpulse) && same(s.hostAngularImpulse,t.hostAngularImpulse));
    }
}

void verifyCover(const Joint& j,int sign) {
    D6InputV1 in;
    D6BatchV1 batch;
    CHECK(j.preview(in,batch)==D6_OK && batch.count==3);
    CHECK(sign*in.body[1].q.x>0 && in.body[1].q.w<0);
    const btScalar theta=SIMD_PI*btScalar(sign*190)/180;
    unsigned limits=0;
    for (unsigned i=0;i<batch.count;++i) {
        const auto& row=batch.rows[i];
        if (row.kind==D6_ROW_ANGULAR_LOWER) {
            CHECK(btFabs(row.geometric_error-(6+theta))<btScalar(2e-5));
            limits|=1;
        }
        if (row.kind==D6_ROW_ANGULAR_UPPER) {
            CHECK(btFabs(row.geometric_error-(6-theta))<btScalar(2e-5));
            limits|=2;
        }
    }
    CHECK(limits==3);
}

void run(const Session& session,bool typed,Backend route,Trial trial,const char* prefix) {
    const int sign=trial==Negative?-1:1;
    const auto start=route==Backend::PGS?Backend::TGS:Backend::PGS;
    const auto angle=[sign](int degrees) { return btQuaternion(X,SIMD_PI*btScalar(sign*degrees)/180); };
    Scene src,dst;
    Joint j;
    Parameters p;
    CHECK(Parameters::defaults(session,p)==D6_OK);
    p.useExtendedLimits(true);
    p.useForceLimits(true);
    CHECK(p.setMotion(Axis::Twist,Motion::Limited)==D6_OK);
    CHECK(p.setTwistLimit(-6,6,D6Limit{})==D6_OK);
    CHECK(p.setDrive(Drive::X,{0,128,8,0,1})==D6_OK);
    CHECK(p.setTarget(identityPose(),{-8,0,0},{0,0,0})==D6_OK);
    CHECK(p.setMassScale({.5f,1.25f,.75f,1.5f})==D6_OK);
    auto frame=identityPose(),offset=identityPose();
    frame.p.x=.125f; offset.p.x=.0625f;
    CHECK(p.setFrame(1,FrameSpace::Actor,frame)==D6_OK);
    CHECK((typed?j.createReferenced(session,src.world,motorId,nullptr,&src.a,p,start):
                 j.create(session,src.world,motorId,nullptr,&src.a,p,start))==D6_OK);
    CHECK(j.rebind(&src.a,Endpoint(&src.b,offset))==D6_OK);
    CHECK(j.setHistoryCapacity(3)==D6_OK && j.setBreakForce(32,12)==D6_OK);
    src.collision(typed,false);
    src.b.setCenterOfMassPose(src.b.getCenterOfMassPosition(),angle(170));
    src.step(2);
    CHECK(info(j).forceB.x()<-7);
    CHECK(j.parameters(p)==D6_OK && p.setTarget(identityPose(),{8,0,0},{0,0,0})==D6_OK);
    // A different cap prevents cancellation of the pre-save velocities.
    CHECK(p.setDrive(Drive::X,{0,128,16,0,1})==D6_OK);
    CHECK(j.update(p,route)==D6_OK);
    src.b.setCenterOfMassPose(src.b.getCenterOfMassPosition(),-angle(190));
    src.step(2);
    CHECK(info(j).completed==4 && info(j).forceB.x()>15);
    CHECK(src.a.getLinearVelocity().x()<-.01 && src.b.getLinearVelocity().x()>.01);
    verifyCover(j,sign);
    if (trial==Disabled) CHECK(j.setEnabled(false)==D6_OK);
    if (trial==Asleep) CHECK(j.sleep()==D6_OK);
    if (trial==Broken) {
        CHECK(j.setBreakForce(8,12)==D6_OK);
        src.step();
        CHECK(info(j).broken && src.world.getConstraintLifecycle().getBreakEvents().size()==1);
        src.collision(typed,true);
    }
    const auto saved=info(j);
    CHECK(saved.backend==route && saved.enabled==(trial!=Disabled) && saved.sleeping==(trial==Asleep));
    CHECK(saved.broken==(trial==Broken));
    std::vector<ImpulseSample> history;
    CHECK(j.history(history)==D6_OK && history.size()==3 && history.back().broken==saved.broken);
    if (trial!=Broken) {
        CHECK(history[0].backend==start && history[0].forceB.x()<-7);
        CHECK(history[1].backend==route && history[1].forceB.x()>15);
    }
    std::string file=std::string(prefix)+"."+labels[trial]+".XXXXXX";
    const int fd=::mkstemp(&file[0]);
    CHECK(fd>=0 && ::close(fd)==0);
    CHECK(Checkpoint::save(file.c_str(),src.world,{{bodyA,&src.a},{bodyB,&src.b}})==D6_OK);
    CHECK(info(j).revision==saved.revision && info(j).prepareCalls==saved.prepareCalls);
    Checkpoint checkpoint;
    CHECK(checkpoint.restore(file.c_str(),session,dst.world,{{bodyB,&dst.b},{bodyA,&dst.a}})==D6_OK);
    CHECK(checkpoint.size()==1 && !checkpoint.couplingCount() && !checkpoint.find(601));
    auto* found=checkpoint.find(motorId);
    CHECK(found && found!=&j && found->alive() && bool(found->coordinate())==typed);
    auto& copy=*found;
    auto* owner=typed?static_cast<btTypedConstraint*>(copy.coordinate()):dst.world.getConstraintLifecycle().find(motorId);
    CHECK(owner && dst.world.getNumConstraints()==1 && dst.world.getConstraint(0)==owner);
    CHECK(&owner->getRigidBodyA()==&dst.a && &owner->getRigidBodyB()==&dst.b);
    CHECK(owner!=src.world.getConstraint(0) && !dst.world.getConstraintLifecycle().getBreakEvents().size());
    dst.collision(typed,trial==Broken);
    Parameters restored;
    CHECK(copy.parameters(restored)==D6_OK && j.parameters(p)==D6_OK);
    CHECK(restored.version==p.version && p.space[0]==restored.space[0] && p.space[1]==restored.space[1]);
    CHECK(!std::memcmp(&p.desc,&restored.desc,sizeof(p.desc)));
    D6Pose local;
    CHECK(copy.frame(1,FrameSpace::Com,local)==D6_OK && local.p.x==.1875f);
    compare(src.a,dst.a); compare(src.b,dst.b);
    compare(j,copy,true);
    checkCold(copy);
    const auto calls=info(copy).prepareCalls;
    CHECK(calls==saved.prepareCalls);
    // A physically identical quaternion on the short branch must still
    // produce the saved signed long-arc Twist limits, including after load.
    dst.b.setCenterOfMassPose(dst.b.getCenterOfMassPosition(),-angle(190));
    CHECK(sign*dst.b.getCenterOfMassRotation().x()<0);
    verifyCover(copy,sign);
    dst.step(0);
    checkCold(copy);
    CHECK(info(copy).prepareCalls==calls && info(copy).completed==saved.completed);
    if (trial==Disabled || trial==Asleep || trial==Broken) {
        src.step(); dst.step();
        CHECK(!dst.world.getConstraintLifecycle().getBreakEvents().size());
        CHECK(info(copy).completed==saved.completed && info(copy).prepareCalls==calls);
        compare(src.a,dst.a); compare(src.b,dst.b);
        if (trial==Disabled) CHECK(j.setEnabled(true)==D6_OK && copy.setEnabled(true)==D6_OK);
        if (trial==Asleep) CHECK(j.wake()==D6_OK && copy.wake()==D6_OK && dst.a.isActive() && dst.b.isActive());
        if (trial==Broken) {
            CHECK(j.repair()==D6_OK && copy.repair()==D6_OK);
            dst.collision(typed,false);
            CHECK(j.setBreakForce(32,12)==D6_OK && copy.setBreakForce(32,12)==D6_OK);
        }
    }
    for (unsigned i=1;i<=8;++i) {
        src.step(); dst.step();
        CHECK(info(copy).completed==saved.completed+i && info(copy).prepareCalls==calls+i);
        CHECK(!info(copy).broken && info(copy).enabled && !info(copy).sleeping);
        compare(src.a,dst.a); compare(src.b,dst.b);
        compare(j,copy,false);
        src.collision(typed,false); dst.collision(typed,false);
    }
    CHECK(checkpoint.clear()==D6_OK && !checkpoint.size() && !checkpoint.find(motorId));
    CHECK(!dst.world.getNumConstraints());
    dst.collision(typed,true);
    CHECK(j.destroy()==D6_OK);
    src.collision(typed,true);
    std::printf("checkpoint %s %s trial=%s sequence=%llu replay=8 PASS file=%s\n",
                typed?"referenced":"connector",route==Backend::PGS?"PGS":"TGS",labels[trial],
                static_cast<unsigned long long>(saved.completed),file.c_str());
}
}

int main(int argc,char** argv) try {
    if (argc!=3) return 2;
    d6::Module module;
    d6::Session session;
    CHECK(module.open(argv[1])==D6_OK && module.acquire(session)==D6_OK);
    for (bool typed:{false,true}) for (auto route:{d6::Backend::PGS,d6::Backend::TGS})
        for (auto trial:{Positive,Negative,Disabled,Asleep,Broken}) run(session,typed,route,trial,argv[2]);
    session.reset();
    CHECK(module.close()==D6_OK);
    std::puts("checkpoint PASS configurations=4 archives=20 replay=160");
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"checkpoint: %s\n",e.what()); return 1; }
