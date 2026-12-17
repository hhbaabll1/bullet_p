#pragma once
#include "three_watch.hpp"
#include "../examples/pgs_joints.hpp"
#include <d6adapter/world.hpp>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>

namespace three {
const btScalar dt=btScalar(1)/128;
const btVector3 zero(0,0,0),X(1,0,0),unit(1,1,1);
using d6::Backend;
using d6::JointInfo;
struct Config {
    bool twist,typed,nativeMath,reverse,startTgs;
    int code() const { return 16*twist+8*typed+4*nativeMath+2*reverse+startTgs; }
};
enum Trial { Loaded,NoB,NoC,Unloaded,Swap,Negative,Servo,ServoLoad,LongSI,LongTGS,Batch,Single };
const char* const labels[]={"loaded","noB","noC","free","swap","negative","servo","servoLoad","longSI","longTGS","batch","single"};
extern int context,step;
extern Trial trial;
extern bool trace;

#define VERIFY(x) do { if (!(x)) {std::fprintf(stderr,"%s:%d ",__FILE__,__LINE__);throw std::runtime_error(#x);} } while(0)
inline void compare(double a,double b,double eps,int line) {
    if (!(std::abs(a-b)<eps)) {
        std::fprintf(stderr,"line %d actual=%.12g expected=%.12g eps=%g ",line,a,b,eps);
        throw std::runtime_error("three-party check");
    }
}
#define NEAR(a,b,e) compare((a),(b),(e),__LINE__)
inline int siBudget() { return trial==LongSI?12:trial==LongTGS?9:10; }

// With interpolation latency disabled and no leftover time, application
// motion states must receive the same pose as the just-completed body.
struct Motion final : btMotionState {
    std::vector<double> x,angle;
    void getWorldTransform(btTransform& t) const override { t.setIdentity(); }
    void setWorldTransform(const btTransform& t) override {
        const auto q=t.getRotation();
        x.push_back(t.getOrigin().x());
        angle.push_back(2*std::atan2(double(q.x()),double(q.w())));
    }
};
struct State {
    Vel speed;
    double x[3],angle[3];
};
struct Sample {
    State start,end;
    Vel load,force;
    int si,tg,overlap;
    bool tgs;
    std::vector<Sweep> rounds;
};
// The angular degree of freedom is X only. Keep the full rotation readback
// independent of the host's constraint coordinate getters.
inline State readState(const Observer& obs) {
    State s{};
    for (int k=0;k<3;++k) {
        const auto& b=*obs.bodies[k];
        const auto q=b.getCenterOfMassRotation();
        s.x[k]=b.getCenterOfMassPosition().x();
        s.angle[k]=2*std::atan2(double(q.x()),double(q.w()));
        s.speed.v[k]=b.getLinearVelocity().x();
        s.speed.w[k]=b.getAngularVelocity().x();
    }
    return s;
}
inline void sameState(const State& a,const State& b) {
    for (int k=0;k<3;++k) {
        NEAR(a.x[k],b.x[k],2e-6);
        NEAR(a.angle[k],b.angle[k],2e-6);
        NEAR(a.speed.v[k],b.speed.v[k],2e-6);
        NEAR(a.speed.w[k],b.speed.w[k],2e-6);
    }
}

struct Hooks {
    d6::Joint* handle;
    btPhysXFixedConstraint* fixed;
    btJointFeedback* feedback;
    bool tgs=false,ok=true;
    unsigned begins=0,ends=0;
    std::vector<Sample> samples;
    static Hooks& get(btDynamicsWorld* w) { return *static_cast<Hooks*>(w->getWorldUserInfo()); }
    static void pre(btDynamicsWorld* world,btScalar h) {
        auto& t=get(world);
        t.ok &= h==dt && t.begins==t.ends;
        ++t.begins;
        // A rejected in-flight request must not alter this substep.
        t.ok &= t.handle->setBackend(t.tgs?Backend::PGS:Backend::TGS)==D6_BUSY;
        observer.rounds.clear();
        t.samples.emplace_back();
        Sample& s=t.samples.back();
        s.start=readState(observer);
        s.tgs=t.tgs;
        for (int k=0;k<3;++k) {
            s.load.v[k]=observer.bodies[k]->getTotalForce().x();
            s.load.w[k]=observer.bodies[k]->getTotalTorque().x();
        }
    }
    static void post(btDynamicsWorld* world,btScalar h) {
        auto& t=get(world);
        if (h!=dt || t.begins!=t.ends+1) { t.ok=false; return; }
        ++t.ends;
        auto& w=*static_cast<d6::World*>(world);
        Sample& s=t.samples.back();
        s.end=readState(observer);
        s.si=w.getBulletPreparedJointRowCount();
        s.tg=w.getTgsPreparedRowCount();
        s.overlap=w.getInterleavedIterationCount();
        t.ok &= !w.getBulletPreparedContactRowCount() && !w.getContactRouting().getPreparedManifoldCount();
        t.ok &= w.getNumConstraints()==3 && w.getConstraintBackend(observer.native)==BT_CONSTRAINT_BACKEND_BULLET &&
                w.getConstraintBackend(t.fixed)==BT_CONSTRAINT_BACKEND_PHYSX_TGS &&
                w.getConstraintBackend(observer.drive)==(t.tgs?BT_CONSTRAINT_BACKEND_PHYSX_TGS:BT_CONSTRAINT_BACKEND_BULLET);
        // Public handle feedback becomes valid only on return from the outer
        // call. Sample the completed host rows here for each individual step.
        const auto& d=observer.drive->getPhysXTgsFeedback();
        const auto& f=t.fixed->getPhysXTgsFeedback();
        const auto& b=*t.feedback;
        s.force={{d.m_forceB.x(),b.m_appliedForceBodyB.x(),f.m_forceB.x()},
                 {d.m_torqueB.x(),b.m_appliedTorqueBodyB.x(),f.m_torqueB.x()}};
        t.ok &= (b.m_appliedForceBodyA+b.m_appliedForceBodyB).length()<.001 &&
                (f.m_forceA+f.m_forceB).length()<.001 &&
                (b.m_appliedTorqueBodyA+b.m_appliedTorqueBodyB).length()<.001 &&
                (f.m_torqueA+f.m_torqueB).length()<.001;
        for (auto* body:observer.bodies) {
            const auto q=body->getCenterOfMassRotation();
            t.ok &= std::abs(q.length2()-1)<1e-5 && std::abs(q.y())+std::abs(q.z())<1e-5 &&
                (body->getLinearVelocity().cross(X)).length()+(body->getAngularVelocity().cross(X)).length()<1e-5;
        }
        s.rounds.swap(observer.rounds);
    }
};
}
