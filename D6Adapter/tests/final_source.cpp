// Standalone reference. Link only the original D6 bridge and its own FP32 Bullet.
#include "btPhysXD6DriveConstraint.h"
#include "btPhysXTwoPhase.h"
#include <btBulletDynamicsCommon.h>
#include "final_cases.hpp"
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace {
using namespace physxbridge;
using namespace finalcase;
using Joint = btPhysXD6DriveConstraint;
static_assert(sizeof(btScalar)==4,"Original TwoPhasePGS requires FP32");

void ensure(bool ok,const char* what) {
    if (!ok) throw std::runtime_error(what);
}

D6Drive settings(Mode mode) {
    D6Drive p;
    p.limitsAreForces=true;
    auto& x=p.axes[0];
    switch (mode) {
    case Free: break;
    case LockX: x.motion=LinearMotion::Locked; break;
    case LockTwist: p.angularLocked=1u; break;
    case DriveX:
        x.driveDamping=128;
        x.forceLimit=16;
        x.targetVelocity=8;
        break;
    case DriveTwist:
        p.twistDrive.damping=128;
        p.twistDrive.forceLimit=16;
        // Keep the SDK input sign. The original prep defines the row convention.
        p.angularVelocity.x=8;
        break;
    case LimitX:
        x.motion=LinearMotion::Limited;
        x.lower=-.0625f;
        x.upper=.0625f;
        break;
    }
    return p;
}

void record(const Case& c,int frame,int index,const btRigidBody& body) {
    const auto& p=body.getCenterOfMassPosition();
    const auto q=body.getOrientation();
    const auto& v=body.getLinearVelocity();
    const auto& w=body.getAngularVelocity();
    for (int k=1;k<3;++k)
        ensure(std::abs(p[k])<=1e-6 && std::abs(q[k])<=1e-6 &&
               std::abs(v[k])<=1e-6 && std::abs(w[k])<=1e-6,"off-axis motion");
    ensure(std::isfinite(p.x()) && std::isfinite(v.x()) && std::isfinite(w.x()) &&
           std::abs(q.length2()-1)<=1e-5,"invalid rigid state");
    emit("source",c,frame,index,p.x(),q.x(),q.w(),v.x(),w.x());
}

struct Scene {
    TwoPhaseContext ctx;
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    TwoPhasePGS solver{ctx};
    TwoPhaseWorld world{ctx,&dispatcher,&broad,&solver,&config};
    btSphereShape shape{.125f};
    btRigidBody a,b;
    Joint joint;

    void add(btRigidBody& body,float vx,float wx) {
        body.setFlags(0);
        body.setDamping(0,0);
        body.setCenterOfMassTransform(btTransform::getIdentity());
        if (body.getInvMass()>0) {
            body.setActivationState(DISABLE_DEACTIVATION);
            body.setLinearVelocity(btVector3(vx,0,0));
            body.setAngularVelocity(btVector3(wx,0,0));
        } else ensure(vx==0 && wx==0,"static anchor has nonzero velocity");
        world.addRigidBody(&body,0,0);
    }

    explicit Scene(const Case& c)
        :a(c.massA,nullptr,&shape,c.massA>0?btVector3(1,1,1):btVector3(0,0,0)),
         b(c.massB,nullptr,&shape,btVector3(1,1,1)),
         joint(ctx,a,b,settings(c.mode)) {
        ctx.positionIterations=4;
        ctx.velocityIterations=1;
        ctx.solvePgsIslandsSeparately=true;
        ctx.warmStartPgs=false;
        world.setGravity(btVector3(0,0,0));
        auto& si=world.getSolverInfo();
        si.m_splitImpulse=false;
        si.m_solverMode&=~(SOLVER_RANDMIZE_ORDER|SOLVER_USE_WARMSTARTING);
        add(a,c.vxA,c.wxA);
        add(b,c.vxB,c.wxB);
        world.addConstraint(&joint,true);
    }
    ~Scene() {
        world.removeConstraint(&joint);
        world.removeRigidBody(&b);
        world.removeRigidBody(&a);
    }

    void run(const Case& c) {
        const int count=c.mode==Free?0:c.mode==LimitX?2:1;
        for (int frame=1;frame<=steps;++frame) {
            ensure(world.stepSimulation(dt,1,dt)==1,"unexpected step count");
            ensure(ctx.positionPhases==unsigned(frame) && ctx.velocityPhases==unsigned(frame) &&
                   ctx.completedFeedbackSubsteps==unsigned(frame),"incorrect phase schedule");
            ensure(dispatcher.getNumManifolds()==0 && world.getNumConstraints()==1,
                   "unexpected constraint topology");
            ensure(joint.getSourceRows().count==count && joint.getPreparedRows().count==count,
                   "incorrect source or prepared row count");
            if (c.mode==DriveX || c.mode==DriveTwist) {
                const auto& row=joint.diagnostics[0];
                ensure(row.lower==-16*dt && row.upper==16*dt,"drive bound conversion");
            }
            record(c,frame,0,a);
            record(c,frame,1,b);
        }
    }
};
}

int main() try {
    for (const auto& c:finalcase::cases) Scene(c).run(c);
    return 0;
} catch (const std::exception& ex) {
    std::fprintf(stderr,"SOURCE trajectory failed: %s\n",ex.what());
    return 1;
}
