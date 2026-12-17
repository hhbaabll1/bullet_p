// This executable uses only the original FP32 D6/TwoPhasePGS archive and its
// Bullet build. cost_common.hpp shares the load history and scoring rules with
// the host executable without sharing solver code or ABI types between them.
#include "btPhysXD6DriveConstraint.h"
#include "btPhysXTwoPhase.h"
#include "btBulletDynamicsCommon.h"
#include "cost_common.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>

namespace {
using namespace physxbridge;
using Joint=btPhysXD6DriveConstraint;
static_assert(sizeof(btScalar)==4,"the original bridge requires FP32 Bullet");
constexpr int n=int(cost::joints);

void ensure(bool value,const char* message) {
    if (!value) throw std::runtime_error(message);
}

struct Original {
    TwoPhaseContext ctx;
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase bp;
    TwoPhasePGS solver{ctx};
    TwoPhaseWorld world{ctx,&dispatcher,&bp,&solver,&config};
    btSphereShape shape{.125f};
    std::unique_ptr<btRigidBody> owned[n+1];
    btRigidBody* bodies[n+1];
    std::unique_ptr<Joint> locks[n];

    Original(int k,int mode) {
        cost::init(world);
        // TwoPhasePGS consumes two k-sweep budgets. Its native PGS seeds
        // are distinct from Bullet's SOLVER_USE_WARMSTARTING flag.
        ctx.positionIterations=k;
        ctx.velocityIterations=k;
        ctx.solvePgsIslandsSeparately=true;
        ctx.warmStartPgs=mode!=0;
        ctx.restartPgsVelocityFromZero=mode==2;
        for (int i=0;i<=n;++i) {
            owned[i].reset(new btRigidBody(i?1.f:0.f,nullptr,&shape,
                                           i?btVector3(1,1,1):btVector3(0,0,0)));
            bodies[i]=owned[i].get();
            cost::add(world,bodies[i],i);
        }
        D6Drive p;
        p.axes[0].motion=LinearMotion::Locked;
        for (int i=0;i<n;++i) {
            locks[i].reset(new Joint(ctx,*bodies[i],*bodies[i+1],p));
            locks[i]->setForceFeedbackEnabled(true);
            locks[i]->setImpulseCacheEnabled(ctx.warmStartPgs);
            world.addConstraint(locks[i].get(),true);
        }
    }
    ~Original() {
        for (int i=n-1;i>=0;--i) world.removeConstraint(locks[i].get());
        for (int i=n;i>=0;--i) world.removeRigidBody(bodies[i]);
    }
    void step() {
        world.stepSimulation(cost::dt,1,cost::dt);
    }
    void validate(int count) {
        // One connected dynamic island, one independent phase pair per frame.
        ensure(ctx.completedFeedbackSubsteps==unsigned(count) &&
               ctx.positionPhases==unsigned(count) && ctx.velocityPhases==unsigned(count),
               "original phase schedule");
        ensure(world.getNumConstraints()==n && dispatcher.getNumManifolds()==0,
               "original chain topology");
        for (const auto& j:locks) {
            const auto& rows=j->getPreparedRows();
            ensure(j->getSourceRows().count==1 && rows.count==1 &&
                   rows.ids[0].kind==D6DriveRowKind::LinearLock && rows.ids[0].axis==0,
                   "original x-lock identity");
            Joint::ForceFeedbackSnapshot fb;
            ensure(j->tryGetForceFeedback(fb) && fb.substep==unsigned(count) &&
                   fb.rowCount==1 && std::isfinite(fb.value.force.x),
                   "original constraint feedback");
            if (!ctx.warmStartPgs) continue;
            Joint::ImpulseCacheReport r;
            const bool seeded=count>1;
            ensure(j->tryGetImpulseCacheReport(r) && r.substep==unsigned(count) &&
                   r.capture==D6ReuseStatus::Ready &&
                   r.admission==(seeded?D6ReuseStatus::Ready:D6ReuseStatus::NoHistory) &&
                   r.positionSeedRows==unsigned(seeded) &&
                   r.velocitySeedRows==unsigned(seeded && ctx.restartPgsVelocityFromZero),
                   "original D6 cache admission or seed masks");
        }
    }
};
}

int main(int argc,char** argv) try {
    const bool bench=argc==2 && std::strcmp(argv[1],"--bench")==0;
    if (!bench && argc!=1) return 2;
    if (bench) cost::header();
    const char* names[]={"plain","warm","restart"};
    for (int mode=0;mode<3;++mode) {
        cost::sweep("original",names[mode],"two_phase",bench,[mode](int k) {
            return std::unique_ptr<Original>(new Original(k,mode));
        });
    }
    if (!bench) std::puts("SOURCE_COST PASS modes=3");
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"SOURCE_COST FAIL %s\n",e.what());
    return 1;
}
