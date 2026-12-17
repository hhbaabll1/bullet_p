#pragma once
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <typeinfo>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d %s ",__FILE__,__LINE__,__func__); throw std::runtime_error(#x); } } while(0)

namespace tgs {
const btScalar dt=btScalar(1)/128;
const btVector3 zero(0,0,0),X(1,0,0),Y(0,1,0),Z(0,0,1);
struct Run {
    const char* name=nullptr;
    unsigned steps=0;
    bool trace=false;
};
extern Run current;
struct Inputs {
    int jointCalls=0,contactCalls=0,joints=0,contacts=0,groups=0;
};
extern Inputs si;

#ifdef D6_OBSERVE_TGS
// Counts the normal world SI route. The separate in-world bridge has its
// own solver, covered by the link observers and world row counters.
class Watch final : public btSequentialImpulseConstraintSolver {
    btScalar solveGroup(btCollisionObject** b,int nb,btPersistentManifold** m,int nm,
                        btTypedConstraint** c,int nc,const btContactSolverInfo& info,
                        btIDebugDraw* debug,btDispatcher* dispatcher) override {
        ++si.groups;
        return btSequentialImpulseConstraintSolver::solveGroup(b,nb,m,nm,c,nc,info,debug,dispatcher);
    }
};
#endif

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
#ifdef D6_OBSERVE_TGS
    Watch watch;
#endif
    bool referenced,native;
    std::unique_ptr<btPhysXTgsDynamicsWorld> holder;
    btPhysXTgsDynamicsWorld& w;
    Scene(bool typed,bool nativeFloat)
        :referenced(typed),native(nativeFloat),
         holder(typed?new d6::World(&dispatcher,&broad,&config):
                      new btPhysXTgsDynamicsWorld(&dispatcher,&broad,&config)),w(*holder) {
        w.setGravity(zero);
        w.setTgsIterations(8,2);
        w.setTgsNativeFloatArithmetic(nativeFloat);
        // Force each tested joint to opt in. No reliance on the world's default.
        w.setDefaultConstraintBackend(BT_CONSTRAINT_BACKEND_BULLET);
        CHECK(typeid(*w.getConstraintSolver())==typeid(btSequentialImpulseConstraintSolver));
#ifdef D6_OBSERVE_TGS
        w.setConstraintSolver(&watch);
#endif
    }
    void attach(d6::Joint& j,const d6::Session& s,uint64_t id,d6::Endpoint a,d6::Endpoint b,
                const d6::Parameters& p) {
        const auto rc=referenced?
            j.createReferenced(s,static_cast<d6::World&>(w),id,a,b,p,d6::Backend::TGS):
            j.create(s,w,id,a,b,p,d6::Backend::TGS);
        CHECK(rc==D6_OK && bool(j.coordinate())==referenced);
        d6::JointInfo info;
        CHECK(j.info(info)==D6_OK && info.id==id && info.backend==d6::Backend::TGS && !info.prepareCalls);
    }
    bool onlyTgs() const {
        return !si.groups && !si.joints && !si.contacts &&
               !w.getBulletPreparedJointRowCount() && !w.getBulletPreparedContactRowCount() &&
               !w.getInterleavedIterationCount() && !w.getContactRouting().getSceneFallbackPairCount();
    }
    void step(int expected,bool contact=false) {
        CHECK(w.getNumConstraints()>0);
        for (int i=0;i<w.getNumConstraints();++i) {
            auto* c=w.getConstraint(i);
            CHECK(c->isEnabled() && !c->isPhysXBroken());
            CHECK(w.getConstraintBackend(c)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
        }
        si=Inputs();
        CHECK(w.stepSimulation(dt,0)==1 && w.getTgsStatus().isOk());
        if (referenced) CHECK(static_cast<d6::World&>(w).lastStatus()==D6_OK);
        auto& routing=w.getContactRouting();
        CHECK(routing.getStatus().isOk());
        const int rows=w.getTgsPreparedRowCount();
        const int normals=routing.getPreparedNormalRowCount();
        const int friction=routing.getPreparedFrictionRowCount()-routing.getPreparedTorsionalRowCount();
        const int manifolds=routing.getPreparedManifoldCount();
        ++current.steps;
        if (current.trace) {
            std::printf("route %s %s %s %u %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n",
                current.name,referenced?"referenced":"connector",native?"native":"host",current.steps,
                expected,rows,manifolds,normals,friction,w.getBulletPreparedJointRowCount(),
                w.getBulletPreparedContactRowCount(),w.getInterleavedIterationCount(),
                routing.getSceneFallbackPairCount(),si.groups,si.joints,si.contacts,si.jointCalls,si.contactCalls);
        }
        CHECK(rows==expected && expected>0);
        CHECK(onlyTgs());
#ifdef D6_OBSERVE_TGS
        // Empty converter calls are expected. Verify the probes are live.
        CHECK(si.jointCalls==1 && si.contactCalls==1);
#endif
        if (contact) {
            CHECK(routing.isSceneContactGenerationEnabled());
            CHECK(manifolds>0 && normals>0 && friction>0);
        } else CHECK(!manifolds && !normals && !friction);
    }
};
}
