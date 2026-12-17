#include <d6adapter/joint.hpp>
#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include <cstdio>

namespace {
using d6::Backend;
using d6::Joint;
using d6::JointInfo;
using d6::Parameters;
using d6::Session;

#define CHECK(e) do { if (!(e)) { std::fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #e); return false; } } while (0)

// The world owns custom constraints and must be destroyed before its bodies.
struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broadphase;
    btSphereShape shape{btScalar(.1)};
    btRigidBody base{0,nullptr,&shape};
    btRigidBody moving{1,nullptr,&shape,btVector3(1,1,1)};
    btPhysXTgsDynamicsWorld world{&dispatcher,&broadphase,&config};

    Scene() {
        world.setGravity(btVector3(0,0,0));
        moving.setActivationState(DISABLE_DEACTIVATION);
        world.addRigidBody(&base,1,0);
        world.addRigidBody(&moving,1,0);
    }
    bool step() {
        return world.stepSimulation(btScalar(1)/128,0)==1 && world.getTgsStatus().isOk();
    }
    bool empty() {
        return world.getNumConstraints()==0 && world.getConstraintLifecycle().getNbConstraints()==0;
    }
};

bool configure(const Session& session,Parameters& p) {
    CHECK(Parameters::defaults(session,p)==D6_OK);
    p.desc.axis[1].motion=p.desc.axis[2].motion=D6_LOCKED;
    p.desc.angular_locked=7;
    auto& x=p.desc.axis[0];
    x.target_position=.5f;
    x.drive.stiffness=120;
    x.drive.damping=24;
    x.drive.force_limit=100;
    x.drive.output_force=1;
    return true;
}

bool registration(const Session& session,const Parameters& p,Backend route) {
    Scene scene,other;
    auto& world=scene.world;
    auto& api=world.getConstraintLifecycle();
    Joint rejected;
    CHECK(rejected.create(session,world,7,&scene.base,&other.moving,p,route)!=D6_OK);
    CHECK(!rejected.alive() && scene.empty() && other.empty());
    {
        Joint first;
        CHECK(first.create(session,world,7,&scene.base,&scene.moving,p,route)==D6_OK);
        auto* original=api.find(7);
        CHECK(original && first.alive());
        CHECK(rejected.create(session,world,7,&scene.base,&scene.moving,p,route)!=D6_OK);
        CHECK(!rejected.alive() && rejected.destroy()!=D6_OK);
        CHECK(api.find(7)==original && api.getNbConstraints()==1 && world.getNumConstraints()==1);
        CHECK(scene.step());
    }
    CHECK(scene.empty() && !api.find(7));
    CHECK(scene.step());
    CHECK(rejected.create(session,world,7,&scene.base,&scene.moving,p,route)==D6_OK);
    CHECK(rejected.destroy()==D6_OK && !rejected.alive() && scene.empty());
    CHECK(rejected.destroy()!=D6_OK);
    return true;
}

bool masks(const Session& session,const Parameters& p) {
    Scene scene;
    auto& world=scene.world;
    Joint joint;
    CHECK(joint.create(session,world,8,&scene.base,&scene.moving,p,Backend::PGS)==D6_OK);
    auto* host=world.getConstraintLifecycle().find(8);
    JointInfo before,after;
    CHECK(host && joint.info(before)==D6_OK);
    Parameters changed=p,actual;
    changed.desc.axis[0].target_position=.25f;
    const btVector3 fractional(btScalar(.5),1,1),unit(1,1,1);
    for (int i=0;i<2;++i) {
        scene.moving.setLinearFactor(i==0?fractional:unit);
        scene.moving.setAngularFactor(i==1?fractional:unit);
        CHECK(joint.setBackend(Backend::TGS)!=D6_OK);
        CHECK(joint.update(changed,Backend::TGS)!=D6_OK);
        CHECK(joint.parameters(actual)==D6_OK && actual.desc.axis[0].target_position==.5f);
        CHECK(joint.info(after)==D6_OK && after.revision==before.revision && after.backend==Backend::PGS);
        CHECK(world.getConstraintLifecycle().find(8)==host);
        CHECK(world.getConstraintBackend(host)==BT_CONSTRAINT_BACKEND_BULLET);
    }
    scene.moving.setAngularFactor(unit);
    CHECK(scene.step());
    CHECK(joint.update(changed,Backend::TGS)==D6_OK);
    CHECK(world.getConstraintBackend(host)==BT_CONSTRAINT_BACKEND_PHYSX_TGS && scene.step());
    CHECK(joint.setBackend(Backend::PGS)==D6_OK);
    CHECK(world.getConstraintBackend(host)==BT_CONSTRAINT_BACKEND_BULLET && scene.step());
    CHECK(world.getNumConstraints()==1 && world.getConstraintLifecycle().find(8)==host);
    return true;
}

struct Tick {
    Joint* joint=nullptr;
    Parameters changed;
    Backend next=Backend::PGS;
    unsigned calls=0;
    D6Status update=D6_INTERNAL,route=D6_INTERNAL,release=D6_INTERNAL;

    static void run(btDynamicsWorld* world,btScalar) {
        auto& tick=*static_cast<Tick*>(world->getWorldUserInfo());
        ++tick.calls;
        tick.update=tick.joint->update(tick.changed);
        tick.route=tick.joint->setBackend(tick.next);
        tick.release=tick.joint->destroy();
    }
};

bool busy(const Session& session,const Parameters& p,Backend route) {
    Scene scene;
    Joint joint;
    CHECK(joint.create(session,scene.world,9,&scene.base,&scene.moving,p,route)==D6_OK);
    JointInfo before,after;
    CHECK(joint.info(before)==D6_OK);
    Tick tick;
    tick.joint=&joint;
    tick.changed=p;
    tick.changed.desc.axis[0].target_position=.25f;
    tick.next=route==Backend::TGS?Backend::PGS:Backend::TGS;
    scene.world.setInternalTickCallback(Tick::run,&tick,true);
    const bool ok=scene.step();
    scene.world.setInternalTickCallback(nullptr,nullptr,true);
    CHECK(ok && tick.calls==1);
    CHECK(tick.update==D6_BUSY && tick.route==D6_BUSY && tick.release==D6_BUSY);
    CHECK(joint.alive() && joint.info(after)==D6_OK);
    CHECK(after.backend==route && after.revision==before.revision);
    Parameters current;
    CHECK(joint.parameters(current)==D6_OK && current.desc.axis[0].target_position==.5f);
    CHECK(joint.update(tick.changed,tick.next)==D6_OK && scene.step());
    CHECK(joint.destroy()==D6_OK && scene.empty());
    return true;
}

enum class Removal { World, Body, Constraint };

bool passive(const char* path,Backend route,Removal how) {
    d6::Module module;
    Session session;
    Parameters p;
    CHECK(module.open(path)==D6_OK && module.acquire(session)==D6_OK && configure(session,p));
    Joint stale;
    {
        Scene scene;
        CHECK(stale.create(session,scene.world,10,&scene.base,&scene.moving,p,route)==D6_OK);
        session.reset();
        CHECK(module.close()==D6_BUSY && scene.step());
        if (how==Removal::Body) scene.world.removeRigidBody(&scene.moving);
        if (how==Removal::Constraint) {
            auto* host=scene.world.getConstraintLifecycle().find(10);
            CHECK(host);
            scene.world.removeConstraint(host);
        }
        if (how!=Removal::World) {
            CHECK(scene.empty() && !stale.alive() && scene.step());
            // A stale owner must not accidentally destroy a new registration of the same ID.
            if (how==Removal::Body) scene.world.addRigidBody(&scene.moving,1,0);
            Joint replacement;
            CHECK(module.acquire(session)==D6_OK);
            CHECK(replacement.create(session,scene.world,10,&scene.base,&scene.moving,p,route)==D6_OK);
            session.reset();
            CHECK(stale.destroy()!=D6_OK && replacement.alive() && scene.step());
            CHECK(replacement.destroy()==D6_OK && scene.empty());
        }
    }
    CHECK(!stale.alive());
    CHECK(module.close()==D6_OK);
    CHECK(stale.destroy()!=D6_OK);
    return true;
}

bool suite(const char* path,Backend route) {
    Scene scene;
    Joint survivor;
    {
        d6::Module module;
        Session session;
        Parameters p;
        CHECK(module.open(path)==D6_OK && module.acquire(session)==D6_OK && configure(session,p));
        CHECK(registration(session,p,route) && busy(session,p,route));
        if (route==Backend::PGS) CHECK(masks(session,p));
        CHECK(survivor.create(session,scene.world,11,&scene.base,&scene.moving,p,route)==D6_OK);
    }
    CHECK(scene.step());
    JointInfo state;
    CHECK(survivor.info(state)==D6_OK && state.hasLastBatch && state.prepareCalls==1);
    CHECK(survivor.destroy()==D6_OK && scene.empty());
    CHECK(passive(path,route,Removal::World));
    CHECK(passive(path,route,Removal::Body));
    CHECK(passive(path,route,Removal::Constraint));
    return true;
}
}

int main(int argc,char** argv) {
    if (argc!=2) {
        std::fprintf(stderr,"Usage: %s /absolute/path/libD6Prep.so\n",argv[0]);
        return 2;
    }
    const bool pgs=suite(argv[1],Backend::PGS);
    const bool tgs=suite(argv[1],Backend::TGS);
    std::printf("ownership PGS=%s TGS=%s\n",pgs?"pass":"fail",tgs?"pass":"fail");
    return pgs && tgs ? 0 : 1;
}
