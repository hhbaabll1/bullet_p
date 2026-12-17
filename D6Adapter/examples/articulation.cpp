// Directly constrain a slider link and a rigid mass. A second mass pulls
// through Bullet P2P. Only the link can collide with the stop.
#include <d6adapter/joint.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h>
#include <cstdio>
#include <stdexcept>
#define REQUIRE(e) do { if (!(e)) throw std::runtime_error(#e); } while (0)

static void run(const d6::Session& session) {
    const btVector3 x(1,0,0), zero(0,0,0), inertia(1,1,1);
    const btScalar dt=btScalar(1)/128;
    btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
    links.resize(2);
    links[1].m_parentIndex=0;
    links[1].m_jointType=BT_CONSTRAINT_ART_PRISMATIC;
    links[1].m_motion[BT_CONSTRAINT_X]=BT_CONSTRAINT_FREE;
    links[1].m_mass=1;
    btPhysXArticulation tree;
    REQUIRE(tree.initialize(10,true,links).isOk());

    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase bp;
    btPhysXArticulationConstraintSolver solver;
    btSphereShape ball(btScalar(.5));
    btRigidBody first(1,nullptr,&ball,inertia),second(1,nullptr,&ball,inertia),stop(0,nullptr,&ball);
    stop.setCenterOfMassTransform(btTransform(btQuaternion::getIdentity(),x*btScalar(.98)));
    second.setLinearVelocity(x);
    btPoint2PointConstraint bullet(first,second,zero,zero);
    btPhysXArticulationDynamicsWorld world(&dispatcher,&bp,solver,&cfg);
    world.setGravity(zero);
    world.getSolverInfo().m_numIterations=9;
    REQUIRE(world.addArticulation(tree).isOk());
    REQUIRE(world.setLinkCollisionShape(tree,1,&ball,1,2).isOk());
    world.addRigidBody(&first,1,0);
    world.addRigidBody(&second,1,0);
    world.addRigidBody(&stop,2,1);
    world.addConstraint(&bullet);
    auto& contacts=world.getContactRouting();
    REQUIRE(contacts.setSceneContactGeneration(true).isOk());
    REQUIRE(contacts.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk());

    d6::Parameters p;
    REQUIRE(d6::Parameters::defaults(session,p)==D6_OK);
    REQUIRE(p.setMotion(d6::Axis::X,d6::Motion::Locked)==D6_OK);
    d6::Joint joint;
    REQUIRE(joint.createArticulation(session,world,20,{tree,1},d6::Endpoint(&first),p)==D6_OK);
    REQUIRE(world.stepSimulation(dt,1,dt)==1 && world.getArticulationStatus().isOk());
    REQUIRE(world.getBulletJointRowCount()==3 && world.getPreparedExtendedJointRowCount()==1);
    REQUIRE(!world.getPreparedRigidJointRowCount() && !world.getBulletContactRowCount());
    REQUIRE(contacts.getStatus().isOk() && !contacts.getSceneFallbackPairCount());
    REQUIRE(contacts.getPreparedNormalRowCount()==1 && contacts.getPreparedFrictionRowCount()==2);
    btScalar normal=0;
    for (int i=0;i<dispatcher.getNumManifolds();++i) {
        auto& manifold=*dispatcher.getManifoldByIndexInternal(i);
        const auto* rows=contacts.getNormalImpulses(manifold);
        if (rows && rows->size()==1 && contacts.getSceneContactFrame(manifold))
            normal+=(*rows)[0].m_impulse;
    }
    d6::JointInfo info;
    REQUIRE(joint.info(info)==D6_OK && info.feedbackValid && info.prepareCalls==1);
    const auto linkSpeed=tree.getState().m_jointVelocity[0];
    const auto rigidSpeed=first.getLinearVelocity().x()+second.getLinearVelocity().x();
    const auto impulse=info.forceA.x()*dt;
    std::printf("link scene normal=%.7g D6_J=%.7g link_v=%.7g sum_rigid_v=%.7g sweeps=%d\n",
                double(normal),double(impulse),double(linkSpeed),double(rigidSpeed),world.getTgsSweepCount());
    REQUIRE(normal>0 && impulse>0 && second.getLinearVelocity().x()!=1);
    REQUIRE(btFabs(linkSpeed+normal-impulse)<btScalar(5e-5));
    REQUIRE(btFabs(rigidSpeed+impulse-1)<btScalar(5e-5));
    REQUIRE(joint.destroy()==D6_OK);
    world.removeConstraint(&bullet);
    world.removeRigidBody(&first); world.removeRigidBody(&second); world.removeRigidBody(&stop);
    REQUIRE(world.removeArticulation(tree).isOk());
}
int main(int argc,char** argv) try {
    if (argc!=2) return 2;
    d6::Module m;
    d6::Session session;
    REQUIRE(m.open(argv[1])==D6_OK && m.acquire(session)==D6_OK);
    run(session);
    session.reset();
    REQUIRE(m.close()==D6_OK);
    std::puts("LINK PASS P2P=3 extended=1 PCM=1 PATCH=2 fallback=0");
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
