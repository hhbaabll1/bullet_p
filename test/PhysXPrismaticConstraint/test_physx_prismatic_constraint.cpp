#include "BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletCollision/BroadphaseCollision/btDbvtBroadphase.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include <cstdio>
#include <cstring>

#define CHECK(x) do { if(!(x)) {std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);return false;} } while(0)

static btTransform pose(btScalar x=0,btScalar y=0,btScalar z=0)
{return btTransform(btQuaternion::getIdentity(),btVector3(x,y,z));}

static bool rowRules()
{
    btPhysXPrismaticParameters p;
    btPhysXPrismaticRow r[7];
    CHECK(btBuildPhysXPrismaticRows(pose(),pose(btScalar(.3),btScalar(.2)),
        btVector3(0,0,0),btVector3(btScalar(.3),btScalar(.2),0),p,r)==5);
    CHECK(r[0].m_linearA==btVector3(0,1,0));
    CHECK(r[1].m_linearA==btVector3(0,0,1));
    CHECK(btFabs(r[0].m_anchorA.x()-btScalar(.3))<btScalar(1e-5));
    CHECK(btFabs(r[0].m_anchorA.y())<btScalar(1e-5));
    CHECK(btFabs(r[1].m_angularA.y()+btScalar(.3))<btScalar(1e-5));
    CHECK(r[2].m_angular && r[3].m_angular && r[4].m_angular);
    p.m_limitEnabled=true;p.m_lower=btScalar(-.2);p.m_upper=btScalar(.2);
    CHECK(btBuildPhysXPrismaticRows(pose(),pose(btScalar(.3)),
        btVector3(0,0,0),btVector3(btScalar(.3),0,0),p,r)==7);
    CHECK(r[5].m_limit && r[6].m_limit);
    CHECK(r[5].m_linearA==btVector3(1,0,0));
    CHECK(r[6].m_linearA==btVector3(-1,0,0));
    CHECK(btFabs(r[5].m_error+btScalar(.1))<btScalar(1e-5));
    CHECK(btFabs(r[5].m_anchorA.x()-btScalar(.3))<btScalar(1e-5));
    p.m_stiffness=50;p.m_damping=4;
    CHECK(btBuildPhysXPrismaticRows(pose(),pose(btScalar(.3)),
        btVector3(0,0,0),btVector3(btScalar(.3),0,0),p,r)==6);
    CHECK(r[5].m_soft && r[5].m_limit && r[5].m_linearA.x()>0);
    CHECK(btBuildPhysXPrismaticRows(pose(),pose(btScalar(-.3)),
        btVector3(0,0,0),btVector3(btScalar(-.3),0,0),p,r)==6);
    CHECK(r[5].m_soft && r[5].m_linearA.x()<0);
    p.m_lower=p.m_upper=btScalar(.2);
    CHECK(btBuildPhysXPrismaticRows(pose(),pose(btScalar(.3)),
        btVector3(0,0,0),btVector3(btScalar(.3),0,0),p,r)==6);
    CHECK(!r[0].m_limit && r[0].m_linearA==btVector3(1,0,0));
    CHECK(btFabs(r[0].m_anchorA.x())<btScalar(1e-5));
    p.m_lower=1;p.m_upper=0;
    CHECK(!p.validate().isOk());
    return true;
}

struct World
{
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher;
    btDbvtBroadphase broadphase;
    btPhysXTgsDynamicsWorld world;
    btSphereShape shape;
    World():dispatcher(&config),world(&dispatcher,&broadphase,&config),shape(btScalar(.1))
    {world.setGravity(btVector3(0,0,0));world.setTgsIterations(8,2);}
    btRigidBody* add(btScalar x,btScalar y=0)
    {
        btVector3 inertia;shape.calculateLocalInertia(1,inertia);
        btRigidBody::btRigidBodyConstructionInfo info(1,0,&shape,inertia);
        btRigidBody* b=new btRigidBody(info);
        b->setWorldTransform(pose(x,y));b->setActivationState(DISABLE_DEACTIVATION);
        world.addRigidBody(b,1,0);return b;
    }
    void remove(btRigidBody* b){world.removeRigidBody(b);delete b;}
};

static bool worldFreeAndLimits()
{
    World w;btRigidBody* body=w.add(btScalar(.3),btScalar(.1));
    btPhysXPrismaticConstraint joint(pose(),*body,pose());
    CHECK(btFabs(joint.getPosition()-btScalar(.3))<btScalar(1e-5));
    btConstraintLocalFrame worldFrame,actorFrame;
    worldFrame.m_space=BT_CONSTRAINT_WORLD_FRAME;
    actorFrame.m_space=BT_CONSTRAINT_ACTOR_FRAME;
    CHECK(joint.setFrames(worldFrame,actorFrame).isOk());
    CHECK(joint.setActorToCom(1,pose(btScalar(.1))).isOk());
    CHECK(btFabs(joint.getPosition()-btScalar(.4))<btScalar(1e-5));
    CHECK(joint.setActorToCom(1,pose()).isOk());
    body->setLinearVelocity(btVector3(1,0,0));
    CHECK(btFabs(joint.getVelocity()-1)<btScalar(1e-5));
    w.world.addConstraint(&joint);
    CHECK(w.world.stepSimulation(btScalar(.01),0,btScalar(.01))==1);
    CHECK(w.world.getTgsStatus().isOk());
    CHECK(w.world.getTgsPreparedRowCount()==5);
    CHECK(joint.getPosition()>btScalar(.3));
    CHECK(btFabs(body->getWorldTransform().getOrigin().y())<btScalar(.01));
    btPhysXPrismaticParameters p;
    p.m_limitEnabled=true;p.m_lower=btScalar(-.2);p.m_upper=btScalar(.2);
    CHECK(joint.setParameters(p).isOk());
    CHECK(w.world.stepSimulation(btScalar(.01),0,btScalar(.01))==1);
    CHECK(w.world.getTgsStatus().isOk());
    CHECK(w.world.getTgsPreparedRowCount()==7);
    CHECK(joint.getPosition()<btScalar(.32));
    w.world.removeConstraint(&joint);w.remove(body);return true;
}

static bool softAndLock()
{
    World w;btRigidBody* body=w.add(btScalar(.3));
    btPhysXPrismaticConstraint joint(pose(),*body,pose());
    btPhysXPrismaticParameters p;
    p.m_limitEnabled=true;p.m_lower=btScalar(-.2);p.m_upper=btScalar(.2);
    p.m_stiffness=100;p.m_damping=5;
    CHECK(joint.setParameters(p).isOk());w.world.addConstraint(&joint);
    CHECK(w.world.stepSimulation(btScalar(.02),0,btScalar(.02))==1);
    CHECK(w.world.getTgsStatus().isOk());
    CHECK(w.world.getTgsPreparedRowCount()==6);
    CHECK(body->getLinearVelocity().x()<0);
    p.m_lower=p.m_upper=0;p.m_stiffness=0;p.m_damping=0;
    CHECK(joint.setParameters(p).isOk());
    CHECK(w.world.stepSimulation(btScalar(.02),0,btScalar(.02))==1);
    CHECK(w.world.getTgsStatus().isOk());
    CHECK(w.world.getTgsPreparedRowCount()==6);
    w.world.removeConstraint(&joint);w.remove(body);return true;
}

static bool tgsMetadata()
{
    World w;btRigidBody* body=w.add(btScalar(.3));
    btPhysXPrismaticConstraint joint(pose(),*body,pose());
    btPhysXPrismaticParameters p;
    p.m_limitEnabled=true;p.m_lower=btScalar(-.2);p.m_upper=btScalar(.2);
    p.m_restitution=btScalar(.5);p.m_bounceThreshold=btScalar(.1);
    CHECK(joint.setParameters(p).isOk());
    btPhysXTgsJointRows rows;
    CHECK(joint.getPhysXTgsJointRows(rows));
    CHECK(rows.m_rows.size()==7);
    CHECK(rows.m_rows[5].m_restitutionEnabled && !rows.m_rows[5].m_keepBias);
    CHECK(rows.m_rows[6].m_restitutionEnabled && rows.m_rows[6].m_keepBias);
    CHECK(rows.m_rows[5].m_hasAnchors);
    CHECK(btFabs(rows.m_rows[5].m_anchorA.x()-btScalar(.3))<btScalar(1e-5));
    p.m_stiffness=50;p.m_damping=4;
    CHECK(joint.setParameters(p).isOk());
    CHECK(joint.getPhysXTgsJointRows(rows));
    CHECK(rows.m_rows.size()==6);
    CHECK(rows.m_rows[5].m_spring && !rows.m_rows[5].m_restitutionEnabled);
    w.remove(body);return true;
}

static bool coupledChain()
{
    World w;
    w.world.setGravity(btVector3(0,btScalar(-9.81),0));
    btRigidBody* cart=w.add(0);
    btRigidBody* first=w.add(0,btScalar(-.1));
    btRigidBody* second=w.add(0,btScalar(-.3));
    btPhysXPrismaticConstraint rail(pose(),*cart,pose());
    // PhysX Revolute frees frame X; rotate that axis onto world Z.
    const btQuaternion axis(btVector3(0,1,0),-SIMD_HALF_PI);
    const btTransform cartPivot(axis,btVector3(0,0,0));
    const btTransform firstTop(axis,btVector3(0,btScalar(.1),0));
    const btTransform firstBottom(axis,btVector3(0,btScalar(-.1),0));
    const btTransform secondTop(axis,btVector3(0,btScalar(.1),0));
    btPhysXRevoluteConstraint hinge1(*cart,*first,cartPivot,firstTop);
    btPhysXRevoluteConstraint hinge2(*first,*second,firstBottom,secondTop);
    w.world.addConstraint(&rail,true);
    w.world.addConstraint(&hinge1,true);
    w.world.addConstraint(&hinge2,true);
    CHECK(w.world.getConstraintBackend(&rail)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
    for(int i=0;i<500;++i) {
        cart->applyCentralForce(btVector3(btScalar(3)*btSin(btScalar(i)*btScalar(.01)),0,0));
        CHECK(w.world.stepSimulation(btScalar(.001),0,btScalar(.001))==1);
        CHECK(w.world.getTgsStatus().isOk());
        CHECK(w.world.getTgsPreparedRowCount()==15);
    }
    const btScalar railY=btFabs(cart->getWorldTransform().getOrigin().y());
    const btScalar error1=(cart->getWorldTransform()*btVector3(0,0,0)-
        first->getWorldTransform()*btVector3(0,btScalar(.1),0)).length();
    const btScalar error2=(first->getWorldTransform()*btVector3(0,btScalar(-.1),0)-
        second->getWorldTransform()*btVector3(0,btScalar(.1),0)).length();
    CHECK(railY<btScalar(.01));
    CHECK(error1<btScalar(.01));
    CHECK(error2<btScalar(.01));
    w.world.removeConstraint(&hinge2);w.world.removeConstraint(&hinge1);
    w.world.removeConstraint(&rail);
    w.remove(second);w.remove(first);w.remove(cart);
    return true;
}

int main(int argc,char** argv)
{
    if(argc!=2)return 2;
    const bool ok=!std::strcmp(argv[1],"rows")?rowRules():
        !std::strcmp(argv[1],"world")?worldFreeAndLimits():
        !std::strcmp(argv[1],"soft_lock")?softAndLock():
        !std::strcmp(argv[1],"metadata")?tgsMetadata():
        !std::strcmp(argv[1],"coupled")?coupledChain():false;
    if(ok)std::printf("PASS %s\n",argv[1]);
    return ok?0:1;
}
