/* One Bullet world, selectable Bullet SI / PhysX TGS joint backend.
 * Distributed under the Bullet zlib license. */
#include "BulletDynamics/Dynamics/btDiscreteDynamicsWorld.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletDynamics/ConstraintSolver/btHingeConstraint.h"
#include "BulletDynamics/ConstraintSolver/btFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletCollision/BroadphaseCollision/btDbvtBroadphase.h"
#include "BulletCollision/CollisionShapes/btCompoundShape.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include "BulletCollision/CollisionShapes/btStaticPlaneShape.h"
#include <cstdio>
#include <cstring>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); return false; } } while(0)

static btTransform pose(const btVector3& p, const btQuaternion& q=btQuaternion::getIdentity())
{ return btTransform(q,p); }

// The arm and its tool tip are one rigid body. Removing the D6 wrist therefore
// adds no replacement joint. The camera remains a separate body on a Fixed.
struct ArmPushScene
{
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher;
    btDbvtBroadphase broadphase;
    btDiscreteDynamicsWorld* world;
    btPhysXTgsDynamicsWorld* hybridWorld;
    btStaticPlaneShape groundShape;
    btSphereShape baseShape, toolShape;
    btBoxShape armBarShape, cameraShape, boxShape;
    btCompoundShape armShape;
    btRigidBody *ground, *base, *arm, *camera, *box;
    btTypedConstraint *hinge, *cameraMount;
    const bool hybrid;
    const btScalar dt;
    const btTransform armInitial, cameraInitial;
    ArmPushScene(bool hybridMode)
        : dispatcher(&config), world(0), hybridWorld(0),
          groundShape(btVector3(0,1,0),0),baseShape(btScalar(.12)),
          toolShape(btScalar(.12)),armBarShape(btVector3(.72,.06,.06)),
          cameraShape(btVector3(.08,.05,.05)),
          boxShape(btVector3(.18,.18,.18)),
          ground(0),base(0),arm(0),camera(0),box(0),hinge(0),cameraMount(0),
          hybrid(hybridMode),dt(btScalar(1)/btScalar(120)),
          armInitial(pose(btVector3(0,.25,0),btQuaternion(btVector3(0,1,0),btScalar(-.55)))),
          cameraInitial(armInitial*pose(btVector3(1.45,.25,0)))
    {
        if(hybrid)
        {
            hybridWorld=new btPhysXTgsDynamicsWorld(&dispatcher,&broadphase,&config);
            hybridWorld->setDefaultConstraintBackend(BT_CONSTRAINT_BACKEND_BULLET);
            hybridWorld->setTgsIterations(8,4);
            world=hybridWorld;
        }
        else world=new btDiscreteDynamicsWorld(&dispatcher,&broadphase,0,&config);
        world->setGravity(btVector3(0,btScalar(-9.81),0));
        world->getSolverInfo().m_numIterations=12;
        world->getSolverInfo().m_solverMode &= ~SOLVER_RANDMIZE_ORDER;
        armShape.addChildShape(pose(btVector3(.72,0,0)),&armBarShape);
        armShape.addChildShape(pose(btVector3(1.45,0,0)),&toolShape);
        ground=addBody(0,&groundShape,pose(btVector3(0,0,0)));
        base=addBody(0,&baseShape,pose(btVector3(0,.25,0)));
        arm=addBody(2,&armShape,armInitial);
        camera=addBody(btScalar(.15),&cameraShape,cameraInitial);
        box=addBody(1,&boxShape,pose(btVector3(1.52,.18,.58)));
        box->setFriction(btScalar(.5));
        arm->setFriction(btScalar(.5));
        camera->setFriction(btScalar(.5));

        const btVector3 hingePoint(0,.25,0);
        // PhysX Revolute frees local X; Bullet btHingeConstraint frees local Z.
        // Both world axes are +Y and both anchor positions are identical.
        const btTransform physxJoint=pose(hingePoint,
            btQuaternion(btVector3(0,0,1),SIMD_HALF_PI));
        const btTransform bulletJoint=pose(hingePoint,
            btQuaternion(btVector3(1,0,0),-SIMD_HALF_PI));
        if(hybrid)
        {
            btPhysXRevoluteConstraint* r=new btPhysXRevoluteConstraint(*base,*arm,
                base->getWorldTransform().inverse()*physxJoint,
                arm->getWorldTransform().inverse()*physxJoint);
            btPhysXRevoluteParameters p;
            p.m_limitEnabled=true;p.m_lower=btScalar(-.8);p.m_upper=btScalar(.8);
            p.m_driveEnabled=true;p.m_driveVelocity=btScalar(1.2);
            p.m_driveForceLimit=btScalar(50);p.m_driveLimitsAreForces=true;
            if(!r->setParameters(p).isOk())std::fprintf(stderr,"invalid PhysX hinge\n");
            hinge=r;
        }
        else
        {
            btHingeConstraint* r=new btHingeConstraint(*base,*arm,
                base->getWorldTransform().inverse()*bulletJoint,
                arm->getWorldTransform().inverse()*bulletJoint);
            r->setLimit(btScalar(-.8),btScalar(.8));
            // Bullet's hinge motor sign is opposite for these matched +Y
            // frames. -1.2 therefore commands the same physical arm motion.
            // Its impulse limit is 50 N.m * dt, matching PhysX's force limit.
            r->enableAngularMotor(true,btScalar(-1.2),btScalar(50)*dt);
            hinge=r;
        }
        world->addConstraint(hinge,true);
        const btTransform mountWorld=cameraInitial;
        cameraMount=new btFixedConstraint(*arm,*camera,
            arm->getWorldTransform().inverse()*mountWorld,
            camera->getWorldTransform().inverse()*mountWorld);
        world->addConstraint(cameraMount,true);
        if(hybrid)
        {
            hybridWorld->setConstraintBackend(hinge,BT_CONSTRAINT_BACKEND_PHYSX_TGS);
            hybridWorld->setConstraintBackend(cameraMount,BT_CONSTRAINT_BACKEND_BULLET);
        }
    }
    btRigidBody* addBody(btScalar mass,btCollisionShape* shape,const btTransform& transform)
    {
        btVector3 inertia(0,0,0);
        if(mass>0)shape->calculateLocalInertia(mass,inertia);
        btRigidBody::btRigidBodyConstructionInfo info(mass,0,shape,inertia);
        btRigidBody* body=new btRigidBody(info);
        body->setWorldTransform(transform);
        body->setDamping(0,0);
        body->setActivationState(DISABLE_DEACTIVATION);
        world->addRigidBody(body);
        return body;
    }
    ~ArmPushScene()
    {
        world->removeConstraint(cameraMount);world->removeConstraint(hinge);
        delete cameraMount;delete hinge;
        world->removeRigidBody(box);world->removeRigidBody(camera);
        world->removeRigidBody(arm);world->removeRigidBody(base);
        world->removeRigidBody(ground);
        delete box;delete camera;delete arm;delete base;delete ground;
        delete world;
    }
};

static bool run(bool hybrid,const char* csvPath)
{
    ArmPushScene s(hybrid);
    CHECK(!hybrid || (s.hybridWorld->getConstraintBackend(s.hinge)==BT_CONSTRAINT_BACKEND_PHYSX_TGS &&
          s.hybridWorld->getConstraintBackend(s.cameraMount)==BT_CONSTRAINT_BACKEND_BULLET));
    FILE* csv=csvPath?std::fopen(csvPath,"w"):0;
    if(csvPath)CHECK(csv!=0);
    if(csv)std::fprintf(csv,"frame,time,hinge_angle,arm_angular_y,tool_x,tool_z,box_x,box_y,box_z,box_vx,box_vz,camera_mount_error,arm_box_contacts,bullet_joint_rows,bullet_contact_rows,tgs_joint_rows,interleaved_iterations\n");
    int contactFrames=0,firstContact=-1,maxBulletContacts=0;
    btScalar maxCameraError=0,maxAngle=0;
    const btVector3 boxInitial=s.box->getWorldTransform().getOrigin();
    for(int frame=0;frame<360;++frame)
    {
        if(s.world->stepSimulation(s.dt,0,s.dt)!=1)
        {std::fprintf(stderr,"step failed frame=%d status=%s\n",frame,
            hybrid?s.hybridWorld->getTgsStatus().m_message:"Bullet");if(csv)std::fclose(csv);return false;}
        if(hybrid && !s.hybridWorld->getTgsStatus().isOk())
        {if(csv)std::fclose(csv);return false;}
        int contacts=0;
        for(int i=0;i<s.dispatcher.getNumManifolds();++i)
        {
            const btPersistentManifold* m=s.dispatcher.getManifoldByIndexInternal(i);
            if((m->getBody0()==s.arm && m->getBody1()==s.box) ||
               (m->getBody0()==s.box && m->getBody1()==s.arm))
                for(int j=0;j<m->getNumContacts();++j)
                    if(m->getContactPoint(j).getDistance()<=btScalar(.01))++contacts;
        }
        if(contacts){++contactFrames;if(firstContact<0)firstContact=frame;}
        const btTransform tool=s.arm->getWorldTransform()*pose(btVector3(1.45,0,0));
        const btTransform expectedCamera=s.arm->getWorldTransform()*
            (s.armInitial.inverse()*s.cameraInitial);
        const btScalar cameraError=(expectedCamera.getOrigin()-
            s.camera->getWorldTransform().getOrigin()).length();
        maxCameraError=btMax(maxCameraError,cameraError);
        const btScalar angle=hybrid?
            static_cast<btPhysXRevoluteConstraint*>(s.hinge)->getAngle():
            static_cast<btHingeConstraint*>(s.hinge)->getHingeAngle();
        maxAngle=btMax(maxAngle,btFabs(angle));
        const btVector3 boxPos=s.box->getWorldTransform().getOrigin();
        const btVector3 boxVel=s.box->getLinearVelocity();
        const int jointRows=hybrid?s.hybridWorld->getBulletPreparedJointRowCount():0;
        const int contactRows=hybrid?s.hybridWorld->getBulletPreparedContactRowCount():0;
        const int tgsRows=hybrid?s.hybridWorld->getTgsPreparedRowCount():0;
        const int interleaved=hybrid?s.hybridWorld->getInterleavedIterationCount():0;
        maxBulletContacts=btMax(maxBulletContacts,contactRows);
        if(hybrid && (jointRows<6 || tgsRows<5 || interleaved<1))
        {std::fprintf(stderr,"missing mixed rows frame=%d B=%d T=%d I=%d\n",frame,jointRows,tgsRows,interleaved);
            if(csv)std::fclose(csv);return false;}
        if(csv)std::fprintf(csv,"%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d,%d,%d,%d\n",
            frame,double((frame+1)*s.dt),double(angle),double(s.arm->getAngularVelocity().y()),
            double(tool.getOrigin().x()),double(tool.getOrigin().z()),
            double(boxPos.x()),double(boxPos.y()),double(boxPos.z()),
            double(boxVel.x()),double(boxVel.z()),double(cameraError),contacts,
            jointRows,contactRows,tgsRows,interleaved);
    }
    if(csv)std::fclose(csv);
    const btVector3 boxFinal=s.box->getWorldTransform().getOrigin();
    const btScalar horizontalDisplacement=btSqrt(
        (boxFinal.x()-boxInitial.x())*(boxFinal.x()-boxInitial.x())+
        (boxFinal.z()-boxInitial.z())*(boxFinal.z()-boxInitial.z()));
    std::printf("%s frames=360 first_contact=%d contact_frames=%d box_start=(%.6g,%.6g,%.6g) box_end=(%.6g,%.6g,%.6g) horizontal_displacement=%.6g max_camera_error=%.6g max_abs_hinge_angle=%.6g max_bullet_contact_rows=%d\n",
        hybrid?"hybrid":"bullet",firstContact,contactFrames,
        double(boxInitial.x()),double(boxInitial.y()),double(boxInitial.z()),
        double(boxFinal.x()),double(boxFinal.y()),double(boxFinal.z()),
        double(horizontalDisplacement),double(maxCameraError),double(maxAngle),maxBulletContacts);
    CHECK(contactFrames>0);
    CHECK(horizontalDisplacement>btScalar(.01));
    CHECK(maxCameraError<btScalar(.2));
    CHECK(maxAngle<btScalar(1.1));
    CHECK(!hybrid || maxBulletContacts>0);
    return true;
}

int main(int argc,char** argv)
{
    if(argc<2 || argc>3)return 2;
    const bool hybrid=std::strcmp(argv[1],"hybrid")==0;
    if(!hybrid && std::strcmp(argv[1],"bullet")!=0)return 2;
    return run(hybrid,argc==3?argv[2]:0)?0:1;
}
