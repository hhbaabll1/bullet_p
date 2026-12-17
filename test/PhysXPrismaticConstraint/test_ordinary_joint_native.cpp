/* Independent SDK oracle. Bullet zlib license. Production path never links SDK. */
#include "PxPhysicsAPI.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletDynamics/ConstraintSolver/btDistanceConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXSphericalConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXJointPayload.h"
#include <memory>
#include "BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletCollision/BroadphaseCollision/btDbvtBroadphase.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <limits>
using namespace physx;

static void synchronizeBodyState(btRigidBody& body, const PxRigidDynamic& oracle)
{
    const PxTransform pose = oracle.getGlobalPose();
    const PxVec3 linear = oracle.getLinearVelocity(), angular = oracle.getAngularVelocity();
    body.setCenterOfMassPose(btVector3(pose.p.x, pose.p.y, pose.p.z),
        btQuaternion(pose.q.x, pose.q.y, pose.q.z, pose.q.w));
    body.setLinearVelocity(btVector3(linear.x, linear.y, linear.z));
    body.setAngularVelocity(btVector3(angular.x, angular.y, angular.z));
}

int main(int argc,char** argv)
{
    if(argc<3||argc>5)return 2;
    const bool rackFirst=argc>=4&&!std::strcmp(argv[3],"matched-rack-first");
    const bool matchRackPhase=rackFirst||(argc>=4&&!std::strcmp(argv[3],"matched-rack-state"));
    const bool sameInput=matchRackPhase||(argc>=4&&!std::strcmp(argv[3],"same-input")),perturbed=argc>=4&&!std::strcmp(argv[3],"perturbed");const int type=std::atoi(argv[1]);const bool forces=!std::strcmp(argv[2],"forces"),damping=!std::strcmp(argv[2],"damping"),speedCap=!std::strcmp(argv[2],"speed_cap");const bool pair=type>=6||!std::strcmp(argv[2],"pair"),offset=!std::strcmp(argv[2],"offset"),scaled=!std::strcmp(argv[2],"scaled"),locked=!std::strcmp(argv[2],"locked"),freeJoint=!std::strcmp(argv[2],"free"),drive=!std::strcmp(argv[2],"drive")||!std::strcmp(argv[2],"freespin")||!std::strcmp(argv[2],"impulse"),freespin=!std::strcmp(argv[2],"freespin"),impulse=!std::strcmp(argv[2],"impulse"),noPreprocess=!std::strcmp(argv[2],"preprocess_off");const bool soft=!std::strcmp(argv[2],"soft");const bool bounce=!std::strcmp(argv[2],"bounce");
    PxDefaultAllocator allocator;PxDefaultErrorCallback error;PxFoundation* foundation=PxCreateFoundation(PX_PHYSICS_VERSION,allocator,error);
    PxPhysics* physics=PxCreatePhysics(PX_PHYSICS_VERSION,*foundation,PxTolerancesScale(),false);PxInitExtensions(*physics,0);
    PxDefaultCpuDispatcher* cpu=PxDefaultCpuDispatcherCreate(1);PxSceneDesc desc(physics->getTolerancesScale());desc.gravity=PxVec3(0);desc.cpuDispatcher=cpu;desc.filterShader=PxDefaultSimulationFilterShader;desc.solverType=PxSolverType::eTGS;
    PxScene* scene=physics->createScene(desc);
    btDefaultCollisionConfiguration config;btCollisionDispatcher dispatcher(&config);btDbvtBroadphase broadphase;btPhysXTgsDynamicsWorld world(&dispatcher,&broadphase,&config);world.setGravity(btVector3(0,0,0));world.setTgsIterations(8,2);
    world.setTgsNativeFloatArithmetic(true);
    btSphereShape shape(.1);btRigidBody::btRigidBodyConstructionInfo info(2,0,&shape,btVector3(.02,.03,.04));btRigidBody body(info);body.setDamping(0,0);body.setFlags(0);body.setActivationState(DISABLE_DEACTIVATION);
    btTransform initial=btTransform::getIdentity();initial.setOrigin(type==0?btVector3(.5,.1,0):type==3?btVector3(.3,.04,.02):btVector3(.02,.03,0));
    if(type==1||type==2)initial.setRotation(btQuaternion(btVector3(1,0,0),btScalar(.7)));
    if(type==4)
    {
        const btVector3 axis = btVector3(0, 2, 1).normalized();
        const btScalar swing = bounce ? btScalar(.5) : freeJoint ? btScalar(.2) : btScalar(.85);
        initial.setRotation(btQuaternion(axis, swing) * btQuaternion(btVector3(1,0,0), btScalar(.95)));
    }
    const auto mode = [&](const char* name) { return !std::strcmp(argv[2],name); };
    if (matchRackPhase && (type!=7 || !(mode("negative_ratio") || mode("offcenter"))))
        return 2;
    if (type==7 && (mode("negative_direction") || mode("offcenter")))
        initial.setOrigin(btVector3(.02,.03,.2));
    if (type==5)
    {
        initial.setOrigin(btVector3(.13,.085,.025));
        initial.setRotation(btQuaternion(btVector3(.5,1,.6).normalized(),btScalar(.72)));
    }
    body.setCenterOfMassTransform(initial);world.addRigidBody(&body,1,0);
    const btQuaternion q=initial.getRotation();const btVector3 p=initial.getOrigin();PxRigidDynamic* native=physics->createRigidDynamic(PxTransform(PxVec3(float(p.x()),float(p.y()),float(p.z())),PxQuat(float(q.x()),float(q.y()),float(q.z()),float(q.w()))));
    native->setMass(2);native->setMassSpaceInertiaTensor(PxVec3(.02f,.03f,.04f));native->setLinearDamping(0);native->setAngularDamping(0);native->setSleepThreshold(0);native->setWakeCounter(1000);native->setSolverIterationCounts(8,2);scene->addActor(*native);
    btRigidBody::btRigidBodyConstructionInfo partnerInfo(3,0,&shape,btVector3(.05,.07,.11));btRigidBody partner(partnerInfo);partner.setDamping(0,0);partner.setFlags(0);partner.setActivationState(DISABLE_DEACTIVATION);PxRigidDynamic* nativePartner=0;
    if(pair){world.addRigidBody(&partner,1,0);nativePartner=physics->createRigidDynamic(PxTransform(PxIdentity));nativePartner->setMass(3);nativePartner->setMassSpaceInertiaTensor(PxVec3(.05f,.07f,.11f));nativePartner->setLinearDamping(0);nativePartner->setAngularDamping(0);nativePartner->setSleepThreshold(0);nativePartner->setWakeCounter(1000);nativePartner->setSolverIterationCounts(8,2);scene->addActor(*nativePartner);}
    btRigidBody& fixed=pair?partner:btTypedConstraint::getFixedBody();PxRigidActor* nfixed=nativePartner;
    std::unique_ptr<btTypedConstraint> references[2];
    PxJoint* sdkReferences[2]={nullptr,nullptr};
    btTypedConstraint* joint=0;PxJoint* oracle=0;btTransform identity=btTransform::getIdentity();
    btTransform local=identity,target=identity;if(offset){local.setOrigin(btVector3(.04,.02,-.03));local.setRotation(btQuaternion(btVector3(0,1,0),.2));target.setOrigin(btVector3(.05,-.01,.03));}
    const btQuaternion lq=local.getRotation(),tq=target.getRotation();const btVector3 lp=local.getOrigin(),tp=target.getOrigin();
    PxTransform nlocal(PxVec3(float(lp.x()),float(lp.y()),float(lp.z())),PxQuat(float(lq.x()),float(lq.y()),float(lq.z()),float(lq.w()))),ntarget(PxVec3(float(tp.x()),float(tp.y()),float(tp.z())),PxQuat(float(tq.x()),float(tq.y()),float(tq.z()),float(tq.w())));
    if(type==0){btDistanceConstraint* c=new btDistanceConstraint(body,fixed,local.getOrigin(),target.getOrigin());btDistanceConstraintParameters settings;settings.m_maxDistance=.3;settings.m_tolerance=0;if(soft){settings.m_flags|=BT_DISTANCE_SPRING_ENABLED;settings.m_stiffness=40;settings.m_damping=3;}c->setParameters(settings);joint=c;PxDistanceJoint* j=PxDistanceJointCreate(*physics,native,nlocal,nfixed,ntarget);j->setMaxDistance(.3f);j->setTolerance(0);if(soft){j->setDistanceJointFlag(PxDistanceJointFlag::eSPRING_ENABLED,true);j->setStiffness(40);j->setDamping(3);}oracle=j;}
    else if(type==1){joint=new btPhysXFixedConstraint(body,fixed,local,target);oracle=PxFixedJointCreate(*physics,native,nlocal,nfixed,ntarget);}
    else if(type==2){btPhysXRevoluteConstraint* c=new btPhysXRevoluteConstraint(fixed,body,target,local);btPhysXRevoluteParameters settings;settings.m_limitEnabled=!freeJoint&&!drive;settings.m_lower=locked?.2:-.25;settings.m_upper=locked?.2:.25;settings.m_driveEnabled=drive;settings.m_driveVelocity=2;settings.m_driveForceLimit=2;settings.m_freeSpin=freespin;settings.m_driveLimitsAreForces=!impulse;settings.m_stiffness=soft?40:0;settings.m_damping=soft?3:0;settings.m_restitution=bounce?.5:0;settings.m_bounceThreshold=.1;c->setParameters(settings);joint=c;PxRevoluteJoint* j=PxRevoluteJointCreate(*physics,nfixed,ntarget,native,nlocal);PxJointAngularLimitPair limit(locked?.2f:-.25f,locked?.2f:.25f);limit.stiffness=soft?40.f:0.f;limit.damping=soft?3.f:0.f;limit.restitution=bounce?.5f:0.f;limit.bounceThreshold=.1f;j->setLimit(limit);j->setRevoluteJointFlag(PxRevoluteJointFlag::eLIMIT_ENABLED,!freeJoint&&!drive);if(drive){j->setDriveVelocity(2);j->setDriveForceLimit(2);j->setRevoluteJointFlag(PxRevoluteJointFlag::eDRIVE_ENABLED,true);j->setRevoluteJointFlag(PxRevoluteJointFlag::eDRIVE_FREESPIN,freespin);j->setConstraintFlag(PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES,!impulse);}oracle=j;}
    else if(type==3){btPhysXPrismaticConstraint* c=new btPhysXPrismaticConstraint(fixed,body,target,local);btPhysXPrismaticParameters settings;settings.m_limitEnabled=!freeJoint&&!drive;settings.m_lower=locked?.2:-.2;settings.m_upper=.2;settings.m_stiffness=soft?40:0;settings.m_damping=soft?3:0;settings.m_restitution=bounce?.5:0;settings.m_bounceThreshold=.1;c->setParameters(settings);joint=c;PxPrismaticJoint* j=PxPrismaticJointCreate(*physics,nfixed,ntarget,native,nlocal);PxJointLinearLimitPair limit(physics->getTolerancesScale(),locked?.2f:-.2f,.2f);limit.stiffness=soft?40.f:0.f;limit.damping=soft?3.f:0.f;limit.restitution=bounce?.5f:0.f;limit.bounceThreshold=.1f;j->setLimit(limit);j->setPrismaticJointFlag(PxPrismaticJointFlag::eLIMIT_ENABLED,!freeJoint);oracle=j;}
    else if (type == 4)
    {
        btPhysXSphericalConstraint* spherical = new btPhysXSphericalConstraint(fixed, body, target, local);
        btPhysXSphericalParameters settings;
        settings.m_yAngle = btScalar(.35);
        settings.m_zAngle = btScalar(.65);
        settings.m_limitEnabled = !freeJoint;
        settings.m_stiffness = soft ? 8 : 0;
        settings.m_damping = soft ? 1 : 0;
        settings.m_restitution = bounce ? btScalar(.5) : 0;
        settings.m_bounceThreshold = btScalar(.1);
        if (!spherical->setParameters(settings).isOk()) return 3;
        joint = spherical;
        PxSphericalJoint* nativeSphere = PxSphericalJointCreate(*physics, nfixed, ntarget, native, nlocal);
        PxJointLimitCone limit(float(settings.m_yAngle), float(settings.m_zAngle));
        limit.stiffness = float(settings.m_stiffness);
        limit.damping = float(settings.m_damping);
        limit.restitution = float(settings.m_restitution);
        limit.bounceThreshold = float(settings.m_bounceThreshold);
        nativeSphere->setLimitCone(limit);
        nativeSphere->setSphericalJointFlag(PxSphericalJointFlag::eLIMIT_ENABLED, settings.m_limitEnabled);
        if (btFabs(spherical->getSwingYAngle() - nativeSphere->getSwingYAngle()) > 1e-5 ||
            btFabs(spherical->getSwingZAngle() - nativeSphere->getSwingZAngle()) > 1e-5)
            return 3;
        oracle = nativeSphere;
    }
    else if (type==5)
    {
        auto* d6=new btPhysXD6Constraint(fixed,body,target,local);
        auto* nd6=PxD6JointCreate(*physics,nfixed,ntarget,native,nlocal);
        btPhysXD6Parameters p;
        if (nd6->getConstraintFlags().isSet(PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES)!=p.m_driveLimitsAreForces)
            return 3;
        auto setMotion=[&](int index, btConstraintMotion motion)
        {
            p.m_motion[index]=motion;
            nd6->setMotion(PxD6Axis::Enum(index),PxD6Motion::Enum(motion));
        };
        if (!mode("locked") && !mode("offset") && !mode("pair"))
            for (int i=0;i<6;++i) setMotion(i,BT_CONSTRAINT_FREE);
        if (mode("linear") || mode("radial") || mode("soft"))
        {
            setMotion(0,BT_CONSTRAINT_LIMITED);
            setMotion(1,BT_CONSTRAINT_LIMITED);
            if (mode("radial"))
            {
                p.m_useDistance=true;
                p.m_distance.m_upper=.1;
                nd6->setDistanceLimit(PxJointLinearLimit(.1f));
            }
            else
            {
                p.m_useLinear=true;
                for (int i=0;i<2;++i)
                {
                    auto& limit=p.m_linear[i];
                    limit.m_lower=-.08;
                    limit.m_upper=.07;
                    limit.m_stiffness=mode("soft")?20:0;
                    limit.m_damping=mode("soft")?2:0;
                    PxJointLinearLimitPair limits(physics->getTolerancesScale(),-.08f,.07f);
                    limits.stiffness=float(limit.m_stiffness);
                    limits.damping=float(limit.m_damping);
                    nd6->setLinearLimit(PxD6Axis::Enum(i),limits);
                }
            }
        }
        if (mode("cone") || mode("pyramid") || mode("cone_pyramid") || mode("single_locked") || mode("dual"))
        {
            setMotion(4,BT_CONSTRAINT_LIMITED);
            setMotion(5,mode("single_locked")?BT_CONSTRAINT_LOCKED:mode("dual")?BT_CONSTRAINT_FREE:BT_CONSTRAINT_LIMITED);
            p.m_useCone=!mode("pyramid");
            p.m_usePyramid=mode("pyramid")||mode("cone_pyramid");
            p.m_cone.m_lower=.32; p.m_cone.m_upper=.61;
            p.m_pyramid.m_lower=-.25; p.m_pyramid.m_upper=.42;
            p.m_pyramidZLower=-.42; p.m_pyramidZUpper=.28;
            if (p.m_useCone) nd6->setSwingLimit(PxJointLimitCone(.32f,.61f));
            if (p.m_usePyramid) nd6->setPyramidSwingLimit(PxJointLimitPyramid(-.25f,.42f,-.42f,.28f));
        }
        if (mode("twist") || mode("extended"))
        {
            setMotion(3,BT_CONSTRAINT_LIMITED);
            p.m_twist.m_lower=-.2; p.m_twist.m_upper=.2;
            nd6->setTwistLimit(PxJointAngularLimitPair(-.2f,.2f));
            p.m_extendedLimits=mode("extended");
            nd6->setConstraintFlag(PxConstraintFlag::eENABLE_EXTENDED_LIMITS,p.m_extendedLimits);
        }
        auto setDrive=[&](btPhysXD6DriveId channel,btScalar k,bool acceleration)
        {
            btPhysXD6Drive drive;
            drive.m_stiffness=k; drive.m_damping=2;
            drive.m_forceLimit=p.m_driveLimitsAreForces?1:btScalar(.015);
            drive.m_acceleration=acceleration;
            drive.m_outputForce=true;
            if (!p.setDrive(channel,drive).isOk()) return false;
            PxD6JointDrive pxDrive(float(k),2,float(drive.m_forceLimit),acceleration);
            pxDrive.flags|=PxD6JointDriveFlag::eOUTPUT_FORCE;
            nd6->setDrive(PxD6Drive::Enum(channel),pxDrive);
            return true;
        };
        p.m_drivePose.setOrigin(btVector3(.03,-.02,0));
        p.m_drivePose.setRotation(btQuaternion(btVector3(0,1,0),btScalar(.12)));
        p.m_driveLinearVelocity=btVector3(.03,-.07,.02);
        p.m_driveAngularVelocity=btVector3(.03,-.07,.02);
        nd6->setDrivePosition(PxTransform(PxVec3(.03f,-.02f,0),PxQuat(.12f,PxVec3(0,1,0))));
        nd6->setDriveVelocity(PxVec3(.03f,-.07f,.02f),PxVec3(.03f,-.07f,.02f));
        if (mode("linear_drive") || mode("accel_drive") || mode("drive_impulse"))
        {
            p.m_driveLimitsAreForces=!mode("drive_impulse");
            nd6->setConstraintFlag(PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES,p.m_driveLimitsAreForces);
            if (!setDrive(BT_D6_DRIVE_X,10,mode("accel_drive")) ||
                !setDrive(BT_D6_DRIVE_Y,15,mode("accel_drive"))) return 3;
        }
        if (mode("swing_twist") || mode("legacy_swing"))
        {
            const bool separate=mode("swing_twist");
            if (separate)
            {
                if (!p.setAngularDriveConfig(BT_D6_SWING_TWIST).isOk()) return 3;
                nd6->setAngularDriveConfig(PxD6AngularDriveConfig::eSWING_TWIST);
            }
            if (!setDrive(BT_D6_DRIVE_TWIST,8,true)) return 3;
            if (separate)
            {
                if (!setDrive(BT_D6_DRIVE_SWING1,4,true) || !setDrive(BT_D6_DRIVE_SWING2,7,true)) return 3;
            }
            else if (!setDrive(BT_D6_DRIVE_SWING,4,false)) return 3;
        }
        if (mode("slerp") || mode("improved_slerp"))
        {
            if (!p.setAngularDriveConfig(BT_D6_SLERP).isOk()) return 3;
            nd6->setAngularDriveConfig(PxD6AngularDriveConfig::eSLERP);
            p.m_improvedSlerp=mode("improved_slerp");
            nd6->setConstraintFlag(PxConstraintFlag::eIMPROVED_SLERP,p.m_improvedSlerp);
            if (!setDrive(BT_D6_DRIVE_SLERP,6,true)) return 3;
        }
        if (!d6->setParameters(p).isOk()) return 3;
        joint=d6;
        oracle=nd6;
    }
    else if (type==6 || type==7)
    {
        btTransform sliderWorld=initial;
        const bool reverse=type==7 && mode("reverse_refs");
        if (type==7 && mode("d6_hinge"))
        {
            auto* d6=new btPhysXD6Constraint(identity,partner,identity);
            btPhysXD6Parameters settings;
            settings.m_motion[BT_CONSTRAINT_TWIST]=BT_CONSTRAINT_FREE;
            if (!d6->setParameters(settings).isOk()) return 3;
            auto* nativeD6=PxD6JointCreate(*physics,nullptr,PxTransform(PxIdentity),nativePartner,PxTransform(PxIdentity));
            nativeD6->setMotion(PxD6Axis::eTWIST,PxD6Motion::eFREE);
            references[0].reset(d6);
            sdkReferences[0]=nativeD6;
        }
        else if (reverse)
        {
            references[0].reset(new btPhysXRevoluteConstraint(partner,identity,identity));
            sdkReferences[0]=PxRevoluteJointCreate(*physics,nativePartner,PxTransform(PxIdentity),nullptr,PxTransform(PxIdentity));
        }
        else
        {
            references[0].reset(new btPhysXRevoluteConstraint(identity,partner,identity));
            sdkReferences[0]=PxRevoluteJointCreate(*physics,nullptr,PxTransform(PxIdentity),nativePartner,PxTransform(PxIdentity));
        }
        btTypedConstraint* hinge=references[0].get();
        const PxTransform nativeWorld=native->getGlobalPose();
        if (type==6)
        {
            auto* gear=new btPhysXGearConstraint(partner,body,identity,identity);
            auto* sdk=PxGearJointCreate(*physics,nativePartner,PxTransform(PxIdentity),native,PxTransform(PxIdentity));
            if (mode("d6_reference"))
            {
                auto* d6=new btPhysXD6Constraint(sliderWorld,body,identity);
                btPhysXD6Parameters settings;
                settings.m_motion[3]=BT_CONSTRAINT_FREE;
                if (!d6->setParameters(settings).isOk()) return 3;
                auto* nativeD6=PxD6JointCreate(*physics,nullptr,nativeWorld,native,PxTransform(PxIdentity));
                nativeD6->setMotion(PxD6Axis::eTWIST,PxD6Motion::eFREE);
                references[1].reset(d6);
                sdkReferences[1]=nativeD6;
            }
            else
            {
                references[1].reset(new btPhysXRevoluteConstraint(sliderWorld,body,identity));
                sdkReferences[1]=PxRevoluteJointCreate(*physics,nullptr,nativeWorld,native,PxTransform(PxIdentity));
            }
            if (!gear->setHinges(hinge,references[1].get()).isOk())return 3;
            if (!sdk->setHinges(sdkReferences[0],sdkReferences[1]))return 3;
            const btScalar ratio=mode("negative")?-2:2;
            gear->setGearRatio(ratio);
            sdk->setGearRatio(float(ratio));
            joint=gear; oracle=sdk;
        }
        else
        {
            btTransform rackFrame=identity;
            if (mode("opposite_side") || mode("negative_direction") || mode("offcenter"))
            {
                const btQuaternion rotation(btVector3(0,0,1),SIMD_HALF_PI);
                rackFrame.setRotation(rotation);
                if (mode("offcenter")) rackFrame.setOrigin(btVector3(.02,0,.04));
                sliderWorld=initial*rackFrame;
            }
            const btQuaternion rackRotation=rackFrame.getRotation();
            const btVector3 offset=rackFrame.getOrigin();
            const PxTransform pxRackFrame(PxVec3(float(offset.x()),float(offset.y()),float(offset.z())),
                PxQuat(float(rackRotation.x()),float(rackRotation.y()),
                float(rackRotation.z()),float(rackRotation.w())));
            const PxTransform pxSlideWorld=nativeWorld*pxRackFrame;
            auto* rack=new btPhysXRackAndPinionConstraint(partner,body,identity,rackFrame);
            if (mode("d6_reference"))
            {
                auto* d6=new btPhysXD6Constraint(sliderWorld,body,rackFrame);
                btPhysXD6Parameters settings;
                settings.m_motion[0]=BT_CONSTRAINT_FREE;
                if (!d6->setParameters(settings).isOk()) return 3;
                auto* nativeD6=PxD6JointCreate(*physics,nullptr,pxSlideWorld,native,pxRackFrame);
                nativeD6->setMotion(PxD6Axis::eX,PxD6Motion::eFREE);
                references[1].reset(d6);
                sdkReferences[1]=nativeD6;
            }
            else if (reverse)
            {
                references[1].reset(new btPhysXPrismaticConstraint(body,rackFrame,sliderWorld));
                sdkReferences[1]=PxPrismaticJointCreate(*physics,native,pxRackFrame,nullptr,pxSlideWorld);
            }
            else
            {
                references[1].reset(new btPhysXPrismaticConstraint(sliderWorld,body,rackFrame));
                sdkReferences[1]=PxPrismaticJointCreate(*physics,nullptr,pxSlideWorld,native,pxRackFrame);
            }
            auto* sdk=PxRackAndPinionJointCreate(*physics,nativePartner,PxTransform(PxIdentity),native,pxRackFrame);
            const bool partial=mode("partial");
            if (!rack->setJoints(hinge,partial?nullptr:references[1].get(),1,partial?0:2).isOk())return 3;
            if (!sdk->setJoints(sdkReferences[0],partial?nullptr:sdkReferences[1]))return 3;
            if (mode("negative_ratio"))
            {
                if (!rack->setRatio(-4).isOk())return 3;
                sdk->setRatio(-4);
            }
            else if (!rack->setData(30,10,2).isOk() || !sdk->setData(30,10,2.f))return 3;
            joint=rack; oracle=sdk;
        }
        if (!rackFirst) for (const auto& c:references)world.addConstraint(c.get());
        const btScalar spin=mode("wrap")?18:btScalar(1.4);
        partner.setAngularVelocity(btVector3(spin,0,0));
        nativePartner->setAngularVelocity(PxVec3(float(spin),0,0));
    }
    else return 2;
    if(scaled){btConstraintCommonParameters common;common.m_outputForce=true;common.m_inverseMassScale[0]=.4;common.m_inverseMassScale[1]=1.3;common.m_inverseInertiaScale[0]=.7;common.m_inverseInertiaScale[1]=.2;
        if(type==0)static_cast<btDistanceConstraint*>(joint)->setCommonParameters(common);if(type==1)static_cast<btPhysXFixedConstraint*>(joint)->setCommonParameters(common);if(type==2)static_cast<btPhysXRevoluteConstraint*>(joint)->setCommonParameters(common);if(type==3)static_cast<btPhysXPrismaticConstraint*>(joint)->setCommonParameters(common);
        if(type==4)static_cast<btPhysXSphericalConstraint*>(joint)->setCommonParameters(common);
        oracle->setInvMassScale0(.4f);oracle->setInvMassScale1(1.3f);oracle->setInvInertiaScale0(.7f);oracle->setInvInertiaScale1(.2f);}
    if(noPreprocess){btPhysXTgsSettings settings;settings.m_disablePreprocessing=true;settings.m_minResponseThreshold=.02;joint->setPhysXTgsSettings(settings);oracle->setConstraintFlag(PxConstraintFlag::eDISABLE_PREPROCESSING,true);oracle->getConstraint()->setMinResponseThreshold(.02f);}
    if(freeJoint&&type==0){btDistanceConstraintParameters settings;settings.m_flags=0;static_cast<btDistanceConstraint*>(joint)->setParameters(settings);static_cast<PxDistanceJoint*>(oracle)->setDistanceJointFlags(PxDistanceJointFlags());}
    if(freespin){body.setAngularVelocity(btVector3(3,0,0));native->setAngularVelocity(PxVec3(3,0,0));}
    if(bounce){body.setLinearVelocity(btVector3(2,0,0));body.setAngularVelocity(btVector3(3,0,0));native->setLinearVelocity(PxVec3(2,0,0));native->setAngularVelocity(PxVec3(3,0,0));}
    if(bounce && type==4){body.setAngularVelocity(btVector3(0,3,1.5));native->setAngularVelocity(PxVec3(0,3,1.5f));}
    if(damping){body.setDamping(.2,.3);native->setLinearDamping(.2f);native->setAngularDamping(.3f);body.setLinearVelocity(btVector3(1,2,0));body.setAngularVelocity(btVector3(2,1,0));native->setLinearVelocity(PxVec3(1,2,0));native->setAngularVelocity(PxVec3(2,1,0));}
    if(speedCap){body.setAngularVelocity(btVector3(140,0,0));native->setAngularVelocity(PxVec3(140,0,0));}
    if(perturbed){PxTransform current=native->getGlobalPose();current.p.x=std::nextafter(current.p.x,std::numeric_limits<float>::infinity());native->setGlobalPose(current);}
    FILE* trace=argc==5?std::fopen(argv[4],"w"):0;if(argc==5&&!trace)return 4;
    if(trace)std::fprintf(trace,"frame,native_x,native_y,native_z,ported_x,ported_y,ported_z,native_wx,native_wy,native_wz,ported_wx,ported_wy,ported_wz\n");
    world.addConstraint(joint);
    if(rackFirst) for (const auto& c:references)world.addConstraint(c.get());
    double maxPosition=0,maxVelocity=0,maxRotation=0,maxAngular=0,maxForce=0,maxTorque=0;btVector3 impulseDifference(0,0,0);
    float previousAngle[2]={0,0}, travel[2]={0,0};
    double maxGearPhaseError=0;
    auto checkGearPhase=[&](int frame)
    {
        const float angles[]={static_cast<PxRevoluteJoint*>(sdkReferences[0])->getAngle(),
            -(mode("d6_reference") ? static_cast<PxD6Joint*>(sdkReferences[1])->getTwistAngle() :
                static_cast<PxRevoluteJoint*>(sdkReferences[1])->getAngle())};
        for (int i=0;i<2;++i)
        {
            if (frame)
            {
                float advance=std::fmod(previousAngle[i]-angles[i]+PxPi,PxTwoPi)-PxPi;
                if (advance < -PxPi) advance+=PxTwoPi;
                travel[i]+=advance;
            }
            previousAngle[i]=angles[i];
        }
        btPhysXTgsJointRows rows;
        if (!joint->getPhysXTgsJointRows(rows)) return;
        const float sourceError=-(travel[0]*(mode("negative")?-2.f:2.f)-travel[1]);
        const double difference=std::abs(double(rows.m_rows[0].m_geometricError)-sourceError);
        maxGearPhaseError=btMax(maxGearPhaseError,difference);
    };
    float previousRackAngle=0, nativeRackTravel=0;
    auto synchronizeRackPhase=[&](int frame)
    {
        // These two datasets bind world->pinion and world->rack, so both
        // native coordinate signs are positive. Reconstruct the phase from
        // the SDK hinge accessor and match it through the archive interface.
        const float angle=static_cast<PxRevoluteJoint*>(sdkReferences[0])->getAngle();
        if (frame)
        {
            float step=std::fmod(previousRackAngle-angle+PxPi,PxTwoPi)-PxPi;
            if (step < -PxPi) step+=PxTwoPi;
            nativeRackTravel+=step;
        }
        previousRackAngle=angle;
        btPhysXRackAndPinionConstraint& rack=static_cast<btPhysXRackAndPinionConstraint&>(*joint);
        const btConstraintObjectRef a(1,BT_CONSTRAINT_RIGID_BODY),b(2,BT_CONSTRAINT_RIGID_BODY);
        btConstraintDescription description;
        if (!rack.writeDescription(3,a,b,description).isOk() ||
            description.m_payloadVersion!=3) return false;
        description.m_payload[0]|=2;
        btAlignedObjectArray<unsigned char> phase;
        btPhysXJointPayload::put(phase,
            static_cast<btPhysXRevoluteConstraint*>(references[0].get())->getCouplingAngle());
        btPhysXJointPayload::put(phase,nativeRackTravel);
        // Skip flags and ratio. Update only previousAngle0 and travel0.
        for (int i=0;i<phase.size();++i) description.m_payload[9+i]=phase[i];
        return rack.readDescription(description).isOk();
    };
    for (int frame = 0; frame < 120; ++frame)
    {
        const btScalar dt = btScalar(1) / 120;
        if (sameInput)
        {
            synchronizeBodyState(body, *native);
            if (pair)
                synchronizeBodyState(partner, *nativePartner);
        }
        if (forces)
        {
            body.applyCentralForce(btVector3(1,2,-.5));
            body.applyTorque(btVector3(.02,-.01,.03));
            native->addForce(PxVec3(1,2,-.5));
            native->addTorque(PxVec3(.02f,-.01f,.03f));
        }
        if (type == 6 && sameInput)
            checkGearPhase(frame);
        if (type==7 && mode("detach"))
        {
            if (frame==59)
            {
                btTransform displaced=body.getCenterOfMassTransform();
                displaced.getOrigin()[0]+=btScalar(.02);
                body.setCenterOfMassTransform(displaced);
                PxTransform nd=native->getGlobalPose();
                nd.p.x+=.02f;
                native->setGlobalPose(nd);
            }
            if (frame==60)
            {
                if (!static_cast<btPhysXRackAndPinionConstraint*>(joint)->setJoints(references[0].get(),nullptr).isOk()) return 3;
                if (!static_cast<PxRackAndPinionJoint*>(oracle)->setJoints(sdkReferences[0],nullptr)) return 3;
            }
        }
        if (matchRackPhase && !synchronizeRackPhase(frame)) return 3;
        if(world.stepSimulation(dt,0)!=1)return 3;scene->simulate(1.f/120.f);scene->fetchResults(true);PxTransform pose=native->getGlobalPose();PxVec3 v=native->getLinearVelocity(),w=native->getAngularVelocity();
        maxPosition=btMax(maxPosition,double((body.getCenterOfMassPosition()-btVector3(pose.p.x,pose.p.y,pose.p.z)).length()));maxVelocity=btMax(maxVelocity,double((body.getLinearVelocity()-btVector3(v.x,v.y,v.z)).length()));maxAngular=btMax(maxAngular,double((body.getAngularVelocity()-btVector3(w.x,w.y,w.z)).length()));btQuaternion bq=body.getOrientation(),nq(pose.q.x,pose.q.y,pose.q.z,pose.q.w);maxRotation=btMax(maxRotation,double(btMin((bq-nq).length(),(bq+nq).length())));
        if(pair){const PxTransform pp=nativePartner->getGlobalPose();const PxVec3 pv=nativePartner->getLinearVelocity(),pw=nativePartner->getAngularVelocity();
            maxPosition=btMax(maxPosition,double((partner.getCenterOfMassPosition()-btVector3(pp.p.x,pp.p.y,pp.p.z)).length()));
            maxVelocity=btMax(maxVelocity,double((partner.getLinearVelocity()-btVector3(pv.x,pv.y,pv.z)).length()));
            maxAngular=btMax(maxAngular,double((partner.getAngularVelocity()-btVector3(pw.x,pw.y,pw.z)).length()));
            const btQuaternion pq=partner.getOrientation(),npq(pp.q.x,pp.q.y,pp.q.z,pp.q.w);maxRotation=btMax(maxRotation,double(btMin((pq-npq).length(),(pq+npq).length())));}
        if(trace)std::fprintf(trace,"%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",frame,double(pose.p.x),double(pose.p.y),double(pose.p.z),double(body.getCenterOfMassPosition().x()),double(body.getCenterOfMassPosition().y()),double(body.getCenterOfMassPosition().z()),double(w.x),double(w.y),double(w.z),double(body.getAngularVelocity().x()),double(body.getAngularVelocity().y()),double(body.getAngularVelocity().z()));
        PxVec3 f,t;oracle->getConstraint()->getForce(f,t);const btPhysXTgsFeedback& feedback=joint->getPhysXTgsFeedback();double fe=double((feedback.m_linearImpulse/dt-btVector3(f.x,f.y,f.z)).length()),te=double((feedback.m_angularImpulse/dt-btVector3(t.x,t.y,t.z)).length());
        if((fe>maxForce&&fe>.2)||(te>maxTorque&&te>.2))std::printf("frame=%d f=(%g,%g,%g) oracle=(%g,%g,%g) t=(%g,%g,%g) oracle=(%g,%g,%g)\n",frame,double(feedback.m_linearImpulse.x()/dt),double(feedback.m_linearImpulse.y()/dt),double(feedback.m_linearImpulse.z()/dt),double(f.x),double(f.y),double(f.z),double(feedback.m_angularImpulse.x()/dt),double(feedback.m_angularImpulse.y()/dt),double(feedback.m_angularImpulse.z()/dt),double(t.x),double(t.y),double(t.z));
        impulseDifference+=feedback.m_linearImpulse-btVector3(f.x,f.y,f.z)*dt;maxForce=btMax(maxForce,fe);maxTorque=btMax(maxTorque,te);
    }
    std::printf("native_parity type=%d mode=%s max_position=%.9g max_velocity=%.9g max_quaternion=%.9g max_angular=%.9g max_force=%.9g max_torque=%.9g total_impulse_error=%.9g\n",type,argv[2],maxPosition,maxVelocity,maxRotation,maxAngular,maxForce,maxTorque,double(impulseDifference.length()));
    if(type==6&&sameInput)std::printf("gear_phase_error=%.9g\n",maxGearPhaseError);
    if(matchRackPhase)std::printf("rack phase synchronized for each input\n");
    if(trace)std::fclose(trace);
    const bool ok=sameInput ? maxPosition<5e-6&&maxVelocity<.001&&maxRotation<5e-6&&maxAngular<.002&&maxForce<.05&&maxTorque<.01 :
        maxPosition<.002&&maxVelocity<.03&&maxRotation<.002&&maxAngular<.03&&impulseDifference.length()<.01&&maxTorque<.2;
    world.removeConstraint(joint);delete joint;world.removeRigidBody(&body);if(pair)world.removeRigidBody(&partner);oracle->release();
    for (int i=0;i<2;++i) if(sdkReferences[i])
    {
        world.removeConstraint(references[i].get());
        references[i].reset();
        sdkReferences[i]->release();
    }
    native->release();if(nativePartner)nativePartner->release();scene->release();cpu->release();PxCloseExtensions();physics->release();foundation->release();return ok?0:1;
}
