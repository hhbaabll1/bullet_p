// Copyright (c) 2026. Bullet/PhysX integration adapter (Bullet zlib license).
// The solver and Revolute shader are the unmodified PhysX CPU implementation.
#include "btPhysXRevoluteNativeBridge.h"
#include "PxPhysicsAPI.h"

#include <cmath>
#include <limits>

using namespace physx;

namespace
{
PxVec3 pxVector(const btVector3& v)
{ return PxVec3(float(v.x()), float(v.y()), float(v.z())); }
PxTransform pxTransform(const btTransform& t)
{
	const btQuaternion q=t.getRotation();
	return PxTransform(pxVector(t.getOrigin()), PxQuat(float(q.x()),float(q.y()),float(q.z()),float(q.w())));
}
btVector3 btVector(const PxVec3& v)
{ return btVector3(btScalar(v.x),btScalar(v.y),btScalar(v.z)); }
btTransform btPose(const PxTransform& t)
{ return btTransform(btQuaternion(btScalar(t.q.x),btScalar(t.q.y),btScalar(t.q.z),btScalar(t.q.w)),btVector(t.p)); }
bool finiteScalar(btScalar x)
{ return std::isfinite(double(x))!=0&&std::fabs(double(x))<=double(std::numeric_limits<float>::max()); }
bool finiteLimit(btScalar x) { return x==SIMD_INFINITY||finiteScalar(x); }
float pxLimit(btScalar x) { return x==SIMD_INFINITY?std::numeric_limits<float>::max():float(x); }
bool finiteVector(const btVector3& v)
{ return finiteScalar(v.x())&&finiteScalar(v.y())&&finiteScalar(v.z()); }
bool finitePose(const btTransform& t)
{
	const btQuaternion q=t.getRotation();
	return finiteVector(t.getOrigin())&&finiteScalar(q.x())&&finiteScalar(q.y())&&finiteScalar(q.z())&&finiteScalar(q.w())&&
		btFabs(q.length2()-btScalar(1))<btScalar(1e-3);
}
btConstraintStatus failed(const char* message)
{ return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,message); }
}

struct btPhysXRevoluteNativeBridge::Impl
{
	PxDefaultAllocator allocator;
	PxDefaultErrorCallback errors;
	PxFoundation* foundation;
	PxPhysics* physics;
	PxDefaultCpuDispatcher* dispatcher;
	PxScene* scene;
	PxRigidActor* actors[2];
	btRigidBody* bodies[2];
	PxRevoluteJoint* joint;
	bool extensionsReady;
	bool outputForce, autoWake;
	Impl():foundation(0),physics(0),dispatcher(0),scene(0),joint(0),extensionsReady(false),outputForce(false),autoWake(true)
	{ actors[0]=actors[1]=0; bodies[0]=bodies[1]=0; }
	~Impl()
	{
		if(joint)joint->release();
		for(int i=0;i<2;++i)if(actors[i])actors[i]->release();
		if(scene)scene->release();
		if(dispatcher)dispatcher->release();
		if(extensionsReady)PxCloseExtensions();
		if(physics)physics->release();
		if(foundation)foundation->release();
	}
	PxRigidActor* makeActor(int index,btRigidBody* body)
	{
		bodies[index]=body;
		if(!body)return 0;
		const PxTransform pose=pxTransform(body->getCenterOfMassTransform());
		if(body->getInvMass()==btScalar(0))
		{
			PxRigidStatic* actor=physics->createRigidStatic(pose);
			if(actor)scene->addActor(*actor);
			return actors[index]=actor;
		}
		PxRigidDynamic* actor=physics->createRigidDynamic(pose);
		if(!actor)return 0;
		actor->setMass(float(btScalar(1)/body->getInvMass()));
		const btVector3 inv=body->getInvInertiaDiagLocal();
		// PhysX rigid dynamics accept zero inertia as a locked rotation axis;
		// Bullet represents the same axis by zero inverse inertia.
		actor->setMassSpaceInertiaTensor(PxVec3(inv.x()>0?float(btScalar(1)/inv.x()):0,
			inv.y()>0?float(btScalar(1)/inv.y()):0,inv.z()>0?float(btScalar(1)/inv.z()):0));
		actor->setLinearDamping(float(body->getLinearDamping()));
		actor->setAngularDamping(float(body->getAngularDamping()));
		// Keep PhysX's own solver-iteration and sleep defaults. A world-level
		// bridge can expose actor tuning later without changing Revolute rules.
		actor->setLinearVelocity(pxVector(body->getLinearVelocity()),autoWake);
		actor->setAngularVelocity(pxVector(body->getAngularVelocity()),autoWake);
		scene->addActor(*actor);
		return actors[index]=actor;
	}
	void syncFromBullet()
	{
		for(int i=0;i<2;++i)if(bodies[i]&&actors[i])
		{
			actors[i]->setGlobalPose(pxTransform(bodies[i]->getCenterOfMassTransform()),autoWake);
			if(PxRigidDynamic* dynamic=actors[i]->is<PxRigidDynamic>())
			{
				dynamic->setLinearVelocity(pxVector(bodies[i]->getLinearVelocity()),autoWake);
				dynamic->setAngularVelocity(pxVector(bodies[i]->getAngularVelocity()),autoWake);
				if(autoWake)dynamic->wakeUp();
			}
		}
	}
	void syncToBullet()
	{
		for(int i=0;i<2;++i)if(bodies[i]&&actors[i])
		{
			const btTransform pose=btPose(actors[i]->getGlobalPose());
			bodies[i]->setCenterOfMassTransform(pose);
			bodies[i]->setInterpolationWorldTransform(pose);
			if(PxRigidDynamic* dynamic=actors[i]->is<PxRigidDynamic>())
			{
				bodies[i]->setLinearVelocity(btVector(dynamic->getLinearVelocity()));
				bodies[i]->setAngularVelocity(btVector(dynamic->getAngularVelocity()));
				bodies[i]->activate(true);
			}
		}
	}
};

btPhysXRevoluteNativeBridge::btPhysXRevoluteNativeBridge(btPhysXNativeCpuSolver solverType,const btVector3& gravity)
	:m_impl(new Impl),m_solverType(solverType)
{
	if(!finiteVector(gravity)|| (solverType!=BT_PHYSX_NATIVE_CPU_PGS&&solverType!=BT_PHYSX_NATIVE_CPU_TGS))
	{m_status=failed("invalid PhysX solver type or gravity");return;}
	m_impl->foundation=PxCreateFoundation(PX_PHYSICS_VERSION,m_impl->allocator,m_impl->errors);
	if(!m_impl->foundation){m_status=failed("PxCreateFoundation failed");return;}
	const PxTolerancesScale scale;
	m_impl->physics=PxCreatePhysics(PX_PHYSICS_VERSION,*m_impl->foundation,scale,false,0);
	if(!m_impl->physics){m_status=failed("PxCreatePhysics failed");return;}
	m_impl->extensionsReady=PxInitExtensions(*m_impl->physics,0);
	if(!m_impl->extensionsReady){m_status=failed("PxInitExtensions failed");return;}
	m_impl->dispatcher=PxDefaultCpuDispatcherCreate(1);
	if(!m_impl->dispatcher){m_status=failed("PxDefaultCpuDispatcherCreate failed");return;}
	PxSceneDesc desc(scale);
	desc.gravity=pxVector(gravity);
	desc.cpuDispatcher=m_impl->dispatcher;
	desc.filterShader=PxDefaultSimulationFilterShader;
	desc.solverType=solverType==BT_PHYSX_NATIVE_CPU_TGS?PxSolverType::eTGS:PxSolverType::ePGS;
	m_impl->scene=m_impl->physics->createScene(desc);
	if(!m_impl->scene)m_status=failed("PxPhysics::createScene failed");
}

btPhysXRevoluteNativeBridge::~btPhysXRevoluteNativeBridge() { delete m_impl; }

btConstraintStatus btPhysXRevoluteNativeBridge::attach(btRigidBody* a,btRigidBody* b,
	const btTransform& frameA,const btTransform& frameB,const btPhysXRevoluteParameters& p,
	const btConstraintCommonParameters& common)
{
	if(!m_status.isOk())return m_status;
	if(m_impl->joint)return failed("bridge supports one Revolute joint");
	if((!a&&!b)||(a&&a==b)||(!a||a->getInvMass()==0)&&(!b||b->getInvMass()==0))
		return failed("Revolute needs distinct endpoints and one dynamic body");
	for(int i=0;i<2;++i)if(btRigidBody* body=i==0?a:b)
	{
		if(body->isKinematicObject())return failed("kinematic Bullet body requires a kinematic-target adapter");
		if((body->getLinearFactor()-btVector3(1,1,1)).length2()>btScalar(1e-8)||
			(body->getAngularFactor()-btVector3(1,1,1)).length2()>btScalar(1e-8))
			return failed("per-axis Bullet body factors have no PhysX actor mapping");
	}
	btConstraintStatus check=p.validate();if(!check.isOk())return check;
	const btScalar values[]={p.m_lower,p.m_upper,p.m_restitution,p.m_bounceThreshold,p.m_stiffness,p.m_damping,
		p.m_driveVelocity,p.m_driveForceLimit,p.m_driveGearRatio};
	for(unsigned i=0;i<sizeof(values)/sizeof(values[0]);++i)if(!(i==7?finiteLimit(values[i]):finiteScalar(values[i])))
		return failed("Revolute parameter exceeds PhysX PxReal range");
	if(!finitePose(frameA)||!finitePose(frameB))return failed("invalid Revolute frame");
	for(int i=0;i<2;++i)if(!finiteScalar(common.m_inverseMassScale[i])||!finiteScalar(common.m_inverseInertiaScale[i])||
		common.m_inverseMassScale[i]<0||common.m_inverseInertiaScale[i]<0)
		return failed("invalid inverse mass scale");
	if(!finiteLimit(common.m_breakForce)||!finiteLimit(common.m_breakTorque)||common.m_breakForce<0||common.m_breakTorque<0)
		return failed("invalid break threshold");
	if(common.m_collisionEnabled)return failed("native bridge has no collision-shape conversion");
	for(int i=0;i<2;++i)if((i==0?a:b)&&!finitePose((i==0?a:b)->getCenterOfMassTransform()))
		return failed("invalid body pose");
	for(int i=0;i<2;++i)if(btRigidBody* body=i==0?a:b)
	{
		if(!finiteVector(body->getLinearVelocity())||!finiteVector(body->getAngularVelocity())||
			!finiteScalar(body->getInvMass())||!finiteVector(body->getInvInertiaDiagLocal())||
			!finiteScalar(body->getLinearDamping())||!finiteScalar(body->getAngularDamping()))
			return failed("body state exceeds PhysX PxReal range");
		if(body->getInvMass()>0)
		{
			if(!finiteScalar(btScalar(1)/body->getInvMass()))return failed("body mass exceeds PhysX PxReal range");
			const btVector3 inv=body->getInvInertiaDiagLocal();
			for(int axis=0;axis<3;++axis)if(inv[axis]>0&&!finiteScalar(btScalar(1)/inv[axis]))
				return failed("body inertia exceeds PhysX PxReal range");
		}
	}
	m_impl->autoWake=common.m_autoWake;
	if(a&&!m_impl->makeActor(0,a))return m_status=failed("PhysX actor A creation failed");
	if(b&&!m_impl->makeActor(1,b))return m_status=failed("PhysX actor B creation failed");
	m_impl->joint=PxRevoluteJointCreate(*m_impl->physics,m_impl->actors[0],pxTransform(frameA),
		m_impl->actors[1],pxTransform(frameB));
	if(!m_impl->joint)return m_status=failed("PxRevoluteJointCreate failed");
	check=setParameters(p);if(!check.isOk())return check;
	return setCommonParameters(common);
}

btConstraintStatus btPhysXRevoluteNativeBridge::attachFrames(btRigidBody* a,btRigidBody* b,
	const btConstraintLocalFrame& frameA,const btConstraintLocalFrame& frameB,
	const btTransform& actorToComA,const btTransform& actorToComB,
	const btPhysXRevoluteParameters& p,const btConstraintCommonParameters& common)
{
	if(!finitePose(actorToComA)||!finitePose(actorToComB))return failed("invalid actor-to-COM transform");
	const btConstraintLocalFrame frames[2]={frameA,frameB};
	const btTransform offsets[2]={actorToComA,actorToComB};
	btRigidBody* bodies[2]={a,b};
	btTransform local[2];
	for(int i=0;i<2;++i)
	{
		if(!finitePose(frames[i].m_transform))return failed("invalid local frame");
		switch(frames[i].m_space)
		{
		case BT_CONSTRAINT_COM_FRAME:local[i]=frames[i].m_transform;break;
		case BT_CONSTRAINT_ACTOR_FRAME:local[i]=offsets[i]*frames[i].m_transform;break;
		case BT_CONSTRAINT_WORLD_FRAME:local[i]=bodies[i]?bodies[i]->getCenterOfMassTransform().inverse()*frames[i].m_transform:frames[i].m_transform;break;
		default:return failed("invalid frame space");
		}
	}
	return attach(a,b,local[0],local[1],p,common);
}

btConstraintStatus btPhysXRevoluteNativeBridge::setParameters(const btPhysXRevoluteParameters& p)
{
	if(!m_impl->joint)return failed("attach a Revolute joint before updating parameters");
	btConstraintStatus check=p.validate();if(!check.isOk())return check;
	const btScalar values[]={p.m_lower,p.m_upper,p.m_restitution,p.m_bounceThreshold,p.m_stiffness,p.m_damping,
		p.m_driveVelocity,p.m_driveForceLimit,p.m_driveGearRatio};
	for(unsigned i=0;i<sizeof(values)/sizeof(values[0]);++i)if(!(i==7?finiteLimit(values[i]):finiteScalar(values[i])))
		return failed("Revolute parameter exceeds PhysX PxReal range");
	PxJointAngularLimitPair limit(float(p.m_lower),float(p.m_upper),PxSpring(float(p.m_stiffness),float(p.m_damping)));
	limit.restitution=float(p.m_restitution);
	limit.bounceThreshold=float(p.m_bounceThreshold);
	m_impl->joint->setLimit(limit);
	m_impl->joint->setDriveVelocity(float(p.m_driveVelocity));
	m_impl->joint->setDriveForceLimit(pxLimit(p.m_driveForceLimit));
	m_impl->joint->setDriveGearRatio(float(p.m_driveGearRatio));
	m_impl->joint->setRevoluteJointFlag(PxRevoluteJointFlag::eLIMIT_ENABLED,p.m_limitEnabled);
	m_impl->joint->setRevoluteJointFlag(PxRevoluteJointFlag::eDRIVE_ENABLED,p.m_driveEnabled);
	m_impl->joint->setRevoluteJointFlag(PxRevoluteJointFlag::eDRIVE_FREESPIN,p.m_freeSpin);
	m_impl->joint->setConstraintFlag(PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES,p.m_driveLimitsAreForces);
	m_impl->joint->setConstraintFlag(PxConstraintFlag::eENABLE_EXTENDED_LIMITS,p.m_extendedLimits);
	if(m_impl->autoWake)for(int i=0;i<2;++i)if(PxRigidDynamic* dynamic=m_impl->actors[i]?m_impl->actors[i]->is<PxRigidDynamic>():0)dynamic->wakeUp();
	return m_status=btConstraintStatus();
}

btConstraintStatus btPhysXRevoluteNativeBridge::setCommonParameters(const btConstraintCommonParameters& common)
{
	if(!m_impl->joint)return failed("attach a Revolute joint before updating common parameters");
	for(int i=0;i<2;++i)if(!finiteScalar(common.m_inverseMassScale[i])||!finiteScalar(common.m_inverseInertiaScale[i])||
		common.m_inverseMassScale[i]<0||common.m_inverseInertiaScale[i]<0)
		return failed("invalid inverse mass scale");
	if(!finiteLimit(common.m_breakForce)||!finiteLimit(common.m_breakTorque)||common.m_breakForce<0||common.m_breakTorque<0)
		return failed("invalid break threshold");
	if(common.m_collisionEnabled)return failed("native bridge has no collision-shape conversion");
	m_impl->autoWake=common.m_autoWake;
	m_impl->outputForce=common.m_outputForce;
	m_impl->joint->setConstraintFlag(PxConstraintFlag::eCOLLISION_ENABLED,common.m_collisionEnabled);
	m_impl->joint->setConstraintFlag(PxConstraintFlag::eDISABLE_CONSTRAINT,!common.m_enabled);
	m_impl->joint->setBreakForce(pxLimit(common.m_breakForce),pxLimit(common.m_breakTorque));
	m_impl->joint->setInvMassScale0(float(common.m_inverseMassScale[0]));
	m_impl->joint->setInvMassScale1(float(common.m_inverseMassScale[1]));
	m_impl->joint->setInvInertiaScale0(float(common.m_inverseInertiaScale[0]));
	m_impl->joint->setInvInertiaScale1(float(common.m_inverseInertiaScale[1]));
	if(m_impl->autoWake)for(int i=0;i<2;++i)if(PxRigidDynamic* dynamic=m_impl->actors[i]?m_impl->actors[i]->is<PxRigidDynamic>():0)dynamic->wakeUp();
	return m_status=btConstraintStatus();
}

btConstraintStatus btPhysXRevoluteNativeBridge::setFrames(const btTransform& frameA,const btTransform& frameB)
{
	if(!m_impl->joint)return failed("attach a Revolute joint before updating frames");
	if(!finitePose(frameA)||!finitePose(frameB))return failed("invalid Revolute frame");
	m_impl->joint->setLocalPose(PxJointActorIndex::eACTOR0,pxTransform(frameA));
	m_impl->joint->setLocalPose(PxJointActorIndex::eACTOR1,pxTransform(frameB));
	if(m_impl->autoWake)for(int i=0;i<2;++i)if(PxRigidDynamic* dynamic=m_impl->actors[i]?m_impl->actors[i]->is<PxRigidDynamic>():0)dynamic->wakeUp();
	return m_status=btConstraintStatus();
}

btConstraintStatus btPhysXRevoluteNativeBridge::step(btScalar dt)
{
	if(!m_status.isOk())return m_status;
	if(!m_impl->joint)return m_status=failed("attach a Revolute joint before stepping");
	if(!finiteScalar(dt)||dt<=0||dt>btScalar(1))return failed("invalid simulation step");
	m_impl->syncFromBullet();
	m_impl->scene->simulate(float(dt));
	if(!m_impl->scene->fetchResults(true))return m_status=failed("PhysX scene fetchResults failed");
	m_impl->syncToBullet();
	return m_status=btConstraintStatus();
}

btScalar btPhysXRevoluteNativeBridge::getAngle() const
{return m_impl->joint?btScalar(m_impl->joint->getAngle()):btScalar(0);}
btScalar btPhysXRevoluteNativeBridge::getVelocity() const
{return m_impl->joint?btScalar(m_impl->joint->getVelocity()):btScalar(0);}
btPhysXNativeCpuSolver btPhysXRevoluteNativeBridge::getSolverType() const
{return m_impl->scene&&m_impl->scene->getSolverType()==PxSolverType::eTGS?BT_PHYSX_NATIVE_CPU_TGS:BT_PHYSX_NATIVE_CPU_PGS;}
bool btPhysXRevoluteNativeBridge::isBroken() const
{return m_impl->joint&&(m_impl->joint->getConstraintFlags()&PxConstraintFlag::eBROKEN);}
void btPhysXRevoluteNativeBridge::getConstraintForce(btVector3& linear,btVector3& angular) const
{
	linear.setZero();angular.setZero();
	if(!m_impl->joint||!m_impl->outputForce)return;
	PxVec3 force(0),torque(0);
	m_impl->joint->getConstraint()->getForce(force,torque);
	linear=btVector(force);angular=btVector(torque);
}
