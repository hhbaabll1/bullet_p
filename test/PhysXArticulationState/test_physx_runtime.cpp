#include "articulation_hybrid_fixture.h"
#include "articulation_state_fixture.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPoint2PointConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"
#include "BulletDynamics/Featherstone/btMultiBodySliderConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include <string>
#include <limits>
#define CHECK(x) do { if (!(x)) { std::cerr << __LINE__ << " failed " << #x << '\n'; return false; } } while (0)

namespace
{
using namespace ArticulationHybridFixture;
using ArticulationStateFixture::slider;
const btTransform I = btTransform::getIdentity();
const btVector3 X(1,0,0), one(1,1,1);
const btScalar dt = btScalar(.01);
bool near(btScalar a, btScalar b, btScalar tol = btScalar(3e-5)) { return btFabs(a-b) < tol; }
struct Rigid
{
	btDefaultCollisionConfiguration config;
	btCollisionDispatcher dispatcher;
	btDbvtBroadphase broadphase;
	btPhysXTgsDynamicsWorld m_world;
	Rigid() : dispatcher(&config), m_world(&dispatcher,&broadphase,&config) { m_world.setGravity(kZero); }
};
bool ok(btPhysXTgsDynamicsWorld& w) { return w.getTgsStatus().isOk(); }
bool ok(btPhysXArticulationDynamicsWorld& w) { return w.getArticulationStatus().isOk(); }
template<class World>
bool step(World& w,int steps = 1)
{
	for (int i = 0; i < steps; ++i)
		if (w.stepSimulation(dt,0)!=1 || !ok(w)) return false;
	return true;
}

template<class Fixture>
bool bodies(const std::string& mode)
{
	btSphereShape shape(btScalar(.25));
	btRigidBody a(2,0,&shape,one), b(2,0,&shape,one), wall(0,0,&shape,kZero);
	Fixture scene;
	auto& w = scene.m_world;
	const bool contact = mode=="contact" || mode=="contact_tgs";
	w.addRigidBody(&a,1,contact?1:0);
	w.addRigidBody(&b,1,contact?1:0);
	auto settings = btPhysXRuntimeSettings();
	settings.m_enableStabilization = mode=="stable";
	CHECK(a.setPhysXRuntimeSettings(settings) && b.setPhysXRuntimeSettings(settings));
	CHECK(!wall.setPhysXRuntimeSettings(settings));
	const btPhysXRuntimeState& state = a.getPhysXRuntime();
	if (mode=="kinematic")
	{
		wall.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
		w.addRigidBody(&wall,1,0);
		btPhysXFixedConstraint fixed(a,wall,I,I);
		w.addConstraint(&fixed);
		CHECK(w.setConstraintBackend(&fixed,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
		CHECK(a.putToSleepPhysX());
		btTransform target=I, read=I;
		target.setOrigin(X*dt);
		CHECK(!a.setPhysXKinematicTarget(target) && wall.setPhysXKinematicTarget(target));
		CHECK(w.stepSimulation(0,1,dt)==0 && wall.getPhysXKinematicTarget(read) && read==target);
		CHECK(step(w) && !state.m_sleeping && !wall.getPhysXKinematicTarget(read));
		CHECK(near(a.getLinearVelocity().x(),1) && near(wall.getCenterOfMassPosition().x(),dt));
		CHECK(step(w,2) && !wall.isActive() && wall.getLinearVelocity().isZero());
		w.removeConstraint(&fixed);
		w.removeRigidBody(&wall);
	}
	else if (mode=="timer")
	{
		CHECK(a.setPhysXWakeCounter(btScalar(.025)) && step(w,2));
		CHECK(!state.m_sleeping && near(state.m_wakeCounter,btScalar(.005)));
		CHECK(step(w) && state.m_readyForSleep && !state.m_sleeping && !state.m_wakeCounter);
		CHECK(step(w) && state.m_sleeping && !a.isActive());
		CHECK(a.setPhysXVelocities(kZero,kZero,false) && state.m_sleeping);
		CHECK(a.setPhysXVelocities(kZero,kZero) && !state.m_sleeping && near(state.m_wakeCounter,btScalar(.4)));
		CHECK(a.putToSleepPhysX() && a.setPhysXVelocities(X,kZero,false));
		CHECK(!state.m_sleeping && !state.m_wakeCounter && step(w) && state.m_wakeCounter>0);
	}
	else if (mode=="motion")
	{
		w.setGravity(X*10);
		btPhysXMotionSettings p;
		p.m_linearDamping = 3;
		p.m_angularDamping = 2;
		CHECK(a.setPhysXMotionSettings(p));
		p.m_disableGravity = true;
		CHECK(b.setPhysXMotionSettings(p));
		CHECK(a.addPhysXForce(X*20,X*10) && w.stepSimulation(dt*2,2,dt)==2);
		CHECK(near(a.getLinearVelocity().x(),btScalar(.38218)) && near(a.getAngularVelocity().x(),btScalar(.19404)));
		CHECK(a.getTotalForce().isZero() && b.getLinearVelocity().isZero());
		p.m_maxLinearVelocity = 1;
		p.m_maxAngularVelocity = 2;
		CHECK(a.setPhysXMotionSettings(p) && a.setPhysXVelocities(X*6,X*7) && step(w));
		CHECK(near(a.getLinearVelocity().x(),1) && near(a.getAngularVelocity().x(),2));
	}
	else if (mode=="invalid")
	{
		const btScalar nan = std::numeric_limits<btScalar>::quiet_NaN();
		btPhysXMotionSettings bad;
		bad.m_maxAngularVelocity = nan;
		settings.m_wakeCounterReset = 0;
		CHECK(!a.setPhysXMotionSettings(bad) && !a.setPhysXRuntimeSettings(settings));
		CHECK(!a.setPhysXWakeCounter(-1) && !a.setPhysXVelocities(X*nan,kZero));
		CHECK(!a.addPhysXForce(kZero,X*nan) && state.valid(1));
	}
	else if (mode=="snapshot")
	{
		CHECK(a.setPhysXWakeCounter(btScalar(.09)) && a.setPhysXVelocities(X*btScalar(.02),kZero,false));
		CHECK(step(w,2) && a.addPhysXForce(X,kZero,false));
		btPhysXRigidRuntimeSnapshot snapshot;
		CHECK(a.capturePhysXRuntime(snapshot) && step(w,3));
		const btScalar position = a.getCenterOfMassPosition().x(), remaining = state.m_wakeCounter;
		a.setLinearFactor(kZero);
		CHECK(a.putToSleepPhysX() && a.restorePhysXRuntime(snapshot) && step(w,3));
		CHECK(a.getLinearFactor()==one);
		CHECK(near(position,a.getCenterOfMassPosition().x()) && near(remaining,state.m_wakeCounter));
		snapshot.m_pose.getBasis()[0][0] = -1;
		CHECK(!a.restorePhysXRuntime(snapshot) && near(position,a.getCenterOfMassPosition().x()));
	}
	else if (mode=="stable")
	{
		settings.m_sleepThreshold = 0;
		CHECK(a.setPhysXRuntimeSettings(settings));
		btPhysXFixedConstraint fixed(a,I,I);
		w.addConstraint(&fixed);
		CHECK(w.setConstraintBackend(&fixed,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
		CHECK(step(w,160) && state.m_frozen && !state.m_sleeping);
		w.removeConstraint(&fixed);
		CHECK(step(w) && !state.m_frozen && state.m_accelerationScale == 1);
	}
	else if (contact)
	{
		if (mode=="contact_tgs") CHECK(w.getContactRouting().setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk());
		setRigidPose(a,-X*btScalar(.49));
		CHECK(b.putToSleepPhysX() && a.setPhysXVelocities(X,kZero) && step(w));
		if (mode=="contact_tgs") CHECK(w.getContactRouting().getPreparedNormalRowCount()>0);
		CHECK(step(w));
		CHECK(!b.getPhysXRuntime().m_sleeping && b.getLinearVelocity().x()>0);
	}
	else
	{
		btPhysXFixedConstraint fixed(a,b,I,I);
		btPoint2PointConstraint bullet(a,b,kZero,kZero);
		const bool mixed = mode=="mixed";
		w.addConstraint(&fixed);
		CHECK(w.setConstraintBackend(&fixed,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
		if (mixed)
		{
			w.addConstraint(&bullet);
			CHECK(w.setConstraintBackend(&bullet,BT_CONSTRAINT_BACKEND_BULLET).isOk());
		}
		CHECK(a.setPhysXWakeCounter(dt) && b.setPhysXWakeCounter(3*dt) && step(w,2));
		CHECK(!state.m_sleeping && step(w,2) && state.m_sleeping && b.getPhysXRuntime().m_sleeping);
		CHECK(a.addPhysXForce(100*X,kZero) && step(w));
		CHECK(!b.getPhysXRuntime().m_sleeping && near(b.getLinearVelocity().x(),btScalar(.25)));
		CHECK(near(a.getLinearVelocity().x()+b.getLinearVelocity().x(),btScalar(.5)));
		if (mixed) w.removeConstraint(&bullet);
		w.removeConstraint(&fixed);
	}
	w.removeRigidBody(&a);
	w.removeRigidBody(&b);
	return true;
}

// Both integration worlds use the same submitted loads, including
// the legacy Bullet-only sweep and the CPU per-iteration policy.
int bulletRows(btPhysXTgsDynamicsWorld& w) { return w.getBulletPreparedJointRowCount(); }
int bulletRows(btPhysXArticulationDynamicsWorld& w) { return w.getBulletJointRowCount(); }
template<class Fixture>
bool forceModes(const std::string& mode)
{
	using M=btPhysXForceMode;
	btSphereShape shape(btScalar(.2));
	btRigidBody b(2,0,&shape,btVector3(2,3,4)), other(2,0,&shape,one), fixed(0,0,&shape,kZero);
	Fixture scene;
	auto& w=scene.m_world;
	auto& api=w.getConstraintLifecycle();
	CHECK(!api.addForce(b,X).isOk());
	w.addRigidBody(&b,1,0);
	if (mode=="invalid")
	{
		w.addRigidBody(&fixed,1,0);
		CHECK(!api.addForce(fixed,X).isOk());
		fixed.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
		CHECK(!api.addTorque(fixed,X).isOk() && !api.clearForce(fixed).isOk());
		const btVector3 bad(std::numeric_limits<btScalar>::quiet_NaN(),0,0);
		CHECK(api.addForce(b,2*X).isOk() && !api.setForceAndTorque(b,X,bad).isOk());
		CHECK(!api.addTorque(b,bad,M::eIMPULSE).isOk());
		CHECK(api.getForceState(b)->m_linear==X);
		w.removeRigidBody(&fixed);
	}
	else if (mode=="snapshot")
	{
		CHECK(b.setPhysXRuntimeSettings(btPhysXRuntimeSettings()));
		CHECK(b.putToSleepPhysX() && api.addForce(b,kZero,M::eFORCE,false).isOk());
		CHECK(b.getPhysXRuntime().m_sleeping);
		CHECK(api.addForce(b,2*X,M::eFORCE,false).isOk() && !b.getPhysXRuntime().m_sleeping);
		CHECK(!b.getPhysXRuntime().m_wakeCounter);
		CHECK(api.addTorque(b,2*X,M::eIMPULSE).isOk() && api.setRetainAccelerations(b,true).isOk());
		btPhysXRigidRuntimeSnapshot snapshot;
		CHECK(b.capturePhysXRuntime(snapshot) && b.putToSleepPhysX() && !api.getForceState(b)->loaded());
		CHECK(b.restorePhysXRuntime(snapshot) && step(w,2));
		CHECK(near(b.getLinearVelocity().x(),2*dt) && near(b.getAngularVelocity().x(),btScalar(.9995*.9995)));
		snapshot.m_forces.m_angularStep.setX(std::numeric_limits<btScalar>::infinity());
		CHECK(!b.restorePhysXRuntime(snapshot));
	}
	else if (mode=="shared" || mode=="tgs")
	{
		w.addRigidBody(&other,1,0);
		btPhysXFixedConstraint joint(b,other,I,I);
		btPoint2PointConstraint point(b,other,kZero,kZero);
		btPhysXCpuSceneSettings policy;
		policy.m_enabled=true;
		CHECK(w.getContactRouting().setCpuSceneSettings(policy).isOk());
		const bool mixed=mode=="shared";
		btTypedConstraint* row=mixed ? static_cast<btTypedConstraint*>(&point) : &joint;
		w.addConstraint(row);
		CHECK(w.setConstraintBackend(row,mixed ? BT_CONSTRAINT_BACKEND_BULLET : BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
		CHECK(api.setRetainAccelerations(b,true).isOk() && api.addForce(b,4*X).isOk());
		CHECK(api.addForce(b,2*X,M::eIMPULSE).isOk());
		CHECK(step(w,3) && (bulletRows(w)>0)==mixed);
		CHECK(near(b.getLinearVelocity().x(),btScalar(.53)) && near(other.getLinearVelocity().x(),btScalar(.53)));
		w.removeConstraint(row);
		w.removeRigidBody(&other);
	}
	else
	{
		if (mode=="managed" || mode=="distributed")
		{
			btPhysXMotionSettings p;
			p.m_angularDamping=0;
			CHECK(b.setPhysXRuntimeSettings(btPhysXRuntimeSettings()) && b.setPhysXMotionSettings(p));
		}
		if (mode=="cpu" || mode=="distributed" || mode=="per_iteration")
		{
			btPhysXCpuSceneSettings cpu;
			cpu.m_enabled=true;
			cpu.m_externalForcesEveryIteration=mode!="cpu";
			CHECK(w.getContactRouting().setCpuSceneSettings(cpu).isOk());
		}
		CHECK(api.addForce(b,100*X).isOk() && api.addTorque(b,100*X).isOk());
		CHECK(api.setForceAndTorque(b,2*X,4*X).isOk());
		CHECK(api.addForce(b,X,M::eACCELERATION).isOk() && api.addTorque(b,X,M::eACCELERATION).isOk());
		CHECK(api.addForce(b,2*X,M::eIMPULSE).isOk() && api.addTorque(b,4*X,M::eIMPULSE).isOk());
		CHECK(api.setForceAndTorque(b,X,X,M::eVELOCITY_CHANGE).isOk());
		CHECK(api.setRetainAccelerations(b,true).isOk());
		CHECK(w.stepSimulation(0,1,dt)==0 && api.getForceState(b)->loaded());
		CHECK(w.stepSimulation(2*dt,2,dt)==2 && ok(w));
		CHECK(near(b.getLinearVelocity().x(),btScalar(2.04)) && near(b.getAngularVelocity().x(),btScalar(3.06)));
		CHECK(api.getForceState(b)->m_linearStep.isZero() && api.getForceState(b)->m_angularStep.isZero());
		CHECK(api.clearTorque(b,M::eFORCE).isOk() && api.setRetainAccelerations(b,false).isOk());
		CHECK(api.addForce(b,X,M::eVELOCITY_CHANGE).isOk() && api.clearForce(b,M::eIMPULSE).isOk());
		CHECK(step(w,2) && near(b.getLinearVelocity().x(),btScalar(2.06)) && near(b.getAngularVelocity().x(),btScalar(3.06)));
		CHECK(!api.getForceState(b)->loaded());
	}
	w.removeRigidBody(&b);
	CHECK(!api.getForceState(b));
	return true;
}

bool treeLoads(const std::string& mode)
{
	using M=btPhysXForceMode;
	btPhysXArticulation tree;
	tree.setUseNativeJointDefaults(false);
	CHECK(tree.initialize(70,true,slider(2)).isOk());
	if (mode=="sleep") CHECK(tree.setRuntimeSettings(btPhysXRuntimeSettings::articulation()).isOk());
	Scene scene;
	auto& w=scene.m_world;
	auto& api=w.getConstraintLifecycle();
	const btPhysXForceTarget link(tree,1);
	CHECK(!api.addForce(link,X).isOk() && w.addArticulation(tree).isOk());
	CHECK(!api.addForce({tree,2},X).isOk() && !api.addTorque(link,X,M::eIMPULSE).isOk());
	CHECK(!api.clearTorque(link,M::eVELOCITY_CHANGE).isOk());
	CHECK(!api.setForceAndTorque(link,X,X,M::eIMPULSE).isOk());
	CHECK(api.setRetainAccelerations(link,true).isOk());
	CHECK(api.addForce(link,4*X).isOk() && api.addForce(link,X,M::eACCELERATION).isOk());
	CHECK(api.addTorque(link,X).isOk());
	if (mode=="sleep")
	{
		CHECK(w.putArticulationToSleep(tree).isOk() && !api.getForceState(link)->loaded());
		CHECK(api.getForceState(link)->m_retain && api.addTorque(link,kZero,M::eFORCE,false).isOk());
		CHECK(step(w) && tree.isSleeping());
		CHECK(api.addForce(link,4*X,M::eFORCE,false).isOk());
		CHECK(!tree.isSleeping() && tree.getRuntime().m_wakeCounter==0);
		CHECK(step(w,2) && near(tree.getState().m_jointVelocity[0],4*dt));
		CHECK(w.putArticulationToSleep(tree).isOk() && step(w) && tree.isSleeping());
		CHECK(api.addTorque(link,kZero).isOk() && !tree.isSleeping() && tree.getRuntime().m_wakeCounter>0);
	}
	else if (mode=="archive")
	{
		btAlignedObjectArray<unsigned char> bytes;
		btPhysXArticulation copy;
		CHECK(tree.writeBinary(bytes).isOk() && bytes[7]=='8');
		for (int i=0;i<bytes.size();++i) CHECK(!copy.readBinary(&bytes[0],i).isOk());
		CHECK(copy.readBinary(&bytes[0],bytes.size()).isOk());
		btPhysXArticulationTgs solver;
		btPhysXArticulationTgsInput input;
		CHECK(solver.begin(copy,dt,input).isOk());
		solver.cancel();
		for (int i=0;i<2;++i) CHECK(solver.step(copy,dt,input).isOk());
		CHECK(near(copy.getState().m_jointVelocity[0],6*dt));
	}
	else if (mode=="mixed" || mode=="full")
	{
		btSphereShape shape(btScalar(.1));
		btRigidBody b(2,0,&shape,one);
		auto* endpoint=w.getArticulationJointEndpoint(tree,1);
		CHECK(endpoint);
		w.addRigidBody(&b,1,0);
		btMultiBodyPoint2Point point(w.getArticulationView(tree),0,&b,kZero,kZero);
		btPhysXFixedConstraint joint(*endpoint,b,I,I);
		const bool mixed=mode=="mixed";
		if (mixed) w.addMultiBodyConstraint(&point);
		else CHECK(w.addTgsConstraint(joint).isOk());
		CHECK(step(w,2) && (w.getBulletJointRowCount()>0)==mixed);
		CHECK(near(tree.getState().m_jointVelocity[0],3*dt) && near(b.getLinearVelocity().x(),3*dt));
		if (mixed) w.removeMultiBodyConstraint(&point);
		else w.removeConstraint(&joint);
		w.removeRigidBody(&b);
	}
	else
	{
		CHECK(w.setArticulationLinkMassProperties(tree,1,4,one,I).isOk());
		CHECK(step(w,2) && near(tree.getState().m_jointVelocity[0],6*dt));
		CHECK(api.setRetainAccelerations(link,false).isOk() && step(w,2));
		CHECK(near(tree.getState().m_jointVelocity[0],9*dt));
		CHECK(api.setForceAndTorque(link,X,X).isOk() && api.clearForce(link,M::eACCELERATION).isOk());
		CHECK(step(w) && near(tree.getState().m_jointVelocity[0],9*dt));
	}
	CHECK(w.removeArticulation(tree).isOk());
	return true;
}

struct DisabledCallback
{
	btRigidBody* body;
	bool rejected;
	static void check(btDynamicsWorld* world, btScalar)
	{
		auto& d=*static_cast<DisabledCallback*>(world->getWorldUserInfo());
		auto& w=*static_cast<btPhysXArticulationDynamicsWorld*>(world);
		auto& api=w.getConstraintLifecycle();
		d.rejected=!api.setSimulationDisabled(*d.body,true).isOk() && !api.addForce(*d.body,X).isOk();
	}
};

template<class Fixture>
bool disableActor(const std::string& mode)
{
	btSphereShape shape(btScalar(.25));
	btRigidBody a(2,0,&shape,one), b(2,0,&shape,one);
	Fixture scene;
	auto& w=scene.m_world;
	auto& api=w.getConstraintLifecycle();
	const bool kin=mode=="kinematic";
	if (kin) a.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
	CHECK(!api.setSimulationDisabled(a,true).isOk());
	w.addRigidBody(&a);
	auto* proxy=a.getBroadphaseHandle();
	if (kin)
	{
		const btTransform goal(btQuaternion::getIdentity(),X);
		btTransform result;
		CHECK(a.setPhysXKinematicTarget(goal) && api.setSimulationDisabled(a,true).isOk());
		CHECK(!a.getPhysXKinematicTarget(result) && !a.setPhysXKinematicTarget(goal) && step(w,2));
		CHECK(a.getCenterOfMassPosition().isZero() && a.getLinearVelocity().isZero());
		CHECK(api.setSimulationDisabled(a,false).isOk() && step(w));
		CHECK(a.getCenterOfMassPosition().isZero() && a.setPhysXKinematicTarget(goal) && step(w));
		CHECK(a.getCenterOfMassPosition()==X);
	}
	else if (mode=="body")
	{
		CHECK(a.setPhysXRuntimeSettings(btPhysXRuntimeSettings()));
		CHECK(a.setPhysXVelocities(X,2*X) && a.addPhysXForce(X,X));
		CHECK(api.setRetainAccelerations(a,true).isOk());
		CHECK(api.addForce(a,100*X).isOk() && api.addTorque(a,X,btPhysXForceMode::eIMPULSE).isOk());
		CHECK(api.setSimulationDisabled(a,true).isOk() && api.setSimulationDisabled(a,true).isOk());
		CHECK(a.isPhysXSimulationDisabled() && a.getActivationState()==DISABLE_SIMULATION);
		CHECK(a.getPhysXRuntime().m_sleeping && !a.getPhysXRuntime().m_wakeCounter);
		CHECK(a.getLinearVelocity().isZero() && a.getAngularVelocity().isZero());
		CHECK(a.getTotalForce().isZero() && a.getTotalTorque().isZero());
		CHECK(!a.setPhysXVelocities(X,X) && !a.putToSleepPhysX() && !a.wakeUpPhysX());
		CHECK(!a.setPhysXWakeCounter(1) && !a.addPhysXForce(X,X));
		CHECK(!api.addForce(a,X).isOk() && !api.addTorque(a,X).isOk());
		CHECK(!api.clearForce(a).isOk() && !api.clearTorque(a).isOk() && !api.setForceAndTorque(a,X,X).isOk());
		a.setLinearVelocity(X);
		a.setAngularVelocity(X);
		a.applyCentralForce(X);
		a.applyTorqueImpulse(X);
		w.setGravity(10*X);
		CHECK(step(w,3) && a.getLinearVelocity().isZero() && a.getAngularVelocity().isZero());
		CHECK(a.getCenterOfMassPosition().isZero() && a.getBroadphaseHandle()==proxy);
		btCollisionWorld::ClosestRayResultCallback query(-X,X);
		w.rayTest(-X,X,query);
		CHECK(query.hasHit() && query.m_collisionObject==&a);
		w.setGravity(kZero);
		CHECK(api.setSimulationDisabled(a,false).isOk() && api.setSimulationDisabled(a,false).isOk());
		CHECK(!a.isPhysXSimulationDisabled() && a.getPhysXRuntime().m_sleeping);
		CHECK(api.getForceState(a)->m_retain && !api.getForceState(a)->loaded());
		CHECK(a.wakeUpPhysX() && step(w) && a.getLinearVelocity().isZero() && a.getAngularVelocity().isZero());
	}
	else
	{
		const bool mixed=mode=="bullet" || mode=="both";
		w.addRigidBody(&b,1,0);
		btPhysXCpuSceneSettings cpu;
		cpu.m_enabled=true;
		CHECK(w.getContactRouting().setCpuSceneSettings(cpu).isOk());
		btPhysXFixedConstraint fixed(a,b,I,I);
		btPoint2PointConstraint point(a,b,kZero,kZero);
		btTypedConstraint* joint=mixed ? static_cast<btTypedConstraint*>(&point) : &fixed;
		w.addConstraint(joint,true);
		CHECK(w.setConstraintBackend(joint,mixed ? BT_CONSTRAINT_BACKEND_BULLET : BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
		CHECK(api.isConstraintInSimulation(*joint) && api.setSimulationDisabled(a,true).isOk());
		CHECK(!api.isConstraintInSimulation(*joint) && joint->isEnabled());
		if (mode=="both")
		{
			CHECK(api.setSimulationDisabled(b,true).isOk() && api.setSimulationDisabled(a,false).isOk());
			CHECK(!api.isConstraintInSimulation(*joint) && step(w));
			CHECK(api.setSimulationDisabled(a,true).isOk() && api.setSimulationDisabled(b,false).isOk());
		}
		CHECK(api.addForce(b,X,btPhysXForceMode::eVELOCITY_CHANGE).isOk() && step(w));
		CHECK(near(b.getLinearVelocity().x(),1) && a.getLinearVelocity().isZero() && !bulletRows(w));
		setRigidPose(b,kZero);
		CHECK(api.setSimulationDisabled(a,false).isOk() && api.isConstraintInSimulation(*joint));
		a.activate(true);
		CHECK(step(w) && (bulletRows(w)>0)==mixed);
		CHECK(near(a.getLinearVelocity().x(),btScalar(.5)) && near(b.getLinearVelocity().x(),btScalar(.5)));
		CHECK(api.setSimulationDisabled(a,true).isOk());
		w.removeConstraint(joint);
		CHECK(!a.checkCollideWith(&b));
		CHECK(api.setSimulationDisabled(a,false).isOk() && !api.isConstraintInSimulation(*joint));
		CHECK(w.getNumConstraints()==0 && a.checkCollideWith(&b));
		w.removeRigidBody(&b);
	}
	w.removeRigidBody(&a);
	CHECK(!api.setSimulationDisabled(a,true).isOk());
	return true;
}

bool disableTreeBridge(const std::string& mode)
{
	btSphereShape shape(btScalar(.25));
	btRigidBody b(2,0,&shape,one);
	btPhysXArticulation tree;
	tree.setUseNativeJointDefaults(false);
	CHECK(tree.initialize(901,true,slider(2)).isOk());
	Scene scene;
	auto& w=scene.m_world;
	auto& api=w.getConstraintLifecycle();
	w.addRigidBody(&b,1,0);
	CHECK(w.addArticulation(tree).isOk());
	auto* view=w.getArticulationView(tree);
	auto* endpoint=w.getArticulationJointEndpoint(tree,1);
	CHECK(view && endpoint && !api.setSimulationDisabled(*endpoint,true).isOk());
	if (mode=="callback")
	{
		DisabledCallback data={&b,false};
		w.setInternalTickCallback(&DisabledCallback::check,&data,true);
		CHECK(step(w) && data.rejected && !b.isPhysXSimulationDisabled());
		w.setInternalTickCallback(0,0,true);
	}
	else
	{
		const bool mixed=mode!="tgs";
		btMultiBodyPoint2Point point(view,0,&b,kZero,kZero);
		btMultiBodySliderConstraint slider(view,0,&b,kZero,kZero,I.getBasis(),I.getBasis(),btVector3(0,1,0));
		btMultiBodyConstraint* row=mode=="slider" ? static_cast<btMultiBodyConstraint*>(&slider) : &point;
		btPhysXFixedConstraint joint(*endpoint,b,I,I);
		if (mixed) w.addMultiBodyConstraint(row);
		else CHECK(w.addTgsConstraint(joint).isOk());
		CHECK(api.setSimulationDisabled(b,true).isOk());
		CHECK(api.addForce({tree,1},200*X).isOk() && step(w));
		CHECK(!w.getBulletJointRowCount() && !w.getPreparedExtendedJointRowCount());
		CHECK(near(tree.getState().m_jointVelocity[0],1) && b.getLinearVelocity().isZero());
		setRigidPose(b,tree.getLinkState(1)->m_actorWorld.getOrigin());
		CHECK(api.setSimulationDisabled(b,false).isOk());
		b.activate(true);
		CHECK(step(w) && (w.getBulletJointRowCount()>0)==mixed);
		CHECK(near(tree.getState().m_jointVelocity[0],btScalar(.5)) && near(b.getLinearVelocity().x(),btScalar(.5)));
		if (mixed) w.removeMultiBodyConstraint(row);
		else w.removeConstraint(&joint);
	}
	w.removeRigidBody(&b);
	CHECK(w.removeArticulation(tree).isOk());
	return true;
}

struct DisableFilter : btPhysXContactSceneFilter
{
	unsigned int filterShader(const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,unsigned int& flags) override
	{
		flags |= BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_LOST;
		return BT_PHYSX_FILTER_DEFAULT;
	}
};

template<class Fixture>
bool disablePair(const std::string& mode)
{
	btSphereShape shape(btScalar(.25));
	btRigidBody wall(0,0,&shape,kZero), b(2,0,&shape,one);
	DisableFilter filter;
	Fixture scene;
	auto& w=scene.m_world;
	auto& api=w.getConstraintLifecycle();
	auto& r=w.getContactRouting();
	const bool trigger=mode=="trigger", ccd=mode=="ccd", native=mode!="manifold";
	setRigidPose(b,(ccd ? btScalar(-2) : btScalar(-.499))*X);
	w.addRigidBody(&wall);
	w.addRigidBody(&b);
	CHECK(b.setPhysXRuntimeSettings(btPhysXRuntimeSettings()));
	if (native)
	{
		btPhysXContactSceneParameters params;
		params.m_enableCcd=ccd;
		if (ccd) params.m_ccdPairFlags=BT_PHYSX_SCENE_DETECT_CCD | BT_PHYSX_SCENE_NOTIFY_CCD;
		CHECK(r.setSceneContactGeneration(true,params).isOk() && (ccd || r.setSceneFilter(&filter).isOk()));
		CHECK(r.setPairBackend(wall,b,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
		btPhysXContactSceneShapeSettings settings;
		settings.m_trigger=trigger;
		settings.m_filterData.word2=137;
		CHECK(r.setSceneShapeSettings(wall,0,settings).isOk());
	}
	if (ccd)
	{
		btPhysXCcdBodySettings flags;
		flags.m_enableCcd=true;
		CHECK(r.setSceneCcdBodySettings(b,flags).isOk());
		CHECK(api.setSimulationDisabled(wall,true).isOk() && b.setPhysXVelocities(400*X,kZero));
		CHECK(step(w) && r.getSceneCcdContacts().size()==0 && b.getCenterOfMassPosition().x()>1);
		setRigidPose(b,-2*X);
		CHECK(api.setSimulationDisabled(wall,false).isOk() && b.setPhysXVelocities(400*X,kZero));
		CHECK(step(w) && r.getSceneCcdContacts().size()>0 && b.getCenterOfMassPosition().x()<0);
	}
	else
	{
		CHECK(step(w));
		uint64_t id=0;
		if (native)
		{
			CHECK(r.getSceneEvents().size()==1);
			const auto& e=r.getSceneEvents()[0];
			CHECK(e.m_type==BT_PHYSX_SCENE_TOUCH_FOUND && e.m_trigger==trigger);
			id=e.m_pairId;
		}
		else CHECK(w.getDispatcher()->getNumManifolds()>0);
		CHECK(b.putToSleepPhysX() && api.setSimulationDisabled(wall,true).isOk());
		CHECK(b.getPhysXRuntime().m_sleeping==trigger);
		CHECK(b.setPhysXVelocities(X,kZero) && step(w));
		CHECK(near(b.getLinearVelocity().x(),1) && !r.getPreparedNormalRowCount());
		if (native)
		{
			CHECK(r.getSceneEvents().size()==1);
			const auto& e=r.getSceneEvents()[0];
			CHECK(e.m_type==BT_PHYSX_SCENE_TOUCH_LOST && e.m_pairId==id && e.m_trigger==trigger);
			CHECK(!e.m_removedActorMask && !e.m_removedShapeMask);
		}
		CHECK(step(w) && !r.getSceneEvents().size());
		setRigidPose(b,-X*btScalar(.499));
		CHECK(api.setSimulationDisabled(wall,false).isOk() && b.setPhysXVelocities(X,kZero) && step(w));
		CHECK(trigger ? near(b.getLinearVelocity().x(),1) : b.getLinearVelocity().x()<btScalar(.1));
		if (native)
		{
			CHECK(r.getSceneEvents().size()==1);
			const auto& e=r.getSceneEvents()[0];
			CHECK(e.m_type==BT_PHYSX_SCENE_TOUCH_FOUND && e.m_pairId!=id && e.m_trigger==trigger);
			CHECK(r.getPairBackend(wall,b)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
			btPhysXContactSceneShapeSettings settings;
			CHECK(r.getSceneShapeSettings(wall,0,settings).isOk() && settings.m_filterData.word2==137);
		}
	}
	w.removeRigidBody(&b);
	w.removeRigidBody(&wall);
	return true;
}

bool limits()
{
	btSphereShape shape(btScalar(.25));
	btRigidBody a(2,0,&shape,one), b(2,0,&shape,one);
	Rigid scene;
	auto& w=scene.m_world;
	CHECK(w.setTgsVelocityLimits(btScalar(.25),btScalar(.25)).isOk());
	w.addRigidBody(&a,1,0);
	w.addRigidBody(&b,1,0);
	btPhysXFixedConstraint fixed(a,b,I,I);
	w.addConstraint(&fixed);
	CHECK(w.setConstraintBackend(&fixed,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	btPhysXMotionSettings p;
	p.m_maxLinearVelocity=1;
	for (btRigidBody* body : {&a,&b})
	{
		CHECK(body->setPhysXRuntimeSettings(btPhysXRuntimeSettings()) && body->setPhysXMotionSettings(p));
		CHECK(body->setPhysXVelocities(X*2,kZero));
	}
	CHECK(step(w) && near(a.getLinearVelocity().x(),1) && near(b.getLinearVelocity().x(),1));
	btPhysXTgsRigidBodySettings overrides;
	overrides.m_maxLinearVelocity=btScalar(.5);
	for (btRigidBody* body : {&a,&b})
	{
		body->setPhysXTgsRigidBodySettings(overrides);
		CHECK(body->setPhysXVelocities(X*2,kZero));
	}
	CHECK(step(w) && near(a.getLinearVelocity().x(),btScalar(.5)) && near(b.getLinearVelocity().x(),btScalar(.5)));
	w.removeConstraint(&fixed);
	w.removeRigidBody(&a);
	w.removeRigidBody(&b);
	return true;
}

bool treeCase(const std::string& mode)
{
	btPhysXArticulation tree;
	auto links = slider(2);
	CHECK(tree.initialize(21,true,links).isOk());
	auto settings = btPhysXRuntimeSettings::articulation();
	CHECK(tree.setRuntimeSettings(settings).isOk());
	const btPhysXRuntimeState& rt = tree.getRuntime();
	btPhysXArticulationTgs solver;
	btPhysXArticulationTgsInput input;
	btPhysXMotionSettings motion = btPhysXMotionSettings::link();
	if (mode == "archive")
	{
		CHECK(tree.setWakeCounter(btScalar(.09)).isOk());
		auto state = tree.getState();
		state.m_jointVelocity[0]=btScalar(.02);
		CHECK(tree.setState(state,false).isOk() && solver.step(tree,dt,input).isOk());
		btAlignedObjectArray<unsigned char> bytes;
		CHECK(tree.writeBinary(bytes).isOk() && bytes[7]=='6');
		btPhysXArticulation copy;
		CHECK(copy.readBinary(&bytes[0],bytes.size()).isOk() && copy.getRuntime().valid(2));
		CHECK(copy.getRuntime().m_filters[1].m_linear==rt.m_filters[1].m_linear);
		CHECK(!copy.readBinary(&bytes[0],bytes.size()-1).isOk() && copy.getId()==tree.getId());
		for (int i=0;i<25;++i)
		{
			CHECK(solver.step(copy,dt,input).isOk() && solver.step(tree,dt,input).isOk());
			CHECK(copy.isSleeping()==tree.isSleeping() && near(copy.getRuntime().m_wakeCounter,rt.m_wakeCounter));
			CHECK(near(copy.getState().m_jointPosition[0],tree.getState().m_jointPosition[0]));
		}
		CHECK(tree.setState(btPhysXArticulationState(),false).m_code != BT_CONSTRAINT_OK);
		CHECK(tree.putToSleep().isOk() && tree.writeBinary(bytes).isOk());
		CHECK(copy.readBinary(&bytes[0],bytes.size()).isOk() && copy.isSleeping());
	}
	else if (mode == "autowake")
	{
		CHECK(tree.putToSleep().isOk());
		btPhysXArticulationJointParameters p;
		CHECK(tree.setJointParameters(1,p,false).isOk() && tree.isSleeping());
		CHECK(tree.setJointParameters(1,p).isOk() && !tree.isSleeping());
		CHECK(tree.putToSleep().isOk() && tree.setState(tree.getState(),false).isOk() && tree.isSleeping());
		auto state = tree.getState();
		state.m_jointVelocity[0]=1;
		CHECK(tree.setState(state,false).isOk() && !tree.isSleeping() && !rt.m_wakeCounter);
		CHECK(solver.step(tree,dt,input).isOk() && rt.m_wakeCounter>0);
		CHECK(tree.putToSleep().isOk() && solver.step(tree,dt,input).isOk() && tree.isSleeping());
		input.m_jointForces.push_back(200);
		CHECK(solver.step(tree,dt,input).isOk() && !tree.isSleeping() && tree.getState().m_jointVelocity[0]>0);
	}
	else if (mode=="invalid")
	{
		CHECK(!tree.setWakeCounter(-1).isOk() && !tree.setLinkMotionSettings(2,motion).isOk());
		motion.m_linearDamping=-1;
		CHECK(!tree.setLinkMotionSettings(1,motion).isOk() && rt.valid(2));
		CHECK(solver.begin(tree,dt,input).isOk());
		CHECK(tree.setWakeCounter(dt).isOk() && !solver.startIteration().isOk());
	}
	else if (mode=="pending")
	{
		CHECK(tree.setWakeCounter(dt).isOk() && solver.step(tree,dt,input).isOk());
		CHECK(rt.m_readyForSleep && !tree.isSleeping());
		btAlignedObjectArray<unsigned char> bytes;
		btPhysXArticulation copy;
		CHECK(tree.writeBinary(bytes).isOk() && copy.readBinary(&bytes[0],bytes.size()).isOk());
		CHECK(copy.getRuntime().m_readyForSleep && !copy.isSleeping());
		CHECK(solver.step(copy,dt,input).isOk() && copy.isSleeping());
	}
	else if (mode=="endpoint")
	{
		Scene scene;
		auto& w=scene.m_world;
		CHECK(w.addArticulation(tree,input).isOk() && w.putArticulationToSleep(tree).isOk());
		auto* endpoint=w.getArticulationJointEndpoint(tree,1);
		CHECK(endpoint && !endpoint->isActive() && step(w) && tree.isSleeping());
		btPhysXFixedConstraint anchor(*endpoint,I,I);
		CHECK(w.addTgsConstraint(anchor).isOk() && w.putArticulationToSleep(tree).isOk());
		auto params=anchor.getCommonParameters();
		params.m_autoWake=false;
		CHECK(anchor.setCommonParameters(params).isOk() && step(w) && tree.isSleeping());
		params.m_autoWake=true;
		CHECK(anchor.setCommonParameters(params).isOk() && step(w) && !tree.isSleeping());
		CHECK(w.getPreparedExtendedJointRowCount()>0 && rt.m_wakeCounter>0);
		w.removeConstraint(&anchor);
		CHECK(w.removeArticulation(tree).isOk());
	}
	else if (mode=="contact_tgs" || mode=="contact")
	{
		btSphereShape shape(btScalar(.25));
		btRigidBody a(2,0,&shape,one);
		Scene scene;
		auto& w=scene.m_world;
		if (mode=="contact_tgs") CHECK(w.getContactRouting().setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk());
		CHECK(w.addArticulation(tree,input).isOk() && w.setLinkCollisionShape(tree,1,&shape).isOk());
		setRigidPose(a,-X*btScalar(.49));
		w.addRigidBody(&a);
		CHECK(a.setPhysXRuntimeSettings(btPhysXRuntimeSettings()) && a.setPhysXVelocities(X,kZero));
		CHECK(w.putArticulationToSleep(tree).isOk() && step(w));
		CHECK(!tree.isSleeping() && tree.getState().m_jointVelocity[0]>0);
		if (mode=="contact_tgs") CHECK(w.getContactRouting().getPreparedNormalRowCount()>0);
		CHECK(w.removeArticulation(tree).isOk());
		w.removeRigidBody(&a);
	}
	else if (mode=="base")
	{
		Scene scene;
		auto& w=scene.m_world;
		CHECK(w.addArticulation(tree,input).isOk());
		auto* view=w.getArticulationView(tree);
		auto* root=w.getArticulationJointEndpoint(tree,0);
		auto* collider=w.getLinkCollider(tree,0);
		CHECK(view && root && collider->isStaticObject());
		const uint64_t version=tree.getDefinitionVersion();
		CHECK(w.setArticulationFixedBase(tree,false).isOk());
		CHECK(!view->hasFixedBase() && !collider->isStaticObject() && tree.getDefinitionVersion()==version);
		auto state=tree.getState();
		state.m_rootLinearVelocity=btVector3(0,2,0);
		CHECK(tree.setState(state).isOk() && step(w) && tree.getState().m_rootPose.getOrigin().y()>0);
		CHECK(w.setArticulationFixedBase(tree,true).isOk() && view->hasFixedBase());
		const auto position=tree.getState().m_rootPose.getOrigin();
		CHECK(tree.getState().m_rootLinearVelocity.isZero() && step(w));
		CHECK(position==tree.getState().m_rootPose.getOrigin() && root==w.getArticulationJointEndpoint(tree,0));
		CHECK(collider==w.getLinkCollider(tree,0) && collider->isStaticObject());
	}
	else
	{
		input.m_gravity=10*X;
		input.m_externalForcesEveryPositionIteration=mode=="substep";
		motion.m_linearDamping=2;
		motion.m_maxLinearVelocity=1;
		motion.m_disableGravity=mode=="mask";
		CHECK(tree.setLinkMotionSettings(1,motion).isOk());
		auto state=tree.getState();
		state.m_jointVelocity[0]=2;
		CHECK(tree.setState(state).isOk() && solver.step(tree,dt,input).isOk());
		const btScalar expected=btScalar(.96)+(mode=="mask"?0:btScalar(.098));
		CHECK(near(tree.getState().m_jointVelocity[0],expected));
	}
	return true;
}

bool coupled(const std::string& mode)
{
	btPhysXArticulation tree;
	CHECK(tree.initialize(28,true,slider(2)).isOk() && tree.setRuntimeSettings(btPhysXRuntimeSettings::articulation()).isOk());
	btSphereShape shape(btScalar(.25));
	btRigidBody a(2,0,&shape,one);
	Scene scene;
	auto& w=scene.m_world;
	w.getSolverInfo().m_numIterations=5;
	w.addRigidBody(&a,1,0);
	CHECK(a.setPhysXRuntimeSettings(btPhysXRuntimeSettings()));
	btPhysXArticulationTgsInput input;
	input.m_linkCfmScales.resize(2,0);
	CHECK(w.addArticulation(tree,input).isOk());
	auto* view=w.getArticulationView(tree);
	auto* endpoint=w.getArticulationJointEndpoint(tree,1);
	btPhysXFixedConstraint fixed(a,*endpoint,I,I);
	btMultiBodyPoint2Point native(view,0,&a,kZero,kZero);
	const bool mixed=mode=="mixed", nativeOnly=mode=="bullet";
	if (!nativeOnly) CHECK(w.addTgsConstraint(fixed).isOk());
	if (mixed || nativeOnly) w.addMultiBodyConstraint(&native);
	CHECK(w.putArticulationToSleep(tree).isOk() && a.putToSleepPhysX() && step(w,2));
	CHECK(tree.isSleeping() && !view->isAwake() && !w.getLinkCollider(tree,1)->isActive());
	CHECK(a.setPhysXVelocities(2*X,kZero) && step(w));
	CHECK(!tree.isSleeping() && view->isAwake() && tree.getState().m_jointVelocity[0]>0);
	CHECK(near(a.getLinearVelocity().x()+tree.getState().m_jointVelocity[0],2));
	if (!nativeOnly) CHECK(w.getPreparedExtendedJointRowCount()>0);
	if (mixed || nativeOnly) CHECK(w.getBulletJointRowCount()>0);
	CHECK(w.putArticulationToSleep(tree).isOk() && a.putToSleepPhysX());
	view->addLinkForce(0,X*200);
	CHECK(step(w) && !tree.isSleeping() && !a.getPhysXRuntime().m_sleeping);
	if (mixed || nativeOnly) w.removeMultiBodyConstraint(&native);
	if (!nativeOnly) w.removeConstraint(&fixed);
	CHECK(w.removeArticulation(tree).isOk());
	w.removeRigidBody(&a);
	return true;
}
#include "actor_events.inl"
}

int main(int argc,char** argv)
{
	if (argc!=3) return 2;
	const std::string kind=argv[1], mode=argv[2];
	if (kind=="rigid" && mode=="limits") return limits()?0:1;
	if (kind=="events_rigid") return actorEvents<Rigid>(mode)?0:1;
	if (kind=="events_world") return actorEvents<Scene>(mode)?0:1;
	if (kind=="forces_rigid") return forceModes<Rigid>(mode)?0:1;
	if (kind=="forces_world") return forceModes<Scene>(mode)?0:1;
	if (kind=="forces_tree") return treeLoads(mode)?0:1;
	if (kind=="pairs_rigid") return disablePair<Rigid>(mode)?0:1;
	if (kind=="pairs_world") return disablePair<Scene>(mode)?0:1;
	if (kind=="disabled_rigid") return disableActor<Rigid>(mode)?0:1;
	if (kind=="disabled_world") return disableActor<Scene>(mode)?0:1;
	if (kind=="disabled_tree") return disableTreeBridge(mode)?0:1;
	if (kind=="tree") return treeCase(mode)?0:1;
	if (kind=="joint") return coupled(mode)?0:1;
	if (kind=="rigid") return bodies<Rigid>(mode)?0:1;
	return bodies<Scene>(mode)?0:1;
}
