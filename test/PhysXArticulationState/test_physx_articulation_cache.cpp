/* Articulation cache and query contracts. Bullet zlib license. */
#include "articulation_hybrid_fixture.h"
#include "articulation_state_fixture.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamics.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include "BulletCollision/CollisionShapes/btCompoundShape.h"
#include "BulletDynamics/ConstraintSolver/btPhysXSphericalConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXJointGeometry.h"
#include <limits>
#include <string>

#define CHECK(x) do { if (!(x)) { std::cerr << __LINE__ << ": " << #x << '\n'; return false; } } while (false)
namespace
{
using namespace ArticulationStateFixture;
using namespace ArticulationHybridFixture;
using Flag = btPhysXArticulationCacheFlag;
const btScalar nanValue = std::numeric_limits<btScalar>::quiet_NaN();
bool near(btScalar a, btScalar b)
{
	return btFabs(a-b)<btScalar(2.e-5)*(1+btFabs(b));
}

bool scalarPositions(bool rotation, bool worldPolicy)
{
	const btScalar dt=btScalar(1)/128, speed=btScalar(1)/32768;
	for (int native=0; native<2; ++native)
	{
		btPhysXArticulation tree;
		tree.setUseNativeJointDefaults(false);
		auto defs=slider(2);
		if (rotation)
		{
			defs[1].m_jointType=BT_CONSTRAINT_ART_REVOLUTE;
			defs[1].m_motion[BT_CONSTRAINT_X]=BT_CONSTRAINT_LOCKED;
			defs[1].m_motion[BT_CONSTRAINT_TWIST]=BT_CONSTRAINT_FREE;
		}
		CHECK(tree.initialize(40,true,defs).isOk());
		auto state=tree.getState();
		state.m_jointPosition[0]=1;
		state.m_jointVelocity[0]=speed;
		CHECK(tree.setState(state).isOk());
		btPhysXArticulationTgsInput input;
		input.m_positionIterations=8;
		input.m_velocityIterations=2;
		if (worldPolicy)
		{
			Scene scene;
			auto& w=scene.m_world;
			btPhysXCpuSceneSettings policy;
			CHECK(policy.m_nativeScalarJointPositions && !input.m_nativeScalarJointPositions);
			policy.m_enabled=true;
			policy.m_nativeScalarJointPositions=native!=0;
			input.m_nativeScalarJointPositions=!native;
			CHECK(w.getContactRouting().setCpuSceneSettings(policy).isOk());
			CHECK(w.addArticulation(tree,input).isOk());
			CHECK(w.stepSimulation(dt,0)==1 && w.getArticulationStatus().isOk());
			CHECK(w.removeArticulation(tree).isOk());
		}
		else
		{
			btPhysXArticulationTgs solver;
			input.m_nativeScalarJointPositions=native!=0;
			CHECK(solver.step(tree,dt,input).isOk());
		}
		// Each increment is 1/4 ULP in PxReal. Rounding only once would move by 2 ULP.
		const btScalar q=native || sizeof(btScalar)==sizeof(float) ? 1 : 1+dt*speed;
		CHECK(tree.getState().m_jointPosition[0]==q);
		CHECK(tree.getState().m_jointVelocity[0]==speed);
	}
	return true;
}

struct MassCallback
{
	btPhysXArticulation* tree;
	bool rejected;
	static void tryChange(btDynamicsWorld* world, btScalar)
	{
		auto& w=*static_cast<btPhysXArticulationDynamicsWorld*>(world);
		auto& data=*static_cast<MassCallback*>(w.getWorldUserInfo());
		data.rejected=!w.setArticulationLinkMassProperties(*data.tree,1,5,btVector3(3,4,5),
			btTransform::getIdentity()).isOk();
	}
};

bool massAngular()
{
	btPhysXArticulation tree;
	tree.setUseNativeJointDefaults(false);
	auto defs=slider(2);
	defs[1].m_jointType=BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED;
	defs[1].m_motion[BT_CONSTRAINT_X]=BT_CONSTRAINT_LOCKED;
	defs[1].m_motion[BT_CONSTRAINT_SWING2]=BT_CONSTRAINT_FREE;
	CHECK(tree.initialize(44,true,defs).isOk());
	Scene scene;
	auto& w=scene.m_world;
	CHECK(w.addArticulation(tree).isOk());
	btPhysXArticulationCache c;
	btPhysXArticulationDynamics q;
	CHECK(tree.createCache(c).isOk());
	const btVector3 inertia(3,5,6);
	const auto com=pose(btVector3(0,1,0),SIMD_HALF_PI,btVector3(0,1,0));
	// Inertia only, then COM only. Rotation puts the X principal moment
	// along the joint axis. Translation adds m*r^2 about that axis.
	CHECK(w.setArticulationLinkMassProperties(tree,1,2,inertia,tree.getLink(1)->m_comLocalPose).isOk());
	CHECK(w.commonInit(tree,q).isOk() && q.computeMassMatrix(c).isOk() && near(c.m_massMatrix[0],6));
	CHECK(w.setArticulationLinkMassProperties(tree,1,2,tree.getLink(1)->m_inertia,com).isOk());
	CHECK(w.commonInit(tree,q).isOk() && q.computeMassMatrix(c).isOk() && near(c.m_massMatrix[0],3+2));
	CHECK(w.setArticulationLinkMassProperties(tree,1,4,inertia,tree.getLink(1)->m_comLocalPose).isOk());
	CHECK(w.commonInit(tree,q).isOk() && q.computeMassMatrix(c).isOk() && near(c.m_massMatrix[0],3+4));
	c.m_jointForce[0]=7;
	CHECK(w.applyArticulationCache(tree,c,Flag::eFORCE).isOk() && scene.step());
	CHECK(near(tree.getState().m_jointVelocity[0],kDt));
	CHECK(w.removeArticulation(tree).isOk());
	return true;
}

bool massContract(const std::string& mode)
{
	btPhysXArticulation tree;
	CHECK(tree.initialize(41,true,slider(2)).isOk());
	btPhysXArticulationJointParameters params;
	params.m_frictionCoefficient=0;
	CHECK(tree.setJointParameters(1,params).isOk());
	btPhysXArticulationCache c;
	btPhysXArticulationDynamics query;
	btPhysXArticulationTgsInput input;
	input.m_armature.push_back(2);
	const btTransform I=btTransform::getIdentity();
	const btVector3 inertia(3,4,5);
	Scene scene;
	auto& w=scene.m_world;
	CHECK(!w.setArticulationLinkMassProperties(tree,1,4,inertia,I).isOk());
	CHECK(w.addArticulation(tree,input).isOk());
	auto* view=w.getArticulationView(tree);
	const auto version=tree.getDefinitionVersion();
	CHECK(view && tree.createCache(c).isOk() && w.commonInit(tree,query).isOk());
	if (mode=="mass_atomic")
	{
		btTransform bad=I;
		bad.getBasis()[1][0]=2;
		CHECK(!w.setArticulationLinkMassProperties(tree,-1,4,inertia,I).isOk());
		CHECK(!w.setArticulationLinkMassProperties(tree,2,4,inertia,I).isOk());
		CHECK(!w.setArticulationLinkMassProperties(tree,0,0,inertia,I).isOk());
		CHECK(!w.setArticulationLinkMassProperties(tree,1,nanValue,inertia,I).isOk());
		CHECK(!w.setArticulationLinkMassProperties(tree,1,4,btVector3(0,1,1),I).isOk());
		CHECK(!w.setArticulationLinkMassProperties(tree,1,4,btVector3(1,-1,1),I).isOk());
		CHECK(!w.setArticulationLinkMassProperties(tree,1,4,btVector3(1,1,nanValue),I).isOk());
		CHECK(!w.setArticulationLinkMassProperties(tree,1,4,inertia,bad).isOk());
		CHECK(query.computeMassMatrix(c).isOk() && near(c.m_massMatrix[0],2));
		CHECK(view->getLink(0).m_mass==2 && tree.getLink(1)->m_comLocalPose==I);
	}
	else if (mode=="mass_callback")
	{
		MassCallback data={&tree,false};
		w.setInternalTickCallback(&MassCallback::tryChange,&data,true);
		CHECK(scene.step() && data.rejected && tree.getLink(1)->m_mass==2);
		w.setInternalTickCallback(0,0,true);
		CHECK(w.setArticulationLinkMassProperties(tree,1,5,inertia,I).isOk());
	}
	else if (mode=="mass_sleep")
	{
		CHECK(tree.setRuntimeSettings(btPhysXRuntimeSettings()).isOk());
		CHECK(w.putArticulationToSleep(tree).isOk());
		CHECK(w.setArticulationLinkMassProperties(tree,0,6,inertia,I).isOk());
		CHECK(tree.isSleeping() && view->getBaseMass()==6 && view->getBaseInertia()==inertia);
		CHECK(w.setArticulationLinkMassProperties(tree,1,4,inertia,I,true).isOk());
		CHECK(!tree.isSleeping());
	}
	else if (mode=="mass_cache")
	{
		c.m_jointForce[0]=6;
		c.m_linkForce[1]=btVector3(3,2,0);
		c.m_jointTargetPositions[0]=btScalar(.125);
		const auto flags=Flag::eFORCE|Flag::eLINK_FORCE|Flag::eJOINT_TARGET_POSITIONS;
		CHECK(w.applyArticulationCache(tree,c,flags).isOk() && w.commonInit(tree,query).isOk());
		btPhysXArticulationTgs solver;
		CHECK(solver.begin(tree,kDt,input).isOk());
		const auto com=pose(btVector3(1,2,3),btScalar(.4),btVector3(.4,0,0));
		CHECK(w.setArticulationLinkMassProperties(tree,1,4,inertia,com).isOk());
		CHECK(!solver.startIteration().isOk() && !query.computeMassMatrix(c).isOk());
		solver.cancel();
		CHECK(w.commonInit(tree,query).isOk() && query.computeMassMatrix(c).isOk());
		CHECK(near(c.m_massMatrix[0],4) && tree.copyInternalStateToCache(c,flags).isOk());
		CHECK(c.m_jointForce[0]==6 && c.m_jointTargetPositions[0]==.125);
		btAlignedObjectArray<unsigned char> bytes;
		btPhysXArticulation copy;
		CHECK(tree.writeBinary(bytes).isOk() && copy.readBinary(&bytes[0],bytes.size()).isOk());
		CHECK(copy.getLink(1)->m_mass==4 && copy.getLink(1)->m_inertia==inertia);
		CHECK((copy.getLinkState(1)->m_comWorld.getOrigin()-com.getOrigin()).length()<1e-5);
		CHECK(copy.createCache(c).isOk() && copy.copyInternalStateToCache(c,flags).isOk());
		CHECK(c.m_jointForce[0]==6 && c.m_jointTargetPositions[0]==.125);
		// Per-link force is an input-only cache field. Verify the load by stepping both trees.
		CHECK(solver.step(copy,kDt,input).isOk());
		std::cout<<"restored velocity="<<copy.getState().m_jointVelocity[0]<<" expected="<<btScalar(1.5)*kDt<<"\n";
		CHECK(near(copy.getState().m_jointVelocity[0],btScalar(1.5)*kDt));
		CHECK(scene.step() && near(tree.getState().m_jointVelocity[0],btScalar(1.5)*kDt));
	}
	else return false;
	CHECK(w.getArticulationView(tree)==view && tree.getDefinitionVersion()==version);
	CHECK(w.removeArticulation(tree).isOk());
	return true;
}

bool massJoint(bool mixed)
{
	btSphereShape shape(btScalar(.2));
	const btTransform I=btTransform::getIdentity();
	const btVector3 inertia(2,3,4), shift(.25,0,0);
	btRigidBody body(2,0,&shape,inertia);
	btPhysXArticulation tree;
	tree.setUseNativeJointDefaults(false);
	CHECK(tree.initialize(42,true,slider(2)).isOk());
	auto state=tree.getState();
	state.m_jointVelocity[0]=3;
	CHECK(tree.setState(state).isOk());
	btPhysXArticulationTgsInput input;
	input.m_armature.push_back(2);
	Scene scene;
	auto& w=scene.m_world;
	w.getSolverInfo().m_numIterations=8;
	CHECK(w.addArticulation(tree,input).isOk());
	auto* view=w.getArticulationView(tree);
	auto* endpoint=w.getArticulationJointEndpoint(tree,1);
	CHECK(view && endpoint);
	w.addRigidBody(&body,1,0);
	btMultiBodyPoint2Point bullet(view,0,&body,-shift,kZero);
	btPhysXSphericalConstraint joint(*endpoint,body,I,I);
	btConstraintLocalFrame actor;
	actor.m_space=BT_CONSTRAINT_ACTOR_FRAME;
	actor.m_transform=I;
	CHECK(joint.setFrames(actor,actor).isOk());
	if (mixed) w.addMultiBodyConstraint(&bullet);
	else CHECK(w.addTgsConstraint(joint).isOk());
	const btTransform com(btQuaternion::getIdentity(),shift);
	CHECK(w.setArticulationLinkMassProperties(tree,1,4,inertia,com).isOk());
	CHECK(w.getArticulationJointEndpoint(tree,1)==endpoint && w.getArticulationView(tree)==view);
	CHECK(view->getLink(0).m_mass==4 && view->getLink(0).m_inertiaLocal==inertia);
	CHECK(endpoint->getCenterOfMassPosition()==shift);
	if (!mixed)
	{
		btPhysXJointKinematics frames;
		CHECK(frames.read(joint) && frames.m_world[0].getOrigin().length()<1e-6);
	}
	CHECK(scene.step());
	CHECK((w.getBulletJointRowCount()>0)==mixed && (w.getPreparedExtendedJointRowCount()>0)==!mixed);
	// Slider mass 4 + armature 2 coupled to a rigid mass 2: 3 * 6 / 8.
	CHECK(near(tree.getState().m_jointVelocity[0],btScalar(2.25)));
	CHECK(near(body.getLinearVelocity().x(),btScalar(2.25)));
	if (mixed)
	{
		CHECK(btFabs(bullet.getAppliedImpulse(0))>0);
		w.removeMultiBodyConstraint(&bullet);
	}
	else w.removeConstraint(&joint);
	w.removeRigidBody(&body);
	CHECK(w.removeArticulation(tree).isOk());
	return true;
}

bool massShape(const std::string& mode)
{
	btSphereShape shape(btScalar(.5)), replacement(btScalar(.25));
	btRigidBody wall(0,0,&shape);
	btPhysXArticulation tree;
	tree.setUseNativeJointDefaults(false);
	CHECK(tree.initialize(43,true,slider(2)).isOk());
	Scene scene;
	auto& w=scene.m_world;
	auto& route=w.getContactRouting();
	const auto I=btTransform::getIdentity();
	const btVector3 inertia(2,3,4);
	if (mode=="mass_native_contact")
	{
		CHECK(route.setSceneContactGeneration(true).isOk());
		CHECK(route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk());
	}
	CHECK(w.addArticulation(tree).isOk() && w.setLinkCollisionShape(tree,1,&shape).isOk());
	auto* collider=w.getLinkCollider(tree,1);
	CHECK(collider && collider->getCollisionShape()==&shape);
	if (mode=="mass_shapes")
	{
		for (int k=1; k<=3; ++k)
		{
			const auto com=pose(btVector3(1,2,3),btScalar(.32*k),btVector3(.16*k,.2,.1));
			CHECK(w.setArticulationLinkMassProperties(tree,1,3,inertia,com).isOk());
			CHECK(w.getLinkCollider(tree,1)==collider && collider->getCollisionShape()->isCompound());
			auto* offset=static_cast<btCompoundShape*>(collider->getCollisionShape());
			CHECK(offset->getNumChildShapes()==1 && offset->getChildShape(0)==&shape);
			const auto world=collider->getWorldTransform()*offset->getChildTransform(0);
			CHECK(world.getOrigin().length()<1e-5 && (world.getBasis()[0]-btVector3(1,0,0)).length()<1e-5);
			CHECK(!w.setLinkCollisionShape(tree,1,offset).isOk());
		}
		CHECK(w.setArticulationLinkMassProperties(tree,1,4,inertia,I).isOk());
		CHECK(collider->getCollisionShape()==&shape);
		const auto off=pose(btVector3(0,1,0),btScalar(.25),btVector3(0,.1,0));
		CHECK(w.setArticulationLinkMassProperties(tree,1,4,inertia,off).isOk());
		CHECK(w.setLinkCollisionShape(tree,1,&replacement).isOk());
		CHECK(collider->getCollisionShape()==&replacement);
		CHECK(w.setArticulationLinkMassProperties(tree,1,4,inertia,I).isOk());
		CHECK(w.setLinkCollisionShape(tree,1,0).isOk());
	}
	else
	{
		setRigidPose(wall,btVector3(.999,0,0));
		w.addRigidBody(&wall);
		CHECK(scene.step());
		btPhysXArticulationCache c;
		CHECK(tree.createCache(c).isOk());
		c.m_jointVelocity[0]=2;
		CHECK(w.applyArticulationCache(tree,c,Flag::ePOSITION|Flag::eVELOCITY).isOk());
		const btTransform com(btQuaternion::getIdentity(),btVector3(-.35,0,0));
		CHECK(w.setArticulationLinkMassProperties(tree,1,4,inertia,com).isOk());
		CHECK(scene.step());
		CHECK(tree.getState().m_jointVelocity[0]<btScalar(.1));
		const bool native=mode=="mass_native_contact";
		CHECK((route.getPreparedNormalRowCount()>0)==native && (w.getBulletContactRowCount()>0)==!native);
		w.removeRigidBody(&wall);
	}
	CHECK(w.removeArticulation(tree).isOk());
	return true;
}

bool contract(const std::string& mode)
{
	btPhysXArticulation tree;
	btPhysXArticulationCache c;
	btPhysXArticulationDynamics q;
	CHECK(!tree.createCache(c).isOk() && !q.commonInit(tree).isOk());
	CHECK(tree.initialize(1,true,slider(2)).isOk());
	CHECK(tree.createCache(c).isOk() && tree.getCacheDataSize()>0);
	CHECK(tree.copyInternalStateToCache(c).isOk());
	CHECK(q.commonInit(tree).isOk());
	if (mode=="flags")
	{
		c.m_jointPosition[0] = .25;
		c.m_jointVelocity[0] = 4;
		c.m_jointForce[0] = 5;
		c.m_jointTargetPositions[0] = 3;
		c.m_linkForce[1].setX(9);
		c.m_linkVelocity[1].setLinear(btVector3(9,0,0));
		CHECK(tree.applyCache(c,Flag::ePOSITION|Flag::eLINK_VELOCITY).isOk());
		CHECK(tree.getState().m_jointPosition[0]==.25 && tree.getState().m_jointVelocity[0]==0);
		CHECK(tree.copyInternalStateToCache(c).isOk());
		CHECK(c.m_jointVelocity[0]==0 && c.m_linkVelocity[1].getLinear().isZero());
		CHECK(c.m_jointForce[0]==5 && c.m_jointTargetPositions[0]==3 && c.m_linkForce[1].x()==9);
		CHECK(tree.copyInternalStateToCache(c,Flag::eFORCE|Flag::eJOINT_TARGET_POSITIONS).isOk());
		CHECK(c.m_jointForce[0]==0 && c.m_jointTargetPositions[0]==0);
		CHECK(!tree.copyInternalStateToCache(c,1u<<8).isOk() && !tree.applyCache(c,1u<<31).isOk());
	}
	else if (mode=="lifecycle")
	{
		btPhysXArticulation other(tree);
		CHECK(!other.applyCache(c).isOk() && !other.zeroCache(c).isOk());
		c.m_jointForce[0]=2;
		c.m_linkForce[1].setX(3);
		CHECK(q.computeMassMatrix(c).isOk() && tree.zeroCache(c).isOk());
		CHECK(c.m_massMatrix[0]==0 && c.m_jointForce[0]==0 && c.m_linkForce[1].isZero());
		CHECK(tree.setFixedBase(false).isOk() && tree.setFixedBase(true).isOk());
		CHECK(!tree.applyCache(c).isOk() && !q.computeMassMatrix(c).isOk());
		CHECK(tree.createCache(c).isOk() && tree.initialize(1,true,slider(2)).isOk());
		CHECK(!tree.copyInternalStateToCache(c).isOk());
		CHECK(tree.createCache(c).isOk());
		c.release(); c.release();
		CHECK(!tree.zeroCache(c).isOk() && !c.m_jointForce.size());
	}
	else if (mode=="atomic")
	{
		c.m_jointPosition[0]=.2;
		c.m_jointForce[0]=2;
		c.m_jointTargetVelocities[0]=nanValue;
		CHECK(!tree.applyCache(c,Flag::ePOSITION|Flag::eFORCE|Flag::eJOINT_TARGET_VELOCITIES).isOk());
		c.m_linkTorque[1].setY(nanValue);
		CHECK(!tree.applyCache(c,Flag::ePOSITION|Flag::eLINK_TORQUE).isOk());
		c.m_jointVelocity[0]=nanValue;
		CHECK(!tree.applyCache(c,Flag::ePOSITION|Flag::eVELOCITY).isOk());
		CHECK(tree.copyInternalStateToCache(c,Flag::ePOSITION|Flag::eFORCE).isOk());
		CHECK(!c.m_jointPosition[0] && !c.m_jointForce[0] && q.computeMassMatrix(c).isOk());
		CHECK(!q.computeJointAcceleration(c).isOk());
		c.m_jointPosition.resize(0);
		CHECK(!q.computeDenseJacobian(c).isOk() && !tree.applyCache(c).isOk());
		CHECK(tree.zeroCache(c).isOk() && tree.applyCache(c).isOk());
	}
	else if (mode=="queries")
	{
		btAlignedObjectArray<btScalar> armature;
		armature.push_back(2);
		CHECK(q.commonInit(tree,btVector3(3,0,0),armature).isOk());
		CHECK(q.computeGravityCompensation(c).isOk() && near(c.m_gravityCompensationForce[0],-6));
		CHECK(q.computeMassMatrix(c).isOk() && near(c.m_massMatrix[0],2));
		c.m_jointForce[0]=6;
		CHECK(q.computeJointAcceleration(c).isOk() && near(c.m_jointAcceleration[0],3));
		CHECK(q.computeJointForce(c).isOk() && near(c.m_jointForce[0],6));
		c.m_externalForces[1].setLinear(btVector3(7,0,0));
		CHECK(q.computeGeneralizedExternalForce(c).isOk() && near(c.m_jointForce[0],-7));
		c.m_externalForces[1].setLinear(btVector3(nanValue,0,0));
		CHECK(!q.computeGeneralizedExternalForce(c).isOk() && near(c.m_jointForce[0],-7));
		CHECK(tree.setRuntimeSettings(btPhysXRuntimeSettings()).isOk());
		btPhysXMotionSettings params;
		params.m_disableGravity=true;
		CHECK(tree.setLinkMotionSettings(1,params).isOk() && !q.computeJointAcceleration(c).isOk());
		CHECK(q.commonInit(tree,btVector3(3,0,0),armature).isOk());
		c.m_jointForce[0]=6;
		CHECK(q.computeJointAcceleration(c).isOk() && near(c.m_jointAcceleration[0],1.5));
		CHECK(q.computeGravityCompensation(c).isOk() && near(c.m_gravityCompensationForce[0],-6));
		CHECK(!q.computeCentroidalMomentumMatrix(c).isOk());
	}
	else if (mode=="sleep")
	{
		CHECK(tree.setRuntimeSettings(btPhysXRuntimeSettings()).isOk() && tree.putToSleep().isOk());
		c.m_jointPosition[0]=btScalar(.15);
		CHECK(tree.applyCache(c,Flag::ePOSITION,false).isOk() && tree.isSleeping());
		c.m_jointVelocity[0]=1;
		CHECK(tree.applyCache(c,Flag::eVELOCITY,false).isOk() && !tree.isSleeping());
		CHECK(tree.putToSleep().isOk());
		c.m_jointForce[0]=1;
		CHECK(tree.applyCache(c,Flag::eFORCE,false).isOk() && !tree.isSleeping());
		CHECK(tree.putToSleep().isOk() && tree.copyInternalStateToCache(c,Flag::eFORCE).isOk());
		CHECK(c.m_jointForce[0]==0);
	}
	else if (mode=="pack")
	{
		btAlignedObjectArray<btScalar> full, reduced;
		full.resize(6,btScalar(9)); full[3]=4;
		CHECK(tree.packJointData(full,reduced).isOk() && reduced.size()==1 && reduced[0]==4);
		CHECK(tree.unpackJointData(reduced,full).isOk());
		for (int i=0;i<6;++i) CHECK(full[i]==(i==3?4:0));
		CHECK(!tree.unpackJointData(full,reduced).isOk() && !tree.packJointData(reduced,full).isOk());
	}
	else return false;
	return true;
}

bool matrices(bool fixed, bool rootOnly)
{
	auto links=rotationalBranch();
	if (rootOnly) links.resize(1);
	auto initial = rootOnly ? state(0,!fixed,1) : rotationalState(!fixed,1);
	btPhysXArticulation tree;
	CHECK(tree.initialize(21,fixed,links,&initial).isOk());
	btPhysXArticulationCache c;
	btPhysXArticulationDynamics q;
	CHECK(tree.createCache(c).isOk() && tree.copyInternalStateToCache(c).isOk());
	CHECK(q.commonInit(tree).isOk() && q.computeDenseJacobian(c).isOk());
	CHECK(q.computeMassMatrix(c).isOk());
	const int base=fixed?0:6, cols=base+tree.getDofCount();
	CHECK(c.m_jacobianCols==cols && c.m_jacobianRows==6*(tree.getLinkCount()-int(fixed)));
	for (int row=0;row<c.m_jacobianRows;++row)
	{
		btScalar predicted=0;
		for (int col=0;col<cols;++col)
		{
			const btScalar v=col>=base?initial.m_jointVelocity[col-base]:
				(col<3?initial.m_rootLinearVelocity[col]:initial.m_rootAngularVelocity[col-3]);
			predicted += c.m_denseJacobian[row*cols+col]*v;
		}
		const auto& actual=c.m_linkVelocity[row/6+int(fixed)];
		CHECK(near(predicted,row%6<3?actual.getLinear()[row%3]:actual.getAngular()[row%3]));
	}
	for (int i=0;i<cols;++i)
	{
		CHECK(c.m_massMatrix[i*cols+i]>0);
		for (int j=0;j<cols;++j) CHECK(near(c.m_massMatrix[i*cols+j],c.m_massMatrix[j*cols+i]));
	}
	CHECK(q.computeGeneralizedMassMatrix(c).isOk() && c.m_massMatrixSize==tree.getDofCount());
	CHECK(q.computeJointAcceleration(c).isOk() && q.computeJointForce(c).isOk());
	if (!fixed) CHECK(q.computeCentroidalMomentumMatrix(c).isOk() && c.m_massMatrixSize==cols);
	CHECK(q.computeMassMatrix(c).isOk());
	btPhysXArticulationTgs solver;
	CHECK(solver.step(tree,kDt,btPhysXArticulationTgsInput()).isOk());
	CHECK(!q.computeMassMatrix(c).isOk());
	CHECK(tree.copyInternalStateToCache(c).isOk());
	if (!rootOnly)
	{
		const auto saved=c.m_sphericalPositionResidual;
		CHECK(saved.size()==tree.getLinkCount());
		CHECK(tree.setState(initial).isOk() && tree.applyCache(c).isOk());
		for (int i=0;i<saved.size();++i) CHECK(saved[i]==tree.getState().m_sphericalPositionResidual[i]);
	}
	return true;
}

bool loads(const std::string& mode)
{
	btPhysXArticulation tree;
	tree.setUseNativeJointDefaults(false);
	CHECK(tree.initialize(33,true,slider(2)).isOk());
	btPhysXArticulationCache c;
	btPhysXArticulationTgs solver;
	btPhysXArticulationTgsInput input;
	CHECK(tree.createCache(c).isOk());
	c.m_jointForce[0]=4;
	c.m_linkForce[1]=btVector3(6,2,0);
	c.m_linkTorque[1]=btVector3(0,3,0);
	CHECK(tree.applyCache(c,Flag::eFORCE|Flag::eLINK_FORCE).isOk());
	CHECK(tree.applyCache(c,Flag::eLINK_TORQUE).isOk());
	if (mode=="archive")
	{
		btAlignedObjectArray<unsigned char> bytes;
		CHECK(tree.writeBinary(bytes).isOk() && bytes[7]=='7');
		const int n=bytes.size();
		for (int k=0;k<n;++k) CHECK(!tree.readBinary(&bytes[0],k).isOk());
		bytes.push_back(0);
		CHECK(!tree.readBinary(&bytes[0],n+1).isOk());
		CHECK(tree.copyInternalStateToCache(c,Flag::eFORCE).isOk() && c.m_jointForce[0]==4);
		CHECK(tree.readBinary(&bytes[0],n).isOk());
		CHECK(!tree.applyCache(c).isOk() && tree.createCache(c).isOk());
	}
	if (mode=="cancel")
	{
		CHECK(solver.begin(tree,kDt,input).isOk() && solver.startIteration().isOk());
		solver.cancel();
		CHECK(tree.copyInternalStateToCache(c).isOk() && !c.m_jointAcceleration[0]);
		CHECK(solver.begin(tree,kDt,input).isOk());
		CHECK(tree.applyCache(c,Flag::ePOSITION).isOk() && !solver.startIteration().isOk());
		solver.cancel();
	}
	CHECK(solver.step(tree,kDt,input).isOk());
	CHECK(tree.copyInternalStateToCache(c,Flag::eALL|Flag::eLINK_INCOMING_JOINT_FORCE).isOk());
	CHECK(near(c.m_jointAcceleration[0],5) && near(c.m_linkAcceleration[1].getLinear().x(),5));
	CHECK(near(c.m_linkIncomingJointForce[1].getLinear().x(),4));
	CHECK(near(c.m_linkIncomingJointForce[1].getLinear().y(),-2));
	CHECK(near(c.m_linkIncomingJointForce[1].getAngular().y(),-3));
	CHECK(c.m_linkIncomingJointForce[0].getLinear().isZero());
	CHECK(solver.step(tree,kDt,input).isOk());
	CHECK(tree.copyInternalStateToCache(c,Flag::eALL|Flag::eFORCE).isOk());
	CHECK(c.m_jointForce[0]==4 && near(c.m_jointAcceleration[0],2));
	CHECK(near(c.m_jointVelocity[0],7*kDt));
	btSpatialMotionVector acc;
	CHECK(!tree.getLinkAcceleration(-1,acc).isOk() && !tree.getLinkAcceleration(2,acc).isOk());
	CHECK(tree.getLinkAcceleration(1,acc).isOk() && near(acc.getLinear().x(),2));
	return true;
}

bool impulse()
{
	btPhysXArticulation tree;
	tree.setUseNativeJointDefaults(false);
	CHECK(tree.initialize(54,true,slider(2)).isOk());
	btPhysXArticulationCache c;
	btPhysXArticulationTgs solver;
	CHECK(tree.createCache(c).isOk() && solver.begin(tree,kDt,btPhysXArticulationTgsInput()).isOk());
	btAlignedObjectArray<btSpatialForceVector> loads;
	loads.resize(2);
	loads[1].setLinear(btVector3(2,-1,0));
	int step=0;
	while (solver.getPhase()!=btPhysXArticulationTgs::Writeback)
	{
		CHECK(solver.startIteration().isOk());
		if (!step++) CHECK(solver.applyImpulse(loads,btAlignedObjectArray<btScalar>()).isOk());
		CHECK(solver.endIteration().isOk());
	}
	CHECK(solver.finish().isOk() && tree.copyInternalStateToCache(c,Flag::eALL|Flag::eLINK_INCOMING_JOINT_FORCE).isOk());
	CHECK(near(c.m_jointVelocity[0],1) && near(c.m_linkAcceleration[1].getLinear().x(),1/kDt));
	CHECK(near(c.m_linkIncomingJointForce[1].getLinear().x(),0));
	CHECK(near(c.m_linkIncomingJointForce[1].getLinear().y(),1/kDt));
	return true;
}

bool world(bool mixed, bool driven)
{
	btSphereShape shape(btScalar(.2));
	btRigidBody body(2,0,&shape,btVector3(1,1,1));
	btPhysXArticulation tree;
	CHECK(tree.initialize(4,true,slider(2)).isOk());
	btPhysXArticulationJointParameters p;
	p.m_frictionCoefficient=0;
	if (driven)
	{
		auto& axis=p.m_axes[BT_CONSTRAINT_X];
		axis.m_driveType=BT_PHYSX_ART_DRIVE_FORCE;
		axis.m_stiffness=200; axis.m_maxForce=100; axis.m_damping=5;
	}
	CHECK(tree.setJointParameters(1,p).isOk());
	btPhysXArticulationCache c;
	btPhysXArticulationDynamics q;
	btPhysXArticulationTgsInput input;
	input.m_enableSolverResidualReporting = driven;
	input.m_armature.push_back(2);
	Scene scene;
	auto& w=scene.m_world;
	// The driver first changes the tree velocity at the end of a sweep.
	// A second Bullet sweep then transmits it to the rigid body.
	if (mixed && driven) w.getSolverInfo().m_numIterations=5;
	CHECK(tree.createCache(c).isOk() && !w.commonInit(tree,q).isOk());
	CHECK(!w.applyArticulationCache(tree,c).isOk());
	CHECK(w.addArticulation(tree,input).isOk());
	w.setGravity(btVector3(3,0,0));
	CHECK(w.commonInit(tree,q).isOk() && q.computeGravityCompensation(c).isOk());
	CHECK(near(c.m_gravityCompensationForce[0],-6));
	CHECK(q.computeJointAcceleration(c).isOk() && near(c.m_jointAcceleration[0],1.5));
	w.setGravity(kZero);
	c.m_jointVelocity[0]=driven ? 0 : 3;
	c.m_jointTargetPositions[0]=.5;
	c.m_jointPosition[0]=.125;
	CHECK(w.applyArticulationCache(tree,c,Flag::ePOSITION|Flag::eVELOCITY|Flag::eJOINT_TARGET_POSITIONS).isOk());
	auto* view=w.getArticulationView(tree);
	CHECK(view && near(view->getJointPos(0),.125));
	CHECK(!q.computeJointAcceleration(c).isOk());
	btMultiBodyPoint2Point row(view,0,&body,kZero,kZero);
	if (mixed)
	{
		setRigidPose(body,btVector3(.125,0,0));
		w.addRigidBody(&body);
		w.addMultiBodyConstraint(&row);
	}
	CHECK(scene.step());
	CHECK(tree.copyInternalStateToCache(c,Flag::eALL|Flag::eLINK_INCOMING_JOINT_FORCE|Flag::eJOINT_TARGET_POSITIONS).isOk());
	CHECK(near(c.m_jointTargetPositions[0],.5));
	CHECK(near(c.m_linkVelocity[1].getLinear().x(),c.m_jointVelocity[0]));
	CHECK(near(c.m_jointVelocity[0],view->getJointVel(0)));
	CHECK(near(c.m_linkAcceleration[1].getLinear().x(),c.m_jointAcceleration[0]));
	CHECK((w.getBulletJointRowCount()>0)==mixed);
	if (driven)
	{
		CHECK(c.m_jointVelocity[0]>0 && tree.getSolverResidual().m_position.m_count>0);
		CHECK(btConstraintScalarFinite(tree.getSolverResidual().m_position.rms()));
	}
	else
	{
		CHECK(!tree.getSolverResidual().m_position.m_count);
		CHECK(near(c.m_jointVelocity[0],mixed?2:3));
		CHECK(near(c.m_jointAcceleration[0],mixed?-1/kDt:0));
		// A joint armature of 2 accounts for the remaining reaction.
		CHECK(near(c.m_linkIncomingJointForce[1].getLinear().x(),mixed?2/kDt:0));
	}
	if (mixed)
	{
		CHECK(btFabs(row.getAppliedImpulse(0))>0 && body.getLinearVelocity().x()>0);
		w.removeMultiBodyConstraint(&row);
		w.removeRigidBody(&body);
	}
	CHECK(w.removeArticulation(tree).isOk() && !w.commonInit(tree,q).isOk());
	return true;
}
}

int main(int argc,char** argv)
{
	if (argc!=2) return 2;
	const std::string mode=argv[1];
	if (mode=="fixed" || mode=="floating" || mode=="root_fixed" || mode=="root_floating")
		return matrices(mode.find("fixed")!=std::string::npos,mode.find("root_")==0)?0:1;
	if (mode=="archive" || mode=="cancel" || mode=="loads") return loads(mode)?0:1;
	if (mode=="impulse") return impulse()?0:1;
	if (mode=="full" || mode=="mixed" || mode=="full_drive" || mode=="mixed_drive")
		return world(mode.find("mixed")==0,mode.find("drive")!=std::string::npos)?0:1;
	if (mode.find("precision_")==0)
		return scalarPositions(mode=="precision_revolute",mode=="precision_world")?0:1;
	if (mode=="mass_full" || mode=="mass_mixed") return massJoint(mode=="mass_mixed")?0:1;
	if (mode=="mass_shapes" || mode=="mass_bullet_contact" || mode=="mass_native_contact") return massShape(mode)?0:1;
	if (mode=="mass_angular") return massAngular()?0:1;
	if (mode.find("mass_")==0) return massContract(mode)?0:1;
	return contract(mode)?0:1;
}
