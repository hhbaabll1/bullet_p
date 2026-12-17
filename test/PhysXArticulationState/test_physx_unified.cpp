#include "articulation_hybrid_fixture.h"
#include "articulation_state_fixture.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXExtendedJointTgs.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXSphericalConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h"
#include "BulletDynamics/ConstraintSolver/btDistanceConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPoint2PointConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"
#include "BulletDynamics/Featherstone/btMultiBodyJointMotor.h"
#include <string>
#include <memory>

#define CHECK(x) do { if (!(x)) { std::cerr << __LINE__ << " failed " << #x << '\n'; return false; } } while (0)
namespace
{
using namespace ArticulationHybridFixture;
using ArticulationStateFixture::slider;
const btTransform I = btTransform::getIdentity();
const btVector3 X(1,0,0), one(1,1,1);
bool near(btScalar a, btScalar b, btScalar tol = btScalar(3e-5)) { return btFabs(a-b) < tol; }

bool fixed(const std::string& mode)
{
	btPhysXArticulation tree, other;
	auto links = slider(2);
	const bool same = mode == "same";
	if (same)
	{
		links.resize(3);
		links[2] = links[1];
	}
	if (mode == "frames") links[1].m_comLocalPose.setOrigin(X*btScalar(.4));
	CHECK(tree.initialize(5,true,links).isOk());
	auto state = tree.getState();
	state.m_jointVelocity[0] = 3;
	CHECK(tree.setState(state).isOk());
	btSphereShape shape(btScalar(.1));
	btRigidBody body(2,0,&shape,one);
	Scene scene;
	auto& w = scene.m_world;
	btPhysXArticulationTgsInput input;
	// Closed-form momentum checks isolate J M^-1 Jt. The separate CFM
	// case exercises the source default with its finite-iteration residual.
	if (mode != "cfm") input.m_linkCfmScales.resize(links.size(),0);
	CHECK(w.addArticulation(tree,input).isOk());
	btRigidBody* a = w.getArticulationJointEndpoint(tree,1);
	btRigidBody* b = &body;
	CHECK(a && a->getWorldArrayIndex() < 0 && !w.getArticulationJointEndpoint(tree,-1));
	btScalar expected = btScalar(1.5);
	if (same) b = w.getArticulationJointEndpoint(tree,2);
	else if (mode == "cross")
	{
		CHECK(other.initialize(6,true,slider(2)).isOk());
		CHECK(w.addArticulation(other,input).isOk());
		b = w.getArticulationJointEndpoint(other,1);
	}
	else if (mode == "world" || mode == "break") { b = 0; expected = 0; }
	else
	{
		if (mode == "static" || mode == "kinematic")
		{
			body.setMassProps(0,kZero);
			expected = 0;
			if (mode == "kinematic")
			{
				body.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
				body.setActivationState(DISABLE_DEACTIVATION);
				setRigidPose(body, X*kDt);
				expected = 1;
			}
		}
		if (mode == "scaled") expected = 2;
		w.addRigidBody(&body);
	}
	if (mode == "reverse") std::swap(a,b);
	std::unique_ptr<btPhysXFixedConstraint> joint(b ? new btPhysXFixedConstraint(*a,*b,I,I) : new btPhysXFixedConstraint(*a,I,I));
	if (mode == "frames")
	{
		btConstraintLocalFrame actor, com;
		actor.m_space = BT_CONSTRAINT_ACTOR_FRAME;
		CHECK(joint->setFrames(actor,com).isOk());
	}
	auto common = joint->getCommonParameters();
	if (mode == "break") common.m_breakForce = 1;
	if (mode == "scaled") common.m_inverseMassScale[1] = 2;
	CHECK(joint->setCommonParameters(common).isOk());
	CHECK(w.addTgsConstraint(*joint).isOk());
	CHECK(!w.addTgsConstraint(*joint).isOk());
	CHECK(scene.step());
	const auto& result = tree.getState();
	std::cout << mode << " qdot=" << result.m_jointVelocity[0] << " q=" << result.m_jointPosition[0]
		<< " impulse=" << joint->getPhysXTgsFeedback().m_linearImpulse.x() << " rows=" << w.getPreparedExtendedJointRowCount() << '\n';
	CHECK(w.getPreparedExtendedJointRowCount() >= 1 && !w.getBulletJointRowCount());
	btScalar displacement = expected*kDt;
	if (mode == "cfm")
	{
		btScalar v = 3, x = 0;
		for (int k=0; k<5; ++k)
		{
			v += (-(k<4 ? 2*x/kDt : 0) - v) / btScalar(1.0125);
			if (k<4) x += v*kDt/4;
		}
		expected = (3+v)/2;
		displacement = (3*kDt+x)/2;
	}
	CHECK(near(result.m_jointVelocity[0],expected));
	if (mode != "kinematic") CHECK(near(result.m_jointPosition[0],displacement));
	if (same) CHECK(near(result.m_jointVelocity[1],expected));
	if (mode == "cross") CHECK(near(other.getState().m_jointVelocity[0],expected));
	if (b == &body && !body.isStaticOrKinematicObject()) CHECK(near(body.getLinearVelocity().x(),mode == "cfm" ? 3-expected : expected));
	const auto& fb = joint->getPhysXTgsFeedback();
	CHECK(near(fb.m_forceA.x(),-fb.m_forceB.x()));
	CHECK(near(btFabs(fb.m_linearImpulse.x()),(3-expected)*2));
	if (mode == "break") { CHECK(joint->isBroken()); CHECK(scene.step()); CHECK(!w.getPreparedExtendedJointRowCount()); }
	CHECK(w.removeArticulation(tree).isOk());
	CHECK(!w.getNumTgsConstraints());
	if (body.isInWorld()) w.removeRigidBody(&body);
	return true;
}

bool rowModes()
{
	btPhysXArticulation tree;
	CHECK(tree.initialize(9,true,slider(2)).isOk());
	btPhysXArticulationTgsInput input;
	input.m_linkCfmScales.resize(2,0);
	input.m_positionIterations=1;
	input.m_velocityIterations=1;
	btPhysXArticulationTgs solver;
	const btPhysXTgsStep step(kDt,1,1);
	for (int kind=0;kind<5;++kind)
	{
		auto state=tree.getState();
		state.m_jointVelocity[0]=-2;
		CHECK(tree.setState(state).isOk() && solver.begin(tree,kDt,input).isOk());
		btPhysXTgsJointRows rows;
		btPhysXTgs1DRow row;
		row.m_linearA=X; row.m_outputForce=true;
		row.m_linearB=-X;
		btPhysXTgsSettings settings;
		btScalar expected=0;
		if (kind==0)
		{
			row.m_drive=true; row.m_driveLimitIsForce=true;
			row.m_maxImpulse=3; row.m_minImpulse=-3;
			expected=3*kDt;
		}
		else if (kind==1)
		{
			row.m_restitutionEnabled=true; row.m_restitution=btScalar(.5);
			row.m_bounceThreshold=1;
			expected=6;
		}
		else if (kind==2 || kind==3)
		{
			row.m_spring=true; row.m_accelerationSpring=kind==3;
			row.m_stiffness=10; row.m_damping=4;
			const btScalar alpha=kDt*(kDt*10+4);
			expected=kind==3 ? 4*alpha/(1+alpha) : 2*alpha/(1+btScalar(.5)*alpha);
		}
		else settings.m_minResponseThreshold=1;
		rows.m_rows.push_back(row);
		btPhysXExtendedJointTgs block;
		CHECK(block.prepare(3,step,rows,btPhysXTgsEndpoint(solver,1),btPhysXTgsEndpoint::world(),settings).isOk());
		for (int i=0;i<2;++i)
		{
			CHECK(solver.startIteration().isOk() && block.solveIteration().isOk());
			CHECK(near(block.getImpulse(0),expected));
			CHECK(solver.endIteration().isOk());
		}
		btPhysXTgsFeedback feedback;
		CHECK(block.finish(feedback).isOk() && solver.finish().isOk());
		CHECK(near(feedback.m_linearImpulse.x(),expected));
		CHECK(near(tree.getState().m_jointVelocity[0],-2+expected/2));
	}
	return true;
}

bool raw()
{
	btPhysXArticulation tree;
	auto links = slider(2);
	links.resize(3);
	links[2] = links[1];
	links[2].m_parentIndex = 1;
	links[2].m_jointType = BT_CONSTRAINT_ART_FIXED;
	links[2].m_motion[0] = BT_CONSTRAINT_LOCKED;
	CHECK(tree.initialize(11, true, links).isOk());
	btPhysXArticulationTgs solver;
	btPhysXArticulationTgsInput input;
	input.m_linkCfmScales.resize(3,0);
	CHECK(solver.begin(tree,kDt,input).isOk());
	btPhysXTgsEndpoint a(solver,1), b(solver,2);
	btPhysXTgsJointRows rows;
	btPhysXTgs1DRow r;
	r.m_linearA = X; r.m_linearB = -X;
	rows.m_rows.push_back(r);
	btPhysXExtendedJointTgs block, combined;
	btPhysXTgsStep step(kDt,4,1);
	CHECK(block.prepare(1,step,rows,a,b).isOk());
	CHECK(block.getRowCount() == 1 && near(block.getResponse(0),btScalar(.5)));
	CHECK(combined.prepare(1,step,rows,a,b,btPhysXTgsSettings(),true).isOk());
	CHECK(!combined.getRowCount());
	rows.m_rows[0].m_linearB = X;
	CHECK(combined.prepare(1,step,rows,a,b,btPhysXTgsSettings(),true).isOk());
	CHECK(combined.getRowCount() == 1 && near(combined.getResponse(0),1));
	CHECK(!combined.prepare(1,step,rows,a,a).isOk());
	CHECK(!combined.prepare(1,btPhysXTgsStep(kDt,3,1),rows,a,b).isOk());
	btPhysXTgsFeedback feedback;
	CHECK(!combined.solveIteration().isOk() && !combined.finish(feedback).isOk());
	for (int i=0;i<5;++i)
	{
		CHECK(solver.startIteration().isOk());
		CHECK(combined.solveIteration().isOk());
		CHECK(!combined.solveIteration().isOk());
		CHECK(solver.endIteration().isOk());
	}
	CHECK(combined.finish(feedback).isOk() && solver.finish().isOk());
	return true;
}

bool unified(bool mixed, bool pcm, bool linkContact)
{
	btPhysXArticulation tree;
	CHECK(tree.initialize(10,true,slider(1)).isOk());
	btSphereShape sphere(btScalar(.5));
	btRigidBody a(1,0,&sphere,one), b(1,0,&sphere,one), ground(0,0,&sphere);
	setRigidPose(ground,X*btScalar(.98));
	a.setLinearVelocity(X);
	btPhysXTgsRigidBodySettings settings;
	settings.m_positionIterations = 6;
	settings.m_velocityIterations = 3;
	CHECK(a.setPhysXTgsRigidBodySettings(settings));
	Scene scene;
	auto& w = scene.m_world;
	w.getSolverInfo().m_numIterations = 9;
	CHECK(w.addArticulation(tree).isOk());
	w.addRigidBody(&a,1,0); w.addRigidBody(&b,1,linkContact ? 0 : 2); w.addRigidBody(&ground,2,1);
	if (linkContact) CHECK(w.setLinkCollisionShape(tree,1,&sphere,1,2).isOk());
	btPhysXFixedConstraint joint(a,b,I,I);
	btPhysXFixedConstraint link(*w.getArticulationJointEndpoint(tree,1),a,I,I);
	btPoint2PointConstraint bullet(a,b,kZero,kZero);
	CHECK(w.addTgsConstraint(joint).isOk());
	CHECK(w.addTgsConstraint(link).isOk());
	if (mixed) w.addConstraint(&bullet);
	if (pcm) CHECK(w.getContactRouting().setSceneContactGeneration(true).isOk());
	CHECK(w.getContactRouting().setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk());
	CHECK(scene.step());
	std::cout << "rigid=" << w.getPreparedRigidJointRowCount() << " extended=" << w.getPreparedExtendedJointRowCount()
		<< " contact=" << w.getContactRouting().getPreparedNormalRowCount() << " bullet=" << w.getBulletJointRowCount()
		<< " sweeps=" << w.getTgsSweepCount() << " v=" << tree.getState().m_jointVelocity[0] << '\n';
	CHECK(w.getPreparedRigidJointRowCount() == 6 && w.getPreparedExtendedJointRowCount() == 6);
	CHECK(w.getContactRouting().getPreparedNormalRowCount() == 1 && w.getContactRouting().getStatus().isOk());
	CHECK(!w.getBulletContactRowCount() && (w.getBulletJointRowCount() > 0) == mixed);
	CHECK(w.getTgsSweepCount() == 9);
	// Independent scalar recurrence for three unit masses. A separated pair
	// can approach again in the velocity sweeps. Check the actual displacement,
	// all three velocities and momentum instead of assuming a final sign.
	btScalar v[] = {1,0,0}, x[] = {0,0,0};
	const int contact = linkContact ? 2 : 1;
	const btScalar h = kDt/6;
	btScalar normal = 0;
	for (int k=0; k<9; ++k)
	{
		const btScalar bias = k<6 ? 1/(btSqrt(btScalar(6))*h) : 0;
		if (mixed) v[0]=v[1]=(v[0]+v[1])/2;
		const btScalar rigidImpulse = (v[1]-v[0]+bias*(x[1]-x[0]))/2;
		v[0]+=rigidImpulse; v[1]-=rigidImpulse;
		const btScalar linkImpulse = (v[0]-v[2]+bias*(x[0]-x[2]))/btScalar(2.025);
		v[2]+=linkImpulse; v[0]-=linkImpulse;
		const btScalar separation = btScalar(-.02)-x[contact];
		const btScalar gap = k<6 ? separation : btMax(btScalar(0),separation);
		const btScalar impulse = btMax(-normal,(v[contact]-btScalar(.8)*gap/h)/(linkContact?btScalar(1.025):btScalar(1)));
		normal+=impulse; v[contact]-=impulse;
		if (k<6) for (int i=0; i<3; ++i) x[i]+=v[i]*h;
	}
	CHECK(near(tree.getState().m_jointVelocity[0],v[2]));
	CHECK(near(a.getLinearVelocity().x(),v[0]) && near(b.getLinearVelocity().x(),v[1]));
	CHECK(near(tree.getState().m_jointPosition[0],x[2]));
	CHECK(near(a.getCenterOfMassPosition().x(),x[0]) && near(b.getCenterOfMassPosition().x(),x[1]));
	CHECK(normal>0 && near(1-normal,v[0]+v[1]+v[2]));
	bool impulseMatched = false;
	for (int i=0; i<scene.m_dispatcher.getNumManifolds(); ++i)
	{
		auto* impulses = w.getContactRouting().getNormalImpulses(*scene.m_dispatcher.getManifoldByIndexInternal(i));
		if (impulses && impulses->size()==1 && near((*impulses)[0].m_impulse,normal)) impulseMatched=true;
	}
	CHECK(impulseMatched);
	if (pcm)
	{
		CHECK(!w.getContactRouting().getSceneFallbackPairCount());
		CHECK(w.getContactRouting().getPreparedFrictionRowCount() > 0);
		bool nativePoints = false;
		for (int i=0; i<scene.m_dispatcher.getNumManifolds(); ++i)
			if (w.getContactRouting().getSceneContactFrame(*scene.m_dispatcher.getManifoldByIndexInternal(i)))
				nativePoints = true;
		CHECK(nativePoints);
	}
	CHECK(w.setConstraintBackend(&joint,BT_CONSTRAINT_BACKEND_BULLET).isOk() && scene.step());
	CHECK(!w.getPreparedRigidJointRowCount() && w.getBulletJointRowCount() >= 6);
	CHECK(w.setConstraintBackend(&joint,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk() && scene.step());
	CHECK(w.getPreparedRigidJointRowCount() == 6);
	if (mixed) w.removeConstraint(&bullet);
	w.removeRigidBody(&a);
	CHECK(w.getNumTgsConstraints() == 0);
	w.removeRigidBody(&b); w.removeRigidBody(&ground);
	return true;
}
bool family(const std::string& name, const std::string& pair, bool mixed)
{
	btPhysXArticulation a,b;
	auto links = slider(1);
	if (pair == "same") { links.resize(3); links[2]=links[1]; }
	CHECK(a.initialize(91,true,links).isOk());
	auto start = a.getState(); start.m_jointVelocity[0] = 1;
	CHECK(a.setState(start).isOk());
	btSphereShape sphere(btScalar(.1));
	btRigidBody rigid(1,0,&sphere,one), extra(1,0,&sphere,one);
	Scene scene;
	auto& w = scene.m_world;
	CHECK(w.addArticulation(a).isOk());
	auto& first = *w.getArticulationJointEndpoint(a,1);
	btRigidBody* second = &btTypedConstraint::getFixedBody();
	if (pair=="same") second = w.getArticulationJointEndpoint(a,2);
	else if (pair=="cross")
	{
		CHECK(b.initialize(92,true,slider(1)).isOk() && w.addArticulation(b).isOk());
		second = w.getArticulationJointEndpoint(b,1);
	}
	else if (pair=="rigid")
	{
		w.addRigidBody(&rigid,1,0);
		second = &rigid;
	}
	std::unique_ptr<btTypedConstraint> joint;
	if (name=="distance") joint.reset(new btDistanceConstraint(first,*second,X*btScalar(.05),kZero));
	if (name=="fixed") joint.reset(new btPhysXFixedConstraint(first,*second,I,I));
	if (name=="spherical") joint.reset(new btPhysXSphericalConstraint(first,*second,I,I));
	if (name=="revolute") joint.reset(new btPhysXRevoluteConstraint(first,*second,I,I));
	if (name=="prismatic")
	{
		const btTransform frame(btQuaternion(btVector3(0,0,1),SIMD_HALF_PI));
		joint.reset(new btPhysXPrismaticConstraint(first,*second,frame,frame));
	}
	if (name=="d6") joint.reset(new btPhysXD6Constraint(first,*second,I,I));
	CHECK(joint && w.addTgsConstraint(*joint).isOk());
	std::unique_ptr<btMultiBodyPoint2Point> native;
	if (mixed)
	{
		w.addRigidBody(&extra,1,0);
		native.reset(new btMultiBodyPoint2Point(w.getArticulationView(a),0,&extra,kZero,kZero));
		w.addMultiBodyConstraint(native.get());
	}
	CHECK(scene.step());
	CHECK(w.getPreparedExtendedJointRowCount()>0 && (w.getBulletJointRowCount()>0)==mixed);
	CHECK(btFabs(joint->getPhysXTgsFeedback().m_linearImpulse.x())>btScalar(1e-4));
	CHECK(a.getState().m_jointVelocity[0]<btScalar(.99));
	if (mixed)
	{
		CHECK(extra.getLinearVelocity().x()>0);
		w.removeMultiBodyConstraint(native.get());
		w.removeRigidBody(&extra);
	}
	w.removeConstraint(joint.get());
	if (rigid.isInWorld()) w.removeRigidBody(&rigid);
	return true;
}

btPhysXArticulationLinkDesc hinge(bool unwrapped)
{
	btPhysXArticulationLinkDesc link;
	link.m_parentIndex = 0;
	link.m_jointType = unwrapped ? BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED : BT_CONSTRAINT_ART_REVOLUTE;
	link.m_motion[BT_CONSTRAINT_TWIST] = BT_CONSTRAINT_FREE;
	return link;
}

bool transmission(bool rack, const std::string& pair, bool mixed)
{
	btPhysXArticulation a,b;
	auto links = slider(1);
	links[1] = hinge(true);
	auto refs = slider(1);
	if (!rack) refs[1] = hinge(false);
	if (pair == "same") links.push_back(refs[1]);
	CHECK(a.initialize(77,true,links).isOk());
	auto start = a.getState();
	start.m_jointPosition[0]=btScalar(3.13);
	start.m_jointVelocity[0]=3;
	CHECK(a.setState(start).isOk());
	Scene scene;
	auto& w = scene.m_world;
	CHECK(w.addArticulation(a).isOk());
	auto& first = *w.getArticulationJointEndpoint(a,1);
	btSphereShape sphere(btScalar(.1));
	btRigidBody rigid(1,0,&sphere,one), extra(1,0,&sphere,one);
	btRigidBody* second = &rigid;
	std::unique_ptr<btTypedConstraint> ordinary;
	if (pair == "same") second = w.getArticulationJointEndpoint(a,2);
	else if (pair == "cross")
	{
		CHECK(b.initialize(88,true,refs).isOk() && w.addArticulation(b).isOk());
		second = w.getArticulationJointEndpoint(b,1);
	}
	else
	{
		w.addRigidBody(&rigid,1,0);
		if (rack) ordinary.reset(new btPhysXPrismaticConstraint(I,rigid,I));
		else ordinary.reset(new btPhysXRevoluteConstraint(I,rigid,I));
		CHECK(w.addTgsConstraint(*ordinary).isOk());
	}
	if (pair=="world") second=&btTypedConstraint::getFixedBody();
	btPhysXGearConstraint gear(first,*second,I,I);
	btPhysXRackAndPinionConstraint pinion(first,*second,I,I);
	btPhysXCouplingConstraint& joint = rack ? static_cast<btPhysXCouplingConstraint&>(pinion) : gear;
	const btPhysXCouplingCoordinate firstRef(77,1);
	const auto secondRef = ordinary ? btPhysXCouplingCoordinate(*ordinary,123) :
		btPhysXCouplingCoordinate(pair=="same"?77:88,pair=="same"?2:1);
	CHECK(w.bindCoupling(joint,firstRef,secondRef).isOk());
	CHECK(!w.bindCoupling(joint,btPhysXCouplingCoordinate(333,1),secondRef).isOk());
	CHECK(!w.bindCoupling(joint,btPhysXCouplingCoordinate(77,0),secondRef).isOk());
	if (rack) CHECK(!w.bindCoupling(joint,firstRef,firstRef).isOk());
	CHECK(joint.setRatio(btScalar(-1.25)).isOk());
	CHECK(w.addTgsConstraint(joint).isOk());
	std::unique_ptr<btMultiBodyConstraint> native;
	if (mixed)
	{
		native.reset(new btMultiBodyJointMotor(w.getArticulationView(a),0,btScalar(2),btScalar(.1)));
		w.addMultiBodyConstraint(native.get());
	}
	for (int k=0;k<6;++k)
	{
		CHECK(scene.step());
		CHECK(w.getPreparedExtendedJointRowCount()==1 && (w.getBulletJointRowCount()>0)==mixed);
		if (!k) CHECK(btFabs(joint.getPhysXTgsFeedback().m_angularImpulse.x())>btScalar(.01));
	}
	const btScalar va=a.getState().m_jointVelocity[0];
	const btScalar vb=ordinary ? (rack? rigid.getLinearVelocity().x():rigid.getAngularVelocity().x()) :
		(pair=="same" ? a.getState().m_jointVelocity[1] : b.getState().m_jointVelocity[0]);
	const btScalar error=rack ? va-joint.getRatio()*vb : va*joint.getRatio()+vb;
	std::cout<<"va="<<va<<" vb="<<vb<<" residual="<<error<<'\n';
	if (pair=="world") CHECK(btFabs(va)<btScalar(.002) && near(vb,0));
	else CHECK(btFabs(vb)>btScalar(.1) && btFabs(error)<btScalar(.002));
	// Move the coordinate across a wrap boundary, so phase loss cannot be
	// hidden by an already-converged gear/rack relation at the last pose.
	auto shifted=a.getState();
	shifted.m_jointPosition[0] += btScalar(2)*SIMD_PI+btScalar(.2);
	CHECK(a.setState(shifted).isOk());
	btPhysXTgsJointRows before,after;
	CHECK(joint.getPhysXTgsJointRows(before));
	CHECK(btFabs(before.m_rows[0].m_geometricError)>btScalar(.1));
	btAlignedObjectArray<unsigned char> bytes;
	CHECK(joint.saveCouplingPhase(bytes).isOk());
	CHECK(w.bindCoupling(joint,firstRef,secondRef).isOk());
	CHECK(joint.setRatio(9).isOk());
	bytes[9]^=1;
	CHECK(!joint.restoreCouplingPhase(bytes).isOk() && joint.getRatio()==9);
	bytes[9]^=1;
	CHECK(joint.restoreCouplingPhase(bytes).isOk() && joint.getRatio()==btScalar(-1.25));
	CHECK(joint.getPhysXTgsJointRows(after));
	CHECK(near(before.m_rows[0].m_geometricError,after.m_rows[0].m_geometricError));
	if (mixed) w.removeMultiBodyConstraint(native.get());
	w.removeConstraint(&joint);
	if (ordinary) { w.removeConstraint(ordinary.get()); w.removeRigidBody(&rigid); }
	return true;
}

bool rigidLimits()
{
	btSphereShape sphere(btScalar(.1));
	btRigidBody body(0,0,&sphere);
	CHECK(!body.setPhysXTgsDynamicMassProperties(-1,one));
	CHECK(body.setPhysXTgsDynamicMassProperties(0,btVector3(1,0,2)));
	CHECK(!body.isStaticObject() && !body.getInvMass());
	body.setLinearFactor(btVector3(1,0,1));
	body.setAngularFactor(btVector3(1,1,0));
	btPhysXTgsRigidBodySettings settings;
	settings.m_maxLinearVelocity=2;
	settings.m_maxAngularVelocity=1;
	settings.m_positionIterations=8;
	CHECK(body.setPhysXTgsRigidBodySettings(settings));
	Scene scene;
	auto& w=scene.m_world;
	w.addRigidBody(&body);
	body.setAngularVelocity(btVector3(10,0,0));
	body.setLinearVelocity(btVector3(4,1,0));
	btPhysXRevoluteConstraint joint(body,I,I);
	CHECK(w.addTgsConstraint(joint).isOk());
	CHECK(scene.step());
	std::cout<<"velocity="<<body.getLinearVelocity().x()<<" omega="<<body.getAngularVelocity().x()<<'\n';
	CHECK(w.getTgsSweepCount()==9 && near(body.getLinearVelocity().x(),2) && near(body.getLinearVelocity().y(),0));
	CHECK(near(body.getAngularVelocity().x(),1) && near(body.getCenterOfMassPosition().x(),2*kDt));
	w.removeConstraint(&joint);
	btPhysXFixedConstraint fixed(body,I,body.getCenterOfMassTransform());
	CHECK(w.addTgsConstraint(fixed).isOk() && scene.step());
	CHECK(near(body.getAngularVelocity().x(),0) && near(body.getLinearVelocity().x(),2));
	CHECK(btFabs(fixed.getPhysXTgsFeedback().m_angularImpulse.x())>btScalar(.9));
	w.removeRigidBody(&body);
	return true;
}

bool lockedContact()
{
	btSphereShape sphere(btScalar(.5));
	btRigidBody rigid(1,0,&sphere,one), ground(0,0,&sphere);
	rigid.setLinearFactor(btVector3(1,0,0));
	rigid.setAngularFactor(kZero);
	rigid.setLinearVelocity(btVector3(1,4,5));
	setRigidPose(ground,X*btScalar(.98));
	Scene scene;
	auto& w=scene.m_world;
	w.addRigidBody(&rigid); w.addRigidBody(&ground);
	CHECK(w.getContactRouting().setPairBackend(rigid,ground,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	CHECK(scene.step());
	CHECK(w.getContactRouting().getPreparedNormalRowCount()==1 && !w.getBulletContactRowCount());
	CHECK(rigid.getLinearVelocity().x()<=0 && near(rigid.getLinearVelocity().y(),0) && near(rigid.getLinearVelocity().z(),0));
	w.removeRigidBody(&rigid); w.removeRigidBody(&ground);
	return true;
}

bool bodyContract()
{
	btPhysXTgsRigidBody body;
	btPhysXTgsRigidBodyState state;
	state.m_linearVelocity = btVector3(3,4,5);
	state.m_angularVelocity = btVector3(3,4,5);
	state.m_linearMask = btVector3(1,0,1);
	state.m_angularMask = btVector3(0,1,1);
	state.m_inverseMass=0;
	state.m_inverseInertia=btVector3(1,2,0);
	state.m_settings.m_maxLinearVelocity=2;
	state.m_settings.m_maxAngularVelocity=3;
	btConstraintObjectRef id(12,BT_CONSTRAINT_RIGID_BODY);
	CHECK(body.initialize(4,id,BT_PHYSX_TGS_DYNAMIC,state).isOk());
	CHECK(near(body.getState().m_linearVelocity.length(),2) && body.getState().m_linearVelocity.y()==0);
	CHECK(body.getState().m_angularVelocity.x()==0 && body.getState().m_angularVelocity.z()==0);
	btPhysXTgsEndpoint endpoints[]={btPhysXTgsEndpoint(body),btPhysXTgsEndpoint::world()};
	btSpatialForceVector j[]={endpoints[0].solverJacobian(btSpatialForceVector(one,one)),btSpatialForceVector()};
	btSpatialMotionVector dv[2];
	btScalar response;
	const btScalar scale[]={1,1};
	CHECK(btPhysXTgsEndpoint::computePairResponse(endpoints,j,scale,scale,false,dv,response).isOk());
	CHECK(near(response,2) && dv[0].getLinear().length2()==0);
	btPhysXTgsEndpointState snapshot;
	CHECK(!endpoints[0].read(5,btPhysXTgsStep(kDt,4,1),-1,snapshot).isOk());
	CHECK(body.advance(kDt).isOk() && near(body.getState().m_pose.getOrigin().length(),2*kDt));
	state.m_settings.m_positionIterations=256;
	CHECK(!body.initialize(4,id,BT_PHYSX_TGS_DYNAMIC,state).isOk());
	return true;
}
}
int main(int argc,char** argv)
{
	const std::string mode = argc > 1 ? argv[1] : "";
	if (mode == "rigid_limits") return rigidLimits()?0:1;
	if (mode == "locked_contact") return lockedContact()?0:1;
	if (mode == "body") return bodyContract()?0:1;
	if (argc == 4)
	{
		const bool mixed = std::string(argv[3]) == "mixed";
		if (mode=="gear" || mode=="rack") return transmission(mode=="rack",argv[2],mixed)?0:1;
		return family(mode,argv[2],mixed)?0:1;
	}
	if (mode == "row_modes") return rowModes()?0:1;
	if (mode == "raw") return raw() ? 0 : 1;
	if (mode == "full" || mode == "mixed" || mode.find("pcm_")==0)
		return unified(mode.find("mixed")!=std::string::npos, mode.find("pcm_")==0, mode.find("link")!=std::string::npos) ? 0 : 1;
	return fixed(mode) ? 0 : 1;
}
