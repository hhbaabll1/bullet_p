/* One scene definition, two project routes and an optional SDK adapter. */
#include "three_path_fixture.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "articulation_hybrid_fixture.h"
#include "articulation_state_fixture.h"
#include "../PhysXContact/contact_acceptance_fixture.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h"
#include "BulletDynamics/ConstraintSolver/btDistanceConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXSphericalConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h"
#include <algorithm>
#include <cmath>
#include <memory>
#include <limits>

namespace ThreePath
{
namespace
{
const btVector3 X(1,0,0), zero(0,0,0), unit(1,1,1);
const btTransform identity=btTransform::getIdentity();
}

bool Spec::init(const std::string& mode)
{
	name=mode;
	complex=name.find("cx_")==0;
	if (complex)
	{
		loop=name=="cx_loop_same" || name=="cx_loop_long" || name=="cx_loop_cross";
		cross=name=="cx_loop_cross" || name=="cx_cycle";
		loop=loop || cross;
		changing=name=="cx_handoff";
		stop=name=="cx_limit_hit";
		restart=name=="cx_restore";
		if (loop) frames=name=="cx_loop_long"?4096:name=="cx_cycle"?1152:512;
		else if (changing) frames=640;
		else if (stop) { frames=192; gap=0; launch=btScalar(.25); }
		else if (restart) frames=384;
		else if (name=="cx_patch" || name=="cx_twist")
		{
			frames=512;
			friction=btScalar(.75);
			twist=name=="cx_twist" ? btScalar(1)/16 : 0;
			spin=twist ? X*2 : btVector3(0,0,1);
		}
		else if (name=="cx_ccd_repeat") { probes=1; passes=3; }
		else if (name=="cx_ccd_links" || name=="cx_ccd_stagger") { probes=2; passes=1; }
		else ACCEPT(false);
	}
	rigid=name.find("rigid_")==0;
	gear=name=="gear";
	rack=name=="rack";
	pair=changing || stop || name=="pair" || name=="pair_last" || name=="switch";
	fixed=name!="floating";
	kind=rigid ? name.substr(6) : name;
	if (kind!="fixed" && kind!="distance" && kind!="revolute" && kind!="prismatic" && kind!="spherical" && kind!="d6")
	{
		ACCEPT(!rigid && (complex || gear || rack || pair || !fixed || name=="impact" || name=="patch" || name=="twist" ||
			name=="soft_force" || name=="soft_accel" || name=="legacy" || name=="substeps" || name=="mimic" ||
			name=="fixed_tendon" || name=="spatial_tendon" || name=="limit" || name=="friction" ||
			name=="tree_fixed" || name=="tree_ball" || name=="acceleration"));
		kind="fixed";
	}
	if (kind=="prismatic") first=second=btTransform(btQuaternion(btVector3(0,0,1),SIMD_HALF_PI));
	// A tensile distance row with a positive X arm is active when the
	// driven endpoint pulls away from the other endpoint.
	if (kind=="distance") first.setOrigin(X*btScalar(.125));
	if (pair) start=X*(2*radius+(stop?btScalar(1)/256:0));
	if (name=="fixed") spin=X;
	if (name=="impact") { speed=2; gap=btScalar(.125); }
	if (name=="patch" || name=="twist")
	{
		friction=btScalar(.5);
		twist=name=="twist" ? btScalar(1)/16 : 0;
		spin=twist ? X*4 : btVector3(0,0,3);
	}
	if (name=="soft_force" || name=="soft_accel") { stiffness=1024; damping=64; }
	if (name=="switch") frames=128;
	// Also restart the project at an active friction anchor. The SDK exposes
	// its reduced coordinates but no public PATCH history import.
	if (name=="cx_patch") restart=true;
	wall=start+X*(2*radius+gap);
	input.m_positionIterations=positions;
	input.m_velocityIterations=velocities;
	input.m_enableSolverResidualReporting=true;
	input.m_externalForcesEveryPositionIteration=name=="substeps";
	links=ArticulationStateFixture::slider(2);
	links[0].m_mass=4;
	if (name=="limit" || stop)
	{
		links[1].m_motion[BT_CONSTRAINT_X]=BT_CONSTRAINT_LIMITED;
		speed=-1;
	}
	if (name=="tree_fixed" || name=="tree_ball")
	{
		btPhysXArticulationLinkDesc child;
		child.m_parentIndex=1;
		if (name=="tree_ball")
		{
			child.m_jointType=BT_CONSTRAINT_ART_SPHERICAL;
			child.m_motion[BT_CONSTRAINT_TWIST]=BT_CONSTRAINT_FREE;
			child.m_motion[BT_CONSTRAINT_SWING1]=BT_CONSTRAINT_FREE;
			child.m_motion[BT_CONSTRAINT_SWING2]=BT_CONSTRAINT_FREE;
		}
		links.push_back(child);
		tip=2;
	}
	if (gear || rack)
	{
		btPhysXArticulationLinkDesc rotor;
		rotor.m_jointType=BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED;
		rotor.m_parentIndex=gear?1:0;
		rotor.m_motion[BT_CONSTRAINT_TWIST]=BT_CONSTRAINT_FREE;
		links.push_back(rotor);
		if (gear)
		{
			rotor.m_jointType=BT_CONSTRAINT_ART_REVOLUTE;
			links.push_back(rotor);
			tip=3;
		}
	}
	if (name=="mimic" || name=="fixed_tendon" || name=="spatial_tendon")
	{
		auto follower=links[1];
		follower.m_parentIndex=name=="fixed_tendon"?1:0;
		follower.m_parentPose.setOrigin(X);
		links.push_back(follower);
	}
	if (cross)
	{
		peerInput=input;
		peerInput.m_armature.push_back(btScalar(.125));
		ACCEPT_STATUS(peer.initialize(18,true,links));
		btPhysXArticulationJointParameters passive;
		passive.m_frictionCoefficient=0;
		ACCEPT_STATUS(peer.setJointParameters(1,passive));
	}
	else if (loop) { const auto passive=links[1]; links.push_back(passive); }
	if (probes==2)
		for (int k=0;k<2;++k)
		{
			auto slider=links[1];
			slider.m_parentPose.setOrigin(probeStart(k));
			links.push_back(slider);
		}
	ACCEPT_STATUS(initial.initialize(17,fixed,links));
	auto state=initial.getState();
	state.m_jointVelocity[0]=speed;
	if (probes==2) state.m_jointVelocity[1]=state.m_jointVelocity[2]=probeSpeed();
	if (name=="tree_ball") state.m_jointVelocity[1]=btScalar(.5);
	if (gear || rack) state.m_jointVelocity[1]=gear ? btScalar(.7) : -1;
	ACCEPT_STATUS(initial.setState(state));
	for (int i=1;i<links.size();++i)
	{
		btPhysXArticulationJointParameters p;
		p.m_frictionCoefficient=0;
		if (!initial.getInboundJoint(i)->m_dofCount) continue;
		if (i==1)
		{
			auto& axis=p.m_axes[BT_CONSTRAINT_X];
			axis.m_driveType=name=="acceleration" ? BT_PHYSX_ART_DRIVE_ACCELERATION : BT_PHYSX_ART_DRIVE_FORCE;
			if (name=="limit" || stop) { axis.m_lower=0; axis.m_upper=1; }
			if (name=="friction")
			{
				axis.m_staticFrictionEffort=1;
				axis.m_dynamicFrictionEffort=btScalar(.75);
				axis.m_viscousFrictionCoefficient=btScalar(.5);
			}
			axis.m_targetVelocity=btScalar(.625);
			axis.m_damping=24;
			axis.m_maxForce=60;
		}
		ACCEPT_STATUS(initial.setJointParameters(i,p));
		for (int k=0;k<initial.getInboundJoint(i)->m_dofCount;++k) input.m_armature.push_back(probes==2 && i>=2 ? 0 : btScalar(.125));
	}
	btPhysXArticulationCouplings couplings;
	if (name=="mimic")
	{
		auto& mimic=couplings.m_mimicJoints.expand();
		mimic.m_a=btPhysXArticulationAxisRef(1,BT_CONSTRAINT_X);
		mimic.m_b=btPhysXArticulationAxisRef(2,BT_CONSTRAINT_X);
		mimic.m_ratio=-2;
		mimic.m_naturalFrequency=20;
		mimic.m_dampingRatio=1;
	}
	if (name=="fixed_tendon")
	{
		couplings.m_fixedTendons.emplace_back();
		auto& t=couplings.m_fixedTendons.back();
		t.m_spring.m_stiffness=32;
		t.m_spring.m_damping=2;
		t.m_spring.m_offset=btScalar(.125);
		t.m_joints.resize(2);
		for (int i=0;i<2;++i)
		{
			t.m_joints[i].m_parent=i-1;
			t.m_joints[i].m_joint=btPhysXArticulationAxisRef(i+1,BT_CONSTRAINT_X);
			t.m_joints[i].m_coefficient=1;
			t.m_joints[i].m_recipCoefficient=1;
		}
	}
	if (name=="spatial_tendon")
	{
		couplings.m_spatialTendons.emplace_back();
		auto& t=couplings.m_spatialTendons.back();
		t.m_spring.m_stiffness=16;
		t.m_spring.m_damping=1;
		t.m_attachments.resize(2);
		for (int i=0;i<2;++i)
		{
			t.m_attachments[i].m_parent=i-1;
			t.m_attachments[i].m_link=i+1;
			t.m_attachments[i].m_coefficient=1;
		}
		t.m_attachments[1].m_length.m_restLength=btScalar(.875);
	}
	if (!couplings.empty()) ACCEPT_STATUS(initial.setCouplings(couplings));
	return true;
}

// Switching changes ownership only. Bodies, anchors, goals and clock survive.
bool Spec::bulletJoint(int frame) const
{
	if (changing) return (frame/64)%2==0;
	return !pair || (name=="switch" && (frame<frames/2 || frame>=frames*3/4));
}
bool Spec::bulletPair(int frame) const
{
	if (changing) return !bulletJoint(frame);
	return pair && (name!="switch" || (frame>=frames/2 && frame<frames*3/4));
}
btScalar Spec::load(int frame) const
{
	// Eight detach/impact cycles followed by one full settling interval.
	if (name=="cx_cycle") return frame<1024 && frame%128>=64 && frame%128<80 ? btScalar(-30) : btScalar(3);
	if (complex && (changing || loop || name=="cx_restore")) return btScalar(1+(frame/32)%4);
	return frame>=frames*3/8 && frame<frames*5/8 ? btScalar(3) : btScalar(0);
}

btScalar Spec::torque(int frame) const
{
	if (!complex || !friction || frame<64) return 0;
	// Alternate stick and slip under load, reversing the torque each cycle.
	const int phase=(frame-64)%128;
	return btScalar(phase<64 ? 1 : -1)*btScalar(phase%64<8 ? (twist ? 2 : 6) : .125);
}
btVector3 Spec::probeStart(int slot) const
{
	return btVector3(name=="cx_ccd_stagger" && slot ? -1.5 : -1.25,3+slot*3,0);
}
btScalar Spec::probeSpeed() const { return probes==1 ? 704 : 256; }

namespace
{
std::unique_ptr<btTypedConstraint> family(const Spec& s,btRigidBody& a,btRigidBody& b)
{
	std::unique_ptr<btTypedConstraint> row;
	if (s.kind=="distance")
	{
		auto* d=new btDistanceConstraint(a,b,s.first.getOrigin(),s.second.getOrigin());
		row.reset(d);
		btDistanceConstraintParameters settings;
		settings.m_maxDistance=s.first.getOrigin().x();
		settings.m_tolerance=0;
		if (!d->setParameters(settings).isOk()) row.reset();
	}
	else if (s.kind=="fixed") row.reset(new btPhysXFixedConstraint(a,b,s.first,s.second));
	else if (s.kind=="spherical") row.reset(new btPhysXSphericalConstraint(a,b,s.first,s.second));
	else if (s.kind=="prismatic") row.reset(new btPhysXPrismaticConstraint(a,b,s.first,s.second));
	else if (s.kind=="revolute") row.reset(new btPhysXRevoluteConstraint(a,b,s.first,s.second));
	else if (s.kind=="d6") row.reset(new btPhysXD6Constraint(a,b,s.first,s.second));
	return row;
}

#include "complex_path_fixture.inl"

bool project(const Spec& s,Route route,Trace& history,RestartState* checkpoint=nullptr)
{
	using namespace ContactAcceptance;
	const int begin=int(history.size());
	btPhysXArticulation tree(s.initial);
	if (begin)
	{
		ACCEPT(s.restart && checkpoint && checkpoint->tree.size() && begin==s.frames/2);
		ACCEPT_STATUS(tree.readBinary(&checkpoint->tree[0],checkpoint->tree.size()));
		ACCEPT(tree.getId()==s.initial.getId() && tree.getDofCount()==s.dofs());
		for (int i=0;i<s.dofs();++i)
			ACCEPT(tree.getState().m_jointPosition[i]==history.back().q[i] &&
				tree.getState().m_jointVelocity[i]==history.back().qd[i]);
	}
	btPhysXArticulation peer(s.peer);
	SweepProbes probes;
	btPhysXArticulationCache cache;
	ACCEPT_STATUS(tree.createCache(cache));
	btSphereShape sphere(s.radius);
	btRigidBody a(s.massA,nullptr,&sphere,unit),b(s.massB,nullptr,&sphere,unit),wall(0,nullptr,&sphere);
	std::unique_ptr<btTypedConstraint> test,bridge,closure;
	std::unique_ptr<btPhysXCouplingConstraint> coupling;
	std::unique_ptr<btMultiBodyPoint2Point> mb;
	btPoint2PointConstraint point(a,b,zero,zero);
	btJointFeedback reaction{};
	point.setJointFeedback(&reaction);
	ArticulationHybridFixture::Scene scene;
	auto& w=scene.m_world;
	auto& r=w.getContactRouting();
	btPhysXCpuSceneSettings cpu;
	cpu.m_enabled=true;
	cpu.m_enableSolverResidualReporting=true;
	cpu.m_externalForcesEveryIteration=s.input.m_externalForcesEveryPositionIteration;
	cpu.m_solveArticulationContactLast=s.name=="pair_last";
	ACCEPT_STATUS(r.setCpuSceneSettings(cpu));
	btPhysXContactSceneParameters settings;
	settings.m_narrowPhase.m_enablePcm=s.name!="legacy";
	if (s.passes)
	{
		settings.m_enableCcd=true;
		settings.m_ccdMaxPasses=s.passes;
		settings.m_ccdPairFlags=BT_PHYSX_SCENE_DETECT_CCD;
	}
	ACCEPT_STATUS(r.setSceneContactGeneration(true,settings));
	ACCEPT_STATUS(r.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true));
	ACCEPT_STATUS(w.setContactTgsIterations(s.positions,s.velocities));
	w.getSolverInfo().m_numIterations=s.positions+s.velocities;
	w.getSolverInfo().m_erp=btScalar(.2);
	w.getSolverInfo().m_erp2=btScalar(.2);
	ACCEPT_STATUS(w.addArticulation(tree,s.input));
	auto* tip=w.getArticulationJointEndpoint(tree,s.tip);
	ACCEPT(tip);
	if (s.cross) ACCEPT_STATUS(w.addArticulation(peer,s.peerInput));
	btRigidBody* follower=nullptr;
	if (s.loop)
	{
		follower=s.cross ? w.getArticulationJointEndpoint(peer,1) : w.getArticulationJointEndpoint(tree,2);
		ACCEPT(follower);
		closure.reset(new btPhysXSphericalConstraint(*tip,*follower,identity,identity));
		ACCEPT_STATUS(w.addTgsConstraint(*closure));
	}
	if (s.pair) ACCEPT_STATUS(w.setLinkCollisionShape(tree,s.tip,&sphere,1,2));
	btPhysXTgsRigidBodySettings body;
	body.m_positionIterations=s.positions;
	body.m_velocityIterations=s.velocities;
	for (auto* actor : {&a,&b})
	{
		actor->setCenterOfMassTransform(at(s.start));
		actor->setActivationState(DISABLE_DEACTIVATION);
		ACCEPT(actor->setPhysXTgsRigidBodySettings(body));
	}
	b.setAngularVelocity(s.spin);
	b.setLinearVelocity(X*s.launch);
	if (begin)
	{
		const Sample& f=history.back();
		a.setCenterOfMassTransform(checkpoint->a);
		b.setCenterOfMassTransform(checkpoint->b);
		a.setLinearVelocity(f.va); b.setLinearVelocity(f.vb);
		a.setAngularVelocity(f.wa); b.setAngularVelocity(f.wb);
	}
	wall.setCenterOfMassTransform(at(s.wall));
	w.addRigidBody(&a,2,s.pair?1:0);
	w.addRigidBody(&b,4,8);
	w.addRigidBody(&wall,8,4);
	ACCEPT(probes.add(s,w,tree));
	btPhysXContactSceneShapeSettings material;
	material.m_endpoint.m_contactOffset=btScalar(.02);
	material.m_endpoint.m_torsionalPatchRadius=s.twist;
	material.m_endpoint.m_minTorsionalPatchRadius=s.twist;
	material.m_material.m_values.m_staticFriction=material.m_material.m_values.m_dynamicFriction=s.friction;
	material.m_material.m_values.m_restitution=-s.stiffness;
	material.m_material.m_values.m_damping=s.damping;
	if (s.name=="soft_accel") material.m_material.m_values.m_flags=BT_PHYSX_CONTACT_ACCELERATION_SPRING;
	for (auto* actor : {&a,&b,&wall})
	{
		actor->setFriction(s.friction);
		ACCEPT_STATUS(r.setSceneShapeSettings(*actor,material));
	}
	auto* collider=w.getLinkCollider(tree,s.tip);
	if (s.pair) { ACCEPT(collider); ACCEPT_STATUS(r.setSceneShapeSettings(*collider,material)); }
	if (!s.pair)
	{
		test=s.rigid ? family(s,a,b) : family(s,*tip,a);
		ACCEPT(test);
		ACCEPT_STATUS(w.addTgsConstraint(*test));
	}
	if (s.gear || s.rack)
	{
		auto& rotor=*w.getArticulationJointEndpoint(tree,2);
		if (s.gear) coupling.reset(new btPhysXGearConstraint(rotor,*tip,identity,identity));
		else coupling.reset(new btPhysXRackAndPinionConstraint(rotor,*tip,identity,identity));
		ACCEPT_STATUS(w.bindCoupling(*coupling,btPhysXCouplingCoordinate(17,2),btPhysXCouplingCoordinate(17,s.tip)));
		ACCEPT_STATUS(coupling->setRatio(s.ratio));
		ACCEPT_STATUS(w.addTgsConstraint(*coupling));
	}
	if (s.rigid)
	{
		mb.reset(new btMultiBodyPoint2Point(w.getArticulationView(tree),s.tip-1,&a,zero,zero));
		bridge.reset(new btPhysXSphericalConstraint(*tip,a,identity,identity));
	}
	else bridge.reset(new btPhysXSphericalConstraint(a,b,identity,identity));
	bool bullet=false,bulletContact=false;
	for (int frame=begin;frame<s.frames;++frame)
	{
		const bool next=route==Mixed && s.bulletJoint(frame);
		if (frame==begin || next!=bullet)
		{
			if (frame!=begin)
			{
				if (!bullet) w.removeConstraint(bridge.get());
				else if (mb) w.removeMultiBodyConstraint(mb.get());
				else w.removeConstraint(&point);
			}
			bullet=next;
			if (!bullet) { ACCEPT_STATUS(w.addTgsConstraint(*bridge)); }
			else if (mb) w.addMultiBodyConstraint(mb.get());
			else w.addConstraint(&point);
		}
		const bool routed=route==Mixed && s.bulletPair(frame);
		if (frame==begin || routed!=bulletContact)
		{
			bulletContact=routed;
			ACCEPT(setBackend(r,b,wall,!bulletContact));
		}
		ACCEPT((r.getPairBackend(b,wall)==BT_CONSTRAINT_BACKEND_BULLET)==bulletContact);
		if (begin && frame==begin)
		{
			w.performDiscreteCollisionDetection();
			btPersistentManifold* marker=nullptr;
			for (int i=0;i<scene.m_dispatcher.getNumManifolds();++i)
			{
				auto* m=scene.m_dispatcher.getManifoldByIndexInternal(i);
				if (m->getBody0()==&wall || m->getBody1()==&wall) marker=m;
			}
			ACCEPT(marker && !r.restoreScenePatchCache(*marker,btPhysXContactPatchCache()).isOk());
			ACCEPT_STATUS(r.restoreScenePatchCache(*marker,checkpoint->patches));
		}
		b.applyCentralForce(X*s.load(frame));
		if (s.torque(frame)) b.applyTorque((s.twist ? X : btVector3(0,0,1))*s.torque(frame));
		ACCEPT(w.stepSimulation(s.dt,0)==1);
		ACCEPT_STATUS(w.getArticulationStatus());
		ACCEPT_STATUS(r.getStatus());
		ACCEPT_STATUS(tree.copyInternalStateToCache(cache));
		Sample f;
		for (int i=0;i<tree.getDofCount();++i)
		{
			f.q.push_back(cache.m_jointPosition[i]);
			f.qd.push_back(cache.m_jointVelocity[i]);
		}
		if (s.cross)
		{
			f.q.push_back(peer.getState().m_jointPosition[0]);
			f.qd.push_back(peer.getState().m_jointVelocity[0]);
			f.peerResidual=peer.getSolverResidual().m_position.rms();
		}
		if (closure)
		{
			f.closure=closure->getPhysXTgsFeedback().m_linearImpulse.length();
			const auto* link=s.cross ? peer.getLinkState(1) : tree.getLinkState(2);
			f.loopGap=(link->m_actorWorld.getOrigin()-tree.getLinkState(s.tip)->m_actorWorld.getOrigin()).length();
		}
		ACCEPT(probes.sample(s,w,tree,f));
		f.root=cache.m_rootLinkData.m_transform.getOrigin();
		f.rootV=cache.m_rootLinkData.m_worldLinVel;
		f.tip=tree.getLinkState(s.tip)->m_actorWorld.getOrigin();
		f.tipV=cache.m_linkVelocity[s.tip].getLinear();
		f.acceleration=cache.m_linkAcceleration[s.tip].getLinear().x();
		f.residual=tree.getSolverResidual().m_position.rms();
		f.treeRows=int(tree.getSolverResidual().m_position.m_count);
		f.a=a.getCenterOfMassPosition(); f.b=b.getCenterOfMassPosition();
		f.va=a.getLinearVelocity(); f.vb=b.getLinearVelocity();
		f.wa=a.getAngularVelocity(); f.wb=b.getAngularVelocity();
		f.ra=a.getOrientation(); f.rb=b.getOrientation();
		f.bridge=bullet ? (mb ? btFabs(mb->getAppliedImpulse(0)) : reaction.m_appliedForceBodyA.length()*s.dt)
			: bridge->getPhysXTgsFeedback().m_linearImpulse.length();
		if (test) f.other=test->getPhysXTgsFeedback().m_linearImpulse.length();
		if (coupling) f.coupling=btFabs(coupling->getPhysXTgsFeedback().m_angularImpulse.x());
		Contact end,link;
		ACCEPT(observe(r,scene.m_dispatcher,b,wall,end));
		if (s.pair) ACCEPT(observe(r,scene.m_dispatcher,*collider,a,link));
		f.points=end.points; f.linkPoints=link.points;
		f.normal=end.normal; f.linkNormal=link.normal;
		f.anchors=end.anchors;
		if (s.complex && end.frame)
		{
			ACCEPT(!end.frame->m_input.m_disableStrongFriction);
			const auto* impulses=r.getFrictionImpulses(*end.marker);
			ACCEPT(impulses && impulses->size()==end.anchors);
			for (int i=0;i<impulses->size();++i) f.reused+=(*impulses)[i].m_reusedAnchor;
		}
		f.tangent=end.tangent.length(); f.torsion=end.torsion;
		f.bulletJ=w.getBulletJointRowCount(); f.bulletC=w.getBulletContactRowCount();
		f.rigid=w.getPreparedRigidJointRowCount(); f.extended=w.getPreparedExtendedJointRowCount();
		f.normalRows=r.getPreparedNormalRowCount(); f.frictionRows=r.getPreparedFrictionRowCount();
		f.twistRows=r.getPreparedTorsionalRowCount(); f.fallback=r.getSceneFallbackPairCount();
		f.sweeps=w.getTgsSweepCount();
		const auto& stats=r.getCpuScene().statistics();
		f.positions=stats.m_maxPositionIterations; f.velocities=stats.m_maxVelocityIterations; f.islands=stats.m_islands;
		f.jointSweeps=stats.m_jointSweeps;
		f.contactSweeps=stats.m_contactSweeps;
		const auto narrow=r.getSceneNarrowPhaseStatistics();
		if (s.name=="legacy" && f.normalRows) ACCEPT(narrow.m_legacyPairs && !narrow.m_pcmPairs);
		if (s.name!="legacy") ACCEPT(!narrow.m_legacyPairs);
		int probeRows=0;
		for (int k=0;k<s.probes;++k)
			for (auto* barrier:{&probes.right,&probes.left})
			{
				Contact hit;
				ACCEPT(observe(r,scene.m_dispatcher,*probes.actor[k],*barrier,hit));
				ACCEPT(!hit.bulletPoints);
				probeRows+=hit.tgsRows;
			}
		ACCEPT(end.tgsRows+link.tgsRows+probeRows==f.normalRows && !link.bulletPoints);
		ACCEPT(!end.points || (end.bulletPoints>0)==bulletContact);
		history.push_back(f);
		if (checkpoint && !begin && frame+1==s.frames/2)
		{
			ACCEPT_STATUS(tree.writeBinary(checkpoint->tree));
			checkpoint->a=a.getCenterOfMassTransform();
			checkpoint->b=b.getCenterOfMassTransform();
			ACCEPT(end.marker);
			ACCEPT_STATUS(r.saveScenePatchCache(*end.marker,checkpoint->patches));
			ACCEPT(!r.restoreScenePatchCache(*end.marker,checkpoint->patches).isOk());
		}
	}
	if (!bullet) w.removeConstraint(bridge.get());
	else if (mb) w.removeMultiBodyConstraint(mb.get());
	else w.removeConstraint(&point);
	if (closure) w.removeConstraint(closure.get());
	if (test) w.removeConstraint(test.get());
	if (coupling) w.removeConstraint(coupling.get());
	probes.remove(s,w);
	if (s.cross) ACCEPT_STATUS(w.removeArticulation(peer));
	w.removeRigidBody(&a); w.removeRigidBody(&b); w.removeRigidBody(&wall);
	ACCEPT_STATUS(w.removeArticulation(tree));
	return true;
}

// Use both quaternion representatives. acos(dot) loses resolution at small
// angles in a single-precision build.
double rotationError(const btQuaternion& a,const btQuaternion& b)
{
	return btMin((a-b).length(),(a+b).length());
}

struct Peaks
{
	double position=0, rotation=0, speed=0, spin=0, impulse=0, feedback=0;
	double acceleration=0, residual=0, velocitySquares=0,normalSquares=0;
	double normalTotal=0,linkTotal=0,bridgeTotal=0;
	int first=-1, contactFrames=0, shared=0;
};

// Physical witnesses in addition to the common routing and numerical gates.
// Never use the dynamic backend counters for the SDK route.
bool auditComplex(const Spec& s,Route route,const Trace& trace)
{
	const bool local=route!=Reference;
	double closure=0,gap=0,tail=0,cacheDelta=0;
	int reused=0,loaded=0,hits=0,episodes=0;
	for (int i=0;i<s.frames;++i)
	{
		const auto& f=trace[i];
		if (f.normal>1e-6 && (!i || trace[i-1].normal<=1e-6)) ++episodes;
		if (s.loop)
		{
			ACCEPT(std::isfinite(f.closure) && f.closure>=0 && std::isfinite(f.loopGap) &&
				std::isfinite(f.peerResidual) && f.peerResidual>=0);
			if (local) ACCEPT(f.extended>=6);
			closure+=f.closure;
			gap=std::max(gap,f.loopGap);
			if (i>=s.frames-128) tail=std::max(tail,f.loopGap);
		}
		if (s.changing && route==Mixed)
		{
			if (f.normal>1e-6 && f.linkNormal>1e-6 && f.bridge>1e-6 &&
				(s.bulletJoint(i) ? f.bulletJ>0 && !f.bulletC : f.bulletC>0 && !f.bulletJ)) ++loaded;
			if (i%64==63) { ACCEPT(loaded>0); loaded=0; }
		}
		if (s.friction && local)
		{
			ACCEPT(f.reused>=0 && f.reused<=f.anchors && (i || !f.reused));
			if (f.reused && f.normal>1e-6) ++reused;
		}
		if (s.stop && !i)
		{
			// On the first step the wall and lower stop both react. Even
			// maximum positive motor effort cannot explain the momentum gain.
			const double motor=s.initial.getJointParameters(1)->m_axes[BT_CONSTRAINT_X].m_maxForce*s.dt;
			const double lower=(s.links[1].m_mass+s.input.m_armature[0])*(f.qd[0]-s.speed)
				+s.massA*f.va.x()+s.massB*(f.vb.x()-s.launch)+f.normal-s.load(i)*s.dt-motor;
			ACCEPT(lower>.1 && f.normal>.1 && f.q[0]>-1e-5 && f.qd[0]>-1e-4);
		}
		for (int j=0;j<s.probes;++j)
		{
			const auto& p=f.probe[j];
			ACCEPT(std::isfinite(p.x) && std::isfinite(p.v) && std::isfinite(p.impulse));
			hits+=p.hits;
			if (s.probes==1)
			{
				ACCEPT(p.hits==s.passes && std::abs(p.impulse-2*s.passes*s.probeSpeed())<.005);
				ACCEPT(std::abs(p.x-(i%2 ? -2.25 : -.25))<1e-4 &&
					std::abs(p.v-(i%2 ? 1 : -1)*s.probeSpeed())<.002);
			}
			else
			{
				ACCEPT(p.hits==int(i==1) && std::abs(p.impulse-(i==1?200.:0.))<.005);
				if (i>=1) ACCEPT(std::abs(p.x+.25)<1e-4 && std::abs(p.v)<.002);
				const double dx=std::abs(f.q[j+1]+s.probeStart(j).x()-p.x);
				const double dv=std::abs(f.qd[j+1]-p.v);
				cacheDelta=std::max(cacheDelta,std::max(dx,dv));
				if (local) ACCEPT(dx<1e-5 && dv<1e-5);
			}
		}
	}
	if (s.name=="cx_cycle")
	{
		ACCEPT(episodes>=9);
		for (int start=0;start<1024;start+=128)
		{
			bool open=false,reloaded=false;
			for (int i=start+64;i<start+128;++i)
			{
				if (trace[i].normal<=1e-6 && (s.wall-trace[i].b).length()>2*s.radius+.001) open=true;
				if (open && trace[i].normal>1e-6) reloaded=true;
			}
			ACCEPT(reloaded);
		}
	}
	if (s.loop) ACCEPT(closure>.01 && gap<.001 && tail<.0001);
	if (s.friction && local) ACCEPT(reused>8);
	std::cout<<"complex "<<s.name<<" "<<route<<" closure="<<closure<<" gap="<<gap
		<<" tail="<<tail<<" reused="<<reused<<" hits="<<hits<<" cache_delta="<<cacheDelta<<std::endl;
	return true;
}

bool audit(const Spec& s,Route route,const Trace& t,Peaks& p)
{
	ACCEPT(int(t.size())==s.frames);
	const bool port=route!=Reference;
	double coupling=0,other=0,friction=0,twist=0,travel=0,spinLoss=0;
	double maxGap=0,penetration=0,drive=0;
	int bulletContacts=0,bulletJoints=0;
	int handoff[3]={0,0,0};
	double maxMomentumError=0;
	double clockDrift=0;
	for (int i=0;i<s.frames;++i)
	{
		const auto& f=t[i];
		const bool bj=route==Mixed && s.bulletJoint(i), bc=route==Mixed && s.bulletPair(i);
		ACCEPT(int(f.q.size())==s.dofs() && f.q.size()==f.qd.size());
		for (size_t d=0;d<f.q.size();++d)
		{
			ACCEPT(std::isfinite(f.q[d]) && std::isfinite(f.qd[d]));
			if (d) travel=std::max(travel,std::abs(f.q[d]));
		}
		for (const auto& v : {f.root,f.rootV,f.tip,f.tipV,f.a,f.b,f.va,f.vb,f.wa,f.wb})
			ACCEPT(btConstraintVectorFinite(v));
		for (double v : {f.normal,f.linkNormal,f.bridge,f.other,f.coupling,f.tangent,f.torsion,f.residual})
			ACCEPT(std::isfinite(v) && v>=0);
		ACCEPT(std::isfinite(f.acceleration) && std::abs(f.ra.length2()-1)<1e-4 && std::abs(f.rb.length2()-1)<1e-4);
		if (port)
		{
			ACCEPT(!f.fallback && f.sweeps==s.positions+s.velocities);
			const int jointBlocks=int(!s.pair)+int(!bj)+int(s.gear || s.rack)+int(s.loop);
			ACCEPT(f.jointSweeps==jointBlocks*f.sweeps);
			ACCEPT(f.contactSweeps==f.normalRows*f.sweeps);
			ACCEPT(f.positions==s.positions && f.velocities==s.velocities && f.islands>=1 && f.treeRows>0);
			ACCEPT((f.bulletJ>0)==bj);
			ACCEPT(!f.bulletC || bc);
			if (route==Full) ACCEPT(!f.bulletJ && !f.bulletC);
			if (!s.pair && s.kind!="distance") ACCEPT(s.rigid ? f.rigid>0 : f.extended>0);
			if (!bj) ACCEPT(s.rigid ? f.extended>=3 : f.rigid>=3);
			if (s.gear || s.rack) ACCEPT(f.extended>=2);
			if (s.pair) ACCEPT(f.linkPoints && f.normalRows>=f.linkPoints);
			if (f.bulletJ && f.bridge>1e-6) ++bulletJoints;
			if (f.bulletC && f.normal>1e-6) ++bulletContacts;
			if ((s.name=="switch" || s.changing) && route==Mixed && f.normal>1e-6 && f.linkNormal>1e-6 &&
				f.bridge>1e-6 && (bj?f.bulletJ:f.bulletC)>0)
				++handoff[i<s.frames/2 ? 0 : i<3*s.frames/4 ? 1 : 2];
			if (f.bulletJ && f.bridge>1e-6 && f.normalRows && f.normal+f.linkNormal>1e-6) ++p.shared;
			if (f.bulletC && f.normal>1e-6 && f.linkNormal>1e-6 && f.rigid && f.bridge>1e-6) ++p.shared;
			if (f.normal>1e-6 && s.friction>0) ACCEPT(f.frictionRows>0);
			if (f.torsion>0) ACCEPT(f.twistRows>0);
		}
		if (f.normal>1e-6)
		{
			ACCEPT(f.points>0);
			if (p.first<0) p.first=i;
			++p.contactFrames;
		}
		if (s.fixed) ACCEPT(f.root.length()<1e-6 && f.rootV.length()<1e-6);
		if (s.name=="fixed")
		{
			const btQuaternion expected(X,s.dt*(i+1));
			const auto prev=i?t[i-1].rb:btQuaternion::getIdentity();
			const auto omega=i?t[i-1].wb:X;
			const auto advance=btQuaternion(X,omega.x()*s.dt)*prev;
			clockDrift=std::max(clockDrift,double((f.wb-X).length()));
			ACCEPT(rotationError(expected,f.rb)<1e-4 && rotationError(advance,f.rb)<1e-6);
			ACCEPT((f.wb-omega).length()<1e-5);
		}
		if (!s.friction)
		{
			// B is free along X apart from the central joint, the wall and
			// the prescribed pulse. Check the measured momentum increment,
			// not just a nonzero row count. No lateral terms in these cases.
			const double previous=i?t[i-1].vb.x():s.launch;
			const double required=s.massB*(f.vb.x()-previous)+f.normal-s.load(i)*s.dt;
			const double received=s.rigid?f.other:f.bridge;
			maxMomentumError=std::max(maxMomentumError,std::abs(std::abs(required)-received));
		}
		p.normalTotal+=f.normal; p.linkTotal+=f.linkNormal; p.bridgeTotal+=f.bridge;
		coupling+=f.coupling; other+=f.other; friction+=f.tangent; twist+=f.torsion;
		drive=std::max(drive,std::abs(f.q[0]));
		spinLoss=std::max(spinLoss,double((f.wb-s.spin).length()));
		const double gap=(f.a-f.b).length();
		const double offset=(f.tip-f.a).length();
		// The distance stop is unilateral and can separate while slack.
		if (s.kind!="distance") maxGap=std::max(maxGap,std::max(gap,s.pair?0.:offset));
		penetration=std::max(penetration,double(2*s.radius-(s.wall-f.b).length()));
	}
	std::cout<<"audit "<<s.name<<" "<<route<<" first="<<p.first<<" frames="<<p.contactFrames<<" shared="<<p.shared
		<<" normal="<<p.normalTotal<<" bridge="<<p.bridgeTotal<<" gap="<<maxGap<<" depth="<<penetration
		<<" friction="<<friction<<" twist="<<twist<<" travel="<<travel<<" spin="<<spinLoss<<" coupling="<<coupling
		<<" momentum="<<maxMomentumError<<" drift="<<clockDrift<<std::endl;
	if (s.complex) ACCEPT(auditComplex(s,route,t));
	ACCEPT(maxMomentumError<.0001);
	ACCEPT(drive>.001 && p.first>=0 && p.normalTotal>.01 && p.bridgeTotal>.01);
	ACCEPT(maxGap<.01 && penetration<(s.stiffness>0?.06:.01));
	if (s.pair) ACCEPT(p.linkTotal>.01);
	else ACCEPT(other>.01);
	if (route==Mixed)
	{
		ACCEPT(p.shared>0);
		if (s.bulletJoint(0)) ACCEPT(bulletJoints>0);
		if (s.pair) ACCEPT(bulletContacts>0);
		if (s.name=="switch") ACCEPT(handoff[0] && handoff[1] && handoff[2]);
	}
	if (s.name=="limit") ACCEPT(t.front().qd[0]>-.2 && t.front().q[0]>-.005);
	if (s.dofs()>1) ACCEPT(travel>1e-5);
	if (s.gear || s.rack) ACCEPT(coupling>.001);
	if (s.friction)
	{
		ACCEPT(spinLoss>.01);
		if (port) ACCEPT(s.twist ? twist>.001 : friction>.001);
	}
	return true;
}

bool compareTrace(const Spec& s,const Trace& a,const Trace& b,const Peaks& p,const Peaks& q,
	const std::string& label,bool strict)
{
	Peaks e;
	// A static friction force can be shared between the guide and the wall.
	// Keep the uniform rollout score, and isolate sticking from sliding.
	const auto& axis=s.initial.getJointParameters(1)->m_axes[BT_CONSTRAINT_X];
	const double capacity=axis.m_staticFrictionEffort*s.dt;
	double slide=0, slideRef=0, peakStatic=0;
	int sticking=0;
	for (int i=0;i<s.frames;++i)
	{
		const auto& x=a[i];
		const auto& y=b[i];
		double speed=std::max({(x.rootV-y.rootV).length(),(x.tipV-y.tipV).length(),(x.va-y.va).length(),(x.vb-y.vb).length()});
		for (auto v : {x.root-y.root,x.tip-y.tip,x.a-y.a,x.b-y.b}) e.position=std::max(e.position,double(v.length()));
		for (size_t d=0;d<x.q.size();++d)
		{
			e.position=std::max(e.position,std::abs(x.q[d]-y.q[d]));
			speed=std::max(speed,std::abs(x.qd[d]-y.qd[d]));
		}
		e.rotation=std::max({e.rotation,rotationError(x.ra,y.ra),rotationError(x.rb,y.rb)});
		e.spin=std::max(e.spin,double(std::max((x.wa-y.wa).length(),(x.wb-y.wb).length())));
		for (int j=0;j<s.probes;++j)
		{
			e.position=std::max(e.position,std::abs(x.probe[j].x-y.probe[j].x));
			speed=std::max(speed,std::abs(x.probe[j].v-y.probe[j].v));
			e.impulse=std::max(e.impulse,std::abs(x.probe[j].impulse-y.probe[j].impulse));
			ACCEPT(x.probe[j].hits==y.probe[j].hits);
		}
		e.speed=std::max(e.speed,speed);
		e.velocitySquares+=speed*speed;
		const double delta=std::max(std::abs(x.normal-y.normal),std::abs(x.linkNormal-y.linkNormal));
		if (capacity>0 && x.normal>0 && y.normal>0 &&
			std::max(std::abs(x.qd[0]),std::abs(y.qd[0]))<1e-6)
		{
			++sticking;
			peakStatic=std::max(peakStatic,delta/capacity);
		}
		else { slide+=std::abs(x.normal-y.normal); slideRef+=y.normal; }
		e.impulse=std::max(e.impulse,delta);
		e.normalSquares+=delta*delta;
		e.feedback=std::max({e.feedback,std::abs(x.bridge-y.bridge),std::abs(x.other-y.other),std::abs(x.coupling-y.coupling),std::abs(x.closure-y.closure)});
		e.acceleration=std::max(e.acceleration,std::abs(x.acceleration-y.acceleration));
		e.residual=std::max({e.residual,std::abs(x.residual-y.residual),std::abs(x.peerResidual-y.peerResidual)});
	}
	const double total=std::max(std::abs(p.normalTotal-q.normalTotal)/(1+q.normalTotal),
		std::abs(p.linkTotal-q.linkTotal)/(1+q.linkTotal));
	const double rms=std::sqrt(e.velocitySquares/s.frames),impulseRms=std::sqrt(e.normalSquares/s.frames);
	std::cout<<"compare "<<s.name<<" "<<label<<" pos="<<e.position<<" rot="<<e.rotation<<" speed="<<e.speed<<" vrms="<<rms
		<<" spin="<<e.spin<<" normal="<<e.impulse<<" nrms="<<impulseRms<<" joint="<<e.feedback<<" total="<<total
		<<" hit="<<std::abs(p.first-q.first)<<" accel="<<e.acceleration<<" residual="<<e.residual
		<<" sticking="<<sticking<<" static_fraction="<<peakStatic<<" sliding="<<slide/(1+slideRef)
		<<" uniform_total="<<int(total<.001)<<std::endl;
	if (strict)
	{
		ACCEPT(e.position<1e-4 && e.rotation<1e-4 && e.speed<.002 && e.spin<.002);
		ACCEPT(e.impulse<.005 && e.feedback<.005 && p.first==q.first);
		ACCEPT(total<.001);
		ACCEPT(e.acceleration<.25 && e.residual<.002);
	}
	else
	{
		ACCEPT(e.position<.01 && e.rotation<.02 && rms<.1 && e.spin<.25);
		ACCEPT(std::abs(p.first-q.first)<=3 && total<.05);
	}
	return true;
}

bool writeTrace(const Spec& s,const Trace traces[],int count,const char* path,int begin=0)
{
	ACCEPT(!std::ifstream(path).good());
	std::ofstream out(path);
	ACCEPT(out.good());
	out<<std::setprecision(17);
	out<<"scene,route,frame,time,load,dt,position_iters,velocity_iters";
	for (int d=0;d<s.dofs();++d) out<<",q"<<d<<",qd"<<d;
	for (const char* field:{"root","root_v","tip","tip_v","a","b","va","vb","wa","wb","ra","rb"})
	{
		out<<","<<field<<"_x,"<<field<<"_y,"<<field<<"_z";
		if (field[0]=='r' && field[1]!='o') out<<","<<field<<"_w";
	}
	out<<",wall_n,link_n,bridge,family,coupling,tip_accel,tree_rms,points,link_points,tangent,twist,bullet_joint,bullet_contact,rigid,extended,normal_rows,friction_rows,twist_rows,fallback,sweeps,pos,vel,islands,internal,joint_sweeps,contact_sweeps";
	if (s.complex)
	{
		out<<",torque,closure,loop_gap,peer_rms,anchors,reused";
		for (int j=0;j<s.probes;++j)
			for (const char* key:{"x","v","hits","impulse"}) out<<",ccd"<<j<<'_'<<key;
	}
	out<<'\n';
	const char* routes[]={"mixed","full","sdk"};
	for (int k=0;k<count;++k)
		for (int i=begin;i<s.frames;++i)
		{
			const auto& f=traces[k][i];
			out<<s.name<<','<<routes[k]<<','<<i<<','<<(i+1)*s.dt<<','<<s.load(i)<<','<<s.dt<<','<<s.positions<<','<<s.velocities;
			for (size_t d=0;d<f.q.size();++d) out<<','<<f.q[d]<<','<<f.qd[d];
			for (const auto& v : {f.root,f.rootV,f.tip,f.tipV,f.a,f.b,f.va,f.vb,f.wa,f.wb})
				out<<','<<v.x()<<','<<v.y()<<','<<v.z();
			for (const auto& q : {f.ra,f.rb}) out<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w();
			out<<','<<f.normal<<','<<f.linkNormal<<','<<f.bridge<<','<<f.other<<','<<f.coupling<<','<<f.acceleration<<','<<f.residual
				<<','<<f.points<<','<<f.linkPoints;
			// The SDK reports normal impulses and states, not project-internal row counts.
			if (k==Reference) out<<std::string(17,',');
			else out<<','<<f.tangent<<','<<f.torsion<<','<<f.bulletJ<<','<<f.bulletC<<','<<f.rigid<<','<<f.extended
				<<','<<f.normalRows<<','<<f.frictionRows<<','<<f.twistRows<<','<<f.fallback<<','<<f.sweeps
				<<','<<f.positions<<','<<f.velocities<<','<<f.islands<<','<<f.treeRows<<','<<f.jointSweeps<<','<<f.contactSweeps;
			if (s.complex)
			{
				out<<','<<s.torque(i)<<','<<f.closure<<','<<f.loopGap<<','<<f.peerResidual<<',';
				if (k!=Reference) out<<f.anchors<<','<<f.reused;
				else out<<',';
				for (int j=0;j<s.probes;++j)
				{
					const auto& p=f.probe[j];
					out<<','<<p.x<<','<<p.v<<','<<p.hits<<','<<p.impulse;
				}
			}
			out<<'\n';
		}
	out.close();
	return !out.fail();
}
}

// Rebuild the entire world and replay only the suffix. The prefix supplies
// the clock and saved dynamic poses. No samples from the future are reused.
bool checkRestart(const Spec& s,const Trace original[],int count,Oracle oracle,
	RestartState checkpoint[],const char* output)
{
	Trace restored[3];
	const int split=s.frames/2;
	for (int k=0;k<count;++k)
	{
		auto& replay=restored[k];
		replay.assign(original[k].begin(),original[k].begin()+split);
		if (k==Reference) { ACCEPT(oracle && oracle(s,replay)); }
		else { ACCEPT(project(s,Route(k),replay,&checkpoint[k])); }
		ACCEPT(int(replay.size())==s.frames);
		Peaks p;
		ACCEPT(audit(s,Route(k),replay,p));
		double peak=0;
		for (int i=split;i<s.frames;++i)
		{
			const auto& a=original[k][i];
			const auto& b=replay[i];
			for (const auto& v:{a.a-b.a,a.b-b.b,a.va-b.va,a.vb-b.vb,a.wa-b.wa,a.wb-b.wb,a.tip-b.tip,a.tipV-b.tipV})
				peak=std::max(peak,double(v.length()));
			peak=std::max({peak,rotationError(a.ra,b.ra),rotationError(a.rb,b.rb),std::abs(a.normal-b.normal),
				std::abs(a.bridge-b.bridge),std::abs(a.other-b.other),std::abs(a.q[0]-b.q[0]),std::abs(a.qd[0]-b.qd[0])});
			ACCEPT(a.bulletJ==b.bulletJ && a.bulletC==b.bulletC && a.normalRows==b.normalRows && a.points==b.points);
			if (s.friction && i==split) ACCEPT(b.reused>0 && b.tangent>1e-6);
			ACCEPT(a.anchors==b.anchors && a.reused==b.reused && a.frictionRows==b.frictionRows && a.twistRows==b.twistRows);
		}
		std::cout<<"restart "<<k<<" frame="<<split<<" max_error="<<peak<<std::endl;
		ACCEPT(peak<1e-5);
	}
	return !output || writeTrace(s,restored,count,(std::string(output)+".resume").c_str(),split);
}

// Mutate real transcripts so that a disabled assertion or an accidentally
// duplicated path cannot silently turn a route test into a smoke test.
bool rejectInvalidTraces()
{
	Spec s;
	ACCEPT(s.init("fixed"));
	Trace t;
	Peaks p;
	ACCEPT(project(s,Full,t) && audit(s,Full,t,p));
	auto reject=[&](const Trace& candidate,Route route) {
		Peaks tmp;
		return !audit(s,route,candidate,tmp);
	};
	ACCEPT(reject(t,Mixed));
	Trace bad=t;
	bad.pop_back();
	ACCEPT(reject(bad,Full));
	bad=t;
	bad[2].fallback=1;
	ACCEPT(reject(bad,Full));
	bad=t;
	bad[4].bulletC=1;
	ACCEPT(reject(bad,Full));
	bad=t;
	bad[9].rb=bad[8].rb;
	ACCEPT(reject(bad,Full));
	bad=t;
	bad.back().bridge=0;
	ACCEPT(reject(bad,Full));
	bad=t;
	bad[0].q[0]=std::numeric_limits<double>::quiet_NaN();
	ACCEPT(reject(bad,Full));
	bad=t;
	bad[7].b+=X*btScalar(.02);
	ACCEPT(!compareTrace(s,t,bad,p,p,"position_corruption",true));
	return true;
}

bool rejectComplexTraces()
{
	for (const char* name:{"cx_loop_same","cx_handoff","cx_patch","cx_limit_hit","cx_ccd_repeat","cx_ccd_links"})
	{
		Spec s;
		Trace t;
		ACCEPT(s.init(name) && project(s,Mixed,t) && auditComplex(s,Mixed,t));
		if (s.loop) t.back().loopGap=.1;
		if (s.changing) for (int i=64;i<128;++i) t[i].bulletC=0;
		if (s.friction) for (auto& f:t) f.reused=0;
		if (s.stop) t[0].normal=0;
		if (s.probes==1) --t.back().probe[0].hits;
		if (s.probes==2) t[1].probe[1].hits=0;
		ACCEPT(!auditComplex(s,Mixed,t));
	}
	return true;
}

bool run(const std::string& mode,Oracle oracle,const char* output,bool routesOnly)
{
	if (mode=="cx_negative" && !oracle && !output) return rejectComplexTraces();
	if (mode=="negative" && !oracle && !output) return rejectInvalidTraces();
	Spec s;
	ACCEPT(s.init(mode));
	Trace traces[3];
	Peaks peaks[3];
	RestartState checkpoint[2];
	for (int k=0;k<2;++k)
		ACCEPT(project(s,Route(k),traces[k],s.restart ? &checkpoint[k] : nullptr));
	if (oracle) ACCEPT(oracle(s,traces[Reference]));
	const int count=oracle?3:2;
	if (output) ACCEPT(writeTrace(s,traces,count,output));
	bool passed=true;
	for (int k=0;k<count;++k)
	{
		ACCEPT(int(traces[k].size())==s.frames);
		passed &= audit(s,Route(k),traces[k],peaks[k]);
	}
	if (s.restart) ACCEPT(checkRestart(s,traces,s.friction ? 2 : count,oracle,checkpoint,output));
	passed &= compareTrace(s,traces[Mixed],traces[Full],peaks[Mixed],peaks[Full],"mixed_full",false);
	if (routesOnly) return s.complex && oracle && passed;
	if (oracle)
	{
		passed &= compareTrace(s,traces[Full],traces[Reference],peaks[Full],peaks[Reference],"full_sdk",true);
		passed &= compareTrace(s,traces[Mixed],traces[Reference],peaks[Mixed],peaks[Reference],"mixed_sdk",false);
	}
	return passed;
}
}
