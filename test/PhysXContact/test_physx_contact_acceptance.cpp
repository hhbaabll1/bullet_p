#include "contact_acceptance_fixture.h"
#include "extended_contact_fixture.h"
#include "BulletDynamics/ConstraintSolver/btFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
#include <cstring>

using namespace ContactAcceptance;

namespace
{
bool stack(Path path, Trace& trace)
{
	History h;
	const SceneSpec spec = stackSpec();
	ACCEPT(runRigids(spec, path, trace, h));
	const int tail = 128;
	btScalar maxDepth = 0, maxTailHeight = 0, maxTailSpeed = 0, load = 0;
	for (size_t i = 0; i < h.size(); ++i)
		for (int step = 0; step < spec.steps; ++step)
		{
			const Sample& s = h[i][step];
			maxDepth = btMax(maxDepth, -s.contact.minSeparation);
			if (step >= spec.steps - tail)
			{
				const btScalar y = btScalar(.25) + btScalar(.5) * int(i);
				maxTailHeight = btMax(maxTailHeight, btFabs(s.pose.getOrigin().y() - y));
				maxTailSpeed = btMax(maxTailSpeed, s.linear.length());
				ACCEPT(btFabs(s.pose.getOrigin().x()) < btScalar(.2) && btFabs(s.pose.getOrigin().z()) < btScalar(.2));
				if (i == 0) load += s.contact.normal / (dt * tail);
			}
		}
	std::cout << "stack_depth=" << maxDepth << " stack_tail_height_error=" << maxTailHeight
		<< " stack_tail_speed=" << maxTailSpeed << " floor_load_N=" << load << '\n';
	ACCEPT(maxDepth <= btScalar(.04) && maxTailHeight <= btScalar(.045) && maxTailSpeed <= btScalar(.1));
	ACCEPT(btFabs(load - 30) < btScalar(1.5));
	return true;
}

bool materials(Path path, Trace& trace)
{
	History h;
	const SceneSpec spec = materialsSpec();
	ACCEPT(runRigids(spec, path, trace, h));
	btScalar bounce = 0, predictiveBounce = 0;
	for (const auto& s : h[0])
	{
		bounce = btMax(bounce, s.linear.y());
		ACCEPT(s.contact.tangent.length2() == 0 && s.contact.torsionalRows == 0);
	}
	for (const auto& s : h[4]) predictiveBounce = btMax(predictiveBounce, s.linear.y());
	std::cout << "bounce_velocity=" << bounce << " predictive_entry_peak=" << predictiveBounce << '\n';
	ACCEPT(bounce > btScalar(1.8) && bounce < btScalar(3.2));
	ACCEPT(predictiveBounce < btScalar(.02));
	for (int b = 1; b <= 2; ++b)
	{
		btScalar twist = 0, tangent = 0, load = 0, y = 0;
		int singleAnchorSteps = 0, twoAnchorSteps = 0;
		const int tail = 64;
		for (int step = 0; step < spec.steps; ++step)
		{
			const Sample& s = h[b][step];
			twist += s.contact.torsion;
			tangent += s.contact.tangent.x();
			ACCEPT(s.contact.torsionalRows == (s.contact.anchors == 1 ? 1 : 0));
			if (s.contact.anchors == 1) ++singleAnchorSteps;
			if (s.contact.anchors == 2) ++twoAnchorSteps;
			if (step >= spec.steps - tail)
			{
				y += s.pose.getOrigin().y() / tail;
				load += s.contact.normal / (dt * tail);
				ACCEPT(s.contact.tgsRows == 1);
			}
		}
		const Sample& end = h[b].back();
		const btScalar expectedHeight = b == 1 ? btScalar(.46) : btScalar(.485);
		std::cout << "spring=" << (b == 1 ? "force" : "acceleration") << " height=" << y << " floor_load_N=" << load
			<< " tangential_impulse=" << tangent << " twist_impulse=" << twist << " final_spin=" << end.angular.y()
			<< " single_anchor_steps=" << singleAnchorSteps << " two_anchor_steps=" << twoAnchorSteps << '\n';
		ACCEPT(btFabs(y - expectedHeight) < btScalar(.008) && btFabs(load - 20) < btScalar(1));
		ACCEPT(singleAnchorSteps > 0 && twoAnchorSteps > 0 && btFabs(twist - btScalar(1.4)) < btScalar(.004));
		ACCEPT(tangent < btScalar(-.4) && btFabs(end.angular.y()) < btScalar(.12));
		ACCEPT(btFabs(tangent - 2 * (end.linear.x() - 2)) < btScalar(.004));
	}
	return true;
}

bool platform(Path path, Trace& trace)
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.dispatcher, &s.broadphase, &s.config);
	auto& routes = world.getContactRouting();
	ACCEPT(configure(routes, world));
	world.setTgsIterations(positions, velocities);
	btBoxShape beltShape(btVector3(1, btScalar(.1), 1));
	btBoxShape riderShape(btVector3(btScalar(.2), btScalar(.2), btScalar(.2)));
	btSphereShape loadShape(btScalar(.12));
	const btVector3 start(0, btScalar(-.1), 0);
	btDefaultMotionState motion(at(start));
	Rigid belt(world, beltShape, 0, start, &motion, true);
	Rigid rider(world, riderShape, 1, btVector3(0, btScalar(.2), 0));
	Rigid load(world, loadShape, btScalar(.75), btVector3(0, btScalar(.64), 0));
	belt.setFriction(btScalar(.75));
	rider.setFriction(btScalar(.75));
	const btTransform anchor = at(btVector3(0, btScalar(.44), 0));
	btFixedConstraint bulletJoint(rider, load, anchor, btTransform::getIdentity());
	btPhysXFixedConstraint tgsJoint(rider, load, anchor, btTransform::getIdentity());
	btTypedConstraint* joint = path == Mixed ? static_cast<btTypedConstraint*>(&bulletJoint) : &tgsJoint;
	world.addConstraint(joint, true);
	struct Registration
	{
		btPhysXTgsDynamicsWorld& world;
		btTypedConstraint* joint;
		~Registration() { world.removeConstraint(joint); }
	} registration{world, joint};
	ACCEPT_STATUS(world.setConstraintBackend(joint, path == Mixed ? BT_CONSTRAINT_BACKEND_BULLET : BT_CONSTRAINT_BACKEND_PHYSX_TGS));
	const btScalar beltSpeed = btScalar(.4);
	const int steps = 256;
	btScalar anchorError = 0, tangent = 0;
	for (int step = 1; step <= steps; ++step)
	{
		motion.setWorldTransform(at(start + btVector3(beltSpeed * dt * step, 0, 0)));
		ACCEPT(world.stepSimulation(dt, 0) == 1);
		ACCEPT_STATUS(world.getTgsStatus());
		ACCEPT_STATUS(routes.getStatus());
		ACCEPT(routes.getSceneFallbackPairCount() == 0 && world.getBulletPreparedContactRowCount() == 0);
		ACCEPT(path == Mixed ? world.getBulletPreparedJointRowCount() > 0 && !world.getTgsPreparedRowCount()
			: world.getTgsPreparedRowCount() == 6 && !world.getBulletPreparedJointRowCount());
		Contact c;
		ACCEPT(observe(routes, s.dispatcher, rider, belt, c) && c.frame && c.normal > 0);
		const int slot = c.marker->getBody0() == &belt ? 0 : 1;
		ACCEPT(c.frame->m_input.m_endpoints[slot].m_type == BT_PHYSX_CONTACT_KINEMATIC);
		anchorError = btMax(anchorError, (rider.getWorldTransform() * anchor.getOrigin() - load.getWorldTransform().getOrigin()).length());
		tangent += c.tangent.x();
		const Sample moving = sample(rider, c);
		const Sample payload = sample(load, ContactReadback());
		ACCEPT(stateValid(moving) && stateValid(payload));
		trace.write("platform", pathName(path), step, 0, moving);
		trace.write("platform", pathName(path), step, 1, payload);
	}
	std::cout << "platform_anchor_error=" << anchorError << " rider_vx=" << rider.getLinearVelocity().x()
		<< " platform_net_tangent=" << tangent << '\n';
	ACCEPT(anchorError < btScalar(.025) && rider.getWorldTransform().getOrigin().y() > btScalar(.175));
	ACCEPT(btFabs(rider.getLinearVelocity().x() - beltSpeed) < btScalar(.06) && tangent > btScalar(.4));
	return true;
}

bool articulation(Path path, Trace& trace)
{
	using ExtendedContactFixture::floating;
	Services s;
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulation trees[3], restored;
	btSphereShape sphere(btScalar(.5));
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btPhysXArticulationDynamicsWorld world(&s.dispatcher, &s.broadphase, solver, &s.config);
	auto& routes = world.getContactRouting();
	ACCEPT(configure(routes, world, zero));
	ACCEPT_STATUS(world.setContactTgsIterations(positions, velocities));
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = positions;
	input.m_velocityIterations = velocities;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(3);
	links[1].m_parentIndex = 0;
	links[1].m_parentPose.getOrigin().setX(btScalar(.45));
	links[2].m_parentIndex = 1;
	links[2].m_parentPose.getOrigin().setX(btScalar(.55));
	links[2].m_jointType = BT_CONSTRAINT_ART_PRISMATIC;
	links[2].m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_FREE;
	btPhysXArticulationState selfInitial;
	selfInitial.m_rootPose.setOrigin(btVector3(0, 2, -5));
	selfInitial.m_rootLinearVelocity.setX(btScalar(1) / 3);
	selfInitial.m_jointPosition.push_back(0);
	selfInitial.m_jointVelocity.push_back(-1);
	ACCEPT_STATUS(trees[0].initialize(10, false, links, &selfInitial));
	trees[0].setUseNativeJointDefaults(false);
	ACCEPT(floating(trees[1], 11, 1, btVector3(0, 2, 5), btVector3(1, 0, 0)));
	ACCEPT(floating(trees[2], 12, 1, btVector3(1, 2, 5), btVector3(-1, 0, 0)));
	for (auto& tree : trees)
	{
		ACCEPT_STATUS(world.addArticulation(tree, input, false));
		ACCEPT_STATUS(world.setLinkCollisionShape(tree, 0, &sphere));
	}
	ACCEPT_STATUS(world.setLinkCollisionShape(trees[0], 2, &sphere));
	ACCEPT_STATUS(world.setArticulationSelfCollision(trees[0], true));
	Rigid ground(world, plane, 0, zero);
	Rigid ordinary(world, sphere, 1, btVector3(8, btScalar(.499), 0));
	ordinary.setLinearVelocity(btVector3(0, -1, 0));
	if (path == Mixed) ACCEPT(setBackend(routes, ordinary, ground, false));
	const auto* a = world.getLinkCollider(trees[1], 0);
	const auto* b = world.getLinkCollider(trees[2], 0);
	const auto* base = world.getLinkCollider(trees[0], 0);
	const auto* leaf = world.getLinkCollider(trees[0], 2);
	btScalar initialCrossImpulse = 0, initialSelfImpulse = 0, momentumError = 0;
	for (int step = 1; step <= 64; ++step)
	{
		ACCEPT(world.stepSimulation(dt, 0) == 1);
		ACCEPT_STATUS(world.getArticulationStatus());
		ACCEPT_STATUS(routes.getStatus());
		ACCEPT(routes.getSceneFallbackPairCount() == 0);
		Contact cross, self, support;
		ACCEPT(observe(routes, s.dispatcher, *a, *b, cross));
		ACCEPT(observe(routes, s.dispatcher, *base, *leaf, self));
		ACCEPT(observe(routes, s.dispatcher, ordinary, ground, support));
		if (step == 1)
		{
			ACCEPT(self.frame && cross.frame && support.points && support.normal > 0);
			ACCEPT(self.frame->m_key.m_shapes[0].m_object.m_id == self.frame->m_key.m_shapes[1].m_object.m_id);
			ACCEPT(cross.frame->m_key.m_shapes[0].m_object.m_id != cross.frame->m_key.m_shapes[1].m_object.m_id);
			ACCEPT(cross.frame->m_input.m_endpoints[0].m_type == BT_PHYSX_CONTACT_ARTICULATION);
			ACCEPT(bool(support.frame) == (path == Full) && self.normal > 0 && cross.normal > 0);
			initialCrossImpulse = cross.normal;
			initialSelfImpulse = self.normal;
		}
		ACCEPT(routes.getPreparedNormalRowCount() == self.tgsRows + cross.tgsRows + support.tgsRows);
		const btVector3 total = trees[1].getState().m_rootLinearVelocity + trees[2].getState().m_rootLinearVelocity;
		momentumError = btMax(momentumError, total.length());
		btVector3 internal = zero;
		for (int i = 0; i < trees[0].getLinkCount(); ++i)
			internal += trees[0].getLinkState(i)->m_linearVelocity * trees[0].getLink(i)->m_mass;
		momentumError = btMax(momentumError, internal.length());
		for (int i = 0; i < 3; ++i)
		{
			const btPhysXArticulationLinkState& state = *trees[i].getLinkState(0);
			const Sample link = {state.m_comWorld, state.m_linearVelocity, state.m_angularVelocity, i == 0 ? self : cross};
			ACCEPT(stateValid(link));
			trace.write("articulation", pathName(path), step, i, link);
		}
		trace.write("articulation", pathName(path), step, 3, sample(ordinary, support));
	}
	ACCEPT(momentumError < btScalar(1e-4) && trees[0].getState().m_jointVelocity[0] > btScalar(-.01));
	ACCEPT_STATUS(trees[0].setState(selfInitial));
	btAlignedObjectArray<unsigned char> bytes;
	ACCEPT_STATUS(trees[0].writeBinary(bytes));
	ACCEPT_STATUS(restored.readBinary(&bytes[0], bytes.size()));
	ACCEPT(restored.getId() == trees[0].getId() && restored.getState().m_rootPose == trees[0].getState().m_rootPose);
	ACCEPT_STATUS(world.removeArticulation(trees[0]));
	ACCEPT_STATUS(world.addArticulation(restored, input, false));
	ACCEPT_STATUS(world.setLinkCollisionShape(restored, 0, &sphere));
	ACCEPT_STATUS(world.setLinkCollisionShape(restored, 2, &sphere));
	ACCEPT_STATUS(world.setArticulationSelfCollision(restored, true));
	ACCEPT(world.stepSimulation(dt, 0) == 1);
	ACCEPT_STATUS(world.getArticulationStatus());
	ACCEPT_STATUS(routes.getStatus());
	Contact after;
	ACCEPT(observe(routes, s.dispatcher, *world.getLinkCollider(restored, 0), *world.getLinkCollider(restored, 2), after));
	ACCEPT(after.frame && after.tgsRows == 1 && btFabs(after.normal - initialSelfImpulse) < btScalar(1e-4));
	std::cout << "cross_tree_impulse=" << initialCrossImpulse << " self_contact_impulse=" << initialSelfImpulse
		<< " momentum_error=" << momentumError << " restored_tree_impulse=" << after.normal << '\n';
	return true;
}

struct Events : btPhysXContactSceneCallbacks
{
	bool edit = true;
	unsigned int filterPair(const btPhysXContactSceneShape&, const btPhysXContactSceneShape&, bool trigger) override
	{
		const unsigned int reports = BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_LOST | BT_PHYSX_SCENE_NOTIFY_PERSISTS;
		return BT_PHYSX_SCENE_DETECT | reports | (trigger ? 0 : BT_PHYSX_SCENE_MODIFY | BT_PHYSX_SCENE_SOLVE);
	}
	void modifyContacts(const btPhysXContactSceneShape& a, const btPhysXContactSceneShape&, btPhysXContactSceneEdit& data) override
	{
		if (!edit) return;
		const int dynamicSlot = a.m_object->isStaticObject() ? 1 : 0;
		data.m_inverseMassScale[dynamicSlot] = btScalar(.5);
		data.m_inverseInertiaScale[dynamicSlot] = btScalar(.75);
		for (int i = 0; i < data.m_count; ++i)
		{
			auto& point = data.m_points[i];
			point.m_position.setX(btScalar(.02));
			point.m_normal = (point.m_normal + btVector3(btScalar(.05), 0, 0)).normalized();
			point.m_separation = btScalar(-.015);
			point.m_targetVelocity = btVector3(dynamicSlot == 0 ? btScalar(.4) : btScalar(-.4), 0, 0);
			point.m_hasMaxImpulse = true;
			point.m_maxImpulse = btScalar(.125);
		}
	}
};

int countEvent(const btPhysXContactRouting& routes, btPhysXContactSceneEventType type, bool trigger)
{
	const auto& events = routes.getSceneEvents();
	int count = 0;
	for (int i = 0; i < events.size(); ++i)
		if (events[i].m_type == type && events[i].m_trigger == trigger) ++count;
	return count;
}

bool lifecycle(Path path, Trace& trace)
{
	Services s;
	Events callbacks;
	btPhysXTgsDynamicsWorld world(&s.dispatcher, &s.broadphase, &s.config);
	auto& routes = world.getContactRouting();
	ACCEPT(configure(routes, world, zero));
	world.setTgsIterations(positions, velocities);
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	Rigid ground(world, plane, 0, zero);
	Rigid moving(world, sphere, 1, btVector3(0, btScalar(.49), 0));
	Rigid sensor(world, sphere, 0, btVector3(10, 2, 0));
	Rigid probe(world, sphere, 1, btVector3(btScalar(10.9), 2, 0));
	Rigid control(world, sphere, 1, btVector3(15, btScalar(.49), 0));
	btPhysXContactSceneShapeSettings settings;
	settings.m_trigger = true;
	ACCEPT_STATUS(routes.setSceneShapeSettings(sensor, settings));
	routes.setSceneCallbacks(&callbacks);
	if (path == Mixed) ACCEPT(setBackend(routes, control, ground, false));
	for (int step = 1; step <= 5; ++step)
	{
		moving.move(btVector3(0, btScalar(.49), 0));
		moving.setLinearVelocity(btVector3(0, -2, 0));
		moving.setAngularVelocity(zero);
		control.move(btVector3(15, btScalar(.49), 0));
		control.setLinearVelocity(btVector3(0, -1, 0));
		if (step == 2) probe.move(btVector3(13, 2, 0));
		if (step == 3) ACCEPT(setBackend(routes, moving, ground, false));
		if (step == 4) routes.clearPairBackend(moving, ground);
		if (step == 5) callbacks.edit = false;
		ACCEPT(world.stepSimulation(dt, 0) == 1);
		ACCEPT_STATUS(routes.getStatus());
		ACCEPT(routes.getSceneFallbackPairCount() == 0);
		Contact c;
		ACCEPT(observe(routes, s.dispatcher, moving, ground, c) && c.normal > 0);
		if (step == 3)
		{
			ACCEPT(!c.frame && countEvent(routes, BT_PHYSX_SCENE_TOUCH_LOST, false) >= 1);
		}
		else if (step == 5)
		{
			ACCEPT(c.frame && !c.frame->m_input.m_hasTargetVelocity && !c.frame->m_input.m_disableStrongFriction);
			ACCEPT(c.normal > btScalar(.125) && countEvent(routes, BT_PHYSX_SCENE_TOUCH_PERSISTS, false) >= 1);
		}
		else
		{
			ACCEPT(c.frame && c.normal <= btScalar(.125001) && c.frame->m_input.m_disableStrongFriction);
			const auto& p = c.frame->m_input.m_points[0];
			const int slot = c.marker->getBody0() == &moving ? 0 : 1;
			ACCEPT(p.m_position.x() == btScalar(.02) && p.m_separation == btScalar(-.015) && p.m_normal.x() > btScalar(.04));
			ACCEPT(c.frame->m_input.m_endpoints[slot].m_inverseMassScale == btScalar(.5));
			ACCEPT(c.frame->m_input.m_endpoints[slot].m_inverseInertiaScale == btScalar(.75));
			ACCEPT(moving.getLinearVelocity().y() < btScalar(-1.9));
			ACCEPT(countEvent(routes, step == 2 ? BT_PHYSX_SCENE_TOUCH_PERSISTS : BT_PHYSX_SCENE_TOUCH_FOUND, false) >= 1);
		}
		if (step == 1) ACCEPT(countEvent(routes, BT_PHYSX_SCENE_TOUCH_FOUND, true) == 1);
		if (step == 2) ACCEPT(countEvent(routes, BT_PHYSX_SCENE_TOUCH_LOST, true) == 1);
		Contact sensorContact;
		ACCEPT(observe(routes, s.dispatcher, probe, sensor, sensorContact) && !sensorContact.points);
		trace.write("lifecycle", pathName(path), step, 0, sample(moving, c));
	}
	return true;
}
}

int main(int argc, char** argv)
{
	if (argc < 3 || argc > 4) return 2;
	const char* file = argc == 4 ? argv[3] : 0;
	Trace trace(file);
	if (!trace.ready(file)) return 2;
	Path path;
	if (!std::strcmp(argv[2], "mixed")) path = Mixed;
	else if (!std::strcmp(argv[2], "full")) path = Full;
	else return 2;
	const struct { const char* name; bool (*run)(Path, Trace&); } cases[] = {
		{"stack", stack}, {"materials", materials}, {"platform", platform}, {"articulation", articulation}, {"lifecycle", lifecycle}};
	for (const auto& test : cases)
		if (!std::strcmp(argv[1], test.name)) return test.run(path, trace) ? 0 : 1;
	return 2;
}
