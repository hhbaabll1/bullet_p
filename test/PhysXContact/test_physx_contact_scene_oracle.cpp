#include "contact_acceptance_fixture.h"
#include "PxPhysicsAPI.h"
#include <cstring>

using namespace ContactAcceptance;
using namespace physx;

namespace
{
PxVec3 native(const btVector3& v) { return PxVec3(float(v.x()), float(v.y()), float(v.z())); }
btVector3 bullet(const PxVec3& v) { return btVector3(v.x, v.y, v.z); }

PxFilterFlags reportContacts(PxFilterObjectAttributes, PxFilterData, PxFilterObjectAttributes, PxFilterData,
	PxPairFlags& flags, const void*, PxU32)
{
	flags = PxPairFlag::eCONTACT_DEFAULT | PxPairFlag::eNOTIFY_TOUCH_FOUND |
		PxPairFlag::eNOTIFY_TOUCH_PERSISTS | PxPairFlag::eNOTIFY_CONTACT_POINTS;
	return PxFilterFlag::eDEFAULT;
}

struct Reports : PxSimulationEventCallback
{
	const SceneSpec& spec;
	std::vector<ContactReadback> contacts;
	bool valid = true;
	explicit Reports(const SceneSpec& scene) : spec(scene), contacts(scene.bodies.size()) {}

	void onContact(const PxContactPairHeader& header, const PxContactPair* pairs, PxU32 count) override
	{
		const int a = *static_cast<const int*>(header.actors[0]->userData);
		const int b = *static_cast<const int*>(header.actors[1]->userData);
		int index = -1;
		if (a >= 0 && spec.bodies[a].support == b) index = a;
		else if (b >= 0 && spec.bodies[b].support == a) index = b;
		if (index < 0)
		{
			valid = false;
			return;
		}
		auto& out = contacts[index];
		for (PxU32 i = 0; i < count; ++i)
		{
			PxContactPairPoint points[64];
			const PxU32 n = pairs[i].extractContacts(points, 64);
			if (n != pairs[i].contactCount) valid = false;
			for (PxU32 j = 0; j < n; ++j)
			{
				// The public report exposes the normal impulse on CPU.
				out.normal += points[j].impulse.magnitude();
				out.minSeparation = btMin(out.minSeparation, btScalar(points[j].separation));
				++out.points;
			}
		}
	}
	void onConstraintBreak(PxConstraintInfo*, PxU32) override {}
	void onWake(PxActor**, PxU32) override {}
	void onSleep(PxActor**, PxU32) override {}
	void onTrigger(PxTriggerPair*, PxU32) override {}
	void onAdvance(const PxRigidBody* const*, const PxTransform*, const PxU32) override {}
};

struct NativeWorld
{
	PxDefaultAllocator allocator;
	PxDefaultErrorCallback errors;
	PxFoundation* foundation = 0;
	PxPhysics* physics = 0;
	PxDefaultCpuDispatcher* dispatcher = 0;
	PxScene* scene = 0;
	std::vector<PxRigidActor*> actors;
	std::vector<PxMaterial*> materials;

	~NativeWorld()
	{
		for (auto* actor : actors) actor->release();
		for (auto* material : materials) material->release();
		if (scene) scene->release();
		if (dispatcher) dispatcher->release();
		if (physics) physics->release();
		if (foundation) foundation->release();
	}

	bool open(Reports& reports)
	{
		foundation = PxCreateFoundation(PX_PHYSICS_VERSION, allocator, errors);
		ACCEPT(foundation);
		const PxTolerancesScale scale;
		physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, scale);
		ACCEPT(physics);
		dispatcher = PxDefaultCpuDispatcherCreate(0);
		ACCEPT(dispatcher);
		PxSceneDesc desc(scale);
		desc.solverType = PxSolverType::eTGS;
		desc.gravity = native(gravity);
		desc.cpuDispatcher = dispatcher;
		desc.filterShader = reportContacts;
		desc.simulationEventCallback = &reports;
		scene = physics->createScene(desc);
		ACCEPT(scene && scene->getSolverType() == PxSolverType::eTGS);
		return true;
	}

	bool addShape(PxRigidActor& actor, const PxGeometry& geometry, PxMaterial& material,
		btScalar contact, btScalar rest, btScalar twist, int& id)
	{
		PxShape* shape = physics->createShape(geometry, material, true);
		ACCEPT(shape);
		shape->setContactOffset(float(contact));
		shape->setRestOffset(float(rest));
		shape->setTorsionalPatchRadius(float(twist));
		shape->setMinTorsionalPatchRadius(float(btMin(twist, btScalar(.05))));
		const bool attached = actor.attachShape(*shape);
		shape->release();
		ACCEPT(attached);
		actor.userData = &id;
		scene->addActor(actor);
		return true;
	}
};

bool runNative(const SceneSpec& spec, Trace& trace, History& history)
{
	std::vector<int> ids(spec.bodies.size());
	int groundId = -1;
	Reports reports(spec);
	NativeWorld nativeWorld;
	ACCEPT(nativeWorld.open(reports));
	PxPhysics& physics = *nativeWorld.physics;
	PxRigidStatic* ground = physics.createRigidStatic(PxTransform(PxQuat(PxHalfPi, PxVec3(0, 0, 1))));
	ACCEPT(ground);
	nativeWorld.actors.push_back(ground);
	PxMaterial* floor = physics.createMaterial(.6f, .6f, 0);
	ACCEPT(floor);
	nativeWorld.materials.push_back(floor);
	ACCEPT(nativeWorld.addShape(*ground, PxPlaneGeometry(), *floor, btScalar(.02), 0, 0, groundId));

	std::vector<PxRigidDynamic*> bodies;
	for (size_t i = 0; i < spec.bodies.size(); ++i)
	{
		const BodySpec& b = spec.bodies[i];
		ids[i] = int(i);
		PxMaterial* material = physics.createMaterial(float(b.friction), float(b.friction), float(b.restitution));
		ACCEPT(material);
		nativeWorld.materials.push_back(material);
		material->setDamping(float(b.damping));
		if (b.restitution > 0) material->setRestitutionCombineMode(PxCombineMode::eMAX);
		material->setFlag(PxMaterialFlag::eDISABLE_FRICTION, (b.materialFlags & BT_PHYSX_CONTACT_DISABLE_FRICTION) != 0);
		material->setFlag(PxMaterialFlag::eCOMPLIANT_ACCELERATION_SPRING,
			(b.materialFlags & BT_PHYSX_CONTACT_ACCELERATION_SPRING) != 0);
		PxRigidDynamic* actor = physics.createRigidDynamic(PxTransform(native(b.center)));
		ACCEPT(actor);
		nativeWorld.actors.push_back(actor);
		const float half = float(b.halfSize);
		const float moment = float(b.mass) * half * half * (b.shape == Box ? 2.f / 3.f : .4f);
		actor->setMass(float(b.mass));
		actor->setMassSpaceInertiaTensor(PxVec3(moment));
		actor->setLinearDamping(0);
		actor->setAngularDamping(0);
		actor->setSleepThreshold(0);
		actor->setSolverIterationCounts(positions, velocities);
		actor->setLinearVelocity(native(b.velocity));
		actor->setAngularVelocity(native(b.spin));
		if (b.shape == Box)
			ACCEPT(nativeWorld.addShape(*actor, PxBoxGeometry(half, half, half), *material, b.contactOffset, b.restOffset, b.twist, ids[i]));
		else
			ACCEPT(nativeWorld.addShape(*actor, PxSphereGeometry(half), *material, b.contactOffset, b.restOffset, b.twist, ids[i]));
		bodies.push_back(actor);
	}
	history.resize(bodies.size());
	for (int step = 1; step <= spec.steps; ++step)
	{
		reports.contacts.assign(bodies.size(), ContactReadback());
		nativeWorld.scene->simulate(float(dt));
		ACCEPT(nativeWorld.scene->fetchResults(true) && reports.valid);
		for (size_t i = 0; i < bodies.size(); ++i)
		{
			const PxRigidDynamic& rigid = *bodies[i];
			const PxTransform frame = rigid.getGlobalPose();
			const btQuaternion q(frame.q.x, frame.q.y, frame.q.z, frame.q.w);
			const Sample s = {btTransform(q, bullet(frame.p)), bullet(rigid.getLinearVelocity()),
				bullet(rigid.getAngularVelocity()), reports.contacts[i]};
			ACCEPT(stateValid(s) && btConstraintScalarFinite(s.contact.normal));
			history[i].push_back(s);
			trace.write(spec.name, "sdk", step, int(i), s);
		}
	}
	return true;
}

struct Error
{
	btScalar position = 0, rotation = 0, linear = 0, angular = 0, impulse = 0, tailLoad = 0, tailHeight = 0;
	int contactStateFrames = 0;
};

Error compare(const std::vector<Sample>& a, const std::vector<Sample>& b)
{
	Error result;
	const int tail = 64;
	for (size_t i = 0; i < a.size(); ++i)
	{
		const btQuaternion qa = a[i].pose.getRotation(), qb = b[i].pose.getRotation();
		result.position = btMax(result.position, (a[i].pose.getOrigin() - b[i].pose.getOrigin()).length());
		result.rotation = btMax(result.rotation, btMin((qa - qb).length(), (qa + qb).length()));
		result.linear = btMax(result.linear, (a[i].linear - b[i].linear).length());
		result.angular = btMax(result.angular, (a[i].angular - b[i].angular).length());
		result.impulse = btMax(result.impulse, btFabs(a[i].contact.normal - b[i].contact.normal));
		if (bool(a[i].contact.points) != bool(b[i].contact.points)) ++result.contactStateFrames;
		if (i >= a.size() - tail)
		{
			result.tailLoad += (a[i].contact.normal - b[i].contact.normal) / (dt * tail);
			result.tailHeight += (a[i].pose.getOrigin().y() - b[i].pose.getOrigin().y()) / tail;
		}
	}
	return result;
}

bool compareScene(const SceneSpec& spec, Trace& trace)
{
	History port, sdk;
	ACCEPT(runRigids(spec, Full, trace, port));
	ACCEPT(runNative(spec, trace, sdk));
	const bool stack = !std::strcmp(spec.name, "stack"), rest = !std::strcmp(spec.name, "rest_offset");
	for (size_t i = 0; i < spec.bodies.size(); ++i)
	{
		const Error diff = compare(port[i], sdk[i]);
		std::cout << "sdk_scene=" << spec.name << " body=" << i << " frames=" << spec.steps
			<< " max_position=" << diff.position << " max_rotation=" << diff.rotation << " max_linear=" << diff.linear
			<< " max_angular=" << diff.angular << " max_normal_impulse=" << diff.impulse
			<< " contact_presence_diff_frames=" << diff.contactStateFrames
			<< " mean_tail_load_diff_N=" << diff.tailLoad << " mean_tail_height_diff=" << diff.tailHeight << '\n';
		if (rest)
			ACCEPT(diff.position < btScalar(.0005) && diff.linear < btScalar(.004) && diff.impulse < btScalar(.005) &&
				diff.contactStateFrames == 0 && btFabs(diff.tailLoad) < btScalar(.05));
		else if (stack)
			ACCEPT(diff.position < btScalar(.03) && diff.rotation < btScalar(.05) && diff.linear < btScalar(.55) &&
				btFabs(diff.tailLoad) < btScalar(1) && btFabs(diff.tailHeight) < btScalar(.02));
		else if (i == 0 || i == 4)
		{
			btScalar vPort = 0, vSource = 0;
			for (size_t k = 0; k < port[i].size(); ++k)
			{
				vPort = btMax(vPort, port[i][k].linear.y());
				vSource = btMax(vSource, sdk[i][k].linear.y());
			}
			std::cout << "rebound_body=" << i << " rebound_peak_port=" << vPort << " rebound_peak_sdk=" << vSource << '\n';
			if (i == 0)
				ACCEPT(vPort > btScalar(1.8) && vSource > btScalar(1.8) &&
					btFabs(vPort - vSource) < btScalar(.35) && diff.position < btScalar(.12));
			else
				ACCEPT(vPort < btScalar(.02) && vSource < btScalar(.02) && diff.position < btScalar(.002));
		}
		else
			ACCEPT(btFabs(diff.tailLoad) < btScalar(1.5) && btFabs(diff.tailHeight) < btScalar(.008) &&
				btFabs(port[i].back().angular.y() - sdk[i].back().angular.y()) < btScalar(.2));
	}
	return true;
}
}

int main(int argc, char** argv)
{
	if (argc < 2 || argc > 3) return 2;
	const char* file = argc == 3 ? argv[2] : 0;
	Trace trace(file);
	if (!trace.ready(file)) return 2;
	if (!std::strcmp(argv[1], "stack")) return compareScene(stackSpec(), trace) ? 0 : 1;
	if (!std::strcmp(argv[1], "materials")) return compareScene(materialsSpec(), trace) ? 0 : 1;
	if (!std::strcmp(argv[1], "rest_offset"))
	{
		SceneSpec spec = {"rest_offset", 256, 0, {
			{Sphere, btScalar(.5), 1, btScalar(.04), btScalar(.01), 0, 0, 0, 0, BT_PHYSX_CONTACT_DISABLE_FRICTION,
				btVector3(0, btScalar(.51), 0), zero, zero, -1}}};
		return compareScene(spec, trace) ? 0 : 1;
	}
	return 2;
}
