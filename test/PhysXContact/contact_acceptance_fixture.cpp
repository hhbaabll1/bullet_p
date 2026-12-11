#include "contact_acceptance_fixture.h"
#include <memory>

namespace ContactAcceptance
{
bool runRigids(const SceneSpec& spec, Path path, Trace& trace, History& history)
{
	Services services;
	btPhysXTgsDynamicsWorld world(&services.dispatcher, &services.broadphase, &services.config);
	auto& routes = world.getContactRouting();
	ACCEPT(configure(routes, world));
	world.setTgsIterations(positions, velocities);
	world.getSolverInfo().m_splitImpulse = true;
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	Rigid ground(world, plane, 0, zero);
	ground.setFriction(btScalar(.6));
	btPhysXContactSceneShapeSettings groundSettings;
	groundSettings.m_material.m_values.m_staticFriction = groundSettings.m_material.m_values.m_dynamicFriction = btScalar(.6);
	ACCEPT_STATUS(routes.setSceneShapeSettings(ground, groundSettings));
	std::vector<std::unique_ptr<btCollisionShape> > shapes;
	std::vector<std::unique_ptr<Rigid> > bodies;
	for (const BodySpec& b : spec.bodies)
	{
		const btVector3 half(b.halfSize, b.halfSize, b.halfSize);
		std::unique_ptr<btCollisionShape> shape;
		if (b.shape == Box) shape.reset(new btBoxShape(half));
		else shape.reset(new btSphereShape(b.halfSize));
		shapes.push_back(std::move(shape));
		bodies.emplace_back(new Rigid(world, *shapes.back(), b.mass, b.center));
		Rigid& rigid = *bodies.back();
		rigid.setLinearVelocity(b.velocity);
		rigid.setAngularVelocity(b.spin);
		rigid.setFriction(b.friction);
		btPhysXContactSceneShapeSettings settings;
		settings.m_endpoint.m_contactOffset = b.contactOffset;
		settings.m_endpoint.m_restOffset = b.restOffset;
		settings.m_endpoint.m_torsionalPatchRadius = b.twist;
		settings.m_endpoint.m_minTorsionalPatchRadius = btMin(b.twist, btScalar(.05));
		settings.m_material.m_values.m_staticFriction = settings.m_material.m_values.m_dynamicFriction = b.friction;
		settings.m_material.m_values.m_restitution = b.restitution;
		settings.m_material.m_values.m_damping = b.damping;
		settings.m_material.m_values.m_flags = b.materialFlags;
		if (b.restitution > 0) settings.m_material.m_restitutionCombine = BT_PHYSX_CONTACT_MAX;
		ACCEPT_STATUS(routes.setSceneShapeSettings(rigid, settings));
	}
	if (path == Mixed)
		ACCEPT(setBackend(routes, *bodies[spec.mixedBulletBody], ground, false));

	history.resize(bodies.size());
	int stepsWithBoth = 0, stepsWithTgs = 0;
	for (int step = 1; step <= spec.steps; ++step)
	{
		ACCEPT(world.stepSimulation(dt, 0) == 1);
		ACCEPT_STATUS(world.getTgsStatus());
		ACCEPT_STATUS(routes.getStatus());
		ACCEPT(routes.getSceneFallbackPairCount() == 0);
		int tgs = 0, bullet = 0;
		for (size_t i = 0; i < bodies.size(); ++i)
		{
			const int support = spec.bodies[i].support;
			Contact contact;
			ACCEPT(observe(routes, services.dispatcher, *bodies[i], support < 0 ? ground : *bodies[support], contact));
			const bool expectedBullet = path == Mixed && int(i) == spec.mixedBulletBody;
			if (contact.points) ACCEPT(bool(contact.frame) != expectedBullet);
			const Sample s = sample(*bodies[i], contact);
			ACCEPT(stateValid(s) && s.linear.length2() < btScalar(100) && s.angular.length2() < btScalar(400));
			tgs += contact.tgsRows;
			bullet += contact.bulletPoints;
			history[i].push_back(s);
			trace.write(spec.name, pathName(path), step, int(i), s);
		}
		if (routes.getPreparedNormalRowCount() != tgs)
			std::cerr << spec.name << " step " << step << " prepared " << routes.getPreparedNormalRowCount()
				<< " native normal rows, observed " << tgs << '\n';
		ACCEPT(routes.getPreparedNormalRowCount() == tgs);
		if (tgs || path == Full) ACCEPT(world.getBulletPreparedContactRowCount() == bullet);
		if (tgs) ++stepsWithTgs;
		if (tgs && bullet) ++stepsWithBoth;
	}
	ACCEPT(stepsWithTgs >= spec.steps * 9 / 10);
	ACCEPT(path == Full ? stepsWithBoth == 0 : stepsWithBoth >= spec.steps * 9 / 10);
	std::cout << "scene=" << spec.name << " path=" << pathName(path) << " steps=" << spec.steps
		<< " tgs_steps=" << stepsWithTgs << " shared_backend_steps=" << stepsWithBoth << " fallback_pairs=0\n";
	return true;
}
}
