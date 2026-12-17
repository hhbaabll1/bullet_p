#ifndef ARTICULATION_HYBRID_FIXTURE_H
#define ARTICULATION_HYBRID_FIXTURE_H

#include "BulletCollision/BroadphaseCollision/btDbvtBroadphase.h"
#include "BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
#include <iostream>

namespace ArticulationHybridFixture
{
const btScalar kDt = btScalar(1.) / 60;
const btVector3 kZero(0, 0, 0);

struct Scene
{
	btDefaultCollisionConfiguration m_config;
	btCollisionDispatcher m_dispatcher;
	btDbvtBroadphase m_broadphase;
	btPhysXArticulationConstraintSolver m_solver;
	btPhysXArticulationDynamicsWorld m_world;

	Scene() : m_dispatcher(&m_config), m_world(&m_dispatcher, &m_broadphase, m_solver, &m_config)
	{
		m_world.setGravity(kZero);
		m_world.getSolverInfo().m_erp = 0;
		m_world.getSolverInfo().m_erp2 = 0;
		m_world.getSolverInfo().m_numIterations = 1;
		// Include constraints from distinct islands while preserving the setting.
		m_world.getSolverInfo().m_minimumSolverBatchSize = 0;
	}

	bool step(int substeps = 1)
	{
		const int count = m_world.stepSimulation(kDt * substeps, substeps, kDt);
		const btConstraintStatus& status = m_world.getArticulationStatus();
		if (!status.isOk()) std::cerr << status.m_code << " " << status.m_index << " " << status.m_message << '\n';
		return status.isOk() && count == substeps && m_world.getSolverInfo().m_minimumSolverBatchSize == 0;
	}
};

inline void setRigidPose(btRigidBody& body, const btVector3& position)
{
	btTransform transform = btTransform::getIdentity();
	transform.setOrigin(position);
	body.setCenterOfMassTransform(transform);
}
}

#endif
