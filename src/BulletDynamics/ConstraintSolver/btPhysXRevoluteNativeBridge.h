#ifndef BT_PHYSX_REVOLUTE_NATIVE_BRIDGE_H
#define BT_PHYSX_REVOLUTE_NATIVE_BRIDGE_H

#include "btPhysXRevoluteConstraint.h"

// Opt-in bridge to the original PhysX 5.6 CPU scene, compiled only when the
// PhysX source and libraries are supplied. This is an independent backend:
// step() owns integration for its bodies. Do not advance a shared body through
// a Bullet world in the same time interval and mistake the result for a joint
// Bullet/PhysX island solve.
enum btPhysXNativeCpuSolver
{
	BT_PHYSX_NATIVE_CPU_PGS,
	BT_PHYSX_NATIVE_CPU_TGS
};

class btPhysXRevoluteNativeBridge
{
	struct Impl;
	Impl* m_impl;
	btPhysXNativeCpuSolver m_solverType;
	btConstraintStatus m_status;
	btPhysXRevoluteNativeBridge(const btPhysXRevoluteNativeBridge&);
	btPhysXRevoluteNativeBridge& operator=(const btPhysXRevoluteNativeBridge&);
public:
	btPhysXRevoluteNativeBridge(btPhysXNativeCpuSolver solverType, const btVector3& gravity);
	~btPhysXRevoluteNativeBridge();
	btConstraintStatus attach(btRigidBody* bodyA, btRigidBody* bodyB,
		const btTransform& frameA, const btTransform& frameB,
		const btPhysXRevoluteParameters& parameters,
		const btConstraintCommonParameters& common = btConstraintCommonParameters());
	btConstraintStatus attachFrames(btRigidBody* bodyA, btRigidBody* bodyB,
		const btConstraintLocalFrame& frameA, const btConstraintLocalFrame& frameB,
		const btTransform& actorToComA, const btTransform& actorToComB,
		const btPhysXRevoluteParameters& parameters,
		const btConstraintCommonParameters& common = btConstraintCommonParameters());
	btConstraintStatus setParameters(const btPhysXRevoluteParameters& parameters);
	btConstraintStatus setCommonParameters(const btConstraintCommonParameters& common);
	btConstraintStatus setFrames(const btTransform& frameA, const btTransform& frameB);
	btConstraintStatus step(btScalar dt);
	btScalar getAngle() const;
	btScalar getVelocity() const;
	bool isBroken() const;
	void getConstraintForce(btVector3& linear, btVector3& angular) const;
	btPhysXNativeCpuSolver getSolverType() const;
	const btConstraintStatus& getStatus() const { return m_status; }
};

#endif
