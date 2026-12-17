/* Reduced-coordinate step-boundary data. Bullet zlib license. */
#ifndef BT_PHYSX_ARTICULATION_CACHE_H
#define BT_PHYSX_ARTICULATION_CACHE_H

#include "BulletDynamics/Dynamics/btPhysXCpuScene.h"
#include "LinearMath/btSpatialAlgebra.h"

class btPhysXArticulation;
class btPhysXArticulationDynamics;

// Match PxArticulationCacheFlag. ALL excludes loads, incoming wrenches and targets.
struct btPhysXArticulationCacheFlag
{
	enum Enum
	{
		eVELOCITY = 1u, eACCELERATION = 1u << 1, ePOSITION = 1u << 2, eFORCE = 1u << 3,
		eLINK_VELOCITY = 1u << 4, eLINK_ACCELERATION = 1u << 5,
		eROOT_TRANSFORM = 1u << 6, eROOT_VELOCITIES = 1u << 7,
		eLINK_INCOMING_JOINT_FORCE = 1u << 10,
		eJOINT_TARGET_POSITIONS = 1u << 11, eJOINT_TARGET_VELOCITIES = 1u << 12,
		eLINK_FORCE = 1u << 13, eLINK_TORQUE = 1u << 14,
		eALL = eVELOCITY | eACCELERATION | ePOSITION | eLINK_VELOCITY |
			eLINK_ACCELERATION | eROOT_TRANSFORM | eROOT_VELOCITIES
	};
};

struct btPhysXArticulationResidual
{
	btPhysXCpuResidual m_position, m_velocity;
};

struct btPhysXArticulationRootLinkData
{
	btTransform m_transform{btTransform::getIdentity()}; // Actor, not COM.
	btVector3 m_worldLinVel{0,0,0}, m_worldAngVel{0,0,0};
	btVector3 m_worldLinAccel{0,0,0}, m_worldAngAccel{0,0,0};
};

// These outputs belong to a completed step. They are never applied as input.
struct btPhysXArticulationStepData
{
	btAlignedObjectArray<btScalar> m_jointAcceleration;
	btAlignedObjectArray<btSpatialMotionVector> m_linkAcceleration;
	btAlignedObjectArray<btSpatialForceVector> m_linkIncomingJointForce;
	btSpatialMotionVector m_rootAcceleration;
	btPhysXArticulationResidual m_residual;
};

class btPhysXArticulationCache
{
	friend class btPhysXArticulation;
	friend class btPhysXArticulationDynamics;
	const btPhysXArticulation* m_owner = nullptr;
	uint64_t m_definition = 0, m_generation = 0;
	bool m_fixed = false;
public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXArticulationRootLinkData m_rootLinkData;
	btAlignedObjectArray<btScalar> m_jointPosition, m_jointVelocity, m_jointAcceleration, m_jointForce;
	btAlignedObjectArray<btScalar> m_jointTargetPositions, m_jointTargetVelocities;
	btAlignedObjectArray<btSpatialMotionVector> m_linkVelocity, m_linkAcceleration;
	btAlignedObjectArray<btSpatialForceVector> m_linkIncomingJointForce, m_externalForces;
	btAlignedObjectArray<btVector3> m_linkForce, m_linkTorque;
	// Preserve locked components of partial spherical joints across a state round trip.
	btAlignedObjectArray<btVector3> m_sphericalPositionResidual;
	// Row-major query outputs. Linear xyz precedes angular xyz. The floating
	// root contributes six columns before joint DOFs. A fixed root is omitted.
	int m_jacobianRows = 0, m_jacobianCols = 0, m_massMatrixSize = 0;
	btAlignedObjectArray<btScalar> m_denseJacobian, m_massMatrix;
	btAlignedObjectArray<btScalar> m_gravityCompensationForce, m_coriolisForce;
	btAlignedObjectArray<btScalar> m_centroidalMomentumMatrix, m_centroidalMomentumBias;
	void release();
};
#endif
