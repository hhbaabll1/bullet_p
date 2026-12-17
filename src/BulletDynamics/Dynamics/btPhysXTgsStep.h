/* Shared CPU TGS step timing and pose integration. Bullet zlib license. */
#ifndef BT_PHYSX_TGS_STEP_H
#define BT_PHYSX_TGS_STEP_H

#include "LinearMath/btTransform.h"
#include <climits>

// An unset limit or iteration count inherits the active TGS world's setting.
struct btPhysXTgsRigidBodySettings
{
	btScalar m_maxLinearVelocity, m_maxAngularVelocity;
	int m_positionIterations, m_velocityIterations;
	btPhysXTgsRigidBodySettings() : m_maxLinearVelocity(-1), m_maxAngularVelocity(-1),
		m_positionIterations(0), m_velocityIterations(0) {}
	bool valid() const;
	void includeIterations(int& positions, int& velocities) const
	{
		if (m_positionIterations)
		{
			positions = btMax(positions, m_positionIterations);
			velocities = btMax(velocities, m_velocityIterations);
		}
	}
};

inline btVector3 btPhysXTgsAxisMask(const btVector3& factor)
{
	return btVector3(factor.x() != 0, factor.y() != 0, factor.z() != 0);
}

inline bool btPhysXTgsValidIterationCounts(int positions, int velocities)
{
	return positions > 0 && velocities >= 0 && velocities <= INT_MAX - positions;
}

struct btPhysXTgsStep
{
	btScalar m_dt, m_positionDt;
	int m_positions, m_iterations;
	btPhysXTgsStep(btScalar dt, int positions, int velocities)
		: m_dt(dt), m_positionDt(dt / btScalar(positions)), m_positions(positions), m_iterations(positions + velocities) {}
	bool isPositionIteration(int iteration) const { return iteration < m_positions; }
	btScalar elapsedPositionTime(int iteration) const
	{
		return isPositionIteration(iteration) ? m_positionDt * btScalar(iteration) : m_dt;
	}
};

inline btQuaternion btPhysXTgsAdvanceRotation(const btQuaternion& rotation, const btVector3& angularVelocity, btScalar dt)
{
	const btScalar speed = angularVelocity.length();
	if (speed > 0)
	{
		const btQuaternion delta(angularVelocity / speed, speed * dt);
		return (delta * rotation).normalized();
	}
	return rotation;
}

inline void btPhysXTgsAdvancePose(btTransform& pose, const btVector3& linearVelocity,
	const btVector3& angularVelocity, btScalar dt)
{
	pose.getOrigin() += linearVelocity * dt;
	if (angularVelocity.length2() > 0)
		pose.setRotation(btPhysXTgsAdvanceRotation(pose.getRotation(), angularVelocity, dt));
}

#endif
