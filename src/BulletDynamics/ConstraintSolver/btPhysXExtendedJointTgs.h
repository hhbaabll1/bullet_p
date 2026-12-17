/* CPU TGS 1D blocks for articulation endpoints. Bullet zlib license. */
#ifndef BT_PHYSX_EXTENDED_JOINT_TGS_H
#define BT_PHYSX_EXTENDED_JOINT_TGS_H
#include "btPhysXJointTgsCommon.h"
#include "BulletDynamics/Dynamics/btPhysXTgsBody.h"

// Borrow endpoints until the final sweep. The caller advances each shared
// rigid body / tree once after all blocks have run a position iteration.
class btPhysXExtendedJointTgs
{
	struct Row : btPhysXTgsRowConstants
	{
		btPhysXTgs1DRow source;
		btSpatialForceVector jac[2];
		btSpatialMotionVector delta[2];
		btVector3 arm[2];
		btScalar response, reciprocal, impulse, pending;
		int index;
	};
	btConstraintValueArray<Row> m_rows;
	btPhysXTgsEndpoint m_endpoints[2];
	uint64_t m_versions[2], m_serial;
	btScalar m_linear[2], m_angular[2], m_breakForce, m_breakTorque;
	btVector3 m_offset;
	btPhysXTgsStep m_step;
	int m_iteration;

public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXExtendedJointTgs() : m_versions{0,0}, m_serial(0), m_linear{1,1}, m_angular{1,1},
		m_breakForce(SIMD_INFINITY), m_breakTorque(SIMD_INFINITY), m_offset(0,0,0), m_step(0,1,0), m_iteration(0) {}
	// PhysX 5.6.1 prepares independent endpoint deltas, then applies both
	// impulses together. Optional coupled prep includes cross terms in J M^-1 Jt.
	btConstraintStatus prepare(uint64_t serial, const btPhysXTgsStep& step, const btPhysXTgsJointRows& source,
		const btPhysXTgsEndpoint& a, const btPhysXTgsEndpoint& b, const btPhysXTgsSettings& settings = btPhysXTgsSettings(),
		bool coupled = false, btScalar lengthScale = 1);
	btConstraintStatus solveIteration(btPhysXTgsRigidBody* a = 0, btPhysXTgsRigidBody* b = 0);
	btConstraintStatus finish(btPhysXTgsFeedback& feedback) const;
	int getRowCount() const { return m_rows.size(); }
	int getSourceIndex(int index) const { return m_rows[index].index; }
	btScalar getResponse(int index) const { return m_rows[index].response; }
	btScalar getImpulse(int index) const { return m_rows[index].impulse; }
};
#endif
