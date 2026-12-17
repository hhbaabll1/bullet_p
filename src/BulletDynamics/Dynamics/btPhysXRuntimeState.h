/* Optional CPU motion and sleep state. Bullet zlib license. */
#ifndef BT_PHYSX_RUNTIME_STATE_H
#define BT_PHYSX_RUNTIME_STATE_H

#include "btPhysXTgsStep.h"
#include "LinearMath/btAlignedObjectArray.h"

// The two clearable accumulators in PxRigidBody. All vectors are world
// space and about the COM. Conversion happens when a load is submitted.
struct btPhysXForceMode
{
	enum Enum { eFORCE, eIMPULSE, eVELOCITY_CHANGE, eACCELERATION };
};

struct btPhysXForceState
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btVector3 m_linear, m_angular, m_linearStep, m_angularStep;
	bool m_retain, m_accelerationDirty;
	btPhysXForceState() : m_linear(0,0,0), m_angular(0,0,0), m_linearStep(0,0,0), m_angularStep(0,0,0),
		m_retain(false), m_accelerationDirty(false) {}
	bool valid() const;
	bool loaded() const
	{
		return !m_linear.isZero() || !m_angular.isZero() || !m_linearStep.isZero() || !m_angularStep.isZero();
	}
	btVector3 linearDelta(btScalar dt) const { return m_linearStep + m_linear*dt; }
	btVector3 angularDelta(btScalar dt) const { return m_angularStep + m_angular*dt; }
	void consume(bool reset = false)
	{
		m_linearStep.setZero();
		m_angularStep.setZero();
		if (!m_retain || reset)
		{
			m_linear.setZero();
			m_angular.setZero();
			m_accelerationDirty = false;
		}
	}
};

// Mass-normalized kinetic energy thresholds. The defaults use PxTolerancesScale::speed=10.
struct btPhysXRuntimeSettings
{
	btScalar m_sleepThreshold, m_stabilizationThreshold, m_wakeCounterReset;
	bool m_enableStabilization;
	explicit btPhysXRuntimeSettings(btScalar speed = 10)
		: m_sleepThreshold(btScalar(5e-5)*speed*speed),
		  m_stabilizationThreshold(btScalar(2.5e-5)*speed*speed),
		  m_wakeCounterReset(btScalar(.4f)), m_enableStabilization(false) {}
	static btPhysXRuntimeSettings articulation(btScalar speed = 10)
	{
		btPhysXRuntimeSettings s(speed);
		s.m_stabilizationThreshold = btScalar(5e-6)*speed*speed;
		return s;
	}
	bool valid() const;
};

struct btPhysXMotionSettings
{
	btScalar m_linearDamping, m_angularDamping, m_maxLinearVelocity, m_maxAngularVelocity;
	bool m_disableGravity;
	btPhysXMotionSettings() : m_linearDamping(0), m_angularDamping(btScalar(.05)),
		m_maxLinearVelocity(btScalar(1e16)), m_maxAngularVelocity(100), m_disableGravity(false) {}
	static btPhysXMotionSettings link(btScalar length = 1)
	{
		btPhysXMotionSettings p;
		p.m_linearDamping = btScalar(.05);
		p.m_maxLinearVelocity = 100 * length;
		p.m_maxAngularVelocity = 50;
		return p;
	}
	bool valid() const;
};

// Each articulation link retains its own low-energy accumulator. Only the
// maximum timer controls the state of the entire articulation.
struct btPhysXSleepFilter
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btScalar m_wakeCounter;
	btVector3 m_linear, m_angular;
	btPhysXSleepFilter() : m_wakeCounter(0), m_linear(0,0,0), m_angular(0,0,0) {}
};

struct btPhysXRuntimeState
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXRuntimeSettings m_settings;
	btAlignedObjectArray<btPhysXMotionSettings> m_motion;
	btAlignedObjectArray<btPhysXSleepFilter> m_filters;
	btScalar m_wakeCounter, m_freezeTime, m_accelerationScale;
	bool m_sleeping, m_frozen, m_readyForSleep;
	// Scene bookkeeping, not persistent dynamics. Detect sleep -> wake
	// even when successive fetches observe the same final state.
	unsigned m_sleepTransitions = 0;
	btPhysXRuntimeState() : m_wakeCounter(0), m_freezeTime(btScalar(1.5)), m_accelerationScale(1),
		m_sleeping(false), m_frozen(false), m_readyForSleep(false) {}
	bool enabled() const { return m_filters.size() != 0; }
	bool valid(int count) const;
	bool configure(int count, const btPhysXRuntimeSettings& settings, bool articulation, btScalar length = 1);
	bool setCounter(btScalar value);
	void wake(bool reset = true);
	void sleep();
	void update(int index, btScalar dt, const btVector3& linear, const btVector3& localAngular,
		const btVector3& inertia, btScalar inverseMass, int interactions, bool rigid, bool staticTouch);
	void finishUpdate();
};

struct btPhysXRigidRuntimeSnapshot
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXRuntimeState m_runtime;
	btPhysXForceState m_forces;
	btPhysXTgsRigidBodySettings m_tgs;
	btVector3 m_linearFactor, m_angularFactor;
	btTransform m_pose;
	btVector3 m_linearVelocity, m_angularVelocity, m_force, m_torque;
	btPhysXRigidRuntimeSnapshot() : m_linearFactor(1,1,1), m_angularFactor(1,1,1), m_pose(btTransform::getIdentity()), m_linearVelocity(0,0,0),
		m_angularVelocity(0,0,0), m_force(0,0,0), m_torque(0,0,0) {}
};
#endif
