#ifndef NATIVE_CONTACT_FIXTURE_H
#define NATIVE_CONTACT_FIXTURE_H

#include "BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h"
#include <memory>

namespace ExtendedContactFixture { struct Link; }

typedef btPhysXTgsRigidBodyState NativeContactBody;

struct NativeContactResult
{
	NativeContactBody m_bodies[2];
	btAlignedObjectArray<NativeContactBody> m_treeLinks[2];
	// Native writeback order is patch order. Use the same order when comparing multiple patches.
	btAlignedObjectArray<btScalar> m_normalImpulses;
	btAlignedObjectArray<btVector3> m_frictionImpulses;  // Native per-anchor output for single-patch blocks.
	int m_frictionPatchCount, m_constraintBytes;
	bool m_seededFrictionCache;
	NativeContactResult() : m_frictionPatchCount(0), m_constraintBytes(0), m_seededFrictionCache(false) {}
};

// A live PhysX foundation must outlive this fixture. Each instance owns one
// pair's native friction allocation until the following fixed step.
class NativeContactFixture
{
	class Allocator;
	std::unique_ptr<Allocator> m_memory;
	btPhysXContactPairKey m_key;
	uint64_t m_step;
	unsigned char* m_friction;
	unsigned char m_frictionCount;
public:
	NativeContactFixture();
	~NativeContactFixture();
	btConstraintStatus solve(const btPhysXContactFrame& frame, const NativeContactBody (&initial)[2],
		btScalar dt, int positions, int velocities, NativeContactResult& result, const ExtendedContactFixture::Link* links = 0);
};

#endif
