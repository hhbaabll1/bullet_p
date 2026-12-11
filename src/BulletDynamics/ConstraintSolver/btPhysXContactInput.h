/* Shared PhysX-style contact input and patch state. Bullet zlib license. */
#ifndef BT_PHYSX_CONTACT_INPUT_H
#define BT_PHYSX_CONTACT_INPUT_H

#include "btConstraintExtension.h"
#include <float.h>

enum btPhysXContactMaterialFlag
{
	BT_PHYSX_CONTACT_DISABLE_FRICTION = 1 << 0,
	BT_PHYSX_CONTACT_DISABLE_STRONG_FRICTION = 1 << 1,
	BT_PHYSX_CONTACT_ACCELERATION_SPRING = 1 << 4
};

enum btPhysXContactCombineMode
{
	BT_PHYSX_CONTACT_AVERAGE, BT_PHYSX_CONTACT_MIN, BT_PHYSX_CONTACT_MULTIPLY, BT_PHYSX_CONTACT_MAX
};

struct btPhysXContactMaterial
{
	btScalar m_staticFriction, m_dynamicFriction;
	btScalar m_restitution, m_damping;  // Negative restitution encodes stiffness.
	unsigned int m_flags;
	btPhysXContactMaterial() : m_staticFriction(0), m_dynamicFriction(0), m_restitution(0), m_damping(0), m_flags(0) {}

	btConstraintSpringMode getSpringMode() const
	{
		if (m_restitution >= 0) return BT_CONSTRAINT_NO_SPRING;
		return (m_flags & BT_PHYSX_CONTACT_ACCELERATION_SPRING) ? BT_CONSTRAINT_ACCELERATION_SPRING : BT_CONSTRAINT_FORCE_SPRING;
	}
};

struct btPhysXContactShapeMaterial
{
	btPhysXContactMaterial m_values;
	btPhysXContactCombineMode m_frictionCombine, m_restitutionCombine, m_dampingCombine;
	btPhysXContactShapeMaterial() : m_frictionCombine(BT_PHYSX_CONTACT_AVERAGE),
		m_restitutionCombine(BT_PHYSX_CONTACT_AVERAGE), m_dampingCombine(BT_PHYSX_CONTACT_AVERAGE) {}
};

// Use for shape or face materials. Callers can also supply resolved point
// materials directly, including contact modifications.
btConstraintStatus btCombinePhysXContactMaterials(const btPhysXContactShapeMaterial& a,
	const btPhysXContactShapeMaterial& b, btPhysXContactMaterial& out);

enum btPhysXContactBodyType
{
	BT_PHYSX_CONTACT_STATIC, BT_PHYSX_CONTACT_DYNAMIC, BT_PHYSX_CONTACT_KINEMATIC, BT_PHYSX_CONTACT_ARTICULATION
};

struct btPhysXContactShapeRef
{
	btConstraintObjectRef m_object;
	uint64_t m_shapeId, m_revision;
	btPhysXContactShapeRef(uint64_t id = 0, const btConstraintObjectRef& object = btConstraintObjectRef(), uint64_t revision = 0)
		: m_object(object), m_shapeId(id), m_revision(revision) {}
	bool operator==(const btPhysXContactShapeRef& other) const
	{
		return m_shapeId == other.m_shapeId && m_revision == other.m_revision && m_object == other.m_object;
	}
};

struct btPhysXContactPairKey
{
	btPhysXContactShapeRef m_shapes[2];  // Ordered. Point normals point from slot 1 to slot 0.
	bool operator==(const btPhysXContactPairKey& other) const
	{
		return m_shapes[0] == other.m_shapes[0] && m_shapes[1] == other.m_shapes[1];
	}
};

struct btPhysXContactEndpoint
{
	btPhysXContactShapeRef m_shape;
	btPhysXContactBodyType m_type;
	btScalar m_contactOffset, m_restOffset, m_torsionalPatchRadius, m_minTorsionalPatchRadius;
	btScalar m_maxContactImpulse, m_maxDepenetrationVelocity, m_offsetSlop;
	btScalar m_inverseMassScale, m_inverseInertiaScale;  // Effective pair-local scales for this endpoint.

	btPhysXContactEndpoint() : m_type(BT_PHYSX_CONTACT_STATIC), m_contactOffset(btScalar(.02)), m_restOffset(0),
		m_torsionalPatchRadius(0), m_minTorsionalPatchRadius(0), m_maxContactImpulse(FLT_MAX),
		m_maxDepenetrationVelocity(FLT_MAX), m_offsetSlop(0), m_inverseMassScale(1), m_inverseInertiaScale(1) {}
};

struct btPhysXContactSolverParameters
{
	btScalar m_bounceThresholdVelocity, m_frictionOffsetThreshold, m_frictionCorrelationDistance;
	btPhysXContactSolverParameters(btScalar lengthScale = 1, btScalar speedScale = 10)
		: m_bounceThresholdVelocity(btScalar(.2) * speedScale), m_frictionOffsetThreshold(btScalar(.04) * lengthScale),
		  m_frictionCorrelationDistance(btScalar(.025) * lengthScale) {}
};

struct btPhysXContactPoint
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btVector3 m_position, m_normal, m_targetVelocity;  // World axes, normal from slot 1 toward slot 0.
	btPhysXContactMaterial m_material;
	btScalar m_separation, m_maxImpulse;
	uint32_t m_faceIndex[2];  // UINT32_MAX means no feature index.
	bool m_hasMaxImpulse;    // Explicit stream override. The frame always holds the resolved limit.

	btPhysXContactPoint() : m_position(0, 0, 0), m_normal(0, 1, 0), m_targetVelocity(0, 0, 0),
		m_separation(0), m_maxImpulse(FLT_MAX), m_hasMaxImpulse(false)
	{
		m_faceIndex[0] = m_faceIndex[1] = UINT32_MAX;
	}
};

enum { BT_PHYSX_CONTACT_MAX_POINTS = 256, BT_PHYSX_CONTACT_MAX_FRICTION_PATCHES = 32 };

struct btPhysXContactPairInput
{
	uint64_t m_step;  // Monotonic fixed-step serial, also used by btConstraintFrameSnapshot.
	btPhysXContactEndpoint m_endpoints[2];
	btPhysXContactSolverParameters m_parameters;
	btScalar m_maxCCDSeparation;
	btScalar m_speculativeInflation;  // Additional scene detection distance. Rest offset is unchanged.
	bool m_hasTargetVelocity, m_disableStrongFriction;  // Stream flags. An explicitly authored zero target can set the first flag.
	btAlignedObjectArray<btPhysXContactPoint> m_points;
	btPhysXContactPairInput() : m_step(0), m_maxCCDSeparation(FLT_MAX), m_speculativeInflation(0),
		m_hasTargetVelocity(false), m_disableStrongFriction(false) {}
};

struct btPhysXContactFrame
{
	btPhysXContactPairKey m_key;
	btPhysXContactPairInput m_input;
	btScalar m_contactDistance, m_restDistance, m_maxImpulse;
	btScalar m_torsionalPatchRadius, m_minTorsionalPatchRadius, m_offsetSlop;
	btAlignedObjectArray<int> m_sourceIndices;  // Index of each retained point for impulse writeback.
	btPhysXContactFrame() : m_contactDistance(0), m_restDistance(0), m_maxImpulse(FLT_MAX),
		m_torsionalPatchRadius(0), m_minTorsionalPatchRadius(0), m_offsetSlop(0) {}
};

// Builds a backend-neutral frame from an ordered point stream. A validation
// failure leaves out intact. The frame owns its input and can outlive the stream.
btConstraintStatus btBuildPhysXContactFrame(const btPhysXContactPairInput& input, btPhysXContactFrame& out);

struct btPhysXContactPatchState
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXContactMaterial m_material;
	btVector3 m_localNormal[2], m_localAnchors[2][2];  // [endpoint][anchor], expressed at each endpoint COM.
	btQuaternion m_relativeRotation;
	int m_anchorCount;
	bool m_broken;

	btPhysXContactPatchState() : m_relativeRotation(0, 0, 0, 1), m_anchorCount(0), m_broken(false)
	{
		for (int i = 0; i < 2; ++i)
		{
			m_localNormal[i].setValue(0, 1, 0);
			m_localAnchors[i][0].setZero();
			m_localAnchors[i][1].setZero();
		}
	}
};

// One cache per ordered pair. Stores the patch state eligible for correlation
// next step. Preparation will still have to check normals, distances and materials.
class btPhysXContactPatchCache
{
	btPhysXContactPairKey m_key;
	uint64_t m_step;
	btAlignedObjectArray<btPhysXContactPatchState> m_patches;
public:
	btPhysXContactPatchCache() : m_step(0) {}
	const btAlignedObjectArray<btPhysXContactPatchState>* previousPatches(const btPhysXContactFrame& frame) const;
	// Publish after solve/writeback. An invalid or stale write preserves the last committed state.
	btConstraintStatus commit(const btPhysXContactFrame& frame, const btAlignedObjectArray<btPhysXContactPatchState>& patches);
	void invalidate() { m_patches.clear(); }  // Separation, shape/backend changes or removal.
};

#endif
