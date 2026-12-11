/* Bullet reduced-coordinate articulation couplings. Bullet zlib license. */
#ifndef BT_PHYSX_ARTICULATION_COUPLINGS_H
#define BT_PHYSX_ARTICULATION_COUPLINGS_H

#include "BulletDynamics/ConstraintSolver/btConstraintExtension.h"
#include <cfloat>
#include <vector>

// Links and axes are resolved within the owning articulation. Link 0 is the base.
struct btPhysXArticulationAxisRef
{
	int m_link;
	btConstraintAxis m_axis;

	btPhysXArticulationAxisRef(int link = 0, btConstraintAxis axis = BT_CONSTRAINT_X) : m_link(link), m_axis(axis) {}
};

struct btPhysXArticulationMimicJoint
{
	btPhysXArticulationAxisRef m_a, m_b;
	// qA + ratio * qB + offset = 0. Two positive compliance parameters enable the spring.
	btScalar m_ratio, m_offset, m_naturalFrequency, m_dampingRatio;

	btPhysXArticulationMimicJoint() : m_ratio(1), m_offset(0), m_naturalFrequency(0), m_dampingRatio(0) {}
};

struct btPhysXArticulationTendonSpring
{
	btScalar m_stiffness, m_damping, m_offset, m_limitStiffness;

	btPhysXArticulationTendonSpring() : m_stiffness(0), m_damping(0), m_offset(0), m_limitStiffness(0) {}
};

struct btPhysXArticulationTendonLength
{
	btScalar m_restLength, m_lower, m_upper;

	// PhysX uses the inverted float endpoints as the unset range.
	btPhysXArticulationTendonLength() : m_restLength(0), m_lower(FLT_MAX), m_upper(-FLT_MAX) {}
};

struct btPhysXArticulationTendonJoint
{
	int m_parent;  // Tendon node index. The first node is the root and uses -1.
	btPhysXArticulationAxisRef m_joint;
	btScalar m_coefficient, m_recipCoefficient;  // Length measurement and effort scaling.

	btPhysXArticulationTendonJoint() : m_parent(-1), m_coefficient(1), m_recipCoefficient(1) {}
};

struct btPhysXArticulationFixedTendon
{
	btPhysXArticulationTendonSpring m_spring;
	btPhysXArticulationTendonLength m_length;
	// The root locates the common reaction link. Other nodes name active inbound axes.
	btAlignedObjectArray<btPhysXArticulationTendonJoint> m_joints;
};

struct btPhysXArticulationAttachment
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	int m_parent, m_link;
	btScalar m_coefficient;
	btVector3 m_offset;
	// ACTOR follows PhysX createAttachment's input conversion. COM is the
	// stored offset used by the PhysX setRelativeOffset/getRelativeOffset path.
	btConstraintFrameSpace m_offsetFrame;
	btPhysXArticulationTendonLength m_length;  // Per-leaf rest length and bounds.

	btPhysXArticulationAttachment() : m_parent(-1), m_link(0), m_coefficient(1), m_offset(0, 0, 0),
		m_offsetFrame(BT_CONSTRAINT_ACTOR_FRAME) {}
};

struct btPhysXArticulationSpatialTendon
{
	btPhysXArticulationTendonSpring m_spring;
	btAlignedObjectArray<btPhysXArticulationAttachment> m_attachments;
};

struct btPhysXArticulationCouplings
{
	btAlignedObjectArray<btPhysXArticulationMimicJoint> m_mimicJoints;
	// Tendon records own their member arrays. Vector assignment preserves
	// those lifetimes when a descriptor is replaced.
	std::vector<btPhysXArticulationFixedTendon> m_fixedTendons;
	std::vector<btPhysXArticulationSpatialTendon> m_spatialTendons;

	bool empty() const { return !m_mimicJoints.size() && m_fixedTendons.empty() && m_spatialTendons.empty(); }
};

#endif
