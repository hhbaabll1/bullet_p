/* Scene input and callbacks for PhysX CPU contacts. Bullet zlib license. */
#ifndef BT_PHYSX_CONTACT_SCENE_H
#define BT_PHYSX_CONTACT_SCENE_H

#include "btPhysXSceneGeometry.h"

class btCollisionObject;
class btCollisionShape;
class btPersistentManifold;

enum btPhysXScenePairFilteringMode
{
	BT_PHYSX_PAIR_KEEP, BT_PHYSX_PAIR_SUPPRESS, BT_PHYSX_PAIR_KILL
};

struct btPhysXSceneFilterData
{
	uint32_t word0, word1, word2, word3;
	btPhysXSceneFilterData(uint32_t a=0, uint32_t b=0, uint32_t c=0, uint32_t d=0)
		: word0(a), word1(b), word2(c), word3(d) {}
	bool operator==(const btPhysXSceneFilterData& rhs) const
	{
		return word0==rhs.word0 && word1==rhs.word1 && word2==rhs.word2 && word3==rhs.word3;
	}
};

// Counts per discrete detection pass and per leaf pair (including empty results).
struct btPhysXNarrowPhaseStatistics
{
	int m_ccdSweeps = 0, m_ccdResweeps = 0, m_ccdUnsupported = 0, m_ccdPasses = 0;
	int m_pcmPairs = 0, m_legacyPairs = 0;
	int m_contactCacheHits = 0, m_contactCacheMisses = 0;
};

struct btPhysXCcdBodySettings
{
	bool m_enableCcd = false, m_enableCcdFriction = false;
	bool m_enableCcdMaxContactImpulse = false;  // Uses the existing endpoint limit.
	btScalar m_minAdvanceCoefficient = btScalar(.15);
};

// Last actual step. Capacity is retained until explicitly flushed. The
// stream contains pair descriptors and extra data, not solver contacts.
struct btPhysXContactReportBufferStats
{
	uint32_t m_capacityBytes=0, m_usedBytes=0, m_growthCount=0;
	uint32_t m_invalidActorPairs=0, m_incompleteActorPairs=0;
	uint32_t m_droppedPairs=0, m_droppedExtraData=0;
	bool overflowed() const { return m_invalidActorPairs || m_incompleteActorPairs; }
};

struct btPhysXContactSceneParameters
{
	btPhysXNarrowPhaseOptions m_narrowPhase;
	btScalar m_lengthScale, m_meshContactMargin;
	btPhysXContactSolverParameters m_solver;
	uint32_t m_contactReportStreamBufferSize = 8192;
	bool m_disableContactReportBufferResize = false;
	bool m_enableCcd = false, m_disableCcdResweep = false;
	int m_ccdMaxPasses = 1;
	btScalar m_ccdThreshold = FLT_MAX, m_ccdMaxSeparation;
	// For the default shader only. A user filter supplies its own pair flags.
	unsigned int m_ccdPairFlags = 0;
	btPhysXScenePairFilteringMode m_staticKinematic = BT_PHYSX_PAIR_SUPPRESS;
	btPhysXScenePairFilteringMode m_kinematicKinematic = BT_PHYSX_PAIR_SUPPRESS;

	explicit btPhysXContactSceneParameters(btScalar lengthScale = 1, btScalar speedScale = 10)
		: m_lengthScale(lengthScale), m_meshContactMargin(btScalar(.01) * lengthScale),
		  m_solver(lengthScale, speedScale), m_ccdMaxSeparation(btScalar(.04)*lengthScale) {}
};

struct btPhysXContactSceneShapeSettings
{
	// Optional cooked or callback geometry relative to the collision leaf.
	// Empty keeps the original conversion of the Bullet shape.
	btPhysXSceneGeometry m_geometry;
	btTransform m_geometryPose = btTransform::getIdentity();
	btPhysXContactEndpoint m_endpoint;
	btPhysXContactShapeMaterial m_material;
	btPhysXSceneFilterData m_filterData;
	bool m_trigger, m_speculativeCcd;
	bool m_enabled = true;  // A disabled leaf participates in neither overlap nor contact generation.
	bool m_forceStaticKinematic = false, m_forceKinematicKinematic = false;

	btPhysXContactSceneShapeSettings() : m_trigger(false), m_speculativeCcd(false) {}

	// Copied once at assignment. Empty uses m_material. A single material overrides all face indices.
	typedef btAlignedObjectArray<btPhysXContactShapeMaterial> MeshMaterials;
	bool setMeshMaterials(const MeshMaterials& materials);
	const MeshMaterials* getMeshMaterials() const { return m_meshMaterials.get(); }
private:
	std::shared_ptr<const MeshMaterials> m_meshMaterials;
};

enum btPhysXSceneAttribute
{
	BT_PHYSX_SCENE_STATIC = 1, BT_PHYSX_SCENE_DYNAMIC = 2, BT_PHYSX_SCENE_LINK = 4,
	BT_PHYSX_SCENE_KINEMATIC = 8, BT_PHYSX_SCENE_TRIGGER = 16, BT_PHYSX_SCENE_CUSTOM = 32
};

struct btPhysXContactSceneShape
{
	const btCollisionObject* m_object;
	const btCollisionShape* m_shape;
	uint64_t m_id;
	int m_leaf;  // Depth-first collision leaf index, 0 for an ordinary shape.
	btPhysXSceneFilterData m_filterData;
	unsigned int m_attributes;
	btPhysXSceneGeometry::Type m_geometryType;
};

enum btPhysXContactScenePairFlag
{
	BT_PHYSX_SCENE_DETECT = 1 << 0,
	BT_PHYSX_SCENE_SOLVE = 1 << 1,
	BT_PHYSX_SCENE_MODIFY = 1 << 2,
	BT_PHYSX_SCENE_NOTIFY_FOUND = 1 << 3,
	BT_PHYSX_SCENE_NOTIFY_PERSISTS = 1 << 4,
	BT_PHYSX_SCENE_NOTIFY_LOST = 1 << 5,
	BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY = 1 << 6,
	BT_PHYSX_SCENE_POST_SOLVER_VELOCITY = 1 << 7,
	BT_PHYSX_SCENE_CONTACT_EVENT_POSE = 1 << 8,
	BT_PHYSX_SCENE_DETECT_CCD = 1 << 9,
	BT_PHYSX_SCENE_NOTIFY_CCD = 1 << 10,
	BT_PHYSX_SCENE_NOTIFY_CONTACT_POINTS = 1 << 11,
	BT_PHYSX_SCENE_CONTACT_DEFAULT = BT_PHYSX_SCENE_DETECT | BT_PHYSX_SCENE_SOLVE,
	BT_PHYSX_SCENE_TRIGGER_DEFAULT = BT_PHYSX_SCENE_DETECT | BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_LOST
};

enum btPhysXSceneFilterFlag
{
	BT_PHYSX_FILTER_DEFAULT = 0, BT_PHYSX_FILTER_KILL = 1, BT_PHYSX_FILTER_SUPPRESS = 2,
	BT_PHYSX_FILTER_CALLBACK = 4, BT_PHYSX_FILTER_NOTIFY = 8 | BT_PHYSX_FILTER_CALLBACK
};

// Stateful filtering is optional. The shader runs on overlap creation or refilter.
// Return NOTIFY from pairFound to track the overlap, including suppressed pairs.
class btPhysXContactSceneFilter
{
public:
	virtual ~btPhysXContactSceneFilter() {}
	virtual unsigned int filterShader(const btPhysXContactSceneShape&, const btPhysXContactSceneShape&,
		unsigned int& pairFlags) = 0;
	virtual unsigned int pairFound(uint64_t, const btPhysXContactSceneShape&, const btPhysXContactSceneShape&,
		unsigned int&) { return BT_PHYSX_FILTER_DEFAULT; }
	// Shape pointers for removed endpoints are null. Identity and filter data remain available.
	virtual void pairLost(uint64_t, const btPhysXContactSceneShape&, const btPhysXContactSceneShape&, bool) {}
	virtual bool statusChange(uint64_t&, unsigned int& /*pairFlags*/, unsigned int& /*filterFlags*/) { return false; }
};

struct btPhysXContactSceneEdit
{
	btPhysXContactPoint* m_points;
	int m_count;
	btScalar m_inverseMassScale[2], m_inverseInertiaScale[2];
	bool m_hasTargetVelocity;

	// Tangential and normal target velocity are in slot 0 relative to slot 1.
	void ignore(int index)
	{
		m_points[index].m_hasMaxImpulse = true;
		m_points[index].m_maxImpulse = 0;
	}
};

struct btPhysXCcdContact
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXContactSceneShape m_shapes[2];
	uint64_t m_pairId;
	int m_pass;  // Zero based. Fraction is relative to this sweep segment.
	btScalar m_fraction, m_penetration, m_advance = 0;
	btPhysXContactPoint m_point;
	btScalar m_normalImpulse = 0;
	btVector3 m_frictionImpulse{0,0,0}; // on slot 0
	btVector3 m_preLinear[2], m_postLinear[2], m_preAngular[2], m_postAngular[2];
	btTransform m_impactPose[2];
	bool m_responded = false, m_clipped = false;
};

struct btPhysXContactReportPoint
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btVector3 m_position, m_normal, m_impulse;  // World normal impulse on slot 0.
	btScalar m_separation;
	uint32_t m_faceIndex[2];
	int m_sourceIndex;
};

struct btPhysXContactReport;
struct btPhysXContactSceneEvent;

class btPhysXContactSceneCallbacks
{
public:
	virtual ~btPhysXContactSceneCallbacks() {}
	// Read only. After the substep's individual break notifications, dispatch
	// one batch of triggers, then one contact report per actor pair.
	virtual void onTrigger(const btPhysXContactSceneEvent*, int) {}
	virtual void onContact(const btPhysXContactReport&) {}
	// Compatibility stream in detection order, once per substep with events.
	// The events, frames and manifolds are borrowed until the next detection.
	virtual void onSceneEvents(const btPhysXContactSceneEvent*, int) {}
	virtual unsigned int filterPair(const btPhysXContactSceneShape&, const btPhysXContactSceneShape&, bool trigger)
	{
		return BT_PHYSX_SCENE_DETECT | (trigger ? 0 : BT_PHYSX_SCENE_SOLVE);
	}
	// Part and triangle refer to the original Bullet mesh or terrain, or -1.
	virtual void sampleMaterial(const btPhysXContactSceneShape&, int part, int face, btPhysXContactShapeMaterial&) {}
	// Called only for a CCD hit with MODIFY. Set m_hasMaxImpulse and m_maxImpulse=0 to ignore.
	virtual void modifyCcdContact(const btPhysXContactSceneShape&, const btPhysXContactSceneShape&, btPhysXContactPoint&) {}
	virtual void modifyContacts(const btPhysXContactSceneShape&, const btPhysXContactSceneShape&, btPhysXContactSceneEdit&) {}
};

enum btPhysXContactSceneEventType
{
	BT_PHYSX_SCENE_TOUCH_FOUND, BT_PHYSX_SCENE_TOUCH_PERSISTS, BT_PHYSX_SCENE_TOUCH_LOST, BT_PHYSX_SCENE_TOUCH_CCD
};

struct btPhysXContactSceneEvent
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXContactSceneShape m_shapes[2];
	btPhysXContactSceneEventType m_type;
	bool m_trigger;
	int m_detectedPoints;
	int m_substep = -1;  // Within stepSimulation. -1 for standalone detection.
	int m_contactPass = 0;  // Discrete 0, CCD 1..N.
	unsigned int m_eventFlags = 0, m_pairFlags = 0; // NOTIFY bits raised, and requested pair flags.
	uint64_t m_actorIds[2] = {};  // Stable through removal. Never group by a released pointer.
	const btPhysXContactReportPoint* m_reportPoints = nullptr;
	int m_reportPointCount = 0;  // Only with NOTIFY_CONTACT_POINTS and live contact data.
	int m_ccdContact = -1;  // Index in getSceneCcdContacts(), or -1 for discrete events.
	const btPersistentManifold* m_manifold;  // Optional solver marker for a live touch.
	const btPhysXContactFrame* m_frame;      // Prepared input for a live contact, until the next detection.
	uint64_t m_pairId;
	bool m_actorPairFirstTouch, m_actorPairLostTouch;
	unsigned int m_removedShapeMask, m_removedActorMask;  // bit i means slot i was removed
	bool m_extraDataDropped = false;
	unsigned int m_extraData;  // valid PRE / POST / POSE bits, never set for triggers or lost touch
	btVector3 m_preLinear[2], m_preAngular[2], m_postLinear[2], m_postAngular[2];
	btTransform m_eventPose[2];  // World COM, preserved for existing readers.
	btTransform m_actorPose[2];  // CONTACT_EVENT_POSE in the actor frame.
};

// Borrowed until detection, actor/shape removal or scene reconfiguration.
// The first requesting pair of each pass supplies that pass's extra data.
struct btPhysXContactReport
{
	const btCollisionObject* m_actors[2];
	unsigned int m_removedActorMask;
	int m_substep;
	const btPhysXContactSceneEvent* m_pairs;
	int m_pairCount;
	const int* m_extraDataIndices;  // Indices into m_pairs, in contact pass order.
	int m_extraDataCount;
	bool m_incomplete;  // Partial stream. Failed initial reservations have no header.
};

#endif
