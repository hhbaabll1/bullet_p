/* Scene input and callbacks for PhysX CPU contacts. Bullet zlib license. */
#ifndef BT_PHYSX_CONTACT_SCENE_H
#define BT_PHYSX_CONTACT_SCENE_H

#include "BulletDynamics/ConstraintSolver/btPhysXContactInput.h"

class btCollisionObject;
class btCollisionShape;
class btPersistentManifold;

struct btPhysXContactSceneParameters
{
	btScalar m_lengthScale, m_meshContactMargin;
	btPhysXContactSolverParameters m_solver;

	explicit btPhysXContactSceneParameters(btScalar lengthScale = 1, btScalar speedScale = 10)
		: m_lengthScale(lengthScale), m_meshContactMargin(btScalar(.01) * lengthScale),
		  m_solver(lengthScale, speedScale) {}
};

struct btPhysXContactSceneShapeSettings
{
	btPhysXContactEndpoint m_endpoint;
	btPhysXContactShapeMaterial m_material;
	bool m_trigger, m_speculativeCcd;

	btPhysXContactSceneShapeSettings() : m_trigger(false), m_speculativeCcd(false) {}
};

struct btPhysXContactSceneShape
{
	const btCollisionObject* m_object;
	const btCollisionShape* m_shape;
	uint64_t m_id;
	int m_leaf;  // Depth-first collision leaf index, 0 for an ordinary shape.
};

enum btPhysXContactScenePairFlag
{
	BT_PHYSX_SCENE_DETECT = 1 << 0,
	BT_PHYSX_SCENE_SOLVE = 1 << 1,
	BT_PHYSX_SCENE_MODIFY = 1 << 2,
	BT_PHYSX_SCENE_NOTIFY_FOUND = 1 << 3,
	BT_PHYSX_SCENE_NOTIFY_PERSISTS = 1 << 4,
	BT_PHYSX_SCENE_NOTIFY_LOST = 1 << 5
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

class btPhysXContactSceneCallbacks
{
public:
	virtual ~btPhysXContactSceneCallbacks() {}
	virtual unsigned int filterPair(const btPhysXContactSceneShape&, const btPhysXContactSceneShape&, bool trigger)
	{
		return BT_PHYSX_SCENE_DETECT | (trigger ? 0 : BT_PHYSX_SCENE_SOLVE);
	}
	// Part and triangle refer to the original Bullet mesh or terrain, or -1.
	virtual void sampleMaterial(const btPhysXContactSceneShape&, int part, int face, btPhysXContactShapeMaterial&) {}
	virtual void modifyContacts(const btPhysXContactSceneShape&, const btPhysXContactSceneShape&, btPhysXContactSceneEdit&) {}
};

enum btPhysXContactSceneEventType
{
	BT_PHYSX_SCENE_TOUCH_FOUND, BT_PHYSX_SCENE_TOUCH_PERSISTS, BT_PHYSX_SCENE_TOUCH_LOST
};

struct btPhysXContactSceneEvent
{
	btPhysXContactSceneShape m_shapes[2];
	btPhysXContactSceneEventType m_type;
	bool m_trigger;
	int m_detectedPoints;
	const btPersistentManifold* m_manifold;  // Optional solver marker for a live touch.
	const btPhysXContactFrame* m_frame;      // Prepared input for a live contact, until the next detection.
};

#endif
