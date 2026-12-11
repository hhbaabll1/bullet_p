/* Private adapter for the pinned PhysX CPU geometry and PCM. Bullet zlib license. */
#ifndef BT_PHYSX_SCENE_GEOMETRY_H
#define BT_PHYSX_SCENE_GEOMETRY_H

#include "LinearMath/btAlignedObjectArray.h"
#include "LinearMath/btTransform.h"
#include <memory>

class btCollisionShape;

struct btPhysXSceneGeometryPoint
{
	btVector3 m_position, m_normal;
	btScalar m_separation;
	int m_part[2], m_face[2];
};

class btPhysXSceneGeometryCache
{
	struct State;
	std::unique_ptr<State> m_state;
	friend class btPhysXSceneGeometry;
public:
	btPhysXSceneGeometryCache();
	~btPhysXSceneGeometryCache();
	void reset();
};

class btPhysXSceneGeometry
{
	struct State;
	std::shared_ptr<State> m_state;
public:
	static bool available();
	static bool supports(const btCollisionShape& shape);
	bool build(const btCollisionShape& shape);
	bool supportsPair(const btPhysXSceneGeometry& other) const;
	btScalar boundsRadius(const btTransform& pose) const;
	void generate(const btPhysXSceneGeometry& other, const btTransform& pose, const btTransform& otherPose,
		btScalar contactDistance, btScalar lengthScale, btScalar meshContactMargin, btPhysXSceneGeometryCache& cache,
		btAlignedObjectArray<btPhysXSceneGeometryPoint>& points) const;
	bool overlap(const btPhysXSceneGeometry& other, const btTransform& pose, const btTransform& otherPose) const;
};

#endif
