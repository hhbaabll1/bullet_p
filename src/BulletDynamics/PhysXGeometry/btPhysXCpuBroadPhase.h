/* Internal bridge to the pinned CPU lowlevelaabb sources. Bullet zlib license. */
#ifndef BT_PHYSX_CPU_BROAD_PHASE_H
#define BT_PHYSX_CPU_BROAD_PHASE_H
#include "../Dynamics/btPhysXCpuScene.h"
#include <set>

struct btPhysXCpuBounds
{
	btVector3 lo, hi;
	int proxy, leaf;
	bool fixed, kinematic;
};
struct btPhysXCpuBroadPhaseState
{
	typedef std::pair<int,int> Pair;
	virtual ~btPhysXCpuBroadPhaseState() {}
	virtual bool update(const std::vector<btPhysXCpuBounds>& input, std::set<Pair>& overlaps, int& outside) = 0;
	static btPhysXCpuBroadPhaseState* create(const btPhysXCpuSceneSettings&);
};
#endif
