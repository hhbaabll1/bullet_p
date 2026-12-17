/* Synchronous CPU implementation of the NpImmediateMode broadphase bridge. */
#include "btPhysXCpuBroadPhase.h"
#include "BpBroadPhase.h"
#include "BpBroadPhaseUpdate.h"
#include "PxcScratchAllocator.h"
#include <algorithm>

namespace
{
class CpuBroadPhase : public btPhysXCpuBroadPhaseState
{
	std::shared_ptr<GeometryFoundation> owner;
	btPhysXCpuSceneSettings settings;
	Bp::BroadPhase* bp = nullptr;
	PxcScratchAllocator scratch;
	Bp::BpFilter filter{false,false};
	std::vector<PxBounds3> bounds;
	std::vector<Bp::FilterGroup::Enum> groups;
	std::vector<float> distance;
	std::vector<btPhysXCpuBounds> prior;
	std::set<Pair> pairs;

	bool reset()
	{
		if (bp) bp->release();
		pairs.clear();
		const PxBroadPhaseType::Enum types[] = { PxBroadPhaseType::eABP, PxBroadPhaseType::ePABP,
			PxBroadPhaseType::eSAP, PxBroadPhaseType::eMBP };
		bp = Bp::BroadPhase::create(types[settings.m_broadPhase],0,0,0,0,0);
		if (!bp) return false;
		for (const auto& r : settings.m_regions)
		{
			PxBroadPhaseRegion region;
			region.mBounds = PxBounds3(native(r.m_min),native(r.m_max));
			region.mUserData = nullptr;
			if (bp->addRegion(region,false,nullptr,nullptr)==PX_MAX_U32) return false;
		}
		return true;
	}
public:
	explicit CpuBroadPhase(const btPhysXCpuSceneSettings& s) : owner(foundation()), settings(s) {}
	~CpuBroadPhase() override { if (bp) bp->release(); }

	bool update(const std::vector<btPhysXCpuBounds>& input, std::set<Pair>& overlaps, int& outside) override
	{
		if (!owner->m_foundation || input.size()>0x0fffffffu) return false;
		const PxU32 count = PxU32(input.size());
		bool rebuild = !bp || count!=prior.size();
		for (PxU32 i=0; i<count && !rebuild; ++i)
			rebuild = input[i].proxy!=prior[i].proxy || input[i].leaf!=prior[i].leaf ||
				input[i].fixed!=prior[i].fixed || input[i].kinematic!=prior[i].kinematic;
		if (rebuild && !reset()) return false;
		// PxBroadPhaseUpdateData permits a SIMD load beyond the last box.
		bounds.resize(count+1);
		groups.resize(count+1);
		distance.resize(count+1,0.f);
		std::vector<PxU32> changed;
		outside = 0;
		PxU32 actor = 0;
		for (PxU32 i=0; i<count; ++i)
		{
			const auto& x = input[i];
			if (i && x.proxy!=input[i-1].proxy) ++actor;
			if (rebuild || x.lo!=prior[i].lo || x.hi!=prior[i].hi) changed.push_back(i);
			bounds[i] = PxBounds3(native(x.lo),native(x.hi));
			if (!bounds[i].isValid()) return false;
			groups[i] = Bp::getFilterGroup(x.fixed,actor,x.kinematic);
			if (settings.m_broadPhase==BT_PHYSX_CPU_MBP)
			{
				bool found = false;
				for (const auto& r : settings.m_regions)
					if (bounds[i].intersects(PxBounds3(native(r.m_min),native(r.m_max)))) { found=true; break; }
				if (!found) ++outside;
			}
		}
		prior = input;
		if (!changed.empty())
		{
			const Bp::BroadPhaseUpdateData data(rebuild?changed.data():nullptr, rebuild?count:0,
				rebuild?nullptr:changed.data(),rebuild?0:PxU32(changed.size()),nullptr,0,
				bounds.data(),groups.data(),distance.data(),count,filter,true,true);
			bp->preBroadPhase(data);
			bp->update(&scratch,data,nullptr);
			bp->fetchBroadPhaseResults();
			PxU32 nb=0;
			auto* list = bp->getDeletedPairs(nb);
			for (PxU32 i=0; i<nb; ++i) pairs.erase(Pair(list[i].mVolA,list[i].mVolB));
			list = bp->getCreatedPairs(nb);
			for (PxU32 i=0; i<nb; ++i) pairs.emplace(list[i].mVolA,list[i].mVolB);
			bp->freeBuffers();
		}
		overlaps = pairs;
		return true;
	}
};
}

btPhysXCpuBroadPhaseState* btPhysXCpuBroadPhaseState::create(const btPhysXCpuSceneSettings& settings)
{
	return new CpuBroadPhase(settings);
}
