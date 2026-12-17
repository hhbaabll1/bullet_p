#ifndef BT_TEST_GEOMETRY_FIXTURE_H
#define BT_TEST_GEOMETRY_FIXTURE_H
#include "contact_scene_fixture.h"
#include <string>
#include <limits>

namespace
{
using Geometry = btPhysXSceneGeometry;
using Core = btPhysXConvexCore;
const btVector3 X(1,0,0), Y(0,1,0), Z(0,0,1);
const btScalar half = btScalar(.5);
const btTransform I = btTransform::getIdentity();

btPhysXNarrowPhaseOptions narrowOptions(const std::string& profile)
{
	btPhysXNarrowPhaseOptions out;
	out.m_enablePcm=profile=="pcm" || profile=="pcm_disabled";
	out.m_disableContactCache=profile=="uncached" || profile=="pcm_disabled";
	return out;
}

template<class World>
bool geometryScene(World& world,const btPhysXNarrowPhaseOptions& options)
{
	world.setGravity(zero);
	btPhysXContactSceneParameters parameters;
	parameters.m_narrowPhase=options;
	auto& route=world.getContactRouting();
	return route.setSceneContactGeneration(true,parameters).isOk() &&
		route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk();
}

bool usedNarrowPhase(const btPhysXContactRouting& route,const btPhysXNarrowPhaseOptions& options)
{
	const auto s=route.getSceneNarrowPhaseStatistics();
	if (options.m_enablePcm) return s.m_pcmPairs>0 && !s.m_legacyPairs && !s.m_contactCacheHits && !s.m_contactCacheMisses;
	return s.m_legacyPairs>0 && !s.m_pcmPairs && (!options.m_disableContactCache || (!s.m_contactCacheHits && !s.m_contactCacheMisses));
}

Core core(const std::string& mode)
{
	if (mode=="point") return Core(Core::Point,zero,half);
	if (mode=="segment") return Core(Core::Segment,X*half,btScalar(.25));
	if (mode=="box") return Core(Core::Box,btVector3(.8,.6,.6),btScalar(.1));
	if (mode=="ellipsoid") return Core(Core::Ellipsoid,btVector3(.4,.3,.2),btScalar(.1));
	if (mode=="cylinder") return Core(Core::Cylinder,btVector3(.8,.3,0),btScalar(.1));
	return Core(Core::Cone,btVector3(.8,.3,0),btScalar(.1));
}

void heightField(btPhysXHeightFieldDesc& desc,bool hole=false)
{
	desc.m_rows=4;
	desc.m_columns=5;
	desc.m_rowScale=btScalar(.8);
	desc.m_columnScale=btScalar(.6);
	desc.m_heightScale=btScalar(.025);
	desc.m_materials.resize(2);
	desc.m_materials[1].m_values.m_staticFriction=btScalar(1.4);
	desc.m_materials[1].m_values.m_dynamicFriction=btScalar(.8);
	desc.m_materials[1].m_values.m_restitution=btScalar(.4);
	for (int i=0;i<20;++i)
	{
		const int material=hole?btPhysXHeightFieldSample::Hole:1;
		desc.m_samples.push_back(btPhysXHeightFieldSample(2,material,material,i%2!=0));
	}
}

const btVector3 cube[] = {
	btVector3(-.5,-.5,-.5),btVector3(.5,-.5,-.5),btVector3(.5,.5,-.5),btVector3(-.5,.5,-.5),
	btVector3(-.5,-.5,.5),btVector3(.5,-.5,.5),btVector3(.5,.5,.5),btVector3(-.5,.5,.5)
};
const unsigned int indices[] = {
	0,2,1, 0,3,2, 4,5,6, 4,6,7, 0,1,5, 0,5,4, 3,7,6, 3,6,2, 0,4,7, 0,7,3, 1,2,6, 1,6,5
};

// The two triangles on the +X face use different material slots.
const uint16_t surfaceSlots[] = {0,0,0,0,0,0,0,0,1,1,2,1};
bool indexedSurface(btPhysXContactSceneShapeSettings& settings,const btPhysXSdfSettings* sdf=nullptr)
{
	btAlignedObjectArray<uint16_t> slots;
	for (uint16_t i : surfaceSlots) slots.push_back(i);
	if (!settings.m_geometry.buildTriangleMesh(cube,8,indices,36,slots,sdf)) return false;
	btPhysXContactSceneShapeSettings::MeshMaterials table;
	table.resize(3);
	table[1].m_values.m_restitution=btScalar(.25);
	table[2].m_values.m_restitution=btScalar(.75);
	table[2].m_values.m_staticFriction=btScalar(1.5);
	return settings.setMeshMaterials(table);
}

bool sdf(Geometry& g, unsigned subgrid=0, unsigned bits=16)
{
	btPhysXSdfSettings s;
	s.m_spacing=btScalar(.1);
	s.m_subgridSize=subgrid;
	s.m_bitsPerPixel=bits;
	s.m_preferProjection=!subgrid;
	return g.buildSdf(cube,8,indices,36,s);
}

// Sphere of radius .5. Tests callback dispatch and swap conventions without
// depending on the Bullet proxy or calling either engine's sphere collider.
struct CustomBall : btPhysXCustomContactGeometry
{
	bool persistent=false, malformed=false;
	mutable int calls=0, overlaps=0;
	void getLocalBounds(btVector3& lo,btVector3& hi) const override
	{
		hi.setValue(.5,.5,.5);
		lo=-hi;
	}
	bool usePersistentContactManifold(btScalar& distance) const override
	{
		distance=btScalar(.01);
		return persistent;
	}
	bool overlap(const btPhysXCustomContactQuery& q) const override
	{
		++overlaps;
		return (q.m_pose.getOrigin()-q.m_otherPose.getOrigin()).length() < 1;
	}
	bool generateContacts(const btPhysXCustomContactQuery& q,btPhysXCustomContactBuffer& out) const override
	{
		++calls;
		const btVector3 p = q.m_pose.getOrigin();
		const btVector3 delta = p-q.m_otherPose.getOrigin();
		btVector3 n;
		btScalar d;
		if (q.m_other.type()==Geometry::Plane)
		{
			n=q.m_otherPose.getBasis().getColumn(0);
			d=n.dot(delta)-half;
		}
		else if (q.m_other.type()==Geometry::Sphere || q.m_other.type()==Geometry::Custom)
		{
			n=delta.length2()>0 ? delta.normalized():X;
			d=delta.length()-half-(q.m_other.getCustom()?half:q.m_other.dimensions().x());
		}
		else return false;
		if (d>q.m_contactDistance) return false;
		return out.add(p-n*(half+half*d),malformed?zero:n,d);
	}
};

bool make(Geometry& g,const std::string& mode)
{
	if (mode=="sdf" || mode=="sparse") return sdf(g,mode=="sdf"?0:4);
	if (mode=="custom" || mode=="pcm")
	{
		auto c=std::make_shared<CustomBall>();
		c->persistent=mode=="pcm";
		return g.buildCustom(c);
	}
	return g.buildConvexCore(core(mode));
}
}
#endif
