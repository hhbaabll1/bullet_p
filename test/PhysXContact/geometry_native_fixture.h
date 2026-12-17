#ifndef BT_TEST_GEOMETRY_NATIVE_FIXTURE_H
#define BT_TEST_GEOMETRY_NATIVE_FIXTURE_H
#include "geometry_fixture.h"
#include "geomutils/PxContactBuffer.h"
#include <vector>

namespace
{
using namespace physx;

// The pinned release libraries omit RTTI for PxDefaultErrorCallback.
// Record SDK errors in the test driver as well as printing the diagnostic.
struct NativeErrors : PxErrorCallback
{
	bool failed=false;
	void reportError(PxErrorCode::Enum code,const char* message,const char* file,int line) override
	{
		if (code!=PxErrorCode::eDEBUG_INFO && code!=PxErrorCode::eDEBUG_WARNING && code!=PxErrorCode::ePERF_WARNING)
			failed=true;
		std::cerr<<file<<":"<<line<<" PhysX "<<int(code)<<" "<<message<<std::endl;
	}
};

struct NativeBall : PxCustomGeometry::Callbacks
{
	bool pcm=false;
	mutable int calls=0;
	PxCustomGeometry::Type getCustomType() const override
	{
		static const PxCustomGeometry::Type type;
		return type;
	}
	PxBounds3 getLocalBounds(const PxGeometry&) const override { return PxBounds3(PxVec3(-.5f),PxVec3(.5f)); }
	bool generateContacts(const PxGeometry&,const PxGeometry&,const PxTransform& a,const PxTransform& b,
		PxReal distance,PxReal,PxReal,PxContactBuffer& points) const override
	{
		++calls;
		const PxVec3 normal=(a.p-b.p).getNormalized();
		const float d=(a.p-b.p).magnitude()-1;
		return d<=distance && points.contact(a.p-normal*(.5f+.5f*d),normal,d);
	}
	bool overlap(const PxGeometry&,const PxTransform& a,const PxGeometry&,const PxTransform& b,PxOverlapThreadContext*) const override
	{
		return (a.p-b.p).magnitude()<1.f;
	}
	bool usePersistentContactManifold(const PxGeometry&,PxReal& threshold) const override { threshold=.01f; return pcm; }
	PxU32 raycast(const PxVec3&,const PxVec3&,const PxGeometry&,const PxTransform&,PxReal,PxHitFlags,
		PxU32,PxGeomRaycastHit*,PxU32,PxRaycastThreadContext*) const override { return 0; }
	bool sweep(const PxVec3&,PxReal,const PxGeometry&,const PxTransform&,const PxGeometry&,
		const PxTransform&,PxGeomSweepHit&,PxHitFlags,PxReal,PxSweepThreadContext*) const override { return false; }
	void visualize(const PxGeometry&,PxRenderOutput&,const PxTransform&,const PxBounds3&) const override {}
	void computeMassProperties(const PxGeometry&,PxMassProperties&) const override {}
};

PxConvexCoreGeometry nativeCore(const std::string& mode)
{
	if (mode=="point") return PxConvexCoreGeometry(PxConvexCore::Point(),.5f);
	if (mode=="segment") return PxConvexCoreGeometry(PxConvexCore::Segment(.5f),.25f);
	if (mode=="box") return PxConvexCoreGeometry(PxConvexCore::Box(.8f,.6f,.6f),.1f);
	if (mode=="ellipsoid") return PxConvexCoreGeometry(PxConvexCore::Ellipsoid(.4f,.3f,.2f),.1f);
	if (mode=="cylinder") return PxConvexCoreGeometry(PxConvexCore::Cylinder(.8f,.3f),.1f);
	return PxConvexCoreGeometry(PxConvexCore::Cone(.8f,.3f),.1f);
}

PxTriangleMesh* cook(int subgrid,PxPhysics* physics=nullptr,const uint16_t* slots=nullptr,PxSDFDesc* input=nullptr)
{
	PxVec3 p[8];
	for (int i=0; i<8; ++i) p[i]=PxVec3(float(cube[i].x()),float(cube[i].y()),float(cube[i].z()));
	PxTriangleMeshDesc desc;
	desc.points.data=p;
	desc.points.count=8;
	desc.points.stride=sizeof(PxVec3);
	desc.triangles.data=indices;
	desc.triangles.count=12;
	desc.triangles.stride=3*sizeof(PxU32);
	if (slots)
	{
		desc.materialIndices.data=slots;
		desc.materialIndices.stride=sizeof(PxU16);
		desc.materialIndices.count=12;
	}
	PxSDFDesc grid;
	if (input) desc.sdfDesc=input;
	else if (subgrid>=0)
	{
		grid.spacing=.1f;
		grid.subgridSize=PxU32(subgrid);
		desc.sdfDesc=&grid;
	}
	PxCookingParams params(PxTolerancesScale{});
	auto* mesh=physics ? PxCreateTriangleMesh(params,desc,physics->getPhysicsInsertionCallback()) : PxCreateTriangleMesh(params,desc);
	if (mesh && subgrid>=0) mesh->setPreferSDFProjection(subgrid==0);
	return mesh;
}

struct Assets
{
	PxTriangleMesh* mesh0=nullptr;
	PxTriangleMesh* mesh1=nullptr;
	PxHeightField* height=nullptr;
	~Assets()
	{
		if (mesh0) mesh0->release();
		if (mesh1) mesh1->release();
		if (height) height->release();
	}
};

PxFilterFlags allowContacts(PxFilterObjectAttributes, PxFilterData, PxFilterObjectAttributes, PxFilterData,
	PxPairFlags& flags,const void*,PxU32)
{
	flags=PxPairFlag::eCONTACT_DEFAULT;
	return PxFilterFlag::eDEFAULT;
}

struct CpuScene
{
	PxPhysics* physics=nullptr;
	PxDefaultCpuDispatcher* dispatcher=nullptr;
	PxScene* scene=nullptr;
	PxMaterial* material=nullptr;
	PxRigidDynamic* moving=nullptr;
	PxRigidStatic* fixed=nullptr;
	~CpuScene()
	{
		if (moving) moving->release();
		if (fixed) fixed->release();
		if (scene) scene->release();
		if (material) material->release();
		if (dispatcher) dispatcher->release();
		if (physics) physics->release();
	}
	bool open(PxFoundation& base,const PxVec3& start,const PxVec3& velocity,const btPhysXNarrowPhaseOptions& options,
		PxSimulationEventCallback* events=nullptr,PxSimulationFilterShader filter=allowContacts,
		const btPhysXContactSceneParameters* ccd=nullptr, PxCCDContactModifyCallback* modifier=nullptr)
	{
		PxTolerancesScale scale;
		physics=PxCreatePhysics(PX_PHYSICS_VERSION,base,scale);
		CHECK(physics);
		dispatcher=PxDefaultCpuDispatcherCreate(0);
		PxSceneDesc desc(scale);
		desc.solverType=PxSolverType::eTGS;
		if (!options.m_enablePcm) desc.flags.clear(PxSceneFlag::eENABLE_PCM);
		if (options.m_disableContactCache) desc.flags|=PxSceneFlag::eDISABLE_CONTACT_CACHE;
		if (ccd)
		{
			desc.contactReportStreamBufferSize=ccd->m_contactReportStreamBufferSize;
			if (ccd->m_disableContactReportBufferResize) desc.flags|=PxSceneFlag::eDISABLE_CONTACT_REPORT_BUFFER_RESIZE;
			desc.ccdContactModifyCallback=modifier;
			if (ccd->m_enableCcd) desc.flags|=PxSceneFlag::eENABLE_CCD;
			if (ccd->m_disableCcdResweep) desc.flags|=PxSceneFlag::eDISABLE_CCD_RESWEEP;
			desc.ccdMaxPasses=ccd->m_ccdMaxPasses;
			desc.ccdThreshold=float(ccd->m_ccdThreshold);
			desc.ccdMaxSeparation=float(ccd->m_ccdMaxSeparation);
		}
		desc.gravity=PxVec3(0);
		desc.cpuDispatcher=dispatcher;
		desc.filterShader=filter;
		desc.simulationEventCallback=events;
		scene=physics->createScene(desc);
		CHECK(scene && scene->getSolverType()==PxSolverType::eTGS && !(scene->getFlags()&PxSceneFlag::eENABLE_GPU_DYNAMICS));
		CHECK(bool(scene->getFlags()&PxSceneFlag::eENABLE_PCM)==options.m_enablePcm);
		CHECK(bool(scene->getFlags()&PxSceneFlag::eDISABLE_CONTACT_CACHE)==options.m_disableContactCache);
		material=physics->createMaterial(0,0,0);
		fixed=physics->createRigidStatic(PxTransform(PxIdentity));
		moving=physics->createRigidDynamic(PxTransform(start));
		CHECK(material && fixed && moving);
		moving->setMass(1);
		moving->setMassSpaceInertiaTensor(PxVec3(1));
		moving->setSolverIterationCounts(4,1);
		moving->setAngularDamping(0);
		moving->setLinearDamping(0);
		moving->setLinearVelocity(velocity);
		return true;
	}
	bool attach(PxRigidActor& actor,const PxGeometry& geometry)
	{
		auto* shape=physics->createShape(geometry,*material,true);
		CHECK(shape);
		const bool ok=actor.attachShape(*shape);
		shape->release();
		CHECK(ok);
		scene->addActor(actor);
		return true;
	}
};

}
#endif
