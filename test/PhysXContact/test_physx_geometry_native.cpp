#include "geometry_native_fixture.h"
#include "sdf_import_fixture.h"

namespace
{
using namespace physx;

// Build an independent, packed PxSDFDesc with the pinned SDK. Only the
// analytic source arrays are shared with the project import path.
PxTriangleMesh* importedMesh(const std::string& mode,PxPhysics* physics=nullptr)
{
	ImportField source(mode);
	PxSDFDesc grid;
	grid.dims={16,20,24};
	grid.meshLower=PxVec3(-1,-1.25f,-1.5f);
	grid.spacing=.125f;
	grid.sdf.data=source.samples.data();
	grid.sdf.count=PxU32(source.samples.size());
	grid.sdf.stride=4;
	grid.sdfSubgrids3DTexBlockDim={0,0,0};
	if (source.bits)
	{
		grid.subgridSize=4;
		grid.bitsPerSubgridPixel=PxSdfBitsPerSubgridPixel::Enum(source.bits/8);
		grid.sdfStartSlots.data=source.slots.data();
		grid.sdfStartSlots.count=PxU32(source.slots.size());
		grid.sdfStartSlots.stride=4;
		if (!source.texture.empty())
		{
			grid.sdfSubgrids3DTexBlockDim={6,5,4};
			grid.sdfSubgrids.data=source.texture.data();
			grid.sdfSubgrids.count=PxU32(source.texture.size());
			grid.sdfSubgrids.stride=1;
			grid.subgridsMinSdfValue=-1;
			grid.subgridsMaxSdfValue=2;
		}
	}
	auto* mesh=cook(int(grid.subgridSize),physics,nullptr,&grid);
	if (mesh && (!mesh->getSDF() || std::memcmp(mesh->getSDF(),source.samples.data(),source.samples.size()*sizeof(float))))
	{
		mesh->release();
		return nullptr;
	}
	return mesh;
}

bool rollout(const std::string& mode,PxFoundation& base,const btPhysXNarrowPhaseOptions& options)
{
	const bool imported=mode.find("scene_import_")==0;
	const bool single=mode=="scene_single" || imported;
	const bool touching=mode=="scene_mesh_touch_top" || mode=="scene_mesh_touch_bottom";
	const bool indexed=touching || mode=="scene_mesh_top" || mode=="scene_mesh_bottom";
	const float y=(mode=="scene_mesh_top" || mode=="scene_mesh_touch_top")?.125f:-.125f;
	const bool height=mode=="scene_height", pair=mode=="scene_meshes" || single, custom=mode=="scene_custom";
	const PxVec3 start=indexed?PxVec3(touching?1.f:.9375f,y,-y):height?PxVec3(1.04f,.49f,1.34f):PxVec3(pair?.94f:(custom?.99f:.49f),0,0);
	const btVector3 normal=height?Y:X;
	NativeBall ball;
	CpuScene sdk;
	CHECK(sdk.open(base,start,height?PxVec3(0,-2,0):PxVec3(indexed?-4.f:-2.f,0,0),options));
	Assets assets;
	PxGeometryHolder a,b;
	btPhysXContactSceneShapeSettings fixed,dynamic;
	if (indexed)
	{
		assets.mesh0=cook(-1,sdk.physics,surfaceSlots);
		CHECK(assets.mesh0 && indexedSurface(fixed));
		PxMaterial* table[]={sdk.material,sdk.physics->createMaterial(0,0,.25f),sdk.physics->createMaterial(0,0,.75f)};
		CHECK(table[1] && table[2]);
		auto* shape=sdk.physics->createShape(PxTriangleMeshGeometry(assets.mesh0),table,3,true);
		table[1]->release();
		table[2]->release();
		CHECK(shape);
		const bool ok=sdk.fixed->attachShape(*shape);
		shape->release();
		CHECK(ok);
		sdk.scene->addActor(*sdk.fixed);
		b.storeAny(PxSphereGeometry(.5f));
	}
	else if (height)
	{
		PxHeightFieldSample samples[20]={};
		PxHeightFieldDesc desc;
		desc.nbRows=4;
		desc.nbColumns=5;
		desc.samples.data=samples;
		desc.samples.stride=sizeof(PxHeightFieldSample);
		assets.height=PxCreateHeightField(desc,sdk.physics->getPhysicsInsertionCallback());
		CHECK(assets.height);
		a.storeAny(PxHeightFieldGeometry(assets.height,PxMeshGeometryFlags(),1,.8f,.6f));
		btPhysXHeightFieldDesc h;
		h.m_rows=4;
		h.m_columns=5;
		h.m_rowScale=btScalar(.8);
		h.m_columnScale=btScalar(.6);
		h.m_samples.resize(20);
		CHECK(fixed.m_geometry.buildHeightField(h));
		b.storeAny(PxSphereGeometry(.5f));
	}
	else
	{
		if (pair)
		{
			assets.mesh0=cook(single?-1:0,sdk.physics);
			CHECK(assets.mesh0);
			if (single) CHECK(!assets.mesh0->getSDF() && fixed.m_geometry.buildTriangleMesh(cube,8,indices,36));
			else CHECK(assets.mesh0->getSDF() && sdf(fixed.m_geometry));
			a.storeAny(PxTriangleMeshGeometry(assets.mesh0));
		}
		else if (custom) a.storeAny(PxSphereGeometry(.5f));
		else a.storeAny(PxPlaneGeometry());
		if (mode=="scene_core")
		{
			b.storeAny(nativeCore("cylinder"));
			CHECK(make(dynamic.m_geometry,"cylinder"));
		}
		else if (custom)
		{
			b.storeAny(PxCustomGeometry(ball));
			CHECK(make(dynamic.m_geometry,"custom"));
		}
		else
		{
			const int size=pair?4:0;
			assets.mesh1=imported?importedMesh(mode.substr(6),sdk.physics):cook(size,sdk.physics);
			CHECK(assets.mesh1 && assets.mesh1->getSDF());
			CHECK(imported?importField(dynamic.m_geometry,mode.substr(6)):sdf(dynamic.m_geometry,size));
			b.storeAny(PxTriangleMeshGeometry(assets.mesh1));
		}
	}
	CHECK((indexed || sdk.attach(*sdk.fixed,a.any())) && sdk.attach(*sdk.moving,b.any()));
	Services service;
	btPhysXTgsDynamicsWorld world(&service.m_dispatcher,&service.m_broadphase,&service.m_config);
	CHECK(geometryScene(world,options));
	world.setTgsIterations(4,1);
	btSphereShape sphere(half);
	btStaticPlaneShape plane(X,0);
	Body ground(world,(height||pair||custom||indexed)?static_cast<btCollisionShape&>(sphere):static_cast<btCollisionShape&>(plane),0,zero);
	Body mover(world,sphere,1,btVector3(start.x,start.y,start.z));
	mover.setLinearVelocity(normal*(indexed?-4:-2));
	auto& route=world.getContactRouting();
	CHECK(route.setSceneShapeSettings(ground,0,fixed).isOk() && route.setSceneShapeSettings(mover,0,dynamic).isOk());
	btScalar maxPose=0,maxLinear=0,maxAngular=0;
	for (int i=0;i<4;++i)
	{
		sdk.scene->simulate(float(dt));
		CHECK(sdk.scene->fetchResults(true));
		CHECK(world.stepSimulation(dt,0)==1 && route.getStatus().isOk() && !route.getSceneFallbackPairCount());
		const auto& t=sdk.moving->getGlobalPose();
		const PxVec3 v=sdk.moving->getLinearVelocity(), omega=sdk.moving->getAngularVelocity();
		CHECK(t.isValid() && v.isFinite() && omega.isFinite());
		if (i==0)
		{
			CHECK(usedNarrowPhase(route,options));
			CHECK(route.getPreparedNormalRowCount()>0 && mover.getLinearVelocity().dot(normal)>-1.99);
			CHECK((height?v.y:v.x)>-1.99f);
			if (indexed)
			{
				std::cout<<mode<<" native="<<v.x<<" project="<<mover.getLinearVelocity().x()<<std::endl;
				if (!touching) CHECK(near(v.x,y>0?btScalar(1.5):btScalar(.5)));
			}
		}
		maxPose=btMax(maxPose,(mover.getCenterOfMassPosition()-btVector3(t.p.x,t.p.y,t.p.z)).length());
		maxLinear=btMax(maxLinear,(mover.getLinearVelocity()-btVector3(v.x,v.y,v.z)).length());
		maxAngular=btMax(maxAngular,(mover.getAngularVelocity()-btVector3(omega.x,omega.y,omega.z)).length());
	}
	std::cout<<mode<<" frames=4 position="<<maxPose<<" linear="<<maxLinear<<" angular="<<maxAngular<<std::endl;
	CHECK(maxPose<btScalar(2e-5) && maxLinear<btScalar(2e-5) && maxAngular<btScalar(2e-5));
	return true;
}

bool compare(const std::string& mode)
{
	Assets assets;
	btSphereShape sphere(half);
	btStaticPlaneShape plane(X,0);
	Geometry a,b;
	PxGeometryHolder x,y;
	NativeBall nativeBall;
	auto custom=std::make_shared<CustomBall>();
	const bool terrain=mode.find("height")!=std::string::npos;
	const bool hole=mode=="height_hole";
	const bool useCustom=mode.find("custom")==0;
	const bool imported=mode.find("import_")==0;
	const bool meshes=mode.find("sdf_")==0 || imported;
	const bool surface=mode=="mesh_plane";
	const bool corePair=mode=="core_pair";
	const bool coreMesh=mode=="core_mesh";
	if (terrain)
	{
		btPhysXHeightFieldDesc local;
		heightField(local,hole);
		PxHeightFieldSample data[20];
		for (int i=0;i<20;++i)
		{
			const bool flip=mode=="height_flip";
			data[i].height=flip && i==6?6:2;
			data[i].materialIndex0=PxBitAndByte(hole?127:1,flip || (i%2!=0));
			data[i].materialIndex1=PxBitAndByte(hole?127:1);
			if (flip)
			{
				local.m_samples[i].m_tessellated=true;
				if (i==6) local.m_samples[i].m_height=6;
			}
		}
		PxHeightFieldDesc desc;
		desc.nbRows=4;
		desc.nbColumns=5;
		desc.samples.data=data;
		desc.samples.stride=sizeof(PxHeightFieldSample);
		if (mode=="height_edge")
		{
			desc.flags=PxHeightFieldFlag::eNO_BOUNDARY_EDGES;
			local.m_noBoundaryEdges=true;
		}
		assets.height=PxCreateHeightField(desc);
		CHECK(assets.height && a.buildHeightField(local));
		x.storeAny(PxHeightFieldGeometry(assets.height,PxMeshGeometryFlags(),.025f,.8f,.6f));
	}
	else if (meshes || coreMesh)
	{
		const int subgrid=mode=="sdf_sparse"?4:0;
		assets.mesh0=imported?importedMesh(mode):cook(subgrid);
		CHECK(assets.mesh0 && assets.mesh0->getSDF());
		CHECK(imported?importField(a,mode):sdf(a,subgrid));
		PxU32 u,v,w,i,j,k;
		assets.mesh0->getSDFDimensions(u,v,w);
		CHECK(a.getSdfDimensions(i,j,k) && u==i && v==j && w==k);
		x.storeAny(PxTriangleMeshGeometry(assets.mesh0));
	}
	else if (corePair)
	{
		x.storeAny(nativeCore("box"));
		CHECK(make(a,"box"));
	}
	else if (useCustom)
	{
		x.storeAny(PxSphereGeometry(.5f));
		CHECK(a.build(sphere));
	}
	else
	{
		x.storeAny(PxPlaneGeometry());
		CHECK(a.build(plane));
	}

	btTriangleMesh triangles;
	if (meshes || surface)
	{
		const int subgrid=(mode=="sdf_mesh" || imported)?-1:(mode=="sdf_pair"?4:0);
		assets.mesh1=cook(subgrid);
		CHECK(assets.mesh1);
		y.storeAny(PxTriangleMeshGeometry(assets.mesh1));
		if (subgrid<0)
		{
			for (int i=0;i<36;i+=3) triangles.addTriangle(cube[indices[i]],cube[indices[i+1]],cube[indices[i+2]]);
			btBvhTriangleMeshShape mesh(&triangles,true);
			CHECK(b.build(mesh));
		}
		else CHECK(sdf(b,subgrid));
	}
	else if (terrain && mode!="core_height")
	{
		y.storeAny(PxSphereGeometry(.5f));
		CHECK(b.build(sphere));
	}
	else if (useCustom)
	{
		nativeBall.pcm=custom->persistent=mode=="custom_pcm";
		y.storeAny(PxCustomGeometry(nativeBall));
		CHECK(b.buildCustom(custom));
	}
	else
	{
		const std::string name=corePair || coreMesh || terrain?"cylinder":mode;
		CHECK(make(b,name));
		y.storeAny(nativeCore(name));
	}

	int total=0, empty=0;
	btScalar worst=0;
	for (int swap=0; swap<2; ++swap)
	{
		PxCache cache;
		NativeCache allocator;
		btPhysXSceneGeometryCache localCache;
		const PxGeometry* p=&(swap?y:x).any();
		const PxGeometry* q=&(swap?x:y).any();
		for (int i=0;i<6;++i)
		{
			float h=(meshes || corePair || coreMesh || useCustom)?.93f:.48f;
			h+=i==5?2.f:.002f*i;
			const PxVec3 pos=terrain?PxVec3(mode=="height_edge"?.002f:1.04f,mode=="core_height"?h-.08f:h+.05f,1.34f):PxVec3(h,0,0);
			const PxTransform t0(PxIdentity), t1(pos);
			const btTransform to=pose(btVector3(pos.x,pos.y,pos.z));
			NativePoints native;
			CHECK(PxGenerateContacts(&p,&q,swap?&t1:&t0,swap?&t0:&t1,&cache,1,native,.04f,.01f,1,allocator));
			btAlignedObjectArray<btPhysXSceneGeometryPoint> points;
			CHECK((swap?b:a).generate(swap?a:b,swap?to:I,swap?I:to,.04,1,.01,localCache,points));
			CHECK(native.m_points.size()==points.size());
			std::vector<bool> used(points.size());
			for (int j=0;j<points.size();++j)
			{
				const auto& src=native.m_points[j];
				const auto& point=src.point;
				const auto& normal=src.normal;
				const btVector3 position(point.x,point.y,point.z), n(normal.x,normal.y,normal.z);
				btScalar best=BT_LARGE_FLOAT;
				int index=-1;
				for (int k=0;k<points.size();++k)
				{
					if (used[k]) continue;
					const auto& dst=points[k];
					if (terrain && PxU32(dst.m_face[swap])!=src.internalFaceIndex1) continue;
					const btScalar delta=btMax((position-dst.m_position).length(),btMax((n-dst.m_normal).length(),
						btFabs(dst.m_separation-src.separation)));
					if (delta<best) { best=delta; index=k; }
				}
				CHECK(index>=0);
				used[index]=true;
				worst=btMax(worst,best);
			}
			total+=points.size();
			empty+=points.size()==0;
		}
	}
	std::cout<<mode<<" cases=12 points="<<total<<" empty="<<empty<<" max_error="<<worst
		<<" callbacks="<<custom->calls<<"/"<<nativeBall.calls<<std::endl;
	CHECK(worst<btScalar(2e-5) && empty>=2 && (hole?total==0:total>0));
	if (useCustom) CHECK(custom->calls==nativeBall.calls && nativeBall.calls>0);
	return true;
}
}

int main(int argc,char** argv)
{
	if (argc!=2 && argc!=3) return 2;
	const auto options=narrowOptions(argc==3?argv[2]:"pcm");
	PxDefaultAllocator allocator;
	NativeErrors errors;
	auto* foundation=PxCreateFoundation(PX_PHYSICS_VERSION,allocator,errors);
	if (!foundation) return 3;
	const std::string mode=argv[1];
	const bool ok=mode.find("scene_")==0?rollout(mode,*foundation,options):compare(mode);
	foundation->release();
	return ok && !errors.failed?0:1;
}
