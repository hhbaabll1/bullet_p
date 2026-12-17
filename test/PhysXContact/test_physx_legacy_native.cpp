#include "geometry_native_fixture.h"
#include "PxcContactMethodImpl.h"

namespace
{
using namespace physx;
using Cache=btPhysXSceneGeometryCache;
const int numTypes=9;
enum Kind { Sphere, Plane, Capsule, Box, CoreShape, Hull, Mesh, Height, Custom };

// Dispatcher probe with the same simple contact rule as NativeBall for all peers.
struct CustomProbe : CustomBall
{
	bool generateContacts(const btPhysXCustomContactQuery& q,btPhysXCustomContactBuffer& out) const override
	{
		const auto d=q.m_pose.getOrigin()-q.m_otherPose.getOrigin();
		const btScalar gap=d.length()-1;
		if (gap>q.m_contactDistance) return false;
		const auto normal=d.normalized();
		return out.add(q.m_pose.getOrigin()-normal*(half+gap*half),normal,gap);
	}
};

struct Shapes
{
	Assets resources;
	NativeBall ball;
	PxConvexMesh* hull=nullptr;
	PxGeometryHolder sdk[numTypes];
	Geometry local[numTypes];
	~Shapes() { if (hull) hull->release(); }

	bool build()
	{
		btSphereShape sphere(half);
		btStaticPlaneShape plane(X,0);
		btCapsuleShapeX capsule(.3,.4);
		btBoxShape box(btVector3(.5,.4,.3));
		CHECK(local[Sphere].build(sphere) && local[Plane].build(plane) && local[Capsule].build(capsule));
		CHECK(local[Box].build(box) && make(local[CoreShape],"cylinder"));
		sdk[Sphere].storeAny(PxSphereGeometry(.5f));
		sdk[Plane].storeAny(PxPlaneGeometry());
		sdk[Capsule].storeAny(PxCapsuleGeometry(.3f,.2f));
		sdk[Box].storeAny(PxBoxGeometry(.5f,.4f,.3f));
		sdk[CoreShape].storeAny(nativeCore("cylinder"));

		btConvexHullShape solid;
		PxVec3 verts[8];
		for (int i=0; i<8; ++i)
		{
			solid.addPoint(cube[i]);
			verts[i]=PxVec3(float(cube[i].x()),float(cube[i].y()),float(cube[i].z()));
		}
		PxConvexMeshDesc desc;
		desc.points.data=verts;
		desc.points.count=8;
		desc.points.stride=sizeof(PxVec3);
		desc.flags=PxConvexFlag::eCOMPUTE_CONVEX;
		hull=PxCreateConvexMesh(PxCookingParams(PxTolerancesScale{}),desc);
		CHECK(hull && local[Hull].build(solid));
		sdk[Hull].storeAny(PxConvexMeshGeometry(hull));
		resources.mesh0=cook(0);
		CHECK(resources.mesh0 && sdf(local[Mesh]));
		sdk[Mesh].storeAny(PxTriangleMeshGeometry(resources.mesh0));

		PxHeightFieldSample samples[20]={};
		PxHeightFieldDesc h;
		h.nbRows=4;
		h.nbColumns=5;
		h.samples.data=samples;
		h.samples.stride=sizeof(PxHeightFieldSample);
		resources.height=PxCreateHeightField(h);
		btPhysXHeightFieldDesc height;
		height.m_rows=4;
		height.m_columns=5;
		height.m_samples.resize(20);
		CHECK(resources.height && local[Height].buildHeightField(height));
		sdk[Height].storeAny(PxHeightFieldGeometry(resources.height,PxMeshGeometryFlags(),1,1,1));
		CHECK(local[Custom].buildCustom(std::make_shared<CustomProbe>()));
		sdk[Custom].storeAny(PxCustomGeometry(ball));
		return true;
	}
};

btVector3 convert(const PxVec3& p) { return btVector3(p.x,p.y,p.z); }

bool table(bool disabled)
{
	Shapes shapes;
	CHECK(shapes.build());
	const auto options=narrowOptions(disabled?"uncached":"legacy");
	int pairs=0, hits=0, points=0, queries=0;
	btScalar worst=0;
	for (int i=0; i<numTypes; ++i)
		for (int j=i; j<numTypes; ++j)
		{
			const bool supported=!(i==Plane && (j==Plane || j==Height)) && !(i==CoreShape && j==Custom) &&
				!(i==Mesh && j==Height) && !(i==Height && j==Height);
			CHECK(shapes.local[i].supportsPair(shapes.local[j])==supported);
			if (!supported) continue;
			++pairs;
			const PxGeometry& a=shapes.sdk[i].any();
			const PxGeometry& b=shapes.sdk[j].any();
			const auto method=g_ContactMethodTable[a.getType()][b.getType()];
			const bool canCache=!disabled && g_CanUseContactCache[a.getType()][b.getType()];
			CHECK(method);
			for (int order=0; order<2; ++order)
			{
				Cache cache;
				Gu::Cache reference;
				// Equal geometry types keep input order, all others are sorted by type.
				const bool flip=order && i!=j;
				for (int frame=0; frame<4; ++frame)
				{
					const float dx=frame<2?0.f:(frame==2?.038f:3.f);
					PxTransform32 left,right;
					left=PxTransform(PxIdentity);
					right=PxTransform(PxVec3(.81f+dx,.031f,.043f));
					if (i==Plane) right.p.x=.36f+dx;
					if (j==Plane) { left.p.x=.38f+dx; right.p=PxVec3(0); }
					if (j==Height) { left.p=PxVec3(1.12f,.24f+dx,1.36f); right.p=PxVec3(0); }
					if (i==Height) right.p=PxVec3(.31f,.41f+dx,.25f);
					const bool reversed=order && i==j;
					PxContactBuffer expected;
					expected.reset();
					method(reversed?b:a,reversed?a:b,reversed?right:left,reversed?left:right,
						Gu::NarrowPhaseParams(.04f,.01f,1),reference,expected,nullptr);
					btAlignedObjectArray<btPhysXSceneGeometryPoint> out;
					const auto& first=shapes.local[order?j:i];
					const auto& second=shapes.local[order?i:j];
					CHECK(first.generate(second,pose(convert(order?right.p:left.p)),pose(convert(order?left.p:right.p)),
						.04,1,.01,cache,out,options));
					const bool hit=frame==1 && canCache;
					CHECK(cache.lastResult()==(hit?Cache::LegacyHit:(canCache?Cache::LegacyMiss:Cache::LegacyUncached)));
					if (out.size()!=int(expected.count))
						std::cerr<<"count mismatch pair "<<i<<"/"<<j<<" order "<<order<<" frame "<<frame<<std::endl;
					CHECK(out.size()==int(expected.count));
					for (int k=0; k<out.size(); ++k)
					{
						const auto& p=expected.contacts[k];
						const auto& q=out[k];
						const btScalar error=btMax((convert(p.point)-q.m_position).length(),btMax(
							(convert(p.normal)*(flip?-1:1)-q.m_normal).length(),btFabs(p.separation-q.m_separation)));
						if (!(error<btScalar(2e-5))) std::cerr<<"pair "<<i<<"/"<<j<<" error "<<error<<std::endl;
						CHECK(error<btScalar(2e-5));
						if (j==Height) CHECK(PxU32(q.m_face[order?0:1])==p.internalFaceIndex1);
						worst=btMax(worst,error);
					}
					++queries;
					hits+=hit?1:0;
					points+=out.size();
				}
			}
		}
	std::cout<<"table disabled="<<disabled<<" pairs="<<pairs<<" queries="<<queries<<" hits="<<hits
		<<" points="<<points<<" max_error="<<worst<<std::endl;
	CHECK(pairs==40 && queries==320 && hits==(disabled?0:38) && points>0);
	return true;
}

PxFilterFlags reportContacts(PxFilterObjectAttributes, PxFilterData, PxFilterObjectAttributes, PxFilterData,
	PxPairFlags& flags,const void*,PxU32)
{
	flags=PxPairFlag::eCONTACT_DEFAULT|PxPairFlag::eNOTIFY_CONTACT_POINTS|
		PxPairFlag::eNOTIFY_TOUCH_FOUND|PxPairFlag::eNOTIFY_TOUCH_PERSISTS;
	return PxFilterFlag::eDEFAULT;
}

struct Reports : PxSimulationEventCallback
{
	PxContactPairPoint points[256];
	PxU32 count=0;
	void onConstraintBreak(PxConstraintInfo*,PxU32) override {}
	void onWake(PxActor**,PxU32) override {}
	void onSleep(PxActor**,PxU32) override {}
	void onTrigger(PxTriggerPair*,PxU32) override {}
	void onAdvance(const PxRigidBody*const*, const PxTransform*,const PxU32) override {}
	void onContact(const PxContactPairHeader&,const PxContactPair* pairs,PxU32) override
	{
		count=pairs[0].extractContacts(points,256);
	}
};

bool timeline(PxFoundation& base,const std::string& kind,const btPhysXNarrowPhaseOptions& options)
{
	const bool height=kind=="height", empty=kind=="empty", teleport=kind=="teleport", load=kind=="load";
	Reports reports;
	CpuScene sdk;
	CHECK(sdk.open(base,PxVec3(0),PxVec3(0),options,&reports,reportContacts));
	Assets resources;
	Services services;
	btPhysXTgsDynamicsWorld world(&services.m_dispatcher,&services.m_broadphase,&services.m_config);
	CHECK(geometryScene(world,options));
	auto& route=world.getContactRouting();
	btStaticPlaneShape plane(X,0);
	btBoxShape box(btVector3(.5,.4,.3));
	btSphereShape sphere(half);
	Body fixed(world,height?static_cast<btCollisionShape&>(sphere):static_cast<btCollisionShape&>(plane),0,zero);
	Body moving(world,height?static_cast<btCollisionShape&>(sphere):static_cast<btCollisionShape&>(box),1,zero);
	fixed.setFriction(0);
	moving.setFriction(0);
	if (height)
	{
		PxHeightFieldSample samples[20]={};
		PxHeightFieldDesc h;
		h.nbRows=4;
		h.nbColumns=5;
		h.samples.data=samples;
		h.samples.stride=sizeof(PxHeightFieldSample);
		resources.height=PxCreateHeightField(h,sdk.physics->getPhysicsInsertionCallback());
		CHECK(resources.height);
		CHECK(sdk.attach(*sdk.fixed,PxHeightFieldGeometry(resources.height,PxMeshGeometryFlags(),1,1,1)));
		CHECK(sdk.attach(*sdk.moving,PxSphereGeometry(.5f)));
		btPhysXHeightFieldDesc desc;
		desc.m_rows=4;
		desc.m_columns=5;
		desc.m_samples.resize(20);
		btPhysXContactSceneShapeSettings cfg;
		CHECK(cfg.m_geometry.buildHeightField(desc) && route.setSceneShapeSettings(fixed,0,cfg).isOk());
	}
	else
	{
		CHECK(sdk.attach(*sdk.fixed,PxPlaneGeometry()) && sdk.attach(*sdk.moving,PxBoxGeometry(.5f,.4f,.3f)));
	}
	const float shift[]={0,.003f,.008f,.012f,.016f,.023f};
	int hits=0, sdkHits=0, points=0, published=0, loadedHits=0;
	btScalar worst=0;
	for (unsigned i=0; i<6; ++i)
	{
		auto position=[&](float s) -> PxVec3
		{
			if (height) return PxVec3(1.17f+s,.51f-s*.1f,1.38f);
			if (empty) return PxVec3(.541f-s,0,0);
			if (load) return PxVec3(.4995f,s,0);
			return PxVec3(.51f+s*.1f,s,0);
		};
		// Teleporting with setGlobalPose invalidates the SDK cache. Move by
		// simulation and compare the contact stream at the start of each step.
		if (!i || teleport)
		{
			sdk.moving->setGlobalPose(PxTransform(position(shift[i])));
			moving.move(convert(position(shift[i])));
			world.setTgsIterations(4,1);
		}
		PxVec3 velocity=(teleport || i==5)?PxVec3(0):(position(shift[i+1])-position(shift[i]))/float(dt);
		if (load) velocity.x=-.09f;
		sdk.moving->setLinearVelocity(velocity);
		moving.setLinearVelocity(convert(velocity));
		reports.count=0;
		sdk.scene->simulate(float(dt));
		CHECK(sdk.scene->fetchResults(true));
		CHECK(world.stepSimulation(dt,0)==1);
		CHECK((moving.getCenterOfMassPosition()-convert(sdk.moving->getGlobalPose().p)).length()<btScalar(2e-5));
		CHECK((moving.getLinearVelocity()-convert(sdk.moving->getLinearVelocity())).length()<btScalar(2e-5));
		CHECK(route.getStatus().isOk() && !route.getSceneFallbackPairCount());
		if (i || !empty) CHECK(usedNarrowPhase(route,options));
		const auto stats=route.getSceneNarrowPhaseStatistics();
		hits+=stats.m_contactCacheHits;
		PxSimulationStatistics nativeStats;
		sdk.scene->getSimulationStatistics(nativeStats);
		sdkHits+=int(nativeStats.nbDiscreteContactPairsWithCacheHits);
		published+=int(nativeStats.nbDiscreteContactPairsTotal);
		const auto* m=manifold(services.m_dispatcher,fixed,moving);
		const auto* frame=m?route.getSceneContactFrame(*m):nullptr;
		const int n=frame?frame->m_input.m_points.size():0;
		if (n!=int(reports.count)) std::cerr<<"frame "<<i<<" counts "<<n<<"/"<<reports.count<<std::endl;
		CHECK(n==int(reports.count));
		if (load)
		{
			CHECK(n>0 && route.getNormalImpulses(*m));
			const auto& forces=*route.getNormalImpulses(*m);
			CHECK(forces.size()==n);
			btScalar total=0, sdkTotal=0;
			for (int k=0; k<n; ++k)
			{
				total+=forces[k].m_impulse;
				sdkTotal+=reports.points[k].impulse.magnitude();
			}
			CHECK(total>0 && sdkTotal>0 && near(total,sdkTotal));
			loadedHits+=stats.m_contactCacheHits;
		}
		std::vector<bool> used(n);
		for (int k=0; k<n; ++k)
		{
			const auto& point=frame->m_input.m_points[k];
			const int movingIndex=m->getBody0()==&moving?0:1;
			const btVector3 normal=movingIndex==0?point.m_normal:-point.m_normal;
			int match=-1;
			btScalar best=BT_LARGE_FLOAT;
			for (int j=0; j<n; ++j)
			{
				if (used[j]) continue;
				const auto& p=reports.points[j];
				if (height && point.m_faceIndex[1-movingIndex]!=p.internalFaceIndex1) continue;
				const btScalar error=btMax((point.m_position-convert(p.position)).length(),
					btMax((normal-convert(p.normal)).length(),btFabs(point.m_separation-p.separation)));
				if (error<best) { best=error; match=j; }
			}
			if (best>=btScalar(2e-5)) std::cerr<<"frame "<<i<<" error "<<best<<std::endl;
			CHECK(match>=0 && best<btScalar(2e-5));
			used[match]=true;
			worst=btMax(worst,best);
		}
		points+=n;
	}
	std::cout<<kind<<" pcm="<<options.m_enablePcm<<" disabled="<<options.m_disableContactCache
		<<" frames=6 points="<<points<<" hits="<<hits<<" loaded_hits="<<loadedHits<<" sdk_stats="<<published<<" sdk_hits="<<sdkHits
		<<" max_error="<<worst<<std::endl;
	CHECK(points>0 && hits==((teleport || options.m_enablePcm || options.m_disableContactCache)?0:3));
	if (load) CHECK(hits==loadedHits);
	CHECK(published==(empty?5:6) && hits==sdkHits);
	return true;
}
}

int main(int argc,char** argv)
{
	if (argc!=3) return 2;
	PxDefaultAllocator allocator;
	NativeErrors errors;
	auto* foundation=PxCreateFoundation(PX_PHYSICS_VERSION,allocator,errors);
	if (!foundation) return 3;
	const std::string mode=argv[1];
	const auto options=narrowOptions(argv[2]);
	const bool ok=mode=="table"?table(options.m_disableContactCache):timeline(*foundation,mode,options);
	foundation->release();
	return ok && !errors.failed?0:1;
}
