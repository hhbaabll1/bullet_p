#include "sdf_import_fixture.h"
namespace
{
struct RigidWorld : Services
{
	btPhysXTgsDynamicsWorld world;
	RigidWorld() : world(&m_dispatcher,&m_broadphase,&m_config) {}
};
struct TreeWorld : Services
{
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulationDynamicsWorld world;
	TreeWorld() : world(&m_dispatcher,&m_broadphase,solver,&m_config) {}
};

struct Reports : btPhysXContactSceneCallbacks
{
	int custom=0;
	unsigned int filterPair(const btPhysXContactSceneShape& a,const btPhysXContactSceneShape& b,bool trigger) override
	{
		if ((a.m_attributes | b.m_attributes) & BT_PHYSX_SCENE_CUSTOM) ++custom;
		return (trigger?BT_PHYSX_SCENE_TRIGGER_DEFAULT:BT_PHYSX_SCENE_CONTACT_DEFAULT) |
			BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_LOST | BT_PHYSX_SCENE_NOTIFY_PERSISTS;
	}
};

template<class Fixture>
bool contacts(const std::string& mode,bool mixed,const btPhysXNarrowPhaseOptions& options)
{
	Reports reports;
	Fixture s;
	auto& w=s.world;
	auto& r=w.getContactRouting();
	CHECK(geometryScene(w,options));
	r.setSceneCallbacks(&reports);
	btStaticPlaneShape plane(X,0);
	btSphereShape small(btScalar(.025)),sphere(half);
	btPhysXContactSceneShapeSettings settings;
	const bool hf=mode=="height" || mode=="hole";
	const bool imported=mode.find("import_")==0;
	const bool single=mode=="mesh_single";
	const bool face=mode=="face_top" || mode=="face_bottom";
	const bool indexed=single || mode=="mesh_top" || mode=="mesh_bottom" || face;
	const btScalar y=(mode=="mesh_top" || mode=="face_top")?btScalar(.125):btScalar(-.125);
	const bool meshPair=mode=="meshes" || mode=="single_sdf" || imported;
	const btVector3 normal=hf?Y:X;
	Body ground(w,(hf || meshPair || indexed)?static_cast<btCollisionShape&>(small):static_cast<btCollisionShape&>(plane),0,zero);
	Body moving(w,(hf || indexed)?sphere:small,1,indexed?btVector3(.9375,y,-y):
		(hf?btVector3(1.04,.53,1.34):X*btScalar(meshPair?.94:.63)));
	if (indexed)
	{
		if (face)
		{
			ImportField f(y>0?"import_dense":"import_sparse16");
			const auto d=f.data();
			const auto state=f.settings(d);
			CHECK(indexedSurface(settings,&state));
		}
		else CHECK(indexedSurface(settings));
		if (single)
		{
			btPhysXContactSceneShapeSettings::MeshMaterials overrideAll;
			overrideAll.resize(1);
			overrideAll[0].m_values.m_restitution=btScalar(.5);
			CHECK(settings.setMeshMaterials(overrideAll));
		}
		CHECK(r.setSceneShapeSettings(ground,0,settings).isOk());
		btPhysXContactSceneShapeSettings::MeshMaterials incomplete;
		incomplete.resize(2);
		CHECK(settings.setMeshMaterials(incomplete) && !r.setSceneShapeSettings(ground,0,settings).isOk());
	}
	else if (hf)
	{
		btPhysXHeightFieldDesc desc;
		heightField(desc,mode=="hole");
		CHECK(settings.m_geometry.buildHeightField(desc));
		CHECK(r.setSceneShapeSettings(ground,0,settings).isOk());
	}
	else
	{
		if (meshPair)
		{
			if (mode=="single_sdf" || imported)
			{
				btTriangleMesh source;
				for (int i=0; i<36; i+=3) source.addTriangle(cube[indices[i]],cube[indices[i+1]],cube[indices[i+2]]);
				btBvhTriangleMeshShape mesh(&source,true);
				CHECK(settings.m_geometry.build(mesh));
			}
			else CHECK(sdf(settings.m_geometry));
			CHECK(r.setSceneShapeSettings(ground,0,settings).isOk());
			CHECK(imported?importField(settings.m_geometry,mode):sdf(settings.m_geometry,4));
		}
		else
		{
			CHECK(make(settings.m_geometry,mode));
			settings.m_geometryPose=pose(-X*btScalar(.15));
		}
		CHECK(r.setSceneShapeSettings(moving,0,settings).isOk());
	}
	Body c(w,sphere,0,btVector3(5,4,0)), d(w,sphere,1,btVector3(5.98,4,0));
	if (mixed) CHECK(r.setPairBackend(c,d,BT_CONSTRAINT_BACKEND_BULLET).isOk());
	d.setLinearVelocity(-X);
	moving.setLinearVelocity(-normal*(indexed?4:2));
	CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk());
	CHECK(usedNarrowPhase(r,options));
	CHECK(!r.getSceneFallbackPairCount());
	const auto* second=manifold(s.m_dispatcher,c,d);
	CHECK(second && (r.getSceneContactFrame(*second)!=nullptr)==!mixed);
	CHECK(second->getContactPoint(0).m_appliedImpulse>0);
	const auto* m=manifold(s.m_dispatcher,ground,moving);
	if (mode=="hole")
	{
		CHECK(!m && near(moving.getLinearVelocity().dot(normal),-2));
		return true;
	}
	CHECK(m && r.getPreparedNormalRowCount()>(mixed?0:1));
	const auto* frame=r.getSceneContactFrame(*m);
	CHECK(frame && frame->m_input.m_points.size()>0 && r.getNormalImpulses(*m));
	const int slot=m->getBody0()==&ground?0:1;
	if (hf)
	{
		const auto& p=frame->m_input.m_points[0];
		CHECK(p.m_faceIndex[slot]!=UINT32_MAX);
		CHECK(near(p.m_material.m_staticFriction,btScalar(.95)) && near(p.m_material.m_restitution,btScalar(.2)));
	}
	if (indexed)
	{
		const auto& point=frame->m_input.m_points[0];
		CHECK(point.m_faceIndex[slot]==(y>0?10u:11u));
		CHECK(near(point.m_material.m_restitution,single?btScalar(.25):y>0?btScalar(.375):btScalar(.125)));
		std::cout<<mode<<" face="<<point.m_faceIndex[slot]<<" vx="<<moving.getLinearVelocity().x()<<" mu="<<point.m_material.m_staticFriction<<std::endl;
		CHECK(near(point.m_material.m_staticFriction,y>0?btScalar(1):btScalar(.25)));
		CHECK(near(moving.getLinearVelocity().x(),single?btScalar(1):y>0?btScalar(1.5):btScalar(.5)));
	}
	if (mode=="custom" || mode=="pcm") CHECK(reports.custom==1);
	CHECK(moving.getLinearVelocity().dot(normal)>btScalar(-1.99));
	std::cout<<mode<<" mixed="<<mixed<<" rows="<<r.getPreparedNormalRowCount()<<" speed="<<moving.getLinearVelocity().dot(normal)<<'\n';
	return true;
}

bool links(const std::string& mode,bool mixed,const btPhysXNarrowPhaseOptions& options)
{
	TreeWorld s;
	auto& w=s.world;
	CHECK(geometryScene(w,options));
	auto& r=w.getContactRouting();
	btPhysXArticulation tree;
	CHECK(ExtendedContactFixture::slider(tree,1,btScalar(.48),2,-3));
	CHECK(w.addArticulation(tree).isOk());
	btStaticPlaneShape plane(X,0);
	btSphereShape tiny(btScalar(.03)),sphere(half);
	btCompoundShape compound;
	compound.addChildShape(I,&tiny);
	compound.addChildShape(pose(4*X),&tiny);
	Body ground(w,mode=="height"?static_cast<btCollisionShape&>(tiny):static_cast<btCollisionShape&>(plane),0,zero);
	btPhysXContactSceneShapeSettings cfg;
	CHECK(w.setLinkCollisionShape(tree,1,&compound).isOk());
	auto* link=w.getLinkCollider(tree,1);
	if (mode=="height")
	{
		btPhysXHeightFieldDesc desc;
		heightField(desc);
		CHECK(cfg.m_geometry.buildHeightField(desc));
		cfg.m_geometryPose.setRotation(shortestArcQuat(Y,X));
		cfg.m_geometryPose.setOrigin(btVector3(-.05,1,-1));
		CHECK(r.setSceneShapeSettings(ground,0,cfg).isOk());
		cfg.m_geometryPose=I;
		CHECK(make(cfg.m_geometry,"point"));
	}
	else if (mode.find("import_")==0) CHECK(importField(cfg.m_geometry,mode));
	else CHECK(make(cfg.m_geometry,mode));
	CHECK(r.setSceneShapeSettings(*link,0,cfg).isOk());
	Body c(w,sphere,0,btVector3(5,4,0)), d(w,sphere,1,btVector3(5.98,4,0));
	if (mixed) CHECK(r.setPairBackend(c,d,BT_CONSTRAINT_BACKEND_BULLET).isOk());
	d.setLinearVelocity(-X);
	CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk() && !r.getSceneFallbackPairCount() && w.getArticulationStatus().isOk());
	CHECK(usedNarrowPhase(r,options));
	const auto* m=manifold(s.m_dispatcher,ground,*link);
	CHECK(m && r.getSceneContactFrame(*m) && r.getNormalImpulses(*m));
	CHECK(tree.getState().m_jointVelocity[0]>-3);
	const auto* second=manifold(s.m_dispatcher,c,d);
	CHECK(second && (r.getSceneContactFrame(*second)!=nullptr)==!mixed && second->getContactPoint(0).m_appliedImpulse>0);
	CHECK(w.removeArticulation(tree).isOk());
	return true;
}

template<class Fixture>
bool sharedBody(bool mixed,const btPhysXNarrowPhaseOptions& options,bool imported=false)
{
	Fixture s;
	auto& world=s.world;
	auto& r=world.getContactRouting();
	CHECK(geometryScene(world,options));
	btStaticPlaneShape x(X,0),y(Y,0);
	btSphereShape sphere(half);
	Body wall(world,x,0,zero), floor(world,y,0,zero), body(world,sphere,1,(X+Y)*btScalar(.48));
	// Isolate both normal rows. Static friction on one wall can otherwise stop sliding along the other.
	for (Body* item : {&body,&wall,&floor}) item->setFriction(0);
	body.setLinearVelocity(-X-Y);
	btPhysXContactSceneShapeSettings cfg;
	if (imported)
	{
		CHECK(cfg.m_geometry.buildTriangleMesh(cube,8,indices,36));
		cfg.m_geometryPose=pose(btVector3(-.46,.48,0));
		CHECK(r.setSceneShapeSettings(wall,0,cfg).isOk());
	}
	CHECK(r.getSceneShapeSettings(body,0,cfg).isOk());
	if (imported) CHECK(importField(cfg.m_geometry,"import_sparse16"));
	else CHECK(cfg.m_geometry.buildConvexCore(Core(Core::Point,zero,btScalar(.55))));
	CHECK(r.setSceneShapeSettings(body,0,cfg).isOk());
	if (mixed) CHECK(r.setPairBackend(body,floor,BT_CONSTRAINT_BACKEND_BULLET).isOk());
	CHECK(world.stepSimulation(dt,0)==1 && r.getStatus().isOk() && !r.getSceneFallbackPairCount());
	CHECK(usedNarrowPhase(r,options));
	const auto* a=manifold(s.m_dispatcher,body,wall);
	const auto* b=manifold(s.m_dispatcher,body,floor);
	CHECK(a && b && r.getSceneContactFrame(*a) && (r.getSceneContactFrame(*b)!=nullptr)==!mixed);
	if (imported)
	{
		CHECK(r.getNormalImpulses(*a) && r.getPreparedNormalRowCount()>0);
		CHECK(near(b->getContactPoint(0).getDistance(),btScalar(-.02)));
	}
	else
	{
		CHECK(near(a->getContactPoint(0).getDistance(),btScalar(-.07)));
		CHECK(near(b->getContactPoint(0).getDistance(),btScalar(mixed?-.02:-.07)));
		CHECK(a->getContactPoint(0).m_appliedImpulse>0 && b->getContactPoint(0).m_appliedImpulse>0);
	}
	CHECK(body.getLinearVelocity().x()>-.99 && body.getLinearVelocity().y()>-.99);
	return true;
}

// Deliberately unaligned and interleaved. The last element has no padding.
std::vector<unsigned char> pad(btPhysXSdfBuffer& view,unsigned width)
{
	if (!view.m_sizeBytes) return {};
	const size_t n=view.m_sizeBytes/width;
	std::vector<unsigned char> bytes(1+(n-1)*(width+3)+width,0xcd);
	for (size_t i=0; i<n; ++i)
		std::memcpy(&bytes[1+i*(width+3)],static_cast<const unsigned char*>(view.m_data)+i*width,width);
	view={&bytes[1],bytes.size()-1,width+3};
	return bytes;
}

bool importData(const std::string& mode)
{
	Geometry g,plain,packed,shape;
	CHECK(plain.buildTriangleMesh(cube,8,indices,36) && importField(packed,mode));
	{
		ImportField field(mode);
		auto d=field.data();
		auto samples=pad(d.m_sdf,4),slots=pad(d.m_startSlots,4),texture=pad(d.m_subgrids,1);
		auto settings=field.settings(d);
		settings.m_threads=0; // Generation-only settings must not be consulted.
		settings.m_useBounds=true;
		CHECK(g.buildSdf(cube,8,indices,36,settings));
		btTriangleMesh triangles;
		for (int i=0; i<36; i+=3) triangles.addTriangle(cube[indices[i]],cube[indices[i+1]],cube[indices[i+2]]);
		btBvhTriangleMeshShape mesh(&triangles,true);
		CHECK(shape.buildSdf(mesh,settings));
		std::fill(samples.begin(),samples.end(),0);
		std::fill(slots.begin(),slots.end(),0);
		std::fill(texture.begin(),texture.end(),0);
	}
	const Geometry saved=g;
	unsigned x,y,z;
	CHECK(saved.getSdfDimensions(x,y,z) && x==16 && y==20 && z==24);
	CHECK(importField(g,mode,-.015625f) && !g.sameResource(saved));
	btPhysXSceneGeometryCache cache;
	auto depth=[&](const Geometry& a) {
		btAlignedObjectArray<btPhysXSceneGeometryPoint> points;
		if (!a.generate(plain,I,pose(X*btScalar(.94)),.04,1,.01,cache,points) || !points.size()) return btScalar(1);
		btScalar lo=1;
		for (int i=0; i<points.size(); ++i)
		{
			if (points[i].m_face[0]!=-1 || points[i].m_face[1]!=-1) return btScalar(1);
			lo=btMin(lo,points[i].m_separation);
		}
		return lo;
	};
	const btScalar before=depth(saved),after=depth(g);
	std::cout<<mode<<" separation="<<before<<" shifted="<<after<<std::endl;
	CHECK(before<0 && before-after>btScalar(.015));
	CHECK(near(depth(packed),before) && near(depth(shape),before) && near(depth(saved),before));
	return true;
}

bool badImport(const std::string& mode)
{
	Geometry g;
	CHECK(importField(g,mode));
	const Geometry saved=g;
	ImportField f(mode);
	const auto original=f.data();
	auto d=original;
	auto s=f.settings(d);
	int rejected=0;
	auto reject=[&]() {
		const bool failed=!g.buildSdf(cube,8,indices,36,s) && g.sameResource(saved);
		d=original;
		s=f.settings(d);
		if (failed) ++rejected;
		return failed;
	};
	const float inf=std::numeric_limits<float>::infinity(),nan=std::numeric_limits<float>::quiet_NaN();
	d.m_sdf.m_data=nullptr; CHECK(reject());
	d.m_sdf.m_stride=3; CHECK(reject());
	d.m_sdf.m_stride=UINT32_MAX; CHECK(reject());
	--d.m_sdf.m_sizeBytes; CHECK(reject());
	d.m_sdf.m_sizeBytes+=4; CHECK(reject());
	d.m_dims[0]=1; CHECK(reject());
	d.m_dims[1]=0; CHECK(reject());
	d.m_dims[0]=d.m_dims[1]=d.m_dims[2]=1u<<24; CHECK(reject());
	d.m_dims[0]=UINT32_MAX; CHECK(reject());
	d.m_meshLower.setY(nan); CHECK(reject());
	d.m_meshLower.setZ(std::numeric_limits<float>::max()); CHECK(reject());
	s.m_spacing=0; CHECK(reject());
	s.m_spacing=std::numeric_limits<float>::max(); CHECK(reject());
	s.m_spacing=std::numeric_limits<float>::denorm_min(); CHECK(reject());
	s.m_bitsPerPixel=24; CHECK(reject());
	const float sample=f.samples.back();
	f.samples.back()=inf; CHECK(reject());
	f.samples.back()=sample;
	if (!f.bits)
	{
		d.m_startSlots={&sample,4}; CHECK(reject());
		d.m_subgrids={&sample,4}; CHECK(reject());
		d.m_subgridTextureBlocks[1]=1; CHECK(reject());
	}
	else
	{
		d.m_dims[0]=17; CHECK(reject());
		s.m_subgridSize=UINT32_MAX; CHECK(reject());
		s.m_subgridSize=0; CHECK(reject());
		d.m_startSlots={}; CHECK(reject());
		--d.m_startSlots.m_sizeBytes; CHECK(reject());
		d.m_startSlots.m_sizeBytes+=4; CHECK(reject());
		d.m_startSlots.m_stride=1; CHECK(reject());
		const uint32_t old=f.slots.back();
		for (uint32_t slot : {6u,5u<<10,4u<<20,1u<<30,0xfffffffeu})
		{
			f.slots.back()=slot; CHECK(reject());
		}
		f.slots.back()=old;
		if (!f.texture.empty())
		{
			d.m_subgrids={}; CHECK(reject());
			--d.m_subgrids.m_sizeBytes; CHECK(reject());
			++d.m_subgrids.m_sizeBytes; CHECK(reject());
			d.m_subgridTextureBlocks[1]=0; CHECK(reject());
			d.m_subgridTextureBlocks[0]=1025; CHECK(reject());
			for (auto& b:d.m_subgridTextureBlocks) b=1024;
			CHECK(reject());
			d.m_subgridsMinSdfValue=3; CHECK(reject());
			d.m_subgridsMaxSdfValue=inf; CHECK(reject());
			if (f.bits==32)
			{
				std::memcpy(&f.texture[f.texture.size()-4],&nan,4); CHECK(reject());
			}
		}
		else { f.slots.back()=0; CHECK(reject()); }
	}
	std::cout<<mode<<" rejected="<<rejected<<std::endl;
	return true;
}

bool limits()
{
	Geometry g;
	CHECK(make(g,"cone"));
	btPhysXConvexCore c;
	CHECK(g.getConvexCore(c) && c.m_type==Core::Cone);
	const Geometry original=g;
	CHECK(!g.buildConvexCore(Core(Core::Point)) && !g.buildConvexCore(Core(Core::Cylinder,X,-1)));
	CHECK(!g.buildConvexCore(Core(Core::Box,btVector3(0,0,1),0)));
	CHECK(!g.buildConvexCore(Core(Core::Segment,X,std::numeric_limits<btScalar>::quiet_NaN())));
	btPhysXHeightFieldDesc desc;
	heightField(desc);
	desc.m_samples[0].m_material1=3;
	CHECK(!g.buildHeightField(desc));
	desc.m_samples[0].m_material1=1;
	desc.m_heightScale=0;
	CHECK(!g.buildHeightField(desc));
	btPhysXSdfSettings st;
	CHECK(!g.buildSdf(cube,8,indices,36,st));
	st.m_spacing=btScalar(.1);
	CHECK(!g.buildSdf(cube,7,indices,36,st) && !g.buildSdf(cube,8,indices,35,st));
	st.m_bitsPerPixel=24;
	CHECK(!g.buildSdf(cube,8,indices,36,st));
	CHECK(!g.buildCustom(nullptr) && original.sameResource(g));
	btPhysXCustomContactBuffer points;
	for (int i=0; i<256; ++i) CHECK(points.add(zero,X,-1));
	CHECK(!points.add(zero,X,0) && !points.valid());
	return true;
}

bool resources(const std::string& mode)
{
	Geometry a,b;
	btPhysXSceneGeometryCache cache;
	btAlignedObjectArray<btPhysXSceneGeometryPoint> out;
	btSphereShape ball(half);
	if (mode=="disabled")
	{
		RigidWorld s;
		btPhysXHeightFieldDesc h;
		heightField(h);
		CHECK(!Geometry::available() && !b.build(ball) && !a.buildHeightField(h));
		CHECK(!make(a,"cylinder") && !make(a,"custom") && !sdf(a) && !b.buildTriangleMesh(cube,8,indices,36));
		btPhysXContactSceneShapeSettings cfg;
		CHECK(!indexedSurface(cfg) && !cfg.m_geometry.getRequiredMeshMaterialCount() && cfg.m_geometry.getTriangleMaterialIndex(0)==-1);
		CHECK(a.empty() && !a.supportsPair(b) && !a.supportsOverlap(b));
		CHECK(!s.world.getContactRouting().setSceneContactGeneration(true).isOk());
		return true;
	}
	if (mode=="mesh_table")
	{
		btPhysXContactSceneShapeSettings cfg;
		CHECK(indexedSurface(cfg));
		Geometry& g=cfg.m_geometry;
		CHECK(g.getRequiredMeshMaterialCount()==3 && g.getTriangleMaterialIndex(-1)==-1 && g.getTriangleMaterialIndex(12)==-1);
		for (int i=0;i<12;++i) CHECK(g.getTriangleMaterialIndex(i)==surfaceSlots[i]);
		const auto saved=cfg;
		btAlignedObjectArray<uint16_t> slots;
		slots.resize(11,0);
		CHECK(!g.buildTriangleMesh(cube,8,indices,36,slots));
		slots.push_back(UINT16_MAX);
		CHECK(!g.buildTriangleMesh(cube,8,indices,36,slots) && g.sameResource(saved.m_geometry));
		btPhysXContactSceneShapeSettings::MeshMaterials one;
		one.resize(1);
		CHECK(cfg.setMeshMaterials(one) && cfg.getMeshMaterials()->size()==1 && saved.getMeshMaterials()->size()==3);
		one[0].m_values.m_staticFriction=-1;
		CHECK(!cfg.setMeshMaterials(one) && (*cfg.getMeshMaterials())[0].m_values.m_staticFriction>=0);
		CHECK(cfg.setMeshMaterials({}) && !cfg.getMeshMaterials());
		btPhysXSdfSettings sdfSettings;
		sdfSettings.m_spacing=btScalar(.1);
		slots[11]=1;
		CHECK(g.buildTriangleMesh(cube,8,indices,36,slots,&sdfSettings) && g.getTriangleMaterialIndex(11)==1);
		return true;
	}
	CHECK(b.build(ball));
	if (mode=="custom_cache" || mode=="invalid_callback")
	{
		auto custom=std::make_shared<CustomBall>();
		custom->persistent=true;
		custom->malformed=mode=="invalid_callback";
		CHECK(a.buildCustom(custom));
		const bool ok=a.generate(b,I,pose(X*btScalar(.98)),.04,1,.01,cache,out);
		if (custom->malformed) { CHECK(!ok && !out.size()); return true; }
		CHECK(ok && out.size()==1 && out[0].m_normal.x()<0);
		CHECK(a.generate(b,I,pose(X*btScalar(.98)),.04,1,.01,cache,out) && out.size()==1);
		CHECK(custom->calls==1);
		CHECK(b.generate(a,pose(X*btScalar(.98)),I,.04,1,.01,cache,out) && out.size()==1 && out[0].m_normal.x()>0);
		CHECK(custom->calls==2);
		CHECK(a.overlap(b,I,pose(half*X)) && !b.overlap(a,pose(2*X),I));
		CHECK(custom->overlaps==2);
		CHECK(make(b,"custom") && a.generate(b,I,pose(X*btScalar(.9)),.04,1,.01,cache,out) && out.size()==1);
		return true;
	}
	if (mode=="mesh")
	{
		btTriangleMesh source;
		for (int i=0;i<36;i+=3) source.addTriangle(cube[indices[i]],cube[indices[i+1]],cube[indices[i+2]]);
		btBvhTriangleMeshShape mesh(&source,true);
		btPhysXSdfSettings s;
		s.m_spacing=btScalar(.1);
		CHECK(b.build(mesh) && !b.supportsPair(b) && b.supportsOverlap(b));
		btStaticPlaneShape plane(X,0);
		CHECK(a.build(plane) && a.supportsPair(b) && !a.supportsOverlap(b));
		CHECK(a.buildSdf(mesh,s));
		CHECK(a.supportsPair(b) && a.generate(b,I,pose(X*btScalar(.92)),.04,1,.01,cache,out) && out.size()>0);
		CHECK(b.generate(a,pose(X*btScalar(.92)),I,.04,1,.01,cache,out) && out.size()>0);
		return true;
	}
	if (mode=="precision")
	{
		for (unsigned bit : {8u,16u,32u})
		{
			CHECK(sdf(a,4,bit));
			unsigned u,v,w;
			CHECK(a.getSdfDimensions(u,v,w) && u>1 && v>1 && w>1);
		}
		return true;
	}
	Reports reports;
	RigidWorld s;
	auto& world=s.world;
	auto& r=world.getContactRouting();
	CHECK(nativeScene(world,true));
	r.setSceneCallbacks(&reports);
	btSphereShape small(btScalar(.05));
	Body fixed(world,small,0,zero), moving(world,ball,1,X*btScalar(.95));
	btPhysXContactSceneShapeSettings cfg;
	if (mode=="bindings")
	{
		btPhysXHeightFieldDesc h;
		heightField(h);
		CHECK(cfg.m_geometry.buildHeightField(h) && !r.setSceneShapeSettings(moving,0,cfg).isOk());
		cfg.m_trigger=true;
		CHECK(!r.setSceneShapeSettings(fixed,0,cfg).isOk());
		CHECK(sdf(cfg.m_geometry) && !r.setSceneShapeSettings(fixed,0,cfg).isOk());
		Geometry plain;
		CHECK(plain.buildTriangleMesh(cube,8,indices,36));
		btPhysXContactSceneShapeSettings solid;
		solid.m_geometry=plain;
		CHECK(!r.setSceneShapeSettings(moving,0,solid).isOk());
		cfg.m_trigger=false;
		CHECK(r.setSceneShapeSettings(moving,0,cfg).isOk());
		cfg.m_geometryPose.getBasis()[0][0]=btScalar(1.5);
		CHECK(!r.setSceneShapeSettings(moving,0,cfg).isOk());
		CHECK(!cfg.m_geometry.generate(b,cfg.m_geometryPose,I,.04,1,.01,cache,out) && !out.size());
		btPhysXContactSceneShapeSettings current;
		CHECK(r.getSceneShapeSettings(moving,0,current).isOk() && current.m_geometry.sameResource(cfg.m_geometry));
		CHECK(current.m_geometryPose==I);
		return true;
	}
	const bool rebind=mode=="rebind";
	if (rebind)
	{
		btPhysXContactSceneShapeSettings other;
		CHECK(other.m_geometry.buildTriangleMesh(cube,8,indices,36));
		CHECK(!r.setSceneShapeSettings(moving,0,other).isOk()); // Dynamic mesh requires an SDF.
		CHECK(importField(other.m_geometry,"import_sparse8") && r.setSceneShapeSettings(moving,0,other).isOk());
		CHECK(importField(cfg.m_geometry,"import_dense"));
	}
	else CHECK(make(cfg.m_geometry,"custom"));
	if (mode=="core_trigger")
	{
		btPhysXContactSceneShapeSettings other;
		CHECK(make(other.m_geometry,"point"));
		CHECK(!other.m_geometry.supportsPair(cfg.m_geometry) && other.m_geometry.supportsOverlap(cfg.m_geometry));
		CHECK(r.setSceneShapeSettings(moving,0,other).isOk());
	}
	cfg.m_trigger=mode=="overlap" || mode=="core_trigger";
	CHECK(r.setSceneShapeSettings(fixed,0,cfg).isOk());
	world.performDiscreteCollisionDetection();
	CHECK(r.getSceneEvents().size()==1 && reports.custom==(rebind?0:1));
	const auto& first=r.getSceneEvents()[0];
	CHECK(first.m_trigger==cfg.m_trigger && bool(first.m_manifold)!=cfg.m_trigger);
	const uint64_t id=first.m_pairId;
	if (cfg.m_trigger)
	{
		moving.move(2*X);
		world.performDiscreteCollisionDetection();
		CHECK(r.getSceneEvents().size()==1 && r.getSceneEvents()[0].m_type==BT_PHYSX_SCENE_TOUCH_LOST);
		return true;
	}
	if (mode=="unsupported")
	{
		btPhysXContactSceneShapeSettings other;
		CHECK(make(other.m_geometry,"cylinder"));
		CHECK(r.setSceneShapeSettings(moving,0,other).isOk());
		world.performDiscreteCollisionDetection();
		CHECK(!r.getStatus().isOk() && !s.m_dispatcher.getNumManifolds() && !r.getSceneFallbackPairCount());
		return true;
	}
	if (rebind)
	{
		const Geometry old=cfg.m_geometry;
		ImportField f("import_sparse16");
		auto d=f.data();
		--d.m_startSlots.m_sizeBytes;
		CHECK(!cfg.m_geometry.buildSdf(cube,8,indices,36,f.settings(d)) && old.sameResource(cfg.m_geometry));
		world.performDiscreteCollisionDetection();
		CHECK(r.getSceneEvents().size()==1 && r.getSceneEvents()[0].m_pairId==id);
		CHECK(r.getSceneEvents()[0].m_type==BT_PHYSX_SCENE_TOUCH_PERSISTS);
		CHECK(importField(cfg.m_geometry,"import_sparse16"));
	}
	else CHECK(make(cfg.m_geometry,"point"));
	CHECK(r.setSceneShapeSettings(fixed,0,cfg).isOk());
	world.performDiscreteCollisionDetection();
	CHECK(r.getSceneEvents().size()==2);
	CHECK(r.getSceneEvents()[0].m_pairId==id && r.getSceneEvents()[0].m_removedShapeMask);
	CHECK(r.getSceneEvents()[1].m_pairId!=id && r.getSceneEvents()[1].m_type==BT_PHYSX_SCENE_TOUCH_FOUND);
	CHECK(r.clearSceneShapeSettings(fixed,0).isOk());
	world.performDiscreteCollisionDetection();
	CHECK(!s.m_dispatcher.getNumManifolds());
	return true;
}
}

int main(int argc,char** argv)
{
	if (argc!=4 && argc!=5) return 2;
	const auto options=narrowOptions(argc==5?argv[4]:"pcm");
	const std::string world=argv[1], mode=argv[2];
	const bool mixed=std::string(argv[3])=="mixed";
	if (mode=="shared" || mode=="shared_sdf")
		return (world=="rigid"?sharedBody<RigidWorld>(mixed,options,mode=="shared_sdf"):sharedBody<TreeWorld>(mixed,options,mode=="shared_sdf"))?0:1;
	if (world=="import") return (std::string(argv[3])=="invalid"?badImport(mode):importData(mode))?0:1;
	if (world=="disabled")
	{
		Geometry g;
		return !Geometry::available() && !importField(g,mode) && g.empty()?0:1;
	}
	if (world=="link") return links(mode,mixed,options)?0:1;
	if (world=="data") return (mode=="invalid"?limits():resources(mode))?0:1;
	return (world=="rigid"?contacts<RigidWorld>(mode,mixed,options):contacts<TreeWorld>(mode,mixed,options))?0:1;
}
