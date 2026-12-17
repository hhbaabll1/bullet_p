#include "contact_scene_fixture.h"
#include <string>

namespace
{
const unsigned int reports = BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_PERSISTS | BT_PHYSX_SCENE_NOTIFY_LOST;
const unsigned int extras = BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY | BT_PHYSX_SCENE_POST_SOLVER_VELOCITY | BT_PHYSX_SCENE_CONTACT_EVENT_POSE;
const btVector3 x(1,0,0);

struct Filter : btPhysXContactSceneFilter
{
	int shaders=0, found=0, lost=0, removed=0;
	unsigned int mask=0, action=BT_PHYSX_FILTER_NOTIFY, requested=0;
	uint64_t id=0;
	bool queued=false, useCallback=true, respond=true;
	unsigned int filterShader(const btPhysXContactSceneShape& a, const btPhysXContactSceneShape& b,
		unsigned int& flags) override
	{
		++shaders;
		mask |= a.m_filterData.word0 | b.m_filterData.word0;
		flags |= reports | extras;
		if (!respond) flags &= ~BT_PHYSX_SCENE_SOLVE;
		return useCallback ? BT_PHYSX_FILTER_CALLBACK : action;
	}
	unsigned int pairFound(uint64_t value, const btPhysXContactSceneShape&, const btPhysXContactSceneShape&, unsigned int&) override
	{
		++found;
		id=value;
		return action;
	}
	void pairLost(uint64_t, const btPhysXContactSceneShape&, const btPhysXContactSceneShape&, bool deleted) override
	{
		++lost;
		removed+=deleted;
	}
	bool statusChange(uint64_t& value, unsigned int& flags, unsigned int& result) override
	{
		if (!queued) return false;
		queued=false;
		value=id;
		flags=BT_PHYSX_SCENE_CONTACT_DEFAULT | reports | extras;
		result=requested;
		return true;
	}
};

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

template<class Fixture>
bool leaves(const std::string& mode)
{
	Filter filter;
	Fixture f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	CHECK(nativeScene(w,true) && r.setSceneFilter(&filter).isOk());
	btSphereShape sphere(btScalar(.5));
	btBoxShape floor(btVector3(3,btScalar(.5),3));
	btCompoundShape nested, parent;
	nested.addChildShape(pose(x),&sphere);
	parent.addChildShape(pose(-x),&sphere);
	parent.addChildShape(pose(zero),&nested);
	const bool gap=mode=="gap";
	Body ground(w,floor,0,btVector3(0,btScalar(-.5),0));
	Body moving(w,parent,1,btVector3(0,gap?btScalar(.65):btScalar(.49),0));
	btPhysXContactSceneShapeSettings common, leaf, read;
	common.m_filterData.word0=1;
	leaf.m_filterData=btPhysXSceneFilterData(2,3,4,5);
	leaf.m_endpoint.m_contactOffset=btScalar(.18);
	leaf.m_endpoint.m_restOffset=btScalar(.015);
	leaf.m_endpoint.m_torsionalPatchRadius=btScalar(.4);
	leaf.m_endpoint.m_minTorsionalPatchRadius=btScalar(.07);
	leaf.m_material.m_values.m_staticFriction=btScalar(1.7);
	leaf.m_trigger=mode=="trigger";
	leaf.m_enabled=mode!="disabled";
	CHECK(r.setSceneShapeSettings(moving,common).isOk() && r.setSceneShapeSettings(moving,1,leaf).isOk());
	CHECK(r.getSceneShapeSettings(moving,1,read).isOk() && read.m_filterData.word3==5);
	CHECK(!r.setSceneShapeSettings(moving,2,leaf).isOk() && !r.clearSceneShapeSettings(moving,-1).isOk());
	read.m_endpoint.m_restOffset=2;
	CHECK(!r.setSceneShapeSettings(moving,1,read).isOk());
	CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk() && !r.getSceneFallbackPairCount());
	const int expected = gap || !leaf.m_enabled ? 1 : 2;
	CHECK(r.getSceneEvents().size()==expected && filter.found==expected-int(leaf.m_trigger));
	CHECK(r.getPreparedNormalRowCount()==expected-int(leaf.m_trigger));
	CHECK(filter.mask==(gap?2u:(!leaf.m_enabled?1u:3u)));
	uint64_t ids[2]={};
	for (int i=0;i<expected;++i)
	{
		const auto& e=r.getSceneEvents()[i];
		const int slot=e.m_shapes[0].m_object==&moving ? 0:1;
		const auto& ref=e.m_shapes[slot];
		ids[ref.m_leaf]=e.m_pairId;
		CHECK(e.m_trigger==(ref.m_leaf==1 && leaf.m_trigger));
		if (e.m_trigger) CHECK(!e.m_frame && !e.m_manifold && !e.m_extraData);
		else
		{
			CHECK(e.m_frame && e.m_manifold && e.m_extraData==extras);
			CHECK(near(e.m_frame->m_restDistance,ref.m_leaf?btScalar(.015):0));
			CHECK(near(e.m_frame->m_torsionalPatchRadius,ref.m_leaf?btScalar(.4):0));
			CHECK(near(e.m_frame->m_minTorsionalPatchRadius,ref.m_leaf?btScalar(.07):0));
			if (ref.m_leaf) CHECK(e.m_frame->m_input.m_points[0].m_material.m_staticFriction>btScalar(.8));
		}
	}
	if (mode=="actor")
	{
		CHECK(int(r.getSceneEvents()[0].m_actorPairFirstTouch)+int(r.getSceneEvents()[1].m_actorPairFirstTouch)==1);
		leaf.m_enabled=false;
		CHECK(r.setSceneShapeSettings(moving,1,leaf).isOk());
		w.performDiscreteCollisionDetection();
		CHECK(r.getSceneEvents().size()==2 && r.getSceneEvents()[0].m_type==BT_PHYSX_SCENE_TOUCH_LOST);
		CHECK(!r.getSceneEvents()[0].m_actorPairLostTouch);
		moving.move(btVector3(0,4,0));
		w.performDiscreteCollisionDetection();
		CHECK(r.getSceneEvents().size()==1 && r.getSceneEvents()[0].m_actorPairLostTouch);
	}
	if (mode=="reset")
	{
		CHECK(r.resetSceneFiltering(moving,1).isOk() && filter.lost==1);
		w.performDiscreteCollisionDetection();
		CHECK(filter.found==3 && r.getSceneEvents().size()==3);
		int kinds=0;
		for (int i=0;i<3;++i)
		{
			const auto& e=r.getSceneEvents()[i];
			if (e.m_type==BT_PHYSX_SCENE_TOUCH_LOST) CHECK(e.m_pairId==ids[1] && !e.m_removedShapeMask);
			if (e.m_type==BT_PHYSX_SCENE_TOUCH_PERSISTS) CHECK(e.m_pairId==ids[0]);
			kinds |= 1<<e.m_type;
		}
		CHECK(kinds==7);
	}
	if (mode=="topology")
	{
		parent.removeChildShapeByIndex(1);
		r.invalidateSceneGeometry(moving);
		w.performDiscreteCollisionDetection();
		CHECK(r.getSceneEvents().size()==3 && filter.removed==2);
		for (int i=0;i<2;++i)
		{
			const auto& e=r.getSceneEvents()[i];
			CHECK(e.m_type==BT_PHYSX_SCENE_TOUCH_LOST && e.m_removedShapeMask && !e.m_removedActorMask);
		}
		CHECK(!r.getSceneShapeSettings(moving,1,read).isOk());
		return true;
	}
	CHECK(r.clearSceneShapeSettings(moving,1).isOk() && r.getSceneShapeSettings(moving,1,read).isOk());
	CHECK(read.m_filterData.word0==1 && !read.m_trigger && read.m_enabled);
	return true;
}

template<class Fixture>
bool lifecycle(const std::string& mode)
{
	Filter filter;
	Fixture f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	CHECK(nativeScene(w,true) && r.setSceneFilter(&filter).isOk());
	btSphereShape sphere(btScalar(.5));
	Body a(w,sphere,0,zero), b(w,sphere,1,x*btScalar(.99));
	btPhysXContactSceneShapeSettings cfg;
	cfg.m_trigger=mode=="trigger_removed";
	CHECK(r.setSceneShapeSettings(a,cfg).isOk());
	if (mode=="kill" || mode=="suppress")
	{
		filter.useCallback=false;
		filter.action=mode=="kill"?BT_PHYSX_FILTER_KILL:BT_PHYSX_FILTER_SUPPRESS;
	}
	if (mode=="once") filter.action=BT_PHYSX_FILTER_DEFAULT;
	if (mode=="reports_only") filter.respond=false;
	w.performDiscreteCollisionDetection();
	CHECK(filter.shaders==1 && r.getStatus().isOk());
	if (!filter.useCallback)
	{
		CHECK(!filter.found && !r.getSceneEvents().size());
		filter.action=BT_PHYSX_FILTER_DEFAULT;
		cfg.m_filterData.word1=4;
		CHECK(r.setSceneShapeSettings(a,cfg).isOk());
		w.performDiscreteCollisionDetection();
		CHECK(filter.shaders==(mode=="kill"?1:2) && r.getSceneEvents().size()==(mode=="kill"?0:1));
		CHECK(r.resetSceneFiltering(b).isOk());
		w.performDiscreteCollisionDetection();
		CHECK(r.getSceneEvents().size()>=1 && f.m_dispatcher.getNumManifolds()==1);
		return true;
	}
	CHECK(filter.found==int(!cfg.m_trigger) && r.getSceneEvents().size()==1);
	const uint64_t id=r.getSceneEvents()[0].m_pairId;
	CHECK(id && (cfg.m_trigger || filter.id==id));
	CHECK(r.getSceneEvents()[0].m_type==BT_PHYSX_SCENE_TOUCH_FOUND);
	if (mode=="removed" || mode=="trigger_removed")
	{
		w.removeRigidBody(&a);
		w.removeRigidBody(&b);
		CHECK(filter.lost==int(!cfg.m_trigger) && filter.removed==int(!cfg.m_trigger));
		w.performDiscreteCollisionDetection();
		CHECK(r.getSceneEvents().size()==1);
		const auto& e=r.getSceneEvents()[0];
		CHECK(e.m_type==BT_PHYSX_SCENE_TOUCH_LOST && e.m_trigger==cfg.m_trigger && e.m_pairId==id);
		CHECK(e.m_removedShapeMask==3 && e.m_removedActorMask==3 && !e.m_extraData && !e.m_frame && !e.m_manifold);
		for (int i=0;i<2;++i) CHECK(!e.m_shapes[i].m_object && !e.m_shapes[i].m_shape && e.m_shapes[i].m_id);
		w.performDiscreteCollisionDetection();
		CHECK(!r.getSceneEvents().size());
		return true;
	}
	w.performDiscreteCollisionDetection();
	CHECK(filter.shaders==1 && filter.found==1 && !filter.lost);
	CHECK(r.getSceneEvents().size()==1 && r.getSceneEvents()[0].m_type==BT_PHYSX_SCENE_TOUCH_PERSISTS);
	if (mode=="status" || mode=="status_kill")
	{
		filter.queued=true;
		filter.requested=BT_PHYSX_FILTER_NOTIFY | (mode=="status"?BT_PHYSX_FILTER_SUPPRESS:BT_PHYSX_FILTER_KILL);
		CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk());
		CHECK(r.getSceneEvents().size()==2 && r.getSceneEvents()[0].m_type==BT_PHYSX_SCENE_TOUCH_PERSISTS);
		CHECK(!r.getSceneEvents()[0].m_manifold && r.getSceneEvents()[1].m_type==BT_PHYSX_SCENE_TOUCH_LOST);
		CHECK(!f.m_dispatcher.getNumManifolds() && filter.shaders==1);
		if (mode=="status_kill") { CHECK(filter.lost==1); return true; }
		filter.queued=true;
		filter.requested=BT_PHYSX_FILTER_NOTIFY;
		CHECK(w.stepSimulation(dt,0)==1 && !r.getSceneEvents().size());
		b.move(x*btScalar(.99));
		w.performDiscreteCollisionDetection();
		CHECK(filter.found==1 && !filter.lost && r.getSceneEvents().size()==1 && r.getSceneEvents()[0].m_pairId==id);
	}
	if (mode=="refilter")
	{
		cfg.m_filterData.word2=7;
		CHECK(r.setSceneShapeSettings(b,cfg).isOk());
		w.performDiscreteCollisionDetection();
		CHECK(filter.shaders==2 && filter.found==2 && filter.lost==1 && filter.id==id);
		CHECK(r.getSceneEvents().size()==1 && r.getSceneEvents()[0].m_type==BT_PHYSX_SCENE_TOUCH_PERSISTS);
	}
	if (mode=="reports_only") CHECK(!f.m_dispatcher.getNumManifolds() && r.getSceneEvents()[0].m_frame);
	if (mode=="backend")
	{
		CHECK(r.setPairBackend(a,b,BT_CONSTRAINT_BACKEND_BULLET).isOk());
		w.performDiscreteCollisionDetection();
		CHECK(filter.lost==1 && r.getSceneEvents().size()==1 && manifold(f.m_dispatcher,a,b));
		r.clearPairBackend(a,b);
		w.performDiscreteCollisionDetection();
		CHECK(filter.found==2 && filter.id!=id && f.m_dispatcher.getNumManifolds()==1);
	}
	b.move(4*x);
	w.performDiscreteCollisionDetection();
	CHECK(filter.lost==(mode=="once"?0:filter.found) && !filter.removed);
	CHECK(r.getSceneEvents().size()==1 && !r.getSceneEvents()[0].m_frame && !r.getSceneEvents()[0].m_extraData);
	return true;
}

template<class Fixture>
bool kine(const std::string& mode)
{
	Filter filter;
	Fixture f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	const bool both=mode=="kk";
	btPhysXContactSceneParameters params;
	if (mode=="keep" || mode=="explicit") params.m_staticKinematic=BT_PHYSX_PAIR_KEEP;
	if (both) params.m_kinematicKinematic=BT_PHYSX_PAIR_KEEP;
	CHECK(r.setSceneContactGeneration(true,params).isOk());
	CHECK(r.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	CHECK(r.setSceneFilter(&filter).isOk());
	btSphereShape sphere(btScalar(.5));
	btRigidBody a(0,0,&sphere,zero), b(0,0,&sphere,zero);
	if (both) a.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
	b.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
	b.setCenterOfMassTransform(pose(x*btScalar(.99)));
	w.addRigidBody(&a,1,1);
	w.addRigidBody(&b,1,1);
	if (mode=="explicit")
	{
		CHECK(r.setDefaultBackend(BT_CONSTRAINT_BACKEND_BULLET).isOk());
		CHECK(r.setPairBackend(a,b,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	}
	CHECK(b.setPhysXKinematicTarget(pose(x*btScalar(.98))));
	btPhysXContactSceneShapeSettings settings;
	settings.m_trigger=mode=="k_trigger";
	settings.m_forceStaticKinematic=mode=="force";
	CHECK(r.setSceneShapeSettings(b,settings).isOk());
	w.performDiscreteCollisionDetection();
	const int expected=mode=="default"?0:1;
	CHECK(r.getStatus().isOk() && !f.m_dispatcher.getNumManifolds() && filter.found==expected-int(settings.m_trigger) && r.getSceneEvents().size()==expected);
	w.removeRigidBody(&b);
	w.removeRigidBody(&a);
	return true;
}

template<class Fixture>
bool solve(bool mixed)
{
	Filter filter;
	Fixture f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	CHECK(nativeScene(w,!mixed) && r.setSceneFilter(&filter).isOk());
	btSphereShape sphere(btScalar(.5));
	Body a(w,sphere,0,zero), b(w,sphere,1,x);
	Body c(w,sphere,0,4*x), d(w,sphere,1,5*x);
	CHECK(b.setPhysXRuntimeSettings(btPhysXRuntimeSettings()));
	w.setGravity(-10*x);
	b.setLinearVelocity(-x);
	d.setLinearVelocity(-x);
	CHECK(r.setPairBackend(a,b,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk() && !r.getSceneFallbackPairCount());
	CHECK(r.getPreparedNormalRowCount()==(mixed?1:2) && r.getSceneEvents().size()==(mixed?1:2));
	const auto* other=manifold(f.m_dispatcher,c,d);
	CHECK(other && (r.getSceneContactFrame(*other)!=0)==!mixed);
	CHECK(other->getContactPoint(0).m_appliedImpulse>0);
	const auto& e=r.getSceneEvents()[0];
	const int slot=e.m_shapes[0].m_object==&b?0:1;
	CHECK(e.m_extraData==extras && near(e.m_preLinear[slot].x(),-1));
	CHECK(near(e.m_eventPose[slot].getOrigin().x(),1));
	CHECK(near(e.m_postLinear[slot].x(),b.getLinearVelocity().x()) && e.m_postLinear[slot].x()>btScalar(-.5));
	return true;
}

struct Recorder : btPhysXContactSceneCallbacks
{
	std::string sequence;
	void onSceneEvents(const btPhysXContactSceneEvent* data,int count) override
	{
		for (int i=0;i<count;++i)
			sequence+=data[i].m_type==BT_PHYSX_SCENE_TOUCH_FOUND?'F':(data[i].m_type==BT_PHYSX_SCENE_TOUCH_PERSISTS?'P':'L');
	}
};

template<class Fixture>
bool substeps()
{
	Filter filter;
	filter.respond=false;
	Recorder recorder;
	Fixture f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	CHECK(nativeScene(w,true) && r.setSceneFilter(&filter).isOk());
	r.setSceneCallbacks(&recorder);
	btSphereShape sphere(btScalar(.5));
	Body a(w,sphere,0,zero), b(w,sphere,1,x*btScalar(.99));
	CHECK(w.stepSimulation(dt*3,3,dt)==3 && recorder.sequence=="FPP");
	CHECK(r.getSceneEvents().size()==1 && r.getSceneEvents()[0].m_type==BT_PHYSX_SCENE_TOUCH_PERSISTS);
	b.move(x*4);
	CHECK(w.stepSimulation(dt*2,2,dt)==2 && recorder.sequence=="FPPL" && !r.getSceneEvents().size());
	b.move(x);
	CHECK(w.stepSimulation(dt,0)==1 && recorder.sequence=="FPPLF");
	CHECK(r.setSceneContactGeneration(false).isOk() && filter.lost==2);
	return true;
}

bool linkPair(bool mixed,bool replace)
{
	Filter filter;
	TreeWorld f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	CHECK(nativeScene(w,!mixed) && r.setSceneFilter(&filter).isOk());
	btPhysXArticulation tree;
	CHECK(ExtendedContactFixture::slider(tree,1,btScalar(.48),2,-3));
	CHECK(w.addArticulation(tree).isOk());
	btStaticPlaneShape plane(x,0);
	btSphereShape sphere(btScalar(.5));
	btCompoundShape compound;
	compound.addChildShape(pose(zero),&sphere);
	compound.addChildShape(pose(btVector3(0,2,0)),&sphere);
	Body ground(w,plane,0,zero);
	CHECK(w.setLinkCollisionShape(tree,1,&compound).isOk());
	auto* link=w.getLinkCollider(tree,1);
	btPhysXContactSceneShapeSettings settings;
	settings.m_trigger=true;
	CHECK(r.setSceneShapeSettings(*link,1,settings).isOk());
	CHECK(r.setPairBackend(*link,ground,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	Body extra(w,sphere,1,btVector3(btScalar(.48),6,0));
	CHECK(w.stepSimulation(dt,0)==1 && w.getArticulationStatus().isOk() && r.getStatus().isOk());
	CHECK(r.getPreparedNormalRowCount()==(mixed?1:2) && !r.getSceneFallbackPairCount());
	int touches=0;
	for (int i=0;i<r.getSceneEvents().size();++i)
	{
		const auto& e=r.getSceneEvents()[i];
		const int slot=e.m_shapes[0].m_object==link?0:1;
		if (e.m_shapes[slot].m_object!=link) continue;
		CHECK(e.m_shapes[slot].m_attributes & BT_PHYSX_SCENE_LINK);
		if (!e.m_trigger)
		{
			CHECK(e.m_extraData==extras && near(e.m_preLinear[slot].x(),-3));
			CHECK(near(e.m_postLinear[slot].x(),tree.getLinkState(1)->m_linearVelocity.x()));
		}
		++touches;
	}
	CHECK(touches==2);
	if (replace)
	{
		CHECK(w.setLinkCollisionShape(tree,1,&sphere).isOk());
		CHECK(r.getPairBackend(*link,ground)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
		w.performDiscreteCollisionDetection();
		int removed=0;
		for (int i=0;i<r.getSceneEvents().size();++i)
		{
			const auto& e=r.getSceneEvents()[i];
			if (e.m_type!=BT_PHYSX_SCENE_TOUCH_LOST) continue;
			CHECK(e.m_removedShapeMask && !e.m_removedActorMask);
			++removed;
		}
		CHECK(removed==2);
		CHECK(w.removeArticulation(tree).isOk());
		return true;
	}
	CHECK(w.removeArticulation(tree).isOk());
	w.performDiscreteCollisionDetection();
	CHECK(filter.removed==1);
	return true;
}

template<class Fixture>
bool dominance(const std::string& mode)
{
	Fixture f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	const bool mixed=mode=="dom_mixed", adapter=mode=="dom_manifold";
	const bool reverse=mode=="dom_reverse", both=mode=="dom_both", patch=mode=="dom_patch";
	w.setGravity(zero);
	if (!adapter) CHECK(nativeScene(w,true));
	else CHECK(r.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk());
	btSphereShape sphere(btScalar(.5));
	const btVector3 y(0,1,0);
	Body a(w,sphere,1,zero), b(w,sphere,1,x), support(w,sphere,0,mixed?x+y:5*x);
	int u=-1,v=-1;
	for (int i=0;i<32;++i) for (int j=0;j<32;++j)
	{
		CHECK(r.getDominanceGroupPair(i,j,u,v).isOk());
		CHECK(u==int(i>=j) && v==int(j>=i));
	}
	CHECK(!r.setDominanceGroupPair(1,1,0,1).isOk() && !r.setDominanceGroupPair(1,2,0,0).isOk());
	CHECK(!r.setDominanceGroupPair(1,32,1,1).isOk() && !r.setDominanceGroupPair(1,2,2,1).isOk());
	CHECK(!r.getDominanceGroupPair(-1,0,u,v).isOk() && !r.setDominanceGroup(a,32).isOk());
	CHECK(r.getDominanceGroup(a)==0 && r.setDominanceGroup(a,2).isOk());
	b.forceActivationState(ISLAND_SLEEPING);
	CHECK(r.setDominanceGroup(b,31).isOk() && !b.isActive());
	b.activate();
	if (reverse || both)
	{
		CHECK(r.setDominanceGroupPair(31,2,both?1:0,1).isOk());
		CHECK(r.getDominanceGroupPair(2,31,u,v).isOk() && u==1 && v==int(both));
	}
	if (mixed)
	{
		b.setFriction(0);
		CHECK(r.setPairBackend(b,support,BT_CONSTRAINT_BACKEND_BULLET).isOk());
	}
	btPhysXContactPairSettings pair;
	pair.m_enablePatchFriction=true;
	// Deliberately reverse the API order relative to registration.
	pair.m_endpoints[1].m_inverseMassScale=both?1:btScalar(.25);
	CHECK(r.setPairBackend(b,a,BT_CONSTRAINT_BACKEND_PHYSX_TGS,pair).isOk());
	a.setLinearVelocity(patch?x+y:x);
	b.setLinearVelocity(mixed?y-x:-x);
	CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk() && !r.getSceneFallbackPairCount());
	CHECK(r.getPreparedNormalRowCount()==1);
	const btScalar expected=both?0:(reverse?-1:1);
	CHECK(near(a.getLinearVelocity().x(),expected) && near(b.getLinearVelocity().x(),expected));
	if (mixed)
	{
		const auto* m=manifold(f.m_dispatcher,b,support);
		CHECK(m && m->getContactPoint(0).m_appliedImpulse>0 && !r.getSceneContactFrame(*m));
	}
	if (patch)
	{
		CHECK(r.getPreparedFrictionRowCount()>0 && near(a.getLinearVelocity().y(),1));
		CHECK(a.getAngularVelocity().length()<1e-5 && b.getAngularVelocity().length()>1e-3);
	}
	// Keep the touching actors and invert the response at a step boundary.
	if (mode=="dom_switch")
	{
		CHECK(r.setDominanceGroupPair(2,31,1,0).isOk());
		a.setLinearVelocity(x);
		b.setLinearVelocity(-x);
		CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk() && near(b.getLinearVelocity().x(),-1));
		CHECK(a.getLinearVelocity().x()<btScalar(-.9));
	}
	w.removeRigidBody(&b);
	CHECK(r.getDominanceGroup(b)==-1 && !r.setDominanceGroup(b,2).isOk());
	w.addRigidBody(&b);
	CHECK(r.getDominanceGroup(b)==0);
	return true;
}

bool dominanceLink(bool reverse)
{
	btPhysXArticulation tree;
	TreeWorld f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	CHECK(nativeScene(w,true));
	CHECK(ExtendedContactFixture::slider(tree,14,1,2,-1) && w.addArticulation(tree).isOk());
	btSphereShape sphere(btScalar(.5));
	Body a(w,sphere,1,zero);
	CHECK(w.setLinkCollisionShape(tree,1,&sphere).isOk());
	auto* link=w.getLinkCollider(tree,1);
	CHECK(link && r.setDominanceGroup(*link,reverse?0:1).isOk() && r.setDominanceGroup(a,reverse?1:0).isOk());
	a.setLinearVelocity(x);
	CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk() && w.getArticulationStatus().isOk());
	const btScalar target=reverse?-1:1;
	CHECK(r.getPreparedNormalRowCount()==1 && !r.getSceneFallbackPairCount());
	CHECK(btFabs(tree.getState().m_jointVelocity[0]-target)<btScalar(.001));
	CHECK(btFabs(a.getLinearVelocity().x()-target)<btScalar(.001));
	CHECK(w.removeArticulation(tree).isOk());
	return true;
}

template<class Fixture>
bool run(const std::string& mode)
{
	if (mode.compare(0,4,"dom_")==0) return dominance<Fixture>(mode);
	if (mode=="mixed" || mode=="full") return solve<Fixture>(mode=="mixed");
	if (mode=="substeps") return substeps<Fixture>();
	if (mode=="actor" || mode=="gap" || mode=="reset" || mode=="trigger" || mode=="disabled" || mode=="topology") return leaves<Fixture>(mode);
	if (mode=="explicit" || mode=="default" || mode=="keep" || mode=="force" || mode=="kk" || mode=="k_trigger") return kine<Fixture>(mode);
	return lifecycle<Fixture>(mode);
}
}

int main(int argc,char** argv)
{
	if (argc!=3) return 2;
	const std::string kind=argv[1], mode=argv[2];
	if (kind=="link" && mode.compare(0,4,"dom_")==0) return dominanceLink(mode=="dom_reverse")?0:1;
	if (kind=="link") return linkPair(mode!="full",mode=="replace")?0:1;
	return (kind=="rigid"?run<RigidWorld>(mode):run<TreeWorld>(mode))?0:1;
}
