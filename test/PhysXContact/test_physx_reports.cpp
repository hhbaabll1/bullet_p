#include "report_fixture.h"
#include <memory>
#include "BulletDynamics/ConstraintSolver/btDistanceConstraint.h"

namespace
{
struct Ledger : Reporter, btPhysXContactSceneFilter
{
	btPhysXConstraintLifecycle* api=nullptr;
	uint64_t monitored=0;
	bool suppress=false;
	int contactCalls=0, triggerBatches=0;
	std::vector<int> broken,frames;
	std::vector<btScalar> impulses;
	Ledger() : Reporter("order") {}
	unsigned int filterShader(const btPhysXContactSceneShape& a,const btPhysXContactSceneShape& b,unsigned int& flags) override
	{
		if ((a.m_attributes|b.m_attributes)&BT_PHYSX_SCENE_TRIGGER)
		{
			flags=BT_PHYSX_SCENE_TRIGGER_DEFAULT;
			return BT_PHYSX_FILTER_DEFAULT;
		}
		flags=BT_PHYSX_SCENE_CONTACT_DEFAULT|BT_PHYSX_SCENE_NOTIFY_FOUND|BT_PHYSX_SCENE_NOTIFY_PERSISTS|
			BT_PHYSX_SCENE_NOTIFY_LOST|BT_PHYSX_SCENE_NOTIFY_CONTACT_POINTS|reportExtras;
		return BT_PHYSX_FILTER_NOTIFY;
	}
	unsigned int pairFound(uint64_t id,const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,unsigned int&) override
	{
		monitored=id;
		return BT_PHYSX_FILTER_NOTIFY;
	}
	bool statusChange(uint64_t& id,unsigned int& flags,unsigned int& result) override
	{
		order+='S';
		if (!suppress) return false;
		suppress=false;
		id=monitored;
		flags=0;
		result=BT_PHYSX_FILTER_SUPPRESS;
		return true;
	}
	void onConstraintBreak(const btPhysXConstraintBreak* e,int n) override
	{
		Reporter::onConstraintBreak(e,n);
		broken.push_back(e->substep);
		ok &= e->feedback.m_broken && !api->setBreakListener(nullptr).isOk();
		ok &= !route->setSceneContactGeneration(false).isOk();
		const auto& events=api->getBreakEvents();
		ok &= events.size()>=n && e>=&events[0] && e<&events[0]+events.size();
	}
	void onTrigger(const btPhysXContactSceneEvent* e,int n) override
	{
		++triggerBatches;
		Reporter::onTrigger(e,n);
	}
	void onContact(const btPhysXContactReport& h) override
	{
		Reporter::onContact(h);
		++contactCalls;
		frames.push_back(h.m_substep);
		impulses.push_back(batches.back().impulse);
		ok &= h.m_pairCount>0 && !route->setSceneFilter(nullptr).isOk();
		if (h.m_pairCount && h.m_actors[0] && h.m_actors[1])
		{
			auto& a=*const_cast<btCollisionObject*>(h.m_actors[0]);
			auto& b=*const_cast<btCollisionObject*>(h.m_actors[1]);
			ok &= !route->setPairBackend(a,b,BT_CONSTRAINT_BACKEND_BULLET).isOk();
			route->setSceneCallbacks(nullptr);
		}
	}
	void onSceneEvents(const btPhysXContactSceneEvent* e,int n) override
	{
		order+='A';
		Reporter::onSceneEvents(e,n);
	}
	template<class W>
	bool start(W& world,bool scene=true)
	{
		world.setGravity(zero);
		route=&world.getContactRouting();
		api=&world.getConstraintLifecycle();
		CHECK(api->setBreakListener(this).isOk());
		if (scene)
		{
			CHECK(enableCcd(world,btPhysXContactSceneParameters()));
			CHECK(route->setSceneFilter(this).isOk());
			route->setSceneCallbacks(this);
		}
		return true;
	}
};

struct Kick
{
	btRigidBody* body=nullptr;
	int tick=0;
	static void pre(btDynamicsWorld* w,btScalar)
	{
		auto& kick=*static_cast<Kick*>(w->getWorldUserInfo());
		if (++kick.tick==2) kick.body->setLinearVelocity(3*X);
	}
};

template<class Fixture>
bool timeline(const std::string& mode)
{
	Ledger log;
	Fixture s;
	auto& w=s.world;
	const bool standalone=mode=="standalone_break";
	CHECK(log.start(w,!standalone));
	auto& r=*log.route;
	btSphereShape sphere(btScalar(.2));
	Body a(w,sphere,1,-btScalar(.4)*X),b(w,sphere,0,zero),trig(w,sphere,0,-btScalar(.45)*X);
	Body u(w,sphere,1,6*Y),v(w,sphere,1,8*Y);
	log.moving=&a;
	if (standalone)
	{
		// An imported manifold rejected by TGS still runs through Bullet.
		// Its diagnostic must not drop either break or block the next substep.
		trig.move(-4*X,zero);
		a.move(-btScalar(.39)*X,X);
		a.setRestitution(btScalar(-.2));
		b.setRestitution(btScalar(.5));
		CHECK(r.setPairBackend(a,b,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	}
	else
	{
		btPhysXContactSceneShapeSettings cfg;
		cfg.m_trigger=true;
		CHECK(r.setSceneShapeSettings(trig,cfg).isOk());
	}
	btPhysXFixedConstraint j(u,I,pose(6*Y)),k(v,I,pose(8*Y));
	CHECK(registerBreak(w,j,mode=="timeline_si",false));
	CHECK(registerBreak(w,k,false,false));
	u.setLinearVelocity(2*X);
	Kick kick;
	kick.body=&v;
	if (mode=="delay") w.setInternalTickCallback(Kick::pre,&kick,true);
	else v.setLinearVelocity(3*X);
	CHECK(w.stepSimulation(3*dt,3,dt)==3);
	std::cout<<mode<<" "<<log.dump()<<std::endl;
	CHECK(log.ok && log.breaks==2 && log.api->getBreakEvents().size()==2);
	CHECK(log.broken[0]==0 && log.broken[1]==(mode=="delay"?1:0));
	if (standalone)
	{
		CHECK(log.order=="BB" && r.getStatus().m_code==BT_CONSTRAINT_UNSUPPORTED);
		CHECK(a.getLinearVelocity().x() < btScalar(.5));
	}
	else
	{
		CHECK(log.order==(mode=="delay"?"SBTCASBCASCA":"SBBTCASCASCA"));
		CHECK(log.frames==std::vector<int>({0,1,2}) && log.triggerBatches==1);
		CHECK(r.getSceneEvents().size()==1 && r.getSceneEvents()[0].m_substep==2);
		CHECK(log.legacy.size()==4 && log.flat==3);
	}
	CHECK(w.stepSimulation(0,1,dt)==0 && !log.api->getBreakEvents().size() && !r.getSceneEvents().size());
	CHECK(!r.getSceneContactReports().size() && !r.getSceneCcdContacts().size() && log.breaks==2);
	w.removeConstraint(&j);
	w.removeConstraint(&k);
	return true;
}

template<class Fixture>
bool recovery(const std::string& mode)
{
	Ledger log;
	Fixture s;
	auto& w=s.world;
	CHECK(log.start(w));
	btSphereShape sphere(btScalar(.2));
	Body a(w,sphere,1,-btScalar(.39)*X),b(w,sphere,1,zero);
	log.moving=&a;
	btPhysXFixedConstraint j(a,b,pose(btScalar(.39)*X),I),second(a,b,pose(btScalar(.39)*X),I);
	const bool si=mode=="recovery_si";
	CHECK(registerBreak(w,j,si,true));
	if (mode=="explicit_ignore") a.setIgnoreCollisionCheck(&b,true);
	if (mode=="two_refs") { second.setEnabled(false); w.addConstraint(&second,true); }
	CHECK(!a.checkCollideWith(&b));
	a.setLinearVelocity(2*X);
	CHECK(w.stepSimulation(dt,0)==1 && j.isBroken());
	CHECK(log.ok && log.breaks==1 && !log.contactCalls && log.api->getBreakEvents()[0].feedback.m_broken);
	if (mode=="two_refs" || mode=="explicit_ignore")
	{
		CHECK(!a.checkCollideWith(&b));
		if (mode=="two_refs") w.removeConstraint(&second);
		else a.setIgnoreCollisionCheck(&b,false);
	}
	CHECK(a.checkCollideWith(&b) && b.checkCollideWith(&a));
	a.move(-btScalar(.39)*X); b.move(zero);
	CHECK(w.stepSimulation(dt,0)==1 && log.contactCalls==1 && log.first==1);
	if (mode=="repair")
	{
		j.repair();
		a.move(-btScalar(.39)*X); b.move(zero);
		CHECK(w.stepSimulation(dt,0)==1 && !a.checkCollideWith(&b));
		CHECK(log.last==1 && log.breaks==1);
		a.setLinearVelocity(3*X);
		CHECK(w.stepSimulation(dt,0)==1 && j.isBroken() && log.breaks==2);
	}
	w.removeConstraint(&j);
	CHECK(!log.api->getBreakEvents().size());
	return log.ok;
}

template<class Fixture>
bool distance(bool si)
{
	Ledger log;
	Fixture s;
	auto& w=s.world;
	CHECK(log.start(w,false));
	btSphereShape sphere(btScalar(.1));
	Body a(w,sphere,1,X),b(w,sphere,1,-X);
	btDistanceConstraint j(a,b,zero,zero);
	auto d=j.getParameters();
	d.m_flags=BT_DISTANCE_MAX_ENABLED;
	d.m_maxDistance=1;
	CHECK(j.setParameters(d).isOk());
	auto p=j.getCommonParameters();
	p.m_breakForce=1;
	CHECK(j.setCommonParameters(p).isOk());
	w.addConstraint(&j);
	CHECK(w.setConstraintBackend(&j,si?BT_CONSTRAINT_BACKEND_BULLET:BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	a.setLinearVelocity(X);
	CHECK(w.stepSimulation(2*dt,2,dt)==2 && log.breaks==1 && log.ok);
	CHECK(log.api->getBreakEvents()[0].feedback.m_broken);
	w.removeConstraint(&j);
	return true;
}

struct Hook : btPhysXConstraintConnector
{
	std::string* order;
	int queries=0;
	const void* prepareData(unsigned& n) override { n=0; return nullptr; }
	void* getExternalReference(unsigned& type) override { type=81; ++queries; *order+='R'; return this; }
	static unsigned row(btPhysX1DConstraint* rows,btVector3& offset,unsigned capacity,btPhysXConstraintInvMassScale&,
		const void*,const btTransform& a,const btTransform& b,bool,btVector3& anchorA,btVector3& anchorB)
	{
		if (!capacity) return 0;
		offset.setZero();
		anchorA=a.getOrigin();
		anchorB=b.getOrigin();
		rows[0].linear0=rows[0].linear1=X;
		rows[0].flags=BT_PX_1D_OUTPUT_FORCE;
		return 1;
	}
};

bool custom(const std::string& mode)
{
	Hook hook;
	Ledger log;
	hook.order=&log.order;
	btPhysXArticulation tree;
	CcdTreeWorld s;
	auto& w=s.world;
	CHECK(log.start(w));
	btSphereShape sphere(btScalar(.2));
	Body a(w,sphere,1,5*Y),b(w,sphere,1,7*Y),u(w,sphere,1,-btScalar(.4)*X),v(w,sphere,0,zero);
	log.moving=&u;
	btRigidBody* endpoint=&a;
	if (mode=="custom_link")
	{
		CHECK(ExtendedContactFixture::slider(tree,1,-2,2,3));
		CHECK(w.addArticulation(tree).isOk());
		endpoint=w.getArticulationJointEndpoint(tree,1);
	}
	else a.setLinearVelocity(3*X);
	btPhysXCustomConstraint* j=nullptr;
	btPhysXConstraintShaderTable table={Hook::row,nullptr,0};
	const auto backend=mode=="custom_si"?BT_CONSTRAINT_BACKEND_BULLET:BT_CONSTRAINT_BACKEND_PHYSX_TGS;
	CHECK(log.api->createConstraint(19,endpoint,&b,hook,table,0,backend,j).isOk());
	CHECK(j->setBreakForce(1,1).isOk());
	CHECK(w.stepSimulation(2*dt,2,dt)==2 && log.ok && log.breaks==1);
	std::cout<<mode<<" "<<log.dump()<<std::endl;
	CHECK(hook.queries==1 && log.order=="SRBCASCA");
	const auto& events=log.api->getBreakEvents();
	CHECK(events.size()==1 && events[0].id==19 && events[0].externalReference==&hook && events[0].typeId==81);
	CHECK(j->release().isOk() && !events.size());
	if (mode=="custom_link") CHECK(w.removeArticulation(tree).isOk());
	return true;
}

struct MultiPoint : CustomBall
{
	bool generateContacts(const btPhysXCustomContactQuery& q,btPhysXCustomContactBuffer& out) const override
	{
		const auto n=(q.m_pose.getOrigin()-q.m_otherPose.getOrigin()).normalized();
		for (int i=0;i<7;++i)
			if (!out.add(q.m_pose.getOrigin()-n*half+Y*(btScalar(i-3)*btScalar(.01)),n,btScalar(-.01)))
				return false;
		return true;
	}
};

struct Subscription : Ledger
{
	bool selective=false,fail=false;
	unsigned int filterShader(const btPhysXContactSceneShape& a,const btPhysXContactSceneShape& b,unsigned int& flags) override
	{
		const auto result=Ledger::filterShader(a,b,flags);
		if (selective && (a.m_leaf==0 && b.m_leaf==0)) flags=BT_PHYSX_SCENE_CONTACT_DEFAULT;
		if (fail) flags|=BT_PHYSX_SCENE_MODIFY;
		return result;
	}
	void modifyContacts(const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,btPhysXContactSceneEdit& edit) override
	{
		if (fail && edit.m_count) edit.m_points[0].m_normal=zero;
	}
};

template<class Fixture>
bool sceneChecks(const std::string& mode)
{
	Subscription log;
	Fixture s;
	auto& w=s.world;
	CHECK(log.start(w));
	auto& r=*log.route;
	btSphereShape sphere(btScalar(.2));
	btCompoundShape compound;
	compound.addChildShape(pose(btScalar(.08)*Y),&sphere);
	compound.addChildShape(pose(-btScalar(.08)*Y),&sphere);
	const bool multi=mode=="subscription" || mode=="actor_loss";
	log.selective=mode=="subscription";
	log.fail=mode=="failed";
	Body a(w,sphere,1,-btScalar(.38)*X);
	Body b(w,multi?static_cast<btCollisionShape&>(compound):static_cast<btCollisionShape&>(sphere),0,zero);
	log.moving=&a;
	a.setLinearVelocity(X);
	if (mode=="mesh_faces")
	{
		btPhysXContactSceneShapeSettings cfg;
		CHECK(cfg.m_geometry.buildTriangleMesh(cube,8,indices,36));
		CHECK(r.setSceneShapeSettings(b,cfg).isOk());
		a.move(-btScalar(.69)*X,X);
	}
	if (mode=="marker_limit")
	{
		btPhysXContactSceneShapeSettings cfg;
		CHECK(cfg.m_geometry.buildCustom(std::make_shared<MultiPoint>()));
		CHECK(r.setSceneShapeSettings(b,cfg).isOk());
	}
	w.stepSimulation(dt,0);
	if (mode=="failed")
	{
		CHECK(!r.getStatus().isOk() && !log.contactCalls && !r.getSceneEvents().size() && !r.getSceneContactReports().size());
		return true;
	}
	CHECK(r.getStatus().isOk() && log.ok && log.contactCalls==1 && log.first==1);
	const auto& reports=r.getSceneContactReports();
	CHECK(reports.size()==1 && reports[0].m_extraDataCount==1 && reports[0].m_extraDataIndices[0]==0);
	const auto& e=reports[0].m_pairs[0];
	if (mode=="mesh_faces")
	{
		CHECK(e.m_reportPointCount>0 && e.m_reportPoints[0].m_faceIndex[0]==UINT32_MAX);
		CHECK(e.m_reportPoints[0].m_faceIndex[1]<12 && log.impulses[0]>0);
		return true;
	}
	if (mode=="marker_limit")
	{
		CHECK(e.m_reportPointCount==7 && e.m_manifold && e.m_manifold->getNumContacts()<=4);
		CHECK(log.impulses[0]>0);
		const auto* solved=r.getNormalImpulses(*e.m_manifold);
		CHECK(solved && solved->size()==7);
		for (int i=0;i<7;++i)
		{
			const auto& pt=e.m_reportPoints[i];
			CHECK(pt.m_sourceIndex==i && pt.m_faceIndex[0]==UINT32_MAX && pt.m_faceIndex[1]==UINT32_MAX);
			CHECK(near(pt.m_position.y(),btScalar(i-3)*btScalar(.01)));
			bool matched=false;
			for (int j=0;j<solved->size();++j)
				if ((*solved)[j].m_sourceIndex==i) matched=near(pt.m_impulse.length(),(*solved)[j].m_impulse);
			CHECK(matched);
		}
		return true;
	}
	if (mode=="subscription") { CHECK(reports[0].m_pairCount==1 && e.m_shapes[1].m_leaf==1); return true; }
	if (mode=="actor_loss" || mode=="removal" || mode=="reuse")
	{
		const uint64_t firstId=e.m_actorIds[1];
		w.removeRigidBody(&b);
		CHECK(!reports.size());
		if (mode=="actor_loss") w.removeRigidBody(&a);
		if (mode=="reuse") { a.move(-btScalar(.38)*X); w.addRigidBody(&b); }
		CHECK(w.stepSimulation(dt,0)==1 && log.ok && log.last==1);
		CHECK(reports.size()==(mode=="reuse"?2:1));
		CHECK(reports[0].m_removedActorMask==(mode=="actor_loss"?3u:2u));
		CHECK(reports[0].m_pairCount==(mode=="actor_loss"?2:1));
		CHECK(!reports[0].m_actors[1] && !reports[0].m_extraDataCount && !reports[0].m_pairs[0].m_reportPoints);
		if (mode=="reuse") CHECK(reports[1].m_pairs[0].m_actorIds[1]!=firstId);
		return true;
	}
	if (mode=="reset")
	{
		CHECK(r.setSceneContactGeneration(false).isOk() && !r.getSceneContactReports().size());
		return true;
	}
	if (mode=="status_change")
	{
		log.suppress=true;
		a.move(-btScalar(.38)*X,2*X);
		CHECK(w.stepSimulation(dt,0)==1 && log.ok && log.last==1 && reports.size()==1);
		CHECK(reports[0].m_pairCount==2 && reports[0].m_extraDataCount==1);
		const auto& first=reports[0].m_pairs[0];
		CHECK(first.m_reportPointCount==1 && first.m_reportPoints[0].m_impulse.length()>0 && !first.m_manifold);
		CHECK(reports[0].m_pairs[1].m_type==BT_PHYSX_SCENE_TOUCH_LOST && !reports[0].m_pairs[1].m_reportPointCount);
		return true;
	}
	return false;
}

template<class Fixture>
bool shared(bool mixed)
{
	Ledger log;
	Fixture s;
	auto& w=s.world;
	CHECK(log.start(w));
	btSphereShape sphere(btScalar(.2));
	Body a(w,sphere,1,zero),b(w,sphere,0,btScalar(.39)*X),c(w,sphere,0,btScalar(.39)*Y);
	log.moving=&a;
	if (mixed) CHECK(log.route->setPairBackend(a,c,BT_CONSTRAINT_BACKEND_BULLET).isOk());
	a.setLinearVelocity(3*X+4*Y);
	CHECK(w.stepSimulation(dt,0)==1 && log.ok && !log.route->getSceneFallbackPairCount());
	CHECK(log.contactCalls==(mixed?1:2) && log.flat==1);
	const auto* second=manifold(s.m_dispatcher,a,c);
	CHECK(second && second->getContactPoint(0).m_appliedImpulse>0);
	CHECK((log.route->getSceneContactFrame(*second)!=nullptr)==!mixed);
	for (const auto& batch:log.batches)
		CHECK(batch.impulse>0 && batch.samples.size()==1 && near(batch.samples[0].before,3) &&
			near(batch.samples[0].after,a.getLinearVelocity().x()));
	return true;
}


bool linkReport(bool sweep)
{
	Reporter log(sweep?"ccd":"points");
	btPhysXArticulation tree;
	CcdTreeWorld scene;
	auto& w=scene.world;
	auto& route=w.getContactRouting();
	CHECK(enableCcd(w,log.trial.settings()));
	route.setSceneCallbacks(&log);
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(2);
	links[1].m_parentIndex=0;
	links[1].m_jointType=BT_CONSTRAINT_ART_PRISMATIC;
	links[1].m_motion[BT_CONSTRAINT_X]=BT_CONSTRAINT_FREE;
	links[1].m_parentPose=pose((log.trial.x-btScalar(.1))*X);
	links[1].m_comLocalPose=pose(btScalar(.1)*X);
	btPhysXArticulationState state;
	state.m_jointPosition.push_back(0);
	state.m_jointVelocity.push_back(log.trial.speed);
	CHECK(tree.initialize(45,true,links,&state).isOk());
	tree.setUseNativeJointDefaults(false);
	CHECK(w.addArticulation(tree).isOk());
	btSphereShape sphere(btScalar(.2));
	btBoxShape wall(btVector3(.05,3,3));
	CHECK(w.setLinkCollisionShape(tree,1,&sphere).isOk());
	auto* link=w.getLinkCollider(tree,1);
	log.moving=link;
	Body b(w,sweep?static_cast<btCollisionShape&>(wall):static_cast<btCollisionShape&>(sphere),0,zero);
	if (sweep) CHECK(route.setSceneCcdBodySettings(*link,swept()).isOk());
	CHECK(w.stepSimulation(dt,0)==1 && w.getArticulationStatus().isOk() && route.getStatus().isOk());
	CHECK(log.ok && log.batches.size()==1 && route.getSceneContactReports().size()==1);
	const auto& e=route.getSceneContactReports()[0].m_pairs[0];
	const int slot=e.m_shapes[0].m_object==link?0:1;
	CHECK(e.m_contactPass==(sweep?1:0) && e.m_reportPointCount==1 && log.batches[0].impulse>0);
	CHECK(near(e.m_eventPose[slot].getOrigin().x(),sweep?btScalar(-.25):log.trial.x));
	CHECK(near(e.m_actorPose[slot].getOrigin().x(),e.m_eventPose[slot].getOrigin().x()-btScalar(.1)));
	CHECK(near(e.m_postLinear[slot].x(),tree.getLinkState(1)->m_linearVelocity.x()));
	CHECK(w.removeArticulation(tree).isOk() && !route.getSceneContactReports().size());
	return true;
}

template<class Fixture>
bool polling()
{
	Fixture scene;
	auto& w=scene.world;
	auto& route=w.getContactRouting();
	btSphereShape sphere(btScalar(.2));
	Body a(w,sphere,1,btScalar(-.4)*X),b(w,sphere,0,zero);
	CHECK(w.getConstraintLifecycle().notifyComShift(a,pose(btScalar(.125)*X)).isOk());
	auto p=continuous();
	p.m_ccdPairFlags|=reportExtras|BT_PHYSX_SCENE_NOTIFY_FOUND|BT_PHYSX_SCENE_NOTIFY_CONTACT_POINTS;
	CHECK(enableCcd(w,p));
	CHECK(a.setPhysXRuntimeSettings(btPhysXRuntimeSettings()));
	a.setLinearVelocity(4*X);
	w.setGravity(X*10);
	CHECK(w.stepSimulation(dt,0)==1 && route.getStatus().isOk());
	CHECK(route.getSceneContactReports().size()==1);
	const auto& header=route.getSceneContactReports()[0];
	CHECK(header.m_pairCount==1 && header.m_extraDataCount==1);
	const auto& e=header.m_pairs[0];
	const int slot=e.m_shapes[0].m_object==&a?0:1;
	CHECK(near(e.m_preLinear[slot].x(),4) && near(e.m_actorPose[slot].getOrigin().x(),btScalar(-.525)));
	CHECK(e.m_reportPointCount==1 && e.m_reportPoints[0].m_impulse.length()>4);
	return true;
}

#include "report_capacity.inl"

template<class Fixture>
bool run(const std::string& mode)
{
	if (mode=="capacity_control" || mode=="capacity_mass" || mode=="capacity_mass_grow")
		return capacityControl<Fixture>(mode);
	if (mode.find("capacity_")==0) return capacity<Fixture>(mode);
	if (mode=="polling") return polling<Fixture>();
	if (mode=="timeline" || mode=="timeline_si" || mode=="delay" || mode=="standalone_break") return timeline<Fixture>(mode);
	if (mode=="recovery" || mode=="recovery_si" || mode=="repair" || mode=="explicit_ignore" || mode=="two_refs")
		return recovery<Fixture>(mode);
	if (mode=="distance" || mode=="distance_si") return distance<Fixture>(mode=="distance_si");
	if (mode=="same_body_mixed" || mode=="same_body_tgs") return shared<Fixture>(mode=="same_body_mixed");
	if (mode=="failed" || mode=="reuse" || mode=="actor_loss" || mode=="reset" || mode=="removal" ||
		mode=="status_change" || mode=="marker_limit" || mode=="mesh_faces" || mode=="subscription") return sceneChecks<Fixture>(mode);
	Reporter log(mode);
	CHECK(drive<Fixture>(log));
	std::cout<<log.dump()<<std::endl;
	if (mode=="order" || mode=="double_break") CHECK(log.order==(mode=="order"?"BTC|":"BBTC|"));
	if (mode=="ccd_only" || mode=="ccd_retouch") CHECK(log.batches.empty());
	else CHECK(!log.batches.empty());
	// Pin the SDK traces on both worlds, including builds without the oracle.
	if (mode=="handover")
	{
		CHECK(log.order=="C|C|" && log.first==1 && log.last==0);
		CHECK(log.batches.size()==2 && log.batches[0].flags=="F." && log.batches[1].flags=="F.L.");
	}
	if (mode=="persist")
		CHECK(log.batches.size()==2 && log.batches[1].flags=="P." && log.first==1 && !log.last);
	if (mode=="lost" || mode=="removed" || mode=="trigger" || mode=="ccd_lost")
	{
		CHECK(log.first==1 && log.last==1 && log.removed==(mode=="removed"?1:0));
		CHECK(log.batches.size()==2 && log.batches[1].flags=="L." && !log.batches[1].points && log.batches[1].samples.empty());
		if (mode=="trigger") CHECK(log.order=="TC|TC|" && log.triggerCount==2);
	}
	if (mode=="independent") CHECK(log.order=="CC|" && log.first==2 && !log.last);
	if (mode=="ccd" || mode=="ccd_found" || mode=="ccd_free" || mode=="ccd_report" || mode=="ccd_ignore")
	{
		const Batch& hit=log.batches[0];
		CHECK(hit.flags=="FX." && hit.points==1 && hit.samples.size()==1);
		CHECK(hit.samples[0].before==(mode=="ccd_free"?256:0));
		if (mode=="ccd_report" || mode=="ccd_ignore") CHECK(!hit.impulse && hit.samples[0].after==256);
	}
	if (mode=="nonsolving") CHECK(log.batches[0].points==1 && !log.batches[0].impulse);
	if (mode=="triple")
	{
		CHECK(log.batches.size()==2 && log.batches[1].samples.size()==2);
		CHECK(log.batches[1].flags=="FX.X." && log.batches[1].samples[0].index==0 && log.batches[1].samples[1].index==1);
		CHECK(log.batches[1].samples[0].before==256 && log.batches[1].samples[1].before==0);
	}
	if (mode=="before_ccd" || mode=="before_unflagged")
	{
		CHECK(log.batches.size()==2 && log.batches[0].samples.size()==1 && log.batches[1].samples.size()==1);
		CHECK(log.batches[0].samples[0].after==(mode=="before_ccd"?256:0));
		CHECK(log.batches[1].samples[0].after==0);
	}
	if (mode=="compound") CHECK(log.batches[0].flags=="F.F." && log.batches[0].samples.size()==1);
	if (mode=="points") CHECK(log.batches[0].points==1 && log.batches[0].impulse>0);
	if (mode=="off_points") CHECK(!log.batches[0].points);
	if (mode=="actor_frame") CHECK(near(log.batches[0].samples[0].x,-half));
	return true;
}
}

int main(int argc,char** argv)
{
	if (argc!=3) return 2;
	const std::string world=argv[1], mode=argv[2];
	if (world=="custom") return custom(mode)?0:1;
	if (world=="link") return linkReport(mode=="sweep")?0:1;
	return (world=="rigid"?run<CcdWorld>(mode):run<CcdTreeWorld>(mode))?0:1;
}
