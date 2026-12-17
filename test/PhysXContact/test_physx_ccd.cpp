#include "ccd_fixture.h"
namespace
{
struct SweepBall : CustomBall
{
	mutable int sweeps=0;
	bool sweep(const btPhysXCustomContactQuery& q,const btVector3& dir,btScalar length,
		btVector3& pos,btVector3& normal,btScalar& distance,int& face) const override
	{
		++sweeps;
		normal=malformed ? zero : -dir;
		pos=q.m_pose.getOrigin()+normal*half;
		distance=(q.m_pose.getOrigin()-q.m_otherPose.getOrigin()).dot(dir)-half-q.m_other.dimensions().x();
		face=19;
		return distance>=0 && distance<=length;
	}
};

bool geometry(const std::string& mode)
{
	btSphereShape sphere(btScalar(.2));
	btBoxShape box(btVector3(.2,.3,.2));
	btCapsuleShape capsule(btScalar(.2),btScalar(.5));
	btConvexHullShape hull;
	for (const auto& v:cube) hull.addPoint(v);
	btCollisionShape* shapes[]={&sphere,&capsule,&box,&hull};
	Geometry a,b;
	CHECK(a.build(sphere));
	CHECK(near(a.ccdThreshold(),btScalar(.15)));
	btPhysXCcdSweepHit hit;
	if (mode=="matrix")
	{
		for (auto* x:shapes) for (auto* y:shapes)
		{
			CHECK(a.build(*x) && b.build(*y));
			CHECK(a.ccdThreshold()>0 && b.ccdThreshold()>0);
			CHECK(a.sweepCcd(b,pose(-2*X),pose(2*X),I,I,0,FLT_MAX,hit));
			CHECK(hit.m_hit && hit.m_fraction>0 && hit.m_fraction<half && hit.m_normal.x()<btScalar(-.99));
			btPhysXCcdSweepHit reverse;
			CHECK(b.sweepCcd(a,I,I,pose(-2*X),pose(2*X),0,FLT_MAX,reverse) && reverse.m_hit);
			CHECK(reverse.m_normal.x()>btScalar(.99) && btFabs(hit.m_fraction-reverse.m_fraction)<btScalar(.001));
		}
		return true;
	}
	if (mode=="unsupported")
	{
		btStaticPlaneShape plane(X,0);
		CHECK(b.build(plane) && !a.supportsSweepCcd(b));
		CHECK(make(b,"point") && !a.supportsSweepCcd(b));
		CHECK(!a.sweepCcd(b,pose(-X),pose(X),I,I,0,FLT_MAX,hit) && !hit.m_hit);
		CHECK(b.buildTriangleMesh(cube,8,indices,36) && !b.supportsSweepCcd(b));
		CHECK(!a.sweepCcd(b,I,I,I,I,0,0,hit));
		return true;
	}
	if (mode=="custom" || mode=="bad_custom")
	{
		auto ball=std::make_shared<SweepBall>();
		ball->malformed=mode=="bad_custom";
		CHECK(b.buildCustom(ball));
		CHECK(a.sweepCcd(b,pose(-2*X),pose(2*X),I,I,0,FLT_MAX,hit)==!ball->malformed);
		CHECK(ball->sweeps==1 && hit.m_hit==!ball->malformed);
		if (hit.m_hit) CHECK(near(hit.m_fraction,btScalar(.325)) && hit.m_face[1]==19);
		return true;
	}
	btVector3 center=zero;
	if (mode=="height" || mode=="hole")
	{
		btPhysXHeightFieldDesc desc;
		heightField(desc,mode=="hole");
		CHECK(b.buildHeightField(desc));
		center=btVector3(1,0,1);
	}
	else if (mode=="sdf") CHECK(sdf(b));
	else CHECK(b.buildTriangleMesh(cube,8,indices,36));
	for (auto* x:shapes)
	{
		CHECK(a.build(*x));
		CHECK(a.sweepCcd(b,pose(center+2*Y),pose(center-2*Y),I,I,0,FLT_MAX,hit));
		if (mode=="hole") { CHECK(!hit.m_hit); continue; }
		CHECK(hit.m_hit && hit.m_face[1]>=0 && hit.m_normal.y()>.99);
		CHECK(b.sweepCcd(a,I,I,pose(center+2*Y),pose(center-2*Y),0,FLT_MAX,hit));
		CHECK(hit.m_hit && hit.m_face[0]>=0 && hit.m_normal.y()<-.99);
	}
	return true;
}

struct Listener : btPhysXContactSceneCallbacks
{
	std::string mode;
	int edits=0,found=0,repeat=0,lost=0,faces=0;
	bool valid=true;
	explicit Listener(const std::string& name) : mode(name) {}
	unsigned int filterPair(const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,bool) override
	{
		return BT_PHYSX_SCENE_CONTACT_DEFAULT | BT_PHYSX_SCENE_DETECT_CCD | BT_PHYSX_SCENE_NOTIFY_CCD |
			BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_LOST | BT_PHYSX_SCENE_MODIFY |
			BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY | BT_PHYSX_SCENE_POST_SOLVER_VELOCITY | BT_PHYSX_SCENE_CONTACT_EVENT_POSE;
	}
	void sampleMaterial(const btPhysXContactSceneShape&,int part,int face,btPhysXContactShapeMaterial& mat) override
	{
		if (part==0 && face>=0)
		{
			++faces;
			if (mode!="face_material") mat.m_values.m_restitution=1;
		}
	}
	void modifyCcdContact(const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,btPhysXContactPoint& p) override
	{
		++edits;
		if (mode=="ignore" || mode=="modify")
		{
			p.m_hasMaxImpulse=true;
			p.m_maxImpulse=mode=="ignore"?0:12;
		}
		if (mode=="events") p.m_material.m_restitution=1;
		if (mode=="bad_edit") p.m_normal=zero;
	}
	void onSceneEvents(const btPhysXContactSceneEvent* events,int count) override
	{
		for (int i=0;i<count;++i)
		{
			const auto& e=events[i];
			if (e.m_type==BT_PHYSX_SCENE_TOUCH_LOST) { ++lost; continue; }
			if (e.m_type==BT_PHYSX_SCENE_TOUCH_FOUND) { ++found; valid &= e.m_actorPairFirstTouch; }
			if (e.m_type==BT_PHYSX_SCENE_TOUCH_CCD) ++repeat;
			valid &= e.m_ccdContact>=0 && e.m_frame==nullptr && !e.m_manifold &&
				(e.m_extraData & BT_PHYSX_SCENE_POST_SOLVER_VELOCITY);
			if (mode=="events") valid &= near(e.m_preLinear[0].x(),-e.m_postLinear[0].x());
		}
	}
};

struct Shader : btPhysXContactSceneFilter
{
	int calls=0;
	unsigned int result=0;
	unsigned int filterShader(const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,unsigned int& flags) override
	{
		++calls;
		flags=BT_PHYSX_SCENE_SOLVE|BT_PHYSX_SCENE_DETECT_CCD;
		return result;
	}
};

bool sceneCase(const std::string& mode)
{
	Listener listener(mode);
	Shader shader;
	CcdWorld s;
	auto& w=s.world;
	auto& r=w.getContactRouting();
	auto p=continuous();
	if (mode=="events") p.m_ccdMaxPasses=3;
	if (mode=="no_resweep") p.m_disableCcdResweep=true;
	CHECK(enableCcd(w,p));
	btSphereShape sphere(btScalar(.2));
	btBoxShape wall(btVector3(.05,4,4));
	btCompoundShape compound;
	compound.addChildShape(pose(4*Y),&sphere);
	compound.addChildShape(pose(btScalar(.25)*X),&sphere);
	Body a(w,mode=="compound"?static_cast<btCollisionShape&>(compound):static_cast<btCollisionShape&>(sphere),1,-X);
	Body b(w,wall,0,zero);
	Body left(w,wall,0,(mode=="events"?-2:-20)*X);
	Body peer(w,sphere,1,(mode=="resweep" || mode=="no_resweep"?2:20)*X);
	a.setLinearVelocity(256*X);
	if (mode=="invalid")
	{
		p.m_ccdThreshold=0;
		CHECK(!r.setSceneContactGeneration(true,p).isOk());
		p=continuous(); p.m_ccdMaxPasses=0;
		CHECK(!r.setSceneContactGeneration(true,p).isOk());
		p=continuous(); p.m_ccdMaxSeparation=-1;
		CHECK(!r.setSceneContactGeneration(true,p).isOk());
		auto bad=swept();
		bad.m_minAdvanceCoefficient=2;
		CHECK(!r.setSceneCcdBodySettings(a,bad).isOk());
		CHECK(!r.setSceneCcdBodySettings(b,swept()).isOk());
		a.setCcdMotionThreshold(1);
		CHECK(!r.setSceneCcdBodySettings(a,swept()).isOk());
		return true;
	}
	CHECK(r.setSceneCcdBodySettings(a,swept()).isOk() && r.getSceneCcdBodySettings(a).m_enableCcd);
	if (mode=="kill" || mode=="suppress" || mode=="shader")
	{
		if (mode!="shader") shader.result=mode=="kill"?BT_PHYSX_FILTER_KILL:BT_PHYSX_FILTER_SUPPRESS;
		CHECK(r.setSceneFilter(&shader).isOk());
	}
	else r.setSceneCallbacks(&listener);
	if (mode=="bullet") CHECK(r.setPairBackend(a,b,BT_CONSTRAINT_BACKEND_BULLET).isOk());
	if (mode=="mask") a.getBroadphaseHandle()->m_collisionFilterMask=0;
	if (mode=="ignore_pair") a.setIgnoreCollisionCheck(&b,true);
	btPhysXContactSceneShapeSettings cfg;
	if (mode=="trigger" || mode=="disabled" || mode=="face" || mode=="face_material")
	{
		cfg.m_trigger=mode=="trigger";
		cfg.m_enabled=mode!="disabled";
		if (mode=="face") CHECK(cfg.m_geometry.buildTriangleMesh(cube,8,indices,36));
		if (mode=="face_material") CHECK(indexedSurface(cfg));
		CHECK(r.setSceneShapeSettings(b,cfg).isOk());
	}
	CHECK(w.stepSimulation(dt,0)==(mode=="bad_edit"?-1:1));
	if (mode=="bad_edit") { CHECK(!r.getStatus().isOk() && !r.getSceneCcdContacts().size()); return true; }
	CHECK(r.getStatus().isOk() && !r.getSceneFallbackPairCount());
	const auto& hits=r.getSceneCcdContacts();
	if (mode=="bullet" || mode=="kill" || mode=="suppress" || mode=="disabled" || mode=="trigger" ||
		mode=="mask" || mode=="ignore_pair")
	{
		CHECK(!hits.size() && near(a.getWorldTransform().getOrigin().x(),3));
		if (mode=="kill" || mode=="suppress") CHECK(shader.calls==1);
		return true;
	}
	CHECK(hits.size()==(mode=="events"?3:1));
	if (mode=="shader") { CHECK(shader.calls==1 && near(a.getLinearVelocity().x(),0)); return true; }
	// With re-sweeps disabled the earlier trajectory still reaches the peer.
	// The modifier sees that candidate, but only the earliest hit is reported.
	CHECK(listener.edits==(mode=="no_resweep"?2:hits.size()) && listener.valid);
	if (mode=="events")
	{
		CHECK(listener.found==2 && listener.repeat==1 && hits[0].m_pairId==hits[2].m_pairId);
		a.move(-10*X);
		CHECK(w.stepSimulation(dt,0)==1 && listener.lost==2 && !hits.size());
	}
	if (mode=="modify") CHECK(near(hits[0].m_normalImpulse,12) && near(a.getLinearVelocity().x(),244));
	if (mode=="ignore") CHECK(!hits[0].m_responded && near(a.getWorldTransform().getOrigin().x(),3));
	if (mode=="compound") CHECK(hits[0].m_shapes[0].m_leaf==1 && near(a.getWorldTransform().getOrigin().x(),-half));
	if (mode=="face_material") CHECK(listener.faces==1 && near(hits[0].m_point.m_material.m_restitution,btScalar(.125)) &&
		near(a.getLinearVelocity().x(),-32));
	if (mode=="face") CHECK(listener.faces==1 && hits[0].m_point.m_faceIndex[1]!=UINT32_MAX && near(a.getLinearVelocity().x(),-128));
	if (mode=="resweep" || mode=="no_resweep")
		CHECK(r.getSceneNarrowPhaseStatistics().m_ccdResweeps==(mode=="resweep"?1:0));
	return true;
}

template<class Fixture>
bool mixedSolve(bool mixed)
{
	Fixture s;
	auto& w=s.world;
	auto& r=w.getContactRouting();
	CHECK(enableCcd(w,continuous()));
	btSphereShape ball(btScalar(.2));
	btBoxShape wall(btVector3(.05,4,4));
	Body a(w,ball,1,-X), b(w,wall,0,zero), support(w,ball,0,-X-btScalar(.39)*Y);
	a.setLinearVelocity(256*X-Y);
	CHECK(r.setSceneCcdBodySettings(a,swept()).isOk());
	if (mixed) CHECK(r.setPairBackend(a,support,BT_CONSTRAINT_BACKEND_BULLET).isOk());
	CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk() && !r.getSceneFallbackPairCount());
	const auto* m=manifold(s.m_dispatcher,a,support);
	CHECK(m && m->getNumContacts() && m->getContactPoint(0).m_appliedImpulse>0);
	CHECK((r.getSceneContactFrame(*m)!=nullptr)==!mixed);
	CHECK(r.getSceneCcdContacts().size()==1 && r.getSceneCcdContacts()[0].m_normalImpulse>200);
	CHECK(btFabs(a.getWorldTransform().getOrigin().x()+btScalar(.25))<btScalar(.003));
	return true;
}

bool linkSolve(const std::string& mode)
{
	btPhysXArticulation tree,other;
	CcdTreeWorld s;
	auto& w=s.world;
	auto& r=w.getContactRouting();
	CHECK(enableCcd(w,continuous()));
	btSphereShape ball(btScalar(.2));
	btBoxShape wall(btVector3(.05,4,4));
	CHECK(ExtendedContactFixture::slider(tree,1,-1,2,256));
	CHECK(w.addArticulation(tree).isOk() && w.setLinkCollisionShape(tree,1,&ball).isOk());
	auto* link=w.getLinkCollider(tree,1);
	CHECK(r.setSceneCcdBodySettings(*link,swept()).isOk());
	const bool links=mode=="links", dynamic=mode=="link_dynamic";
	Body obstacle(w,wall,dynamic?1:0,links?10*X:zero);
	if (links)
	{
		CHECK(ExtendedContactFixture::slider(other,2,0,1,0));
		CHECK(w.addArticulation(other).isOk() && w.setLinkCollisionShape(other,1,&wall).isOk());
	}
	Body c(w,ball,1,6*Y), d(w,ball,0,6*Y+btScalar(.39)*X);
	c.setLinearVelocity(X);
	if (mode=="link_mixed") CHECK(r.setPairBackend(c,d,BT_CONSTRAINT_BACKEND_BULLET).isOk());
	CHECK(w.stepSimulation(dt,0)==1 && w.getArticulationStatus().isOk() && r.getStatus().isOk());
	CHECK(!r.getSceneFallbackPairCount());
	const auto* m=manifold(s.m_dispatcher,c,d);
	CHECK(m && (r.getSceneContactFrame(*m)!=nullptr)==(mode!="link_mixed") && m->getContactPoint(0).m_appliedImpulse>0);
	if (links)
	{
		CHECK(!r.getSceneCcdContacts().size() && r.getSceneNarrowPhaseStatistics().m_ccdUnsupported>0);
		CHECK(w.removeArticulation(other).isOk());
	}
	else
	{
		CHECK(r.getSceneCcdContacts().size()==1);
		CHECK(near(link->getWorldTransform().getOrigin().x(),btScalar(-.25)));
		CHECK(near(tree.getState().m_jointPosition[0],btScalar(.75)));
		CHECK(near(tree.getState().m_jointVelocity[0],dynamic?btScalar(512)/3:0));
		CHECK(near(tree.getLinkState(1)->m_linearVelocity.x(),obstacle.getLinearVelocity().x()));
	}
	CHECK(w.removeArticulation(tree).isOk());
	return true;
}

bool run(const std::string& mode)
{
	if (mode=="matrix" || mode=="unsupported" || mode=="height" || mode=="hole" || mode=="mesh" || mode=="sdf" ||
		mode=="custom" || mode=="bad_custom") return geometry(mode);
	if (mode=="full" || mode=="mixed") return mixedSolve<CcdWorld>(mode=="mixed");
	if (mode=="tree_full" || mode=="tree_mixed") return mixedSolve<CcdTreeWorld>(mode=="tree_mixed");
	if (mode.find("link")==0) return linkSolve(mode);
	for (const char* m : {"invalid","kill","suppress","shader","bullet","mask","ignore_pair","trigger","disabled","face","face_material","modify","ignore","bad_edit","compound","events","resweep","no_resweep"})
		if (mode==m) return sceneCase(mode);
	const Trial trial(mode);
	Result out;
	CHECK(project(trial,out));
	CHECK((out.hits>0)==trial.expectHit());
	if (!out.hits || mode=="report" || mode=="ignore_sdk") CHECK(near(out.p.x(),trial.x+trial.speed*dt));
	else if (mode=="edit_sdk") CHECK(near(out.v.x(),245));
	else if (mode=="kinematic") CHECK(near(out.v.x(),-64));
	else if (mode=="event_stream" || mode=="nonpcm_multi") CHECK(out.hits==trial.p.m_ccdMaxPasses);
	else if (mode=="capped") CHECK(near(out.v.x(),240));
	else if (mode=="dom_direct") CHECK(near(out.v.x(),256) && near(out.peerV.x(),256));
	else if (mode=="dom_reverse") CHECK(near(out.v.x(),0) && near(out.peerV.x(),0));
	else if (mode=="relative") CHECK(near(out.v.x(),128) && near(out.peerV.x(),128));
	else if (mode=="moving_peer") CHECK(near(out.v.x(),96) && near(out.peerV.x(),96));
	else if (mode=="double_hit" || mode=="triple_hit") CHECK(out.hits==trial.p.m_ccdMaxPasses);
	else if (mode=="bounce" || mode=="multi") CHECK(near(out.v.x(),-256) && out.p.x()<0);
	else if (mode=="friction") CHECK(btFabs(out.v.y())<btScalar(.001));
	else if (mode=="slide") CHECK(btFabs(out.v.y()-btScalar(51.2))<btScalar(.001));
	else CHECK(out.p.x()<0 && out.v.x()<btScalar(.002));
	return true;
}
}
int main(int argc,char** argv) { return argc==2 && run(argv[1])?0:1; }
