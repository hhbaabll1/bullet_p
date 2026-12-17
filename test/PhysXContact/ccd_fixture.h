#ifndef BT_TEST_CCD_FIXTURE_H
#define BT_TEST_CCD_FIXTURE_H
#include "geometry_fixture.h"

namespace
{
struct CcdWorld : Services
{
	btPhysXTgsDynamicsWorld world;
	CcdWorld() : world(&m_dispatcher,&m_broadphase,&m_config) {}
};

struct CcdTreeWorld : Services
{
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulationDynamicsWorld world;
	CcdTreeWorld() : world(&m_dispatcher,&m_broadphase,solver,&m_config) {}
};

template<class W>
bool enableCcd(W& world, const btPhysXContactSceneParameters& scene)
{
	world.setGravity(zero);
	auto& route=world.getContactRouting();
	CHECK(route.setSceneContactGeneration(true,scene).isOk());
	CHECK(route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk());
	return true;
}

btPhysXCcdBodySettings swept()
{
	btPhysXCcdBodySettings s;
	s.m_enableCcd=true;
	return s;
}

btPhysXContactSceneParameters continuous()
{
	btPhysXContactSceneParameters p;
	p.m_enableCcd=true;
	p.m_ccdPairFlags=BT_PHYSX_SCENE_DETECT_CCD;
	return p;
}

struct Trial
{
	std::string mode;
	bool peer,second,initial;
	btScalar x=-1, speed=256, tangent=0, peerSpeed=0, bounce=0, friction=0, rest=0;
	btPhysXContactSceneParameters p=continuous();
	btPhysXCcdBodySettings body=swept();
	explicit Trial(const std::string& m) : mode(m)
	{
		peer=m=="dom_direct" || m=="dom_reverse" || m=="relative" || m=="moving_peer" || m=="kinematic";
		second=m=="double_hit" || m=="triple_hit" || m=="event_stream" || m=="nonpcm_multi";
		initial=m=="overlap" || m=="no_advance";
		if (m=="multi" || second) p.m_ccdMaxPasses=m=="triple_hit"?3:2;
		if (p.m_ccdMaxPasses>1 || m=="bounce") bounce=1;
		if (m=="friction" || m=="slide")
		{
			friction=m=="friction"?btScalar(.5):btScalar(.05);
			tangent=64;
			body.m_enableCcdFriction=true;
		}
		if (m=="moving_peer" || m=="kinematic") peerSpeed=-64;
		if (m=="event_stream") p.m_ccdMaxPasses=3;
		if (m=="nonpcm_multi") { p.m_narrowPhase.m_enablePcm=false; p.m_disableCcdResweep=true; }
		if (m=="capped") body.m_enableCcdMaxContactImpulse=true;
		if (m=="threshold" || m=="slow") { x=btScalar(-.32); speed=10; }
		if (m=="threshold") p.m_ccdThreshold=btScalar(.1);
		if (m=="rest") rest=btScalar(.01);
		if (m=="legacy") p.m_narrowPhase.m_enablePcm=false;
		if (m=="body_off") body.m_enableCcd=false;
		if (m=="scene_off") p.m_enableCcd=false;
		if (m=="pair_off") p.m_ccdPairFlags=0;
		if (initial) x=btScalar(-.23);
		if (m=="no_advance") body.m_minAdvanceCoefficient=0;
	}
	bool expectHit() const { return mode!="slow" && body.m_enableCcd && p.m_enableCcd && p.m_ccdPairFlags; }
};

struct Result
{
	btVector3 p,v,peerP,peerV;
	int hits=0;
};

struct DetectionOnly : btPhysXContactSceneCallbacks
{
	std::string mode;
	int changes=0,events=0;
	void onSceneEvents(const btPhysXContactSceneEvent* e,int n) override
	{
		for (int i=0;i<n;++i) if (e[i].m_ccdContact>=0) ++events;
	}
	void modifyCcdContact(const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,btPhysXContactPoint& p) override
	{
		++changes;
		p.m_hasMaxImpulse=true;
		p.m_maxImpulse=mode=="edit_sdk"?11:0;
	}
	unsigned int filterPair(const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,bool) override
	{
		if (mode=="event_stream") return BT_PHYSX_SCENE_CONTACT_DEFAULT|BT_PHYSX_SCENE_DETECT_CCD|
			BT_PHYSX_SCENE_NOTIFY_FOUND|BT_PHYSX_SCENE_NOTIFY_CCD;
		if (mode!="report") return BT_PHYSX_SCENE_CONTACT_DEFAULT|BT_PHYSX_SCENE_DETECT_CCD|BT_PHYSX_SCENE_MODIFY;
		return BT_PHYSX_SCENE_DETECT_CCD;
	}
};

bool project(const Trial& trial,Result& out)
{
	DetectionOnly callback;
	CcdWorld s;
	auto& world=s.world;
	auto& r=world.getContactRouting();
	CHECK(enableCcd(world,trial.p));
	callback.mode=trial.mode;
	if (trial.mode=="report" || trial.mode=="event_stream" || trial.mode=="edit_sdk" || trial.mode=="ignore_sdk")
		r.setSceneCallbacks(&callback);
	btSphereShape sphere(btScalar(.2));
	btCapsuleShape capsule(btScalar(.2),btScalar(.35));
	btBoxShape box(btVector3(.2,.2,.2)), wall(btVector3(.05,4,4));
	btCollisionShape* shape=&sphere;
	if (trial.mode=="box") shape=&box;
	if (trial.mode=="capsule") shape=&capsule;
	Body a(world,*shape,1,trial.x*X), b(world,wall,trial.peer?1:0,zero);
	Body left(world,wall,0,(trial.second?-2:-20)*X);
	a.setLinearVelocity(trial.speed*X+trial.tangent*Y);
	b.setLinearVelocity(trial.peerSpeed*X);
	if (trial.mode=="dom_direct") CHECK(r.setDominanceGroup(b,1).isOk());
	if (trial.mode=="dom_reverse") CHECK(r.setDominanceGroup(a,1).isOk());
	if (trial.mode=="kinematic")
	{
		b.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
		CHECK(b.setPhysXKinematicTarget(pose(dt*trial.peerSpeed*X)));
	}
	if (trial.mode=="angular") a.setAngularVelocity(6*Z);
	btPhysXContactSceneShapeSettings cfg;
	cfg.m_endpoint.m_restOffset=trial.rest;
	cfg.m_material.m_values.m_restitution=trial.bounce;
	cfg.m_material.m_values.m_staticFriction=cfg.m_material.m_values.m_dynamicFriction=trial.friction;
	CHECK(r.setSceneShapeSettings(b,cfg).isOk() && r.setSceneShapeSettings(left,cfg).isOk());
	cfg.m_speculativeCcd=trial.mode=="speculative" || trial.mode=="angular";
	cfg.m_endpoint.m_maxContactImpulse=16;
	CHECK(r.setSceneShapeSettings(a,cfg).isOk());
	CHECK(r.setSceneCcdBodySettings(a,trial.body).isOk());
	CHECK(world.stepSimulation(dt,0)==1 && r.getStatus().isOk() && r.getSceneFallbackPairCount()==0);
	out.p=a.getWorldTransform().getOrigin();
	out.v=a.getLinearVelocity();
	out.peerP=b.getWorldTransform().getOrigin();
	out.peerV=b.getLinearVelocity();
	out.hits=r.getSceneCcdContacts().size();
	if (trial.mode=="event_stream") CHECK(callback.events==3);
	if (trial.mode=="edit_sdk" || trial.mode=="ignore_sdk") CHECK(callback.changes==1);
	if (trial.mode=="angular")
	{
		CHECK(near(a.getAngularVelocity().z(),6));
		CHECK(btFabs(a.getOrientation().getAngle()-6*dt*btScalar(.1875))<btScalar(.0001));
	}
	std::cout<<trial.mode<<" hits="<<out.hits<<" p="<<out.p.x()<<","<<out.p.y()<<" v="<<out.v.x()<<","<<out.v.y()
		<<" peer="<<out.peerP.x()<<","<<out.peerV.x();
	for (int i=0;i<out.hits;++i)
	{
		const auto& h=r.getSceneCcdContacts()[i];
		std::cout<<" pass="<<h.m_pass<<" toi="<<h.m_fraction<<" j="<<h.m_normalImpulse<<" advance="<<h.m_advance;
		CHECK(h.m_pairId && h.m_fraction>=0 && h.m_fraction<1);
	}
	std::cout<<std::endl;
	return true;
}
}
#endif
