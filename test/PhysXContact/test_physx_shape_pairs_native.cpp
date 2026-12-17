#include "contact_scene_fixture.h"
#include "PxPhysicsAPI.h"
#include <string>

namespace
{
using namespace physx;
const unsigned int notifications=BT_PHYSX_SCENE_DETECT | BT_PHYSX_SCENE_NOTIFY_FOUND |
	BT_PHYSX_SCENE_NOTIFY_PERSISTS | BT_PHYSX_SCENE_NOTIFY_LOST;
const btVector3 x(1,0,0);

struct Trace
{
	std::string events;
	int found=0, lost=0, firstTouch=0, lastTouch=0;
	bool removed=false, change=false;
	float pre=0, post=0, at=0;
};

struct Local : Trace, btPhysXContactSceneFilter
{
	uint64_t id=0;
	unsigned int filterShader(const btPhysXContactSceneShape& a,const btPhysXContactSceneShape& b,unsigned int& flags) override
	{
		const unsigned int data=a.m_filterData.word0 | b.m_filterData.word0;
		if (data==1) return BT_PHYSX_FILTER_SUPPRESS;
		if (data==2) return BT_PHYSX_FILTER_KILL;
		flags=notifications;
		if (data==3) flags |= BT_PHYSX_SCENE_SOLVE | BT_PHYSX_SCENE_CONTACT_EVENT_POSE |
			BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY | BT_PHYSX_SCENE_POST_SOLVER_VELOCITY;
		return BT_PHYSX_FILTER_CALLBACK;
	}
	unsigned int pairFound(uint64_t value,const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,unsigned int&) override
	{
		++found;
		id=value;
		return BT_PHYSX_FILTER_NOTIFY;
	}
	void pairLost(uint64_t,const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,bool) override { ++lost; }
	bool statusChange(uint64_t& value,unsigned int& flags,unsigned int& result) override
	{
		if (!change) return false;
		change=false;
		flags=notifications;
		result=BT_PHYSX_FILTER_SUPPRESS | BT_PHYSX_FILTER_NOTIFY;
		value=id;
		return true;
	}
};

PxPairFlags detect()
{
	return PxPairFlag::eDETECT_DISCRETE_CONTACT | PxPairFlag::eNOTIFY_TOUCH_FOUND |
		PxPairFlag::eNOTIFY_TOUCH_PERSISTS | PxPairFlag::eNOTIFY_TOUCH_LOST;
}

PxFilterFlags shader(PxFilterObjectAttributes a, PxFilterData d0, PxFilterObjectAttributes b, PxFilterData d1,
	PxPairFlags& flags, const void*, PxU32)
{
	const PxU32 data=d0.word0 | d1.word0;
	if (data==1) return PxFilterFlag::eSUPPRESS;
	if (data==2) return PxFilterFlag::eKILL;
	flags=detect();
	if (PxFilterObjectIsTrigger(a) || PxFilterObjectIsTrigger(b)) flags=PxPairFlag::eTRIGGER_DEFAULT;
	if (data==3) flags |= PxPairFlag::eSOLVE_CONTACT | PxPairFlag::eCONTACT_EVENT_POSE |
		PxPairFlag::ePRE_SOLVER_VELOCITY | PxPairFlag::ePOST_SOLVER_VELOCITY;
	return PxFilterFlag::eCALLBACK;
}

struct Native : Trace, PxSimulationFilterCallback, PxSimulationEventCallback
{
	PxU64 id=0;
	PxRigidDynamic* moving=0;
	PxFilterFlags pairFound(PxU64 value,PxFilterObjectAttributes,PxFilterData,const PxActor*,const PxShape*,
		PxFilterObjectAttributes,PxFilterData,const PxActor*,const PxShape*,PxPairFlags&) override
	{
		id=value;
		++found;
		return PxFilterFlag::eNOTIFY;
	}
	void pairLost(PxU64,PxFilterObjectAttributes,PxFilterData,PxFilterObjectAttributes,PxFilterData,bool) override { ++lost; }
	bool statusChange(PxU64& value,PxPairFlags& flags,PxFilterFlags& result) override
	{
		if (!change) return false;
		change=false;
		flags=detect();
		result=PxFilterFlag::eSUPPRESS | PxFilterFlag::eNOTIFY;
		value=id;
		return true;
	}
	void onContact(const PxContactPairHeader& h,const PxContactPair* pairs,PxU32 count) override
	{
		for (PxU32 i=0;i<count;++i)
		{
			if (pairs[i].events & PxPairFlag::eNOTIFY_TOUCH_LOST) events+='L';
			if (pairs[i].events & PxPairFlag::eNOTIFY_TOUCH_FOUND) events+='F';
			if (pairs[i].events & PxPairFlag::eNOTIFY_TOUCH_PERSISTS) events+='P';
			if (pairs[i].flags & PxContactPairFlag::eACTOR_PAIR_HAS_FIRST_TOUCH) ++firstTouch;
			if (pairs[i].flags & PxContactPairFlag::eACTOR_PAIR_LOST_TOUCH) ++lastTouch;
			removed |= bool(h.flags & (PxContactPairHeaderFlag::eREMOVED_ACTOR_0 | PxContactPairHeaderFlag::eREMOVED_ACTOR_1));
		}
		if (!h.extraDataStreamSize) return;
		const int i=h.actors[0]==moving?0:1;
		PxContactPairExtraDataIterator it(h.extraDataStream,h.extraDataStreamSize);
		while (it.nextItemSet())
		{
			if (it.preSolverVelocity) pre=it.preSolverVelocity->linearVelocity[i].x;
			if (it.postSolverVelocity) post=it.postSolverVelocity->linearVelocity[i].x;
			if (it.eventPose) at=it.eventPose->globalPose[i].p.x;
		}
	}
	void onTrigger(PxTriggerPair* pairs,PxU32 count) override
	{
		for (PxU32 i=0;i<count;++i) events+=pairs[i].status==PxPairFlag::eNOTIFY_TOUCH_FOUND?'F':'L';
	}
	void onConstraintBreak(PxConstraintInfo*,PxU32) override {}
	void onWake(PxActor**,PxU32) override {}
	void onSleep(PxActor**,PxU32) override {}
	void onAdvance(const PxRigidBody* const*,const PxTransform*,const PxU32) override {}
};

struct Sdk
{
	PxDefaultAllocator alloc;
	PxDefaultErrorCallback errors;
	PxFoundation* foundation=0;
	PxPhysics* physics=0;
	PxDefaultCpuDispatcher* dispatcher=0;
	PxScene* scene=0;
	PxRigidStatic* fixed=0;
	PxRigidDynamic* moving=0;
	PxMaterial* material=0;

	~Sdk()
	{
		if (moving) moving->release();
		if (fixed) fixed->release();
		if (material) material->release();
		if (scene) scene->release();
		if (dispatcher) dispatcher->release();
		if (physics) physics->release();
		if (foundation) foundation->release();
	}
	bool open(Native& cb,bool keep,float pos)
	{
		foundation=PxCreateFoundation(PX_PHYSICS_VERSION,alloc,errors);
		CHECK(foundation);
		PxTolerancesScale scale;
		physics=PxCreatePhysics(PX_PHYSICS_VERSION,*foundation,scale);
		CHECK(physics);
		dispatcher=PxDefaultCpuDispatcherCreate(0);
		PxSceneDesc desc(scale);
		desc.solverType=PxSolverType::eTGS;
		desc.gravity=PxVec3(0);
		desc.cpuDispatcher=dispatcher;
		desc.filterShader=shader;
		desc.filterCallback=&cb;
		desc.simulationEventCallback=&cb;
		if (keep) desc.staticKineFilteringMode=PxPairFilteringMode::eKEEP;
		scene=physics->createScene(desc);
		CHECK(scene);
		fixed=physics->createRigidStatic(PxTransform(PxIdentity));
		cb.moving=moving=physics->createRigidDynamic(PxTransform(PxVec3(pos,0,0)));
		material=physics->createMaterial(.5f,.5f,0);
		return moving && fixed && material;
	}
};

bool dominanceOracle(const std::string& mode)
{
	Native cb;
	Sdk sdk;
	CHECK(sdk.open(cb,false,1));
	Services services;
	btPhysXTgsDynamicsWorld world(&services.m_dispatcher,&services.m_broadphase,&services.m_config);
	CHECK(nativeScene(world,true));
	auto& r=world.getContactRouting();
	const bool reverse=mode=="dom_reverse", both=mode=="dom_both";
	btSphereShape sphere(btScalar(.5));
	Body a(world,sphere,1,zero), b(world,sphere,1,x);
	auto* p=sdk.physics->createRigidDynamic(PxTransform(PxIdentity));
	auto* q=sdk.moving;
	CHECK(p && q);
	for (auto* actor : {p,q})
	{
		auto* shape=sdk.physics->createShape(PxSphereGeometry(.5f),*sdk.material,true);
		CHECK(shape);
		shape->setSimulationFilterData(PxFilterData(3,0,0,0));
		CHECK(actor->attachShape(*shape));
		shape->release();
		actor->setMass(1);
		actor->setMassSpaceInertiaTensor(PxVec3(1));
		actor->setAngularDamping(0);
		actor->setDominanceGroup(actor==p?3:31);
		sdk.scene->addActor(*actor);
	}
	CHECK(r.setDominanceGroup(a,3).isOk() && r.setDominanceGroup(b,31).isOk());
	if (reverse || both)
	{
		sdk.scene->setDominanceGroupPair(31,3,PxDominanceGroupPair(both?1:0,1));
		CHECK(r.setDominanceGroupPair(31,3,both?1:0,1).isOk());
	}
	for (int i=0;i<32;++i) for (int j=0;j<32;++j)
	{
		int u,v;
		const auto pair=sdk.scene->getDominanceGroupPair(PxU8(i),PxU8(j));
		CHECK(r.getDominanceGroupPair(i,j,u,v).isOk() && u==pair.dominance0 && v==pair.dominance1);
	}
	p->setLinearVelocity(PxVec3(1,0,0));
	q->setLinearVelocity(PxVec3(-1,0,0));
	a.setLinearVelocity(x);
	b.setLinearVelocity(-x);
	sdk.scene->simulate(float(dt));
	CHECK(sdk.scene->fetchResults(true));
	CHECK(world.stepSimulation(dt,0)==1 && r.getStatus().isOk() && r.getPreparedNormalRowCount()==1);
	const float v0=p->getLinearVelocity().x, v1=q->getLinearVelocity().x;
	const float x0=p->getGlobalPose().p.x, x1=q->getGlobalPose().p.x;
	p->release();
	std::cout<<"v="<<a.getLinearVelocity().x()<<","<<b.getLinearVelocity().x()<<" sdk="<<v0<<","<<v1<<std::endl;
	CHECK(near(a.getLinearVelocity().x(),v0) && near(b.getLinearVelocity().x(),v1));
	CHECK(near(a.getCenterOfMassPosition().x(),x0) && near(b.getCenterOfMassPosition().x(),x1));
	return true;
}

bool compare(const std::string& mode)
{
	if (mode.compare(0,4,"dom_")==0) return dominanceOracle(mode);
	Native native;
	Local local;
	Sdk sdk;
	const bool extra=mode=="extra" || mode=="loaded", trigger=mode=="trigger", kine=mode=="keep" || mode=="keep_move" || mode=="suppress_kine";
	const float pos=extra?1.f:(mode=="gap"?1.12f:.99f);
	CHECK(sdk.open(native,mode=="keep" || mode=="keep_move",pos));
	Services services;
	btPhysXTgsDynamicsWorld world(&services.m_dispatcher,&services.m_broadphase,&services.m_config);
	btPhysXContactSceneParameters params;
	if (mode=="keep" || mode=="keep_move") params.m_staticKinematic=BT_PHYSX_PAIR_KEEP;
	auto& r=world.getContactRouting();
	world.setGravity(zero);
	CHECK(r.setSceneContactGeneration(true,params).isOk() && r.setSceneFilter(&local).isOk());
	CHECK(r.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk());
	btSphereShape sphere(btScalar(.5));
	Body a(world,sphere,0,zero), b(world,sphere,1,x*pos);
	btPhysXContactSceneShapeSettings cfg;
	cfg.m_trigger=trigger;
	cfg.m_filterData.word0=mode=="suppress"?1:(mode=="kill"?2:(extra?3:0));
	if (mode=="gap") cfg.m_endpoint.m_contactOffset=btScalar(.15);
	PxShape* s0=sdk.physics->createShape(PxSphereGeometry(.5f),*sdk.material,true);
	PxShape* s1=sdk.physics->createShape(PxSphereGeometry(.5f),*sdk.material,true);
	CHECK(s0 && s1 && sdk.fixed->attachShape(*s0) && sdk.moving->attachShape(*s1));
	if (trigger) s1->setFlags(PxShapeFlag::eTRIGGER_SHAPE);
	if (kine)
	{
		b.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
		sdk.moving->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC,true);
	}
	if (extra)
	{
		if (mode=="loaded")
		{
			CHECK(b.setPhysXRuntimeSettings(btPhysXRuntimeSettings()));
			world.setGravity(-10*x);
			sdk.scene->setGravity(PxVec3(-10,0,0));
		}
		b.setLinearVelocity(-x);
		sdk.moving->setLinearVelocity(PxVec3(-1,0,0));
	}
	CHECK(r.setSceneShapeSettings(b,0,cfg).isOk());
	s1->setContactOffset(float(cfg.m_endpoint.m_contactOffset));
	s1->setSimulationFilterData(PxFilterData(cfg.m_filterData.word0,0,0,0));
	s0->release();
	s1->release();
	sdk.scene->addActor(*sdk.fixed);
	sdk.scene->addActor(*sdk.moving);
	if (mode=="keep_move")
	{
		sdk.moving->setKinematicTarget(PxTransform(PxVec3(.98f,0,0)));
		CHECK(b.setPhysXKinematicTarget(pose(x*btScalar(.98))));
	}
	const int steps=(extra || kine)?1:3;
	for (int i=0;i<steps;++i)
	{
		if (i==1 && (mode=="refilter" || mode=="suppress" || mode=="kill"))
		{
			cfg.m_filterData=btPhysXSceneFilterData(0,9,0,0);
			s1->setSimulationFilterData(PxFilterData(0,9,0,0));
			CHECK(r.setSceneShapeSettings(b,0,cfg).isOk());
		}
		if (i==1 && mode=="status") local.change=native.change=true;
		if ((i==1 && mode=="reset") || (i==2 && mode=="kill"))
		{
			CHECK(sdk.scene->resetFiltering(*sdk.moving));
			CHECK(r.resetSceneFiltering(b).isOk());
		}
		if (i==2 && (mode=="touch" || trigger))
		{
			b.move(4*x);
			sdk.moving->setGlobalPose(PxTransform(PxVec3(4,0,0)));
		}
		if (i==2 && mode=="removed")
		{
			world.removeRigidBody(&b);
			sdk.scene->removeActor(*sdk.moving);
		}
		native.events+='|';
		local.events+='|';
		sdk.scene->simulate(float(dt));
		CHECK(sdk.scene->fetchResults(true));
		CHECK(world.stepSimulation(dt,0)==1 && r.getStatus().isOk() && !r.getSceneFallbackPairCount());
		for (int j=0;j<r.getSceneEvents().size();++j)
		{
			const auto& e=r.getSceneEvents()[j];
			local.events+=e.m_type==BT_PHYSX_SCENE_TOUCH_FOUND?'F':(e.m_type==BT_PHYSX_SCENE_TOUCH_PERSISTS?'P':'L');
			local.firstTouch+=e.m_actorPairFirstTouch;
			local.lastTouch+=e.m_actorPairLostTouch;
			local.removed |= e.m_removedActorMask!=0;
			if (extra)
			{
				const int side=e.m_shapes[0].m_object==&b?0:1;
				local.pre=float(e.m_preLinear[side].x());
				local.post=float(e.m_postLinear[side].x());
				local.at=float(e.m_eventPose[side].getOrigin().x());
			}
		}
	}
	std::cout<<mode<<" events="<<local.events<<"/"<<native.events<<" pairFound="<<local.found<<"/"<<native.found
		<<" pairLost="<<local.lost<<"/"<<native.lost<<" removed="<<local.removed<<"/"<<native.removed
		<<" first="<<local.firstTouch<<"/"<<native.firstTouch<<" last="<<local.lastTouch<<"/"<<native.lastTouch
		<<" pre="<<local.pre<<"/"<<native.pre<<" post="<<local.post<<"/"<<native.post<<" pose="<<local.at<<"/"<<native.at<<std::endl;
	CHECK(local.events==native.events && local.found==native.found && local.lost==native.lost && local.removed==native.removed);
	CHECK(local.firstTouch==native.firstTouch && local.lastTouch==native.lastTouch);
	if (extra) CHECK(near(local.pre,native.pre) && near(local.post,native.post) && near(local.at,native.at) && near(native.pre,-1));
	return true;
}
}
int main(int argc,char** argv)
{
	return argc==2 && compare(argv[1])?0:1;
}
