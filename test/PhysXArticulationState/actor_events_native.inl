// Exercise PxSimulationEventCallback and the integrated world independently.
static_assert(unsigned(BT_PHYSX_SEND_SLEEP_NOTIFIES)==unsigned(PxActorFlag::eSEND_SLEEP_NOTIFIES) &&
	unsigned(BT_PHYSX_ENABLE_POSE_INTEGRATION_PREVIEW)==unsigned(PxRigidBodyFlag::eENABLE_POSE_INTEGRATION_PREVIEW),
	"review source notification bits");

struct ActorOracle : PxSimulationEventCallback, btPhysXActorEventListener
{
	std::string sdk, local;
	PxVec3 expected{0};
	btVector3 actual{0,0,0};
	const PxRigidBody* actor=nullptr;
	const btRigidBody* body=nullptr;
	const btPhysXArticulation* tree=nullptr;
	bool ok=true;
	void onConstraintBreak(PxConstraintInfo*,PxU32) override {}
	void onContact(const PxContactPairHeader&,const PxContactPair*,PxU32) override {}
	void onTrigger(PxTriggerPair*,PxU32) override {}
	void onWake(PxActor** actors,PxU32 n) override { ok &= n==1 && actors[0]==actor; sdk+='W'; }
	void onSleep(PxActor** actors,PxU32 n) override { ok &= n==1 && actors[0]==actor; sdk+='S'; }
	void onAdvance(const PxRigidBody* const* actors,const PxTransform* poses,PxU32 n) override
	{
		ok &= n==1 && actors[0]==actor;
		sdk+='A';
		expected=poses[0].p;
	}
	void onWake(const btPhysXActorEvent* e,int n) override { ok &= n==1 && e->m_body==body; local+='W'; }
	void onSleep(const btPhysXActorEvent* e,int n) override { ok &= n==1 && e->m_body==body; local+='S'; }
	void onAdvance(const btPhysXActorEvent* e,int n) override
	{
		ok &= n==1 && e->m_body==body && e->m_tree==tree;
		actual=e->m_actorPose.getOrigin();
		local+='A';
	}
};

bool nativeActorEvents(const std::string& mode)
{
	using namespace ArticulationHybridFixture;
	const bool kin=mode=="kinematic", link=mode=="link" || mode=="root";
	const float h=1.f/128;
	const btVector3 axis(1,0,0);
	ActorOracle log;
	Sdk sdk;
	SceneOverrides config;
	config.events=&log;
	btPhysXArticulation tree;
	btPhysXArticulationTgsInput input;
	btSphereShape shape(.1f);
	btRigidBody body(1,0,&shape,btVector3(1,1,1));
	Scene scene;
	auto& w=scene.m_world;
	auto& api=w.getConstraintLifecycle();
	CHECK(api.setActorEventListener(&log).isOk());
	const int slot=mode=="root"?0:1;
	const auto target=link ? btPhysXActorTarget(tree,slot) : btPhysXActorTarget(body);
	PxRigidDynamic* rigid=nullptr;
	PxRigidBody* ref=nullptr;
	if (link)
	{
		auto defs=ArticulationStateFixture::slider(2);
		defs[slot].m_comLocalPose.setOrigin(btVector3(.125,0,0));
		tree.setUseNativeJointDefaults(false);
		CHECK(tree.initialize(901,true,defs).isOk() && tree.setRuntimeSettings(btPhysXRuntimeSettings::articulation()).isOk());
		std::vector<PxArticulationLink*> links;
		CHECK(setupTree(sdk,tree,defs,links,&input,false,false,&config));
		CHECK(w.addArticulation(tree,input).isOk());
		ref=links[slot];
		log.tree=&tree;
	}
	else
	{
		CHECK(sdk.initialize(true,&input,false,false,&config));
		rigid=sdk.m_physics->createRigidDynamic(PxTransform(PxIdentity));
		CHECK(rigid);
		if (kin)
		{
			rigid->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC,true);
			body.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
		}
		else
		{
			CHECK(body.setPhysXRuntimeSettings(btPhysXRuntimeSettings()));
			if (mode=="counter")
			{
				rigid->setWakeCounter(h*2);
				CHECK(body.setPhysXWakeCounter(h*2));
			}
			if (mode=="frame")
			{
				rigid->setCMassLocalPose(PxTransform(PxVec3(.125f,0,0)));
				setRigidPose(body,.125*axis);
				rigid->setLinearVelocity(PxVec3(2,0,0));
				CHECK(body.setPhysXVelocities(2*axis,kZero));
			}
		}
		sdk.m_scene->addActor(*rigid);
		w.addRigidBody(&body,1,0);
		if (mode=="frame") CHECK(api.notifyComShift(body,btTransform(btQuaternion::getIdentity(),.125*axis)).isOk());
		ref=rigid;
		log.body=&body;
	}
	log.actor=ref;
	auto flags=[&](bool notify,bool pose)
	{
		ref->setActorFlag(PxActorFlag::eSEND_SLEEP_NOTIFIES,notify);
		ref->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_POSE_INTEGRATION_PREVIEW,pose);
		const unsigned bits=(notify?BT_PHYSX_SEND_SLEEP_NOTIFIES:0) | (pose?BT_PHYSX_ENABLE_POSE_INTEGRATION_PREVIEW:0);
		return api.setActorNotificationFlags(target,bits).isOk();
	};
	CHECK(flags(mode!="toggle",true));
	double peak=0;
	for (int i=0;i<6;++i)
	{
		if (mode=="coalesce")
		{
			if (i==1 || i==2) { rigid->putToSleep(); CHECK(body.putToSleepPhysX()); }
			if (i==1 || i==3 || i==4) { rigid->wakeUp(); CHECK(body.wakeUpPhysX()); }
			if (i==3) { rigid->putToSleep(); CHECK(body.putToSleepPhysX()); }
		}
		if (kin && (i==1 || i==5))
		{
			btTransform p(btQuaternion::getIdentity(),axis*btScalar(i));
			rigid->setKinematicTarget(toPx(p));
			CHECK(body.setPhysXKinematicTarget(p));
		}
		if (mode=="toggle" && i==1) CHECK(flags(true,false));
		if (mode=="toggle" && i==2) { rigid->putToSleep(); CHECK(body.putToSleepPhysX()); }
		if (mode=="toggle" && i==3) { CHECK(flags(false,true)); rigid->wakeUp(); CHECK(body.wakeUpPhysX()); }
		if (mode=="disable" && (i==1 || i==3))
		{
			rigid->setActorFlag(PxActorFlag::eDISABLE_SIMULATION,i==1);
			CHECK(api.setSimulationDisabled(body,i==1).isOk());
		}
		if (mode=="disable" && i==4) { rigid->wakeUp(); CHECK(body.wakeUpPhysX()); }
		if (mode=="remove" && i==1)
		{
			rigid->putToSleep();
			CHECK(body.putToSleepPhysX());
			sdk.m_scene->removeActor(*rigid);
			w.removeRigidBody(&body);
		}
		if (mode=="remove" && i==3) { sdk.m_scene->addActor(*rigid); w.addRigidBody(&body,1,0); }
		if (link && i==2) { sdk.m_tree->putToSleep(); CHECK(w.putArticulationToSleep(tree).isOk()); }
		if (link && i==4) { sdk.m_tree->wakeUp(); CHECK(w.wakeUpArticulation(tree).isOk()); }
		sdk.m_scene->simulate(h);
		CHECK(sdk.m_scene->fetchResults(true));
		CHECK(w.stepSimulation(h,0)==1 && w.getArticulationStatus().isOk());
		log.sdk+='|'; log.local+='|';
		peak=std::max(peak,error(log.actual,log.expected));
	}
	std::cout<<mode<<" sdk="<<log.sdk<<" local="<<log.local<<" max_error="<<peak<<'\n';
	if (link)
	{
		CHECK(api.getActorNotificationFlags(target)!=0 && w.removeArticulation(tree).isOk());
		CHECK(!api.getActorNotificationFlags(target) && !api.setActorNotificationFlags(target,0).isOk());
		CHECK(w.addArticulation(tree,input).isOk() && !api.getActorNotificationFlags(target));
		CHECK(w.removeArticulation(tree).isOk());
	}
	else { w.removeRigidBody(&body); rigid->release(); }
	CHECK(log.ok && log.sdk==log.local && peak<kTolerance);
	return true;
}
