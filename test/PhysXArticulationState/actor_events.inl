struct ActorRecorder : btPhysXActorEventListener
{
	btPhysXConstraintLifecycle* api=nullptr;
	btRigidBody* probe=nullptr;
	std::string order;
	std::vector<int> substeps;
	int previews=0, sleepers=0, woken=0;
	bool locked=true;
	btTransform pose=btTransform::getIdentity();
	const btPhysXActorEvent* held=nullptr;
	void record(char what,const btPhysXActorEvent* batch,int n)
	{
		order+=what;
		locked &= api->busy() && n>0 && !api->setActorEventListener(nullptr).isOk();
		for (int i=0;i<n;++i)
		{
			const auto& e=batch[i];
			locked &= e.m_body && !e.m_tree && e.m_link==-1 && e.m_substep==batch->m_substep;
			if (e.m_body==probe) pose=e.m_actorPose;
		}
		if (probe) locked &= !api->setActorNotificationFlags(*probe,0).isOk() &&
			!api->setSimulationDisabled(*probe,true).isOk() && !api->addForce(*probe,X).isOk();
		substeps.push_back(batch->m_substep);
	}
	void onAdvance(const btPhysXActorEvent* e,int n) override { held=e; previews+=n; record('A',e,n); }
	void onSleep(const btPhysXActorEvent* e,int n) override { sleepers+=n; record('S',e,n); }
	void onWake(const btPhysXActorEvent* e,int n) override { woken+=n; record('W',e,n); }
};

template<class Fixture>
bool actorEvents(const std::string& mode)
{
	btSphereShape shape(btScalar(.125));
	btRigidBody a(1,0,&shape,one), b(1,0,&shape,one), c(1,0,&shape,one), wall(0,0,&shape,kZero);
	ActorRecorder log;
	Fixture scene;
	auto& w=scene.m_world;
	auto& api=w.getConstraintLifecycle();
	log.api=&api; log.probe=&a;
	const unsigned both=BT_PHYSX_SEND_SLEEP_NOTIFIES|BT_PHYSX_ENABLE_POSE_INTEGRATION_PREVIEW;
	CHECK(!api.setActorNotificationFlags(a,both).isOk());
	CHECK(api.setActorEventListener(&log).isOk());
	const bool kin=mode=="kinematic";
	if (kin) a.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
	w.addRigidBody(&a,1,0);
	w.addRigidBody(&wall,1,0);
	CHECK(!api.setActorNotificationFlags(wall,both).isOk());
	if (!kin && mode!="plain") CHECK(a.setPhysXRuntimeSettings(btPhysXRuntimeSettings()));
	CHECK(api.setActorNotificationFlags(a,both).isOk());
	CHECK(!api.setActorNotificationFlags(a,16).isOk() && api.getActorNotificationFlags(a)==both);
	if (mode=="coalesce")
	{
		CHECK(step(w) && log.order=="AW");
		CHECK(a.putToSleepPhysX() && a.wakeUpPhysX() && step(w) && log.order=="AWAW");
		CHECK(a.putToSleepPhysX() && step(w));
		CHECK(a.wakeUpPhysX() && a.putToSleepPhysX() && step(w,2) && log.order=="AWAWSS");
		CHECK(a.wakeUpPhysX() && step(w,2) && log.order=="AWAWSSAWA");
	}
	else if (mode=="substeps")
	{
		CHECK(a.setPhysXWakeCounter(2*dt) && w.stepSimulation(0,1,dt)==0 && log.order.empty());
		CHECK(w.stepSimulation(4*dt,4,dt)==4 && ok(w));
		CHECK(log.order=="AWAS" && log.substeps==std::vector<int>({0,0,1,2}));
	}
	else if (mode=="frame")
	{
		btTransform shift(btQuaternion(X,btScalar(.3)),btVector3(.2,.4,.1));
		btTransform start(btQuaternion(btVector3(0,0,1),btScalar(.8)),btVector3(2,3,4));
		a.setCenterOfMassTransform(start*shift);
		CHECK(api.notifyComShift(a,shift).isOk() && a.setPhysXVelocities(X,kZero) && step(w));
		CHECK((log.pose.getOrigin()-(start.getOrigin()+dt*X)).length()<1e-5);
		CHECK(log.pose.getBasis()[1].distance(start.getBasis()[1])<1e-5);
		CHECK(log.held && log.held->m_actorPose==log.pose && log.held->m_substep==0);
	}
	else if (mode=="listener")
	{
		CHECK(api.setActorNotificationFlags(a,0).isOk() && step(w) && log.order.empty());
		CHECK(api.setActorNotificationFlags(a,both).isOk() && step(w) && log.order=="A");
		CHECK(api.setActorEventListener(nullptr).isOk() && a.putToSleepPhysX() && step(w));
		CHECK(api.setActorEventListener(&log).isOk() && step(w) && log.order=="A");
		CHECK(a.wakeUpPhysX() && step(w) && log.order=="AAW");
	}
	else if (mode=="batch")
	{
		w.addRigidBody(&b,1,0); w.addRigidBody(&c,1,0);
		CHECK(api.setActorNotificationFlags(b,both).isOk() && api.setActorNotificationFlags(c,both).isOk());
		CHECK(a.putToSleepPhysX() && step(w) && log.order=="ASW");
		CHECK(log.previews==2 && log.woken==2 && log.sleepers==1);
		w.removeRigidBody(&b); w.removeRigidBody(&c);
	}
	else if (mode=="kinematic")
	{
		CHECK(step(w) && log.order=="S");
		CHECK(a.setPhysXKinematicTarget(btTransform(btQuaternion::getIdentity(),X)) && step(w,4));
		CHECK(log.order=="SAWAAS" && log.pose.getOrigin()==X);
	}
	else if (mode=="remove")
	{
		CHECK(a.putToSleepPhysX());
		w.removeCollisionObject(&a);
		CHECK(step(w) && log.order.empty() && !api.getActorNotificationFlags(a));
		w.addRigidBody(&a,1,0);
		CHECK(step(w) && log.order=="S");
	}
	else if (mode=="restore")
	{
		btPhysXRigidRuntimeSnapshot snap;
		CHECK(a.capturePhysXRuntime(snap) && step(w) && a.putToSleepPhysX() && step(w));
		CHECK(a.restorePhysXRuntime(snap) && step(w) && a.restorePhysXRuntime(snap) && step(w));
		CHECK(log.order=="AWSAWA");
	}
	else if (mode=="frozen")
	{
		btPhysXRuntimeSettings settings;
		settings.m_enableStabilization=true;
		settings.m_sleepThreshold=0;
		CHECK(a.setPhysXRuntimeSettings(settings));
		btPhysXFixedConstraint fixed(a,I,I);
		w.addConstraint(&fixed);
		CHECK(w.setConstraintBackend(&fixed,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
		CHECK(step(w,160) && a.getPhysXRuntime().m_frozen && log.previews>0 && log.previews<160);
		const int before=log.previews;
		CHECK(step(w) && log.previews==before && log.woken==1 && !log.sleepers);
		w.removeConstraint(&fixed);
		CHECK(step(w) && log.previews==before+1 && log.woken==1 && !log.sleepers);
	}
	else if (mode=="plain")
	{
		a.setLinearVelocity(X);
		CHECK(step(w) && log.order=="AW" && near(log.pose.getOrigin().x(),dt));
	}
	else
	{
		const bool mixed=mode=="mixed";
		btPhysXCpuSceneSettings cpu;
		cpu.m_enabled=true;
		CHECK(w.getContactRouting().setCpuSceneSettings(cpu).isOk());
		w.addRigidBody(&b,1,0);
		btPhysXFixedConstraint fixed(a,b,I,I);
		btPoint2PointConstraint point(a,b,kZero,kZero);
		btTypedConstraint* joint=mixed?static_cast<btTypedConstraint*>(&point):&fixed;
		w.addConstraint(joint);
		CHECK(w.setConstraintBackend(joint,mixed?BT_CONSTRAINT_BACKEND_BULLET:BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
		CHECK(api.addForce(a,2*X,btPhysXForceMode::eIMPULSE).isOk() && step(w));
		std::cout<<"events="<<log.order<<" x="<<log.pose.getOrigin().x()<<" BulletRows="<<bulletRows(w)<<'\n';
		CHECK(log.order=="AW" && near(log.pose.getOrigin().x(),dt) && (bulletRows(w)>0)==mixed);
		w.removeConstraint(joint); w.removeRigidBody(&b);
	}
	CHECK(log.locked);
	w.removeRigidBody(&wall); w.removeRigidBody(&a);
	return true;
}
