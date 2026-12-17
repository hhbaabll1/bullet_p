// The SDK receives exactly the same calls, independent of the project solver.
bool nativeLoads(const std::string& name)
{
	using namespace ArticulationHybridFixture;
	using Mode=btPhysXForceMode;
	const bool isLink=name.find("link")!=std::string::npos;
	const bool turn=name.find("turn")!=std::string::npos;
	const bool distributed=name.find("distributed")!=std::string::npos;
	const bool cached=name.find("cache")!=std::string::npos;
	const bool impulse=name.find("impulse")!=std::string::npos;
	const bool direct=name.find("direct")!=std::string::npos;
	const auto m=direct ? Mode::eACCELERATION : Mode::eFORCE;
	const auto pm=direct ? PxForceMode::eACCELERATION : PxForceMode::eFORCE;
	const auto im=direct ? Mode::eVELOCITY_CHANGE : Mode::eIMPULSE;
	const auto pim=direct ? PxForceMode::eVELOCITY_CHANGE : PxForceMode::eIMPULSE;
	const float h=1.f/128;
	const btVector3 axis(1,0,0);
	btPhysXArticulation tree;
	btPhysXArticulationTgsInput input;
	input.m_externalForcesEveryPositionIteration=distributed;
	btSphereShape shape(btScalar(.1));
	btRigidBody body(2,0,&shape,btVector3(2,3,4));
	Scene scene;
	auto& w=scene.m_world;
	auto& api=w.getConstraintLifecycle();
	btPhysXCpuSceneSettings cpu;
	cpu.m_enabled=true;
	cpu.m_externalForcesEveryIteration=distributed;
	CHECK(w.getContactRouting().setCpuSceneSettings(cpu).isOk());
	CHECK(w.setContactTgsIterations(4,1).isOk());
	Sdk sdk;
	PxRigidBody* ref=nullptr;
	std::vector<PxArticulationLink*> links;
	if (isLink)
	{
		auto defs=ArticulationStateFixture::slider(2);
		defs[1].m_inertia=btVector3(2,3,4);
		if (turn)
		{
			defs[1].m_jointType=BT_CONSTRAINT_ART_REVOLUTE;
			defs[1].m_motion[BT_CONSTRAINT_X]=BT_CONSTRAINT_LOCKED;
			defs[1].m_motion[BT_CONSTRAINT_TWIST]=BT_CONSTRAINT_FREE;
		}
		tree.setUseNativeJointDefaults(false);
		CHECK(tree.initialize(519,true,defs).isOk() && setupTree(sdk,tree,defs,links,&input));
		CHECK(w.addArticulation(tree,input).isOk());
		ref=links[1];
	}
	else
	{
		CHECK(sdk.initialize(true,&input));
		const btTransform pose(btQuaternion(btVector3(0,0,1),SIMD_HALF_PI),kZero);
		body.setCenterOfMassTransform(pose);
		auto* rigid=sdk.m_physics->createRigidDynamic(toPx(pose));
		CHECK(rigid);
		rigid->setMass(2);
		rigid->setMassSpaceInertiaTensor(PxVec3(2,3,4));
		rigid->setSleepThreshold(0);
		sdk.m_scene->addActor(*rigid);
		w.addRigidBody(&body,1,0);
		ref=rigid;
	}
	ref->setAngularDamping(0);
	ref->setLinearDamping(0);
	const auto target=isLink ? btPhysXForceTarget(tree,1) : btPhysXForceTarget(body);
	ref->setRigidBodyFlag(PxRigidBodyFlag::eRETAIN_ACCELERATIONS,true);
	CHECK(api.setRetainAccelerations(target,true).isOk());
	CHECK(api.addForce(target,10*axis,m).isOk() && api.addTorque(target,11*axis,m).isOk());
	ref->addForce(toPx(10*axis),pm);
	ref->addTorque(toPx(11*axis),pm);
	CHECK(api.setForceAndTorque(target,4*axis,3*axis,m).isOk());
	ref->setForceAndTorque(toPx(4*axis),toPx(3*axis),pm);
	CHECK(api.addForce(target,axis,Mode::eACCELERATION).isOk() && api.addTorque(target,axis,Mode::eACCELERATION).isOk());
	ref->addForce(toPx(axis),PxForceMode::eACCELERATION);
	ref->addTorque(toPx(axis),PxForceMode::eACCELERATION);
	if (impulse)
	{
		CHECK(api.addForce(target,axis,im).isOk() && api.addTorque(target,axis,im).isOk());
		ref->addForce(toPx(axis),pim);
		ref->addTorque(toPx(axis),pim);
		CHECK(api.setForceAndTorque(target,axis,axis,im).isOk());
		ref->setForceAndTorque(toPx(axis),toPx(axis),pim);
	}
	if (cached)
	{
		btPhysXArticulationCache c;
		CHECK(tree.createCache(c).isOk());
		c.m_linkForce[1]=20*axis;
		sdk.m_cache->linkForce[0]=PxVec3(0);
		sdk.m_cache->linkForce[1]=toPx(20*axis);
		sdk.m_tree->applyCache(*sdk.m_cache,PxArticulationCacheFlag::eLINK_FORCE);
		CHECK(w.applyArticulationCache(tree,c,btPhysXArticulationCacheFlag::eLINK_FORCE).isOk());
	}
	double peak=0;
	for (int i=0; i<7; ++i)
	{
		if (i==2)
		{
			if (turn)
			{
				ref->clearForce(PxForceMode::eACCELERATION);
				CHECK(api.clearForce(target,Mode::eACCELERATION).isOk());
			}
			else
			{
				ref->clearTorque();
				CHECK(api.clearTorque(target).isOk());
			}
		}
		if (i==3)
		{
			ref->setRigidBodyFlag(PxRigidBodyFlag::eRETAIN_ACCELERATIONS,false);
			CHECK(api.setRetainAccelerations(target,false).isOk());
		}
		if (i==5 && impulse)
		{
			ref->setForceAndTorque(toPx(axis),toPx(axis),pim);
			ref->clearTorque(PxForceMode::eIMPULSE);
			ref->clearForce(PxForceMode::eVELOCITY_CHANGE);
			CHECK(api.setForceAndTorque(target,axis,axis,im).isOk());
			CHECK(api.clearTorque(target,Mode::eIMPULSE).isOk() && api.clearForce(target,Mode::eVELOCITY_CHANGE).isOk());
		}
		sdk.m_scene->simulate(h);
		CHECK(sdk.m_scene->fetchResults(true) && w.stepSimulation(h,0)==1 && w.getArticulationStatus().isOk());
		const auto linear=isLink ? tree.getLinkState(1)->m_linearVelocity : body.getLinearVelocity();
		const auto angular=isLink ? tree.getLinkState(1)->m_angularVelocity : body.getAngularVelocity();
		const auto& pose=isLink ? tree.getLinkState(1)->m_actorWorld : body.getCenterOfMassTransform();
		peak=std::max(peak,error(linear,ref->getLinearVelocity()));
		peak=std::max(peak,error(angular,ref->getAngularVelocity()));
		peak=std::max(peak,error(pose.getOrigin(),ref->getGlobalPose().p));
		std::cout<<name<<" step="<<i<<" v="<<linear.x()<<"/"<<ref->getLinearVelocity().x
			<<" w="<<angular.x()<<"/"<<ref->getAngularVelocity().x<<'\n';
	}
	if (isLink) CHECK(w.removeArticulation(tree).isOk());
	else w.removeRigidBody(&body);
	std::cout<<"max_error="<<peak<<'\n';
	CHECK(peak<kTolerance);
	return true;
}

bool nativeDisable(const std::string& name)
{
	using namespace ArticulationHybridFixture;
	const bool kin=name=="disabled_kinematic";
	const bool stat=name=="disabled_static";
	const bool joined=stat || name=="disabled_joint";
	const float h=1.f/128;
	const btVector3 X(1,0,0), one(1,1,1);
	const btTransform I=btTransform::getIdentity();
	btPhysXArticulationTgsInput input;
	Sdk sdk;
	CHECK(sdk.initialize(true,&input));
	auto& physics=*sdk.m_physics;
	auto& scene=*sdk.m_scene;
	PxRigidDynamic* dynamic=stat ? nullptr : physics.createRigidDynamic(PxTransform(PxIdentity));
	PxRigidActor* actor=stat ? static_cast<PxRigidActor*>(physics.createRigidStatic(PxTransform(PxIdentity))) : dynamic;
	CHECK(actor);
	if (kin) dynamic->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC,true);
	scene.addActor(*actor);
	btSphereShape shape(btScalar(.2));
	btRigidBody b(stat || kin ? 0 : 1,0,&shape,one), partner(1,0,&shape,one);
	if (kin) b.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
	Scene local;
	auto& w=local.m_world;
	auto& api=w.getConstraintLifecycle();
	w.addRigidBody(&b,1,0);
	btPhysXFixedConstraint joint(b,partner,I,I);
	PxFixedJoint* constraint=nullptr;
	PxRigidDynamic* other=nullptr;
	if (joined)
	{
		other=physics.createRigidDynamic(PxTransform(PxIdentity));
		CHECK(other);
		scene.addActor(*other);
		constraint=PxFixedJointCreate(physics,actor,PxTransform(PxIdentity),other,PxTransform(PxIdentity));
		CHECK(constraint && constraint->getConstraint()->getScene()==&scene);
		w.addRigidBody(&partner,1,0);
		CHECK(w.addTgsConstraint(joint).isOk() && api.isConstraintInSimulation(joint));
	}
	const btTransform goal(btQuaternion::getIdentity(),X);
	if (kin)
	{
		dynamic->setKinematicTarget(toPx(goal));
		CHECK(b.setPhysXKinematicTarget(goal));
	}
	else if (dynamic)
	{
		dynamic->setLinearVelocity(toPx(X));
		dynamic->setAngularVelocity(toPx(2*X));
		dynamic->setRigidBodyFlag(PxRigidBodyFlag::eRETAIN_ACCELERATIONS,true);
		dynamic->addForce(toPx(10*X));
		dynamic->addTorque(toPx(X),PxForceMode::eIMPULSE);
		CHECK(b.setPhysXRuntimeSettings(btPhysXRuntimeSettings()) && b.setPhysXVelocities(X,2*X));
		CHECK(api.setRetainAccelerations(b,true).isOk() && api.addForce(b,10*X).isOk());
		CHECK(api.addTorque(b,X,btPhysXForceMode::eIMPULSE).isOk());
	}
	actor->setActorFlag(PxActorFlag::eDISABLE_SIMULATION,true);
	CHECK(api.setSimulationDisabled(b,true).isOk());
	CHECK(actor->getScene()==&scene && actor->getActorFlags().isSet(PxActorFlag::eDISABLE_SIMULATION));
	if (dynamic)
	{
		CHECK(dynamic->getLinearVelocity().isZero() && dynamic->getAngularVelocity().isZero());
		CHECK(b.getLinearVelocity().isZero() && b.getAngularVelocity().isZero());
		CHECK(!dynamic->getWakeCounter() && dynamic->isSleeping() && !b.isActive());
	}
	if (joined)
	{
		CHECK(!constraint->getConstraint()->getScene() && !api.isConstraintInSimulation(joint));
		other->setLinearVelocity(toPx(X));
		partner.setLinearVelocity(X);
	}
	double peak=0;
	for (int i=0; i<5; ++i)
	{
		if (i==2)
		{
			actor->setActorFlag(PxActorFlag::eDISABLE_SIMULATION,false);
			CHECK(api.setSimulationDisabled(b,false).isOk());
			if (joined)
			{
				CHECK(constraint->getConstraint()->getScene()==&scene && api.isConstraintInSimulation(joint));
				other->setGlobalPose(PxTransform(PxIdentity));
				setRigidPose(partner,kZero);
			}
			if (kin)
			{
				PxTransform px;
				btTransform localTarget;
				CHECK(!dynamic->getKinematicTarget(px) && !b.getPhysXKinematicTarget(localTarget));
			}
			else if (dynamic)
			{
				dynamic->wakeUp();
				CHECK(b.wakeUpPhysX());
			}
		}
		if (kin && i==3)
		{
			dynamic->setKinematicTarget(toPx(goal));
			CHECK(b.setPhysXKinematicTarget(goal));
		}
		scene.simulate(h);
		CHECK(scene.fetchResults(true) && w.stepSimulation(h,0)==1 && w.getArticulationStatus().isOk());
		peak=std::max(peak,error(b.getCenterOfMassPosition(),actor->getGlobalPose().p));
		if (dynamic) peak=std::max(peak,error(b.getLinearVelocity(),dynamic->getLinearVelocity()));
		if (joined)
		{
			CHECK((w.getPreparedRigidJointRowCount()>0)==(i>=2));
			peak=std::max(peak,error(partner.getLinearVelocity(),other->getLinearVelocity()));
		}
	}
	if (constraint)
	{
		constraint->release();
		w.removeConstraint(&joint);
		w.removeRigidBody(&partner);
	}
	w.removeRigidBody(&b);
	std::cout<<name<<" max_error="<<peak<<'\n';
	CHECK(peak<kTolerance);
	return true;
}
