// This adapter uses the SDK's own PxScene, constraints, contacts and integration.
// Only immutable inputs and the output schema cross the two implementations.
PxFilterFlags threeFilter(PxFilterObjectAttributes,PxFilterData a,PxFilterObjectAttributes,PxFilterData b,
	PxPairFlags& flags,const void*,PxU32)
{
	if (!(a.word0 & b.word1) || !(b.word0 & a.word1)) return PxFilterFlag::eSUPPRESS;
	flags=PxPairFlag::eCONTACT_DEFAULT|PxPairFlag::eNOTIFY_TOUCH_FOUND|
		PxPairFlag::eNOTIFY_TOUCH_PERSISTS|PxPairFlag::eNOTIFY_CONTACT_POINTS;
	if ((a.word0|b.word0)&16)
		flags|=PxPairFlag::eDETECT_CCD_CONTACT|PxPairFlag::eNOTIFY_TOUCH_CCD;
	return PxFilterFlag::eDEFAULT;
}

struct ThreeReports : PxSimulationEventCallback
{
	ThreePath::Sample* sample=nullptr;
	PxRigidActor* wall=nullptr;
	PxRigidActor* tip=nullptr;
	PxRigidBody* probes[2]={nullptr,nullptr};
	bool valid=true;
	void onContact(const PxContactPairHeader& h,const PxContactPair* pairs,PxU32 n) override
	{
		if (!sample) { valid=false; return; }
		for (int slot=0;slot<2;++slot)
			if (probes[slot] && (h.actors[0]==probes[slot] || h.actors[1]==probes[slot]))
			{
				auto& p=sample->probe[slot];
				for (PxU32 i=0;i<n;++i)
				{
					if (!(pairs[i].events & PxPairFlag::eNOTIFY_TOUCH_CCD)) continue;
					PxContactPairPoint points[8];
					const PxU32 count=pairs[i].extractContacts(points,8);
					if (count!=pairs[i].contactCount) valid=false;
					for (PxU32 j=0;j<count;++j)
					{
						const double impulse=points[j].impulse.magnitude();
						if (impulse>1e-6) ++p.hits;
						p.impulse+=impulse;
					}
				}
				return;
			}
		const bool end=h.actors[0]==wall || h.actors[1]==wall;
		const bool link=h.actors[0]==tip || h.actors[1]==tip;
		if (!sample || end==link) { valid=false; return; }
		for (PxU32 i=0;i<n;++i)
		{
			PxContactPairPoint points[4];
			const PxU32 count=pairs[i].extractContacts(points,4);
			if (count!=pairs[i].contactCount) valid=false;
			for (PxU32 k=0;k<count;++k)
			{
				const double impulse=points[k].impulse.magnitude();
				if (end) { sample->normal+=impulse; ++sample->points; }
				else { sample->linkNormal+=impulse; ++sample->linkPoints; }
			}
		}
	}
	void onTrigger(PxTriggerPair*,PxU32) override { valid=false; }
	void onConstraintBreak(PxConstraintInfo*,PxU32) override { valid=false; }
	void onWake(PxActor**,PxU32) override {}
	void onSleep(PxActor**,PxU32) override {}
	void onAdvance(const PxRigidBody* const*,const PxTransform*,const PxU32) override {}
};

PxJoint* threeFamily(PxPhysics& px,const ThreePath::Spec& s,PxRigidActor* a,PxRigidActor* b)
{
	const auto f=toPx(s.first),g=toPx(s.second);
	if (s.kind=="fixed") return PxFixedJointCreate(px,a,f,b,g);
	if (s.kind=="prismatic") return PxPrismaticJointCreate(px,a,f,b,g);
	if (s.kind=="revolute") return PxRevoluteJointCreate(px,a,f,b,g);
	if (s.kind=="spherical") return PxSphericalJointCreate(px,a,f,b,g);
	if (s.kind=="d6") return PxD6JointCreate(px,a,f,b,g);
	if (s.kind!="distance") return nullptr;
	auto* d=PxDistanceJointCreate(px,a,f,b,g);
	if (d)
	{
		d->setMaxDistance(f.p.x);
		d->setTolerance(0);
		d->setDistanceJointFlag(PxDistanceJointFlag::eMAX_DISTANCE_ENABLED,true);
	}
	return d;
}

#include "complex_path_native.inl"

bool threeOracle(const ThreePath::Spec& s,ThreePath::Trace& out)
{
	ThreeReports events;
	SceneOverrides options;
	options.filter=threeFilter;
	options.ccdPasses=s.passes;
	options.events=&events;
	options.pcm=s.name!="legacy";
	options.contactLast=s.name=="pair_last";
	Sdk sdk;
	std::vector<PxArticulationLink*> links;
	CHECK(setupTree(sdk,s.initial,s.links,links,&s.input,false,true,&options));
	auto& px=*sdk.m_physics;
	auto& scene=*sdk.m_scene;
	CHECK(scene.getSolverType()==PxSolverType::eTGS && !(scene.getFlags()&PxSceneFlag::eENABLE_GPU_DYNAMICS));
	CHECK(bool(scene.getFlags()&PxSceneFlag::eENABLE_PCM)==options.pcm);
	CHECK(bool(scene.getFlags()&PxSceneFlag::eSOLVE_ARTICULATION_CONTACT_LAST)==options.contactLast);
	auto* tip=links[s.tip];
	PxArticulationReducedCoordinate* peer=nullptr;
	std::vector<PxArticulationLink*> followers;
	if (s.cross)
	{
		peer=px.createArticulationReducedCoordinate();
		CHECK(peer);
		peer->setArticulationFlag(PxArticulationFlag::eFIX_BASE,true);
		peer->setSleepThreshold(0);
		peer->setSolverIterationCounts(s.positions,s.velocities);
		CHECK(populateLinks(*peer,s.peer,s.links,followers,&s.peerInput,false));
		applyJointState(s.peer,followers,s.peer.getState());
		CHECK(scene.addArticulation(*peer));
		peer->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
	}
	NativeProbes probes;
	CHECK(probes.add(sdk,s,events,links));
	events.tip=tip;
	auto* a=px.createRigidDynamic(PxTransform(toPx(s.start)));
	auto* b=px.createRigidDynamic(PxTransform(toPx(s.start)));
	auto* wall=px.createRigidStatic(PxTransform(toPx(s.wall)));
	events.wall=wall;
	auto* material=px.createMaterial(float(s.friction),float(s.friction),-float(s.stiffness));
	CHECK(a && b && wall && material);
	material->setDamping(float(s.damping));
	material->setFlag(PxMaterialFlag::eCOMPLIANT_ACCELERATION_SPRING,s.name=="soft_accel");
	auto attach=[&](PxRigidActor* actor,unsigned group,unsigned mask) {
		auto* shape=px.createShape(PxSphereGeometry(float(s.radius)),*material,true);
		CHECK(shape);
		shape->setSimulationFilterData(PxFilterData(group,mask,0,0));
		shape->setContactOffset(.02f);
		shape->setTorsionalPatchRadius(float(s.twist));
		shape->setMinTorsionalPatchRadius(float(s.twist));
		const bool attached=actor->attachShape(*shape);
		shape->release();
		return attached;
	};
	if (s.pair) CHECK(attach(tip,1,2));
	CHECK(attach(a,2,s.pair?1:0) && attach(b,4,8) && attach(wall,8,4));
	for (auto* actor : {a,b})
	{
		actor->setMass(float(actor==a?s.massA:s.massB));
		actor->setMassSpaceInertiaTensor(PxVec3(1));
		actor->setLinearDamping(0);
		actor->setAngularDamping(0);
		actor->setSleepThreshold(0);
		actor->setSolverIterationCounts(s.positions,s.velocities);
		scene.addActor(*actor);
	}
	b->setAngularVelocity(toPx(s.spin));
	b->setLinearVelocity(PxVec3(float(s.launch),0,0));
	scene.addActor(*wall);
	const PxTransform id(PxIdentity);
	PxJoint* closure=nullptr;
	auto* follower=s.cross ? followers[1] : s.loop ? links[2] : nullptr;
	if (follower)
	{
		closure=PxSphericalJointCreate(px,tip,id,follower,id);
		CHECK(closure);
	}
	PxJoint* family=nullptr;
	if (!s.pair)
	{
		family=s.rigid ? threeFamily(px,s,a,b) : threeFamily(px,s,tip,a);
		CHECK(family);
	}
	PxJoint* coupling=nullptr;
	if (s.gear)
	{
		auto* g=PxGearJointCreate(px,links[2],id,tip,id);
		CHECK(g && g->setHinges(links[2]->getInboundJoint(),tip->getInboundJoint()));
		g->setGearRatio(float(s.ratio));
		coupling=g;
	}
	if (s.rack)
	{
		auto* g=PxRackAndPinionJointCreate(px,links[2],id,tip,id);
		CHECK(g && g->setJoints(links[2]->getInboundJoint(),tip->getInboundJoint()));
		g->setRatio(float(s.ratio));
		coupling=g;
	}
	PxJoint* bridge=s.rigid ? PxSphericalJointCreate(px,tip,id,a,id) : PxSphericalJointCreate(px,a,id,b,id);
	CHECK(bridge);
	auto vec=[](const PxVec3& v) { return btVector3(v.x,v.y,v.z); };
	auto quat=[](const PxQuat& q) { return btQuaternion(q.x,q.y,q.z,q.w); };
	const float dt=float(s.dt);
	auto impulse=[&](PxJoint* joint,bool rotation) {
		PxVec3 force,torque;
		joint->getConstraint()->getForce(force,torque);
		return (rotation?PxAbs(torque.x):force.magnitude())*dt;
	};
	const int begin=int(out.size());
	if (begin)
	{
		CHECK(s.restart && begin==s.frames/2);
		const auto& saved=out.back();
		auto& cache=*sdk.m_cache;
		for (int i=0;i<s.dofs();++i)
		{
			const PxU32 slot=nativeDofIndex(s.initial,i,links);
			cache.jointPosition[slot]=float(saved.q[i]);
			cache.jointVelocity[slot]=float(saved.qd[i]);
		}
		sdk.m_tree->applyCache(cache,PxArticulationCacheFlag::ePOSITION|PxArticulationCacheFlag::eVELOCITY);
		a->setGlobalPose(toPx(btTransform(saved.ra,saved.a)));
		b->setGlobalPose(toPx(btTransform(saved.rb,saved.b)));
		a->setLinearVelocity(toPx(saved.va)); b->setLinearVelocity(toPx(saved.vb));
		a->setAngularVelocity(toPx(saved.wa)); b->setAngularVelocity(toPx(saved.wb));
	}
	for (int frame=begin;frame<s.frames;++frame)
	{
		ThreePath::Sample f;
		events.sample=&f;
		b->addForce(PxVec3(float(s.load(frame)),0,0));
		if (s.torque(frame)) b->addTorque(PxVec3(s.twist?1.f:0.f,0,s.twist?0.f:1.f)*float(s.torque(frame)));
		scene.simulate(dt);
		CHECK(scene.fetchResults(true) && events.valid);
		events.sample=nullptr;
		auto& cache=*sdk.m_cache;
		sdk.m_tree->copyInternalStateToCache(cache,PxArticulationCacheFlag::eALL);
		for (int d=0;d<s.initial.getDofCount();++d)
		{
			const int slot=int(nativeDofIndex(s.initial,d,links));
			f.q.push_back(cache.jointPosition[slot]);
			f.qd.push_back(cache.jointVelocity[slot]);
		}
		if (peer)
		{
			auto* inbound=follower->getInboundJoint();
			f.q.push_back(inbound->getJointPosition(PxArticulationAxis::eX));
			f.qd.push_back(inbound->getJointVelocity(PxArticulationAxis::eX));
			f.peerResidual=peer->getSolverResidual().positionIterationResidual.rmsResidual;
		}
		if (closure)
		{
			f.closure=impulse(closure,false);
			f.loopGap=(follower->getGlobalPose().p-tip->getGlobalPose().p).magnitude();
		}
		for (int i=0;i<s.probes;++i)
		{
			f.probe[i].x=events.probes[i]->getGlobalPose().p.x;
			f.probe[i].v=events.probes[i]->getLinearVelocity().x;
		}
		f.root=vec(links[0]->getGlobalPose().p);
		f.rootV=vec(links[0]->getLinearVelocity());
		f.tip=vec(tip->getGlobalPose().p);
		f.tipV=vec(tip->getLinearVelocity());
		f.acceleration=tip->getLinearAcceleration().x;
		f.residual=sdk.m_tree->getSolverResidual().positionIterationResidual.rmsResidual;
		f.a=vec(a->getGlobalPose().p); f.b=vec(b->getGlobalPose().p);
		f.va=vec(a->getLinearVelocity()); f.vb=vec(b->getLinearVelocity());
		f.wa=vec(a->getAngularVelocity()); f.wb=vec(b->getAngularVelocity());
		f.ra=quat(a->getGlobalPose().q); f.rb=quat(b->getGlobalPose().q);
		f.bridge=impulse(bridge,false);
		if (family) f.other=impulse(family,false);
		if (coupling) f.coupling=impulse(coupling,true);
		out.push_back(f);
	}
	bridge->release();
	if (closure) closure->release();
	if (peer) peer->release();
	if (coupling) coupling->release();
	if (family) family->release();
	a->release();
	b->release();
	wall->release();
	material->release();
	return true;
}
