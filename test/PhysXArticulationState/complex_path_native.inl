// Build independent SDK bodies and shapes from the shared SI inputs.
struct NativeProbes
{
	PxRigidDynamic* freeBody=nullptr;
	PxRigidStatic* walls[2]={nullptr,nullptr};
	~NativeProbes()
	{
		if (freeBody) freeBody->release();
		for (auto* wall:walls) if (wall) wall->release();
	}
	bool add(Sdk& sdk,const ThreePath::Spec& s,ThreeReports& events,const std::vector<PxArticulationLink*>& links)
	{
		if (!s.probes) return true;
		auto& px=*sdk.m_physics;
		auto& scene=*sdk.m_scene;
		CHECK((scene.getFlags() & PxSceneFlag::eENABLE_CCD) && scene.getCCDMaxPasses()==PxU32(s.passes));
		auto* mat=px.createMaterial(0,0,s.probes==1 ? 1.f : 0.f);
		CHECK(mat);
		auto attach=[&](PxRigidActor& actor,const PxGeometry& geometry,unsigned group,unsigned mask)
		{
			PxShape* shape=px.createShape(geometry,*mat,true);
			CHECK(shape);
			shape->setSimulationFilterData(PxFilterData(group,mask,0,0));
			const bool ok=actor.attachShape(*shape);
			shape->release();
			return ok;
		};
		for (int i=0;i<(s.probes==1?2:1);++i)
		{
			walls[i]=px.createRigidStatic(PxTransform(PxVec3(i?-2.5f:0.f,4,0)));
			CHECK(walls[i] && attach(*walls[i],PxBoxGeometry(.125f,4,1),32,16));
			scene.addActor(*walls[i]);
		}
		for (int i=0;i<s.probes;++i)
		{
			if (s.probes==1)
			{
				freeBody=px.createRigidDynamic(PxTransform(toPx(s.probeStart(0))));
				CHECK(freeBody);
				freeBody->setMass(1);
				freeBody->setSolverIterationCounts(s.positions,s.velocities);
				freeBody->setMassSpaceInertiaTensor(PxVec3(1));
				freeBody->setLinearDamping(0);
				freeBody->setAngularDamping(0);
				freeBody->setSleepThreshold(0);
				freeBody->setLinearVelocity(PxVec3(float(s.probeSpeed()),0,0));
				events.probes[i]=freeBody;
			}
			else events.probes[i]=links[2+i];
			auto& moving=*events.probes[i];
			CHECK(attach(moving,PxSphereGeometry(.125f),16,32));
			moving.setRigidBodyFlag(PxRigidBodyFlag::eENABLE_CCD,true);
			CHECK(moving.getRigidBodyFlags()&PxRigidBodyFlag::eENABLE_CCD);
			if (freeBody) scene.addActor(*freeBody);
		}
		mat->release();
		return true;
	}
};
