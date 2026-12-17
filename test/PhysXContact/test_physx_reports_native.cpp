#include "geometry_native_fixture.h"
#include "report_fixture.h"

namespace
{
using namespace physx;
static_assert(sizeof(PxContactPair)==72 && sizeof(PxContactPairVelocity)==52 &&
	sizeof(PxContactPairPose)==60 && sizeof(PxContactPairIndex)==4,"review pinned CPU contact report layout");
const ReportCase* trial;
PxFilterFlags filterReports(PxFilterObjectAttributes a,PxFilterData fd0,PxFilterObjectAttributes b,PxFilterData fd1,
	PxPairFlags& flags,const void*,PxU32)
{
	if (PxFilterObjectIsTrigger(a) || PxFilterObjectIsTrigger(b))
	{
		flags=PxPairFlag::eTRIGGER_DEFAULT;
		return PxFilterFlag::eDEFAULT;
	}
	flags=PxPairFlag::eCONTACT_DEFAULT;
	if (trial->extras&BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY) flags|=PxPairFlag::ePRE_SOLVER_VELOCITY;
	if (trial->extras&BT_PHYSX_SCENE_POST_SOLVER_VELOCITY) flags|=PxPairFlag::ePOST_SOLVER_VELOCITY;
	if (trial->extras&BT_PHYSX_SCENE_CONTACT_EVENT_POSE) flags|=PxPairFlag::eCONTACT_EVENT_POSE;
	if (trial->mode!="ccd_only" && trial->mode!="ccd_retouch")
		flags|=PxPairFlag::eNOTIFY_TOUCH_FOUND|PxPairFlag::eNOTIFY_TOUCH_PERSISTS|PxPairFlag::eNOTIFY_TOUCH_LOST;
	if (trial->mode!="off_points") flags|=PxPairFlag::eNOTIFY_CONTACT_POINTS;
	if (trial->mode=="nonsolving" || trial->mode=="ccd_report" || trial->compound || trial->mode=="independent") flags.clear(PxPairFlag::eSOLVE_CONTACT);
	if (trial->mode=="ccd_ignore") flags|=PxPairFlag::eMODIFY_CONTACTS;
	if (trial->sweep && !(trial->mode=="before_unflagged" && fd0.word0 && fd1.word0))
	{
		flags|=PxPairFlag::eDETECT_CCD_CONTACT;
		if (trial->mode!="ccd_found") flags|=PxPairFlag::eNOTIFY_TOUCH_CCD;
	}
	return PxFilterFlag::eDEFAULT;
}

struct NativeTrace : Trace, PxSimulationEventCallback, PxCCDContactModifyCallback
{
	PxRigidDynamic* moving=nullptr;
	void onContact(const PxContactPairHeader& h,const PxContactPair* pairs,PxU32 n) override
	{
		order+='C';
		batches.emplace_back();
		auto& b=batches.back();
		const int side=h.actors[0]==moving?0:1;
		if (h.flags & (PxContactPairHeaderFlag::eREMOVED_ACTOR_0 | PxContactPairHeaderFlag::eREMOVED_ACTOR_1)) ++removed;
		for (PxU32 i=0;i<n;++i)
		{
			const auto& e=pairs[i];
			if (e.events&PxPairFlag::eNOTIFY_TOUCH_FOUND) b.flags+='F';
			if (e.events&PxPairFlag::eNOTIFY_TOUCH_PERSISTS) b.flags+='P';
			if (e.events&PxPairFlag::eNOTIFY_TOUCH_LOST) b.flags+='L';
			if (e.events&PxPairFlag::eNOTIFY_TOUCH_CCD) b.flags+='X';
			b.flags+='.';
			if (e.flags&PxContactPairFlag::eACTOR_PAIR_HAS_FIRST_TOUCH) ++first;
			if (e.flags&PxContactPairFlag::eACTOR_PAIR_LOST_TOUCH) ++last;
			PxContactPairPoint points[64];
			if (e.contactCount)
			{
				const int count=e.extractContacts(points,64);
				b.points+=count;
				for (int k=0;k<count;++k) b.impulse+=points[k].impulse.magnitude();
			}
		}
		if (!h.extraDataStreamSize) return;
		PxContactPairExtraDataIterator it(h.extraDataStream,h.extraDataStreamSize);
		while (it.nextItemSet())
		{
			ok &= bool(it.preSolverVelocity)==bool(trial->extras&BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY) &&
				bool(it.postSolverVelocity)==bool(trial->extras&BT_PHYSX_SCENE_POST_SOLVER_VELOCITY) &&
				bool(it.eventPose)==bool(trial->extras&BT_PHYSX_SCENE_CONTACT_EVENT_POSE);
			b.samples.push_back({int(it.contactPairIndex),it.preSolverVelocity?it.preSolverVelocity->linearVelocity[side].x:0,
				it.postSolverVelocity?it.postSolverVelocity->linearVelocity[side].x:0,it.eventPose?it.eventPose->globalPose[side].p.x:0});
		}
	}
	void onCCDContactModify(PxContactModifyPair* pairs,PxU32 n) override
	{
		for (PxU32 i=0;i<n;++i) pairs[i].contacts.ignore(0);
	}
	void onTrigger(PxTriggerPair*,PxU32 count) override { order+='T'; triggerCount+=int(count); }
	void onConstraintBreak(PxConstraintInfo* data,PxU32 n) override
	{
		order+='B';
		breaks+=int(n);
		ok &= n==1 && data->externalReference && (data->constraint->getFlags() & PxConstraintFlag::eBROKEN);
	}
	void onWake(PxActor** e,PxU32 n) override { order+='W'; ok &= n==1 && e[0]==moving; }
	void onSleep(PxActor**,PxU32) override { order+='S'; }
	void onAdvance(const PxRigidBody* const* actors,const PxTransform* poses,const PxU32 n) override
	{
		order+='A';
		ok &= n==1 && actors[0]==moving;
		advanceX=poses[0].p.x;
	}
};

bool nativeRun(PxFoundation& foundation,const ReportCase& cfg,NativeTrace& report)
{
	trial=&cfg;
	const auto settings=cfg.settings();
	CpuScene sdk;
	const float offset=cfg.mode=="actor_frame"?.1f:0.f;
	CHECK(sdk.open(foundation,PxVec3(float(cfg.x)-offset,0,0),PxVec3(cfg.speed,0,0),settings.m_narrowPhase,
		&report,filterReports,&settings,&report));
	report.moving=sdk.moving;
	CHECK(sdk.scene->getContactReportStreamBufferSize()==cfg.bytes);
	if (cfg.previews)
	{
		sdk.moving->setActorFlag(PxActorFlag::eSEND_SLEEP_NOTIFIES,true);
		sdk.moving->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_POSE_INTEGRATION_PREVIEW,true);
	}
	if (offset) sdk.moving->setCMassLocalPose(PxTransform(PxVec3(offset,0,0)));
	if (cfg.sweep) sdk.moving->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_CCD,true);
	if (cfg.mode=="triple" || cfg.mode=="ccd_retouch" || cfg.mode=="ccd_free") sdk.material->setRestitution(1);
	const PxSphereGeometry sphere(.2f);
	const PxBoxGeometry wall(.05f,4,4);
	auto attach=[&](PxRigidActor& actor,const PxGeometry& g,const PxVec3& at,bool trigger=false)
	{
		auto* shape=sdk.physics->createShape(g,*sdk.material,true);
		CHECK(shape);
		shape->setLocalPose(PxTransform(at));
		if (g.getType()==PxGeometryType::eSPHERE) shape->setSimulationFilterData(PxFilterData(1,0,0,0));
		if (trigger)
		{
			shape->setFlag(PxShapeFlag::eSIMULATION_SHAPE,false);
			shape->setFlag(PxShapeFlag::eTRIGGER_SHAPE,true);
		}
		const bool ok=actor.attachShape(*shape);
		shape->release();
		return ok;
	};
	CHECK(attach(*sdk.moving,sphere,PxVec3(offset,0,0)));
	sdk.scene->addActor(*sdk.moving);
	if (cfg.compound)
	{
		CHECK(attach(*sdk.fixed,sphere,PxVec3(0,cfg.mode=="handover"?0.f:.12f,0)));
		CHECK(attach(*sdk.fixed,sphere,PxVec3(0,cfg.mode=="handover"?.25f:-.12f,0)));
		if (cfg.third) CHECK(attach(*sdk.fixed,sphere,PxVec3(0)));
	}
	else if (cfg.sweep) { CHECK(attach(*sdk.fixed,wall,PxVec3(0))); }
	else CHECK(attach(*sdk.fixed,sphere,PxVec3(0)));
	sdk.scene->addActor(*sdk.fixed);
	PxRigidStatic* extra=nullptr;
	if (cfg.second || cfg.trigger)
	{
		PxVec3 pos(cfg.x,0,0);
		if (cfg.second) pos=(cfg.mode=="triple" || cfg.mode=="ccd_retouch")?PxVec3(-2,0,0):
			(cfg.mode.find("before_")==0?PxVec3(-1,-.4f,0):PxVec3(cfg.x,.39f,0));
		extra=sdk.physics->createRigidStatic(PxTransform(pos));
		if (cfg.mode=="triple" || cfg.mode=="ccd_retouch") { CHECK(attach(*extra,wall,PxVec3(0))); }
		else CHECK(attach(*extra,sphere,PxVec3(0),cfg.trigger));
		sdk.scene->addActor(*extra);
	}
	PxFixedJoint* joints[2]={};
	PxRigidDynamic* bodies[2]={};
	for (int i=0;i<cfg.breaks;++i)
	{
		const PxTransform pose(PxVec3(0,float(6+2*i),0));
		bodies[i]=sdk.physics->createRigidDynamic(pose);
		CHECK(sdk.attach(*bodies[i],PxSphereGeometry(.1f)));
		joints[i]=PxFixedJointCreate(*sdk.physics,bodies[i],PxTransform(PxIdentity),nullptr,pose);
		CHECK(joints[i]);
		joints[i]->setBreakForce(1,PX_MAX_F32);
		bodies[i]->setLinearVelocity(PxVec3(float(2+i),0,0));
	}
	for (int i=0;i<cfg.steps;++i)
	{
		if (i && (cfg.mode=="lost" || cfg.mode=="trigger" || cfg.mode=="ccd_lost")) sdk.moving->setGlobalPose(PxTransform(PxVec3(-5,0,0)));
		if (i && cfg.mode=="removed") sdk.scene->removeActor(*sdk.fixed);
		if (i && cfg.mode=="handover") sdk.moving->setGlobalPose(PxTransform(PxVec3(cfg.x,.25f,0)));
		sdk.scene->simulate(float(dt));
		CHECK(sdk.scene->fetchResults(true));
		report.order+='|';
	}
	for (int i=0;i<cfg.breaks;++i) { joints[i]->release(); bodies[i]->release(); }
	if (extra) extra->release();
	report.canonical();
	return report.ok;
}

bool compare(PxFoundation& foundation,const std::string& mode)
{
	NativeTrace sdk;
	Reporter local(mode);
	const bool native=nativeRun(foundation,local.trial,sdk);
	const bool project=drive<CcdWorld>(local);
	std::cout<<mode<<" sdk "<<sdk.dump()<<"\nproject "<<local.dump()<<std::endl;
	CHECK(native && project);
	if (local.trial.previews) { std::cout<<"preview="<<local.advanceX<<"/"<<sdk.advanceX<<'\n'; CHECK(near(local.advanceX,sdk.advanceX)); }
	CHECK(local.order==sdk.order && local.breaks==sdk.breaks && local.triggerCount==sdk.triggerCount);
	CHECK(local.batches.size()==sdk.batches.size() && local.removed==sdk.removed && local.first==sdk.first && local.last==sdk.last);
	for (size_t i=0;i<sdk.batches.size();++i)
	{
		const auto& a=local.batches[i];
		const auto& b=sdk.batches[i];
		CHECK(a.flags==b.flags && a.points==b.points && a.samples.size()==b.samples.size());
		CHECK(btFabs(a.impulse-b.impulse)<btScalar(.002));
		for (size_t j=0;j<a.samples.size();++j)
		{
			const auto& x=a.samples[j];
			const auto& y=b.samples[j];
			CHECK(x.index==y.index && near(x.before,y.before) && near(x.after,y.after) && near(x.x,y.x));
		}
	}
	return true;
}
}

int main(int argc,char** argv)
{
	if (argc!=2) return 2;
	PxDefaultAllocator allocator;
	NativeErrors errors;
	auto* foundation=PxCreateFoundation(PX_PHYSICS_VERSION,allocator,errors);
	if (!foundation) return 3;
	const bool ok=compare(*foundation,argv[1]);
	foundation->release();
	return ok && !errors.failed?0:1;
}
