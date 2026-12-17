#include "geometry_native_fixture.h"
#include "cpu_scene_fixture.h"

namespace
{
using namespace physx;
bool blockOracle(CpuScene& sdk,const std::string& mode,SampleCPU& out)
{
	const bool fixed=mode=="fixed_lanes" || mode=="residual_joint";
	const bool box=mode=="avg" || mode=="no_avg";
	const int n=(mode=="lanes" || mode=="fixed_lanes")?4:1;
	std::vector<PxRigidActor*> actors;
	std::vector<PxFixedJoint*> joints;
	PxRigidDynamic* first=nullptr;
	for (int i=0;i<n;++i)
	{
		const PxTransform start(PxVec3(-.4f,2.f*i,0));
		auto* a=sdk.physics->createRigidDynamic(start);
		actors.push_back(a);
		if (!i) first=a;
		a->setSolverIterationCounts(1,1);
		a->setMass(1);
		a->setMassSpaceInertiaTensor(PxVec3(1));
		a->setAngularDamping(0);
		CHECK(box?sdk.attach(*a,PxBoxGeometry(.2f,.2f,.2f)):sdk.attach(*a,PxSphereGeometry(.2f)));
		a->setLinearVelocity(PxVec3(float(i+1),0,0));
		if (fixed)
		{
			joints.push_back(PxFixedJointCreate(*sdk.physics,a,PxTransform(PxIdentity),nullptr,start));
			CHECK(joints.back());
		}
		else
		{
			auto* b=sdk.physics->createRigidStatic(PxTransform(PxVec3(0,2.f*i,0)));
			actors.push_back(b);
			CHECK(box?sdk.attach(*b,PxBoxGeometry(.2f,.2f,.2f)):sdk.attach(*b,PxSphereGeometry(.2f)));
		}
	}
	sdk.scene->simulate(float(dt));
	CHECK(sdk.scene->fetchResults(true));
	out.x=first->getGlobalPose().p.x;
	out.y=first->getGlobalPose().p.y;
	out.vx=first->getLinearVelocity().x;
	out.vy=first->getLinearVelocity().y;
	out.w=first->getAngularVelocity().z;
	out.ax=first->getLinearAcceleration().x;
	out.ay=first->getLinearAcceleration().y;
	out.alpha=first->getAngularAcceleration().z;
	PxU32 size=0;
	sdk.scene->getActiveActors(size);
	out.active=int(size);
	for (auto* j:joints) j->release();
	for (auto* b:actors) b->release();
	return true;
}

bool linkOracle(CpuScene& sdk,const std::string& mode,SampleCPU& out)
{
	auto* art=sdk.physics->createArticulationReducedCoordinate();
	CHECK(art);
	art->setArticulationFlag(PxArticulationFlag::eFIX_BASE,true);
	art->setSolverIterationCounts(2,1);
	auto* root=art->createLink(nullptr,PxTransform(PxIdentity));
	auto* child=art->createLink(root,PxTransform(PxIdentity));
	for (auto* link:{root,child})
	{
		link->setMass(1);
		link->setMassSpaceInertiaTensor(PxVec3(1));
		link->setLinearDamping(0);
		link->setAngularDamping(0);
	}
	const auto x=PxArticulationAxis::eX;
	auto* joint=child->getInboundJoint();
	joint->setJointType(PxArticulationJointType::ePRISMATIC);
	joint->setMotion(x,PxArticulationMotion::eFREE);
	joint->setFrictionCoefficient(0);
	joint->setMaxJointVelocity(x,mode=="link_limit"?.05f:100.f);
	joint->setDriveParams(x,PxArticulationDrive(0,80,1000,PxArticulationDriveType::eFORCE));
	joint->setDriveVelocity(x,3);
	auto* shape=sdk.physics->createShape(PxSphereGeometry(.2f),*sdk.material,true);
	CHECK(child->attachShape(*shape));
	shape->release();
	sdk.scene->addArticulation(*art);
	const bool fixed=mode.find("link_static")==0;
	auto* actor=fixed?static_cast<PxRigidActor*>(sdk.fixed):static_cast<PxRigidActor*>(sdk.moving);
	actor->setGlobalPose(PxTransform(PxVec3(.4f,0,0)));
	CHECK(sdk.attach(*actor,PxSphereGeometry(.2f)));
	sdk.scene->simulate(float(dt));
	CHECK(sdk.scene->fetchResults(true));
	out.ax=child->getLinearAcceleration().x;
	out.alpha=child->getAngularAcceleration().z;
	out.x=joint->getJointPosition(x);
	out.vx=joint->getJointVelocity(x);
	out.y=actor->getGlobalPose().p.x;
	out.vy=fixed?0:sdk.moving->getLinearVelocity().x;
	art->release();
	return true;
}
void sampleResidual(PxScene& scene,SampleCPU& out)
{
	const auto e=scene.getSolverResidual();
	out.rms=e.positionIterationResidual.rmsResidual;
	out.peak=e.positionIterationResidual.maxResidual;
	out.vrms=e.velocityIterationResidual.rmsResidual;
	out.vpeak=e.velocityIterationResidual.maxResidual;
}
bool isBlock(const std::string& m)
{
	return m=="avg" || m=="no_avg" || m=="lanes" || m=="fixed_lanes" || m=="residual_joint";
}
bool oracle(PxFoundation& base,const std::string& mode,bool contact,SampleCPU& out)
{
	CpuScene sdk;
	auto cfg=policy(mode);
	const bool outside=mode=="mbp_out" || mode=="mbp_empty";
	const bool two=mode=="batch" || mode=="split" || mode=="batch_zero_velocity";
	const PxVec3 start(contact?-.4f:0.f,outside?6.f:0.f,0.f);
	CHECK(sdk.open(base,start,PxVec3(contact?4.f:mode=="damped"?1.f:0.f,0,0),btPhysXNarrowPhaseOptions()));
	sdk.scene->release();
	sdk.scene=nullptr;
	PxSceneDesc d(sdk.physics->getTolerancesScale());
	d.cpuDispatcher=sdk.dispatcher;
	d.filterShader=allowContacts;
	d.solverType=PxSolverType::eTGS;
	const bool tree=mode.find("link")==0;
	d.gravity=PxVec3(0,contact || tree || isBlock(mode)?0.f:-8.f,0);
	if (mode=="avg") d.flags|=PxSceneFlag::eENABLE_AVERAGE_POINT;
	if (cfg.m_solveArticulationContactLast) d.flags|=PxSceneFlag::eSOLVE_ARTICULATION_CONTACT_LAST;
	d.solverBatchSize=cfg.m_solverBatchSize;
	d.solverArticulationBatchSize=cfg.m_solverArticulationBatchSize;
	const PxBroadPhaseType::Enum types[]={PxBroadPhaseType::eABP,PxBroadPhaseType::ePABP,PxBroadPhaseType::eSAP,PxBroadPhaseType::eMBP};
	d.broadPhaseType=types[cfg.m_broadPhase];
	d.flags|=PxSceneFlag::eENABLE_ACTIVE_ACTORS|PxSceneFlag::eENABLE_SOLVER_RESIDUAL_REPORTING;
	if (cfg.m_externalForcesEveryIteration) d.flags|=PxSceneFlag::eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS;
	if (cfg.m_enableBodyAccelerations) d.flags|=PxSceneFlag::eENABLE_BODY_ACCELERATIONS;
	if (cfg.m_enhancedDeterminism) d.flags|=PxSceneFlag::eENABLE_ENHANCED_DETERMINISM;
	sdk.scene=sdk.physics->createScene(d);
	CHECK(sdk.scene && sdk.scene->getSolverType()==PxSolverType::eTGS);
	if (!cfg.m_regions.empty())
	{
		PxBroadPhaseRegion region;
		region.mBounds=PxBounds3(PxVec3(-2),PxVec3(2));
		region.mUserData=nullptr;
		CHECK(sdk.scene->addBroadPhaseRegion(region)!=PX_MAX_U32);
	}
	if (tree || isBlock(mode))
	{
		CHECK(tree ? linkOracle(sdk,mode,out) : blockOracle(sdk,mode,out));
		sampleResidual(*sdk.scene,out);
		return true;
	}
	auto& a=*sdk.moving;
	a.setSolverIterationCounts(contact?(mode=="residual"?1:4):2,mode=="batch_zero_velocity"?0:1);
	if (mode=="locked") a.setRigidDynamicLockFlag(PxRigidDynamicLockFlag::eLOCK_LINEAR_X,true);
	if (mode=="damped") a.setLinearDamping(.5f);
	const PxSphereGeometry sphere(.2f);
	if (mode=="before_insert") a.setLinearVelocity(PxVec3(1,0,0));
	CHECK(sdk.attach(a,sphere));
	// Match the project fixture: velocity is assigned after scene insertion.
	if (mode!="before_insert") a.setLinearVelocity(PxVec3(contact?4.f:mode=="damped"?1.f:0.f,0,0));
	if (contact)
	{
		sdk.fixed->setGlobalPose(PxTransform(PxVec3(0,outside?6.f:0.f,0)));
		CHECK(sdk.attach(*sdk.fixed,sphere));
	}
	else
	{
		a.addForce(PxVec3(4,0,0));
		if (mode=="torque") a.addTorque(PxVec3(0,0,2));
	}
	PxRigidDynamic* b=nullptr;
	if (two)
	{
		b=sdk.physics->createRigidDynamic(PxTransform(PxVec3(5,0,0)));
		b->setSolverIterationCounts(8,2);
		CHECK(sdk.attach(*b,sphere));
	}
	sdk.scene->simulate(float(dt));
	CHECK(sdk.scene->fetchResults(true));
	out.x=a.getGlobalPose().p.x; out.y=a.getGlobalPose().p.y;
	out.vx=a.getLinearVelocity().x; out.vy=a.getLinearVelocity().y;
	out.w=a.getAngularVelocity().z;
	out.ax=a.getLinearAcceleration().x; out.ay=a.getLinearAcceleration().y;
	out.alpha=a.getAngularAcceleration().z;
	PxU32 n=0;
	sdk.scene->getActiveActors(n);
	out.active=int(n);
	const auto residual=sdk.scene->getSolverResidual();
	out.rms=residual.positionIterationResidual.rmsResidual;
	out.peak=residual.positionIterationResidual.maxResidual;
	out.vrms=residual.velocityIterationResidual.rmsResidual;
	out.vpeak=residual.velocityIterationResidual.maxResidual;
	if (b) b->release();
	return true;
}
bool compareCpu(PxFoundation& foundation,const std::string& mode)
{
	const bool contact=mode=="pabp" || mode=="abp" || mode=="sap" || mode=="residual" || mode.find("mbp")==0;
	SampleCPU sdk,a,b;
	CHECK(oracle(foundation,mode,contact,sdk));
	sdk.print(mode+" sdk");
	if (mode.find("link")==0)
	{
		CHECK(treeCase(mode,&a));
		a.print(mode+" project");
		CHECK(near(a.x,sdk.x) && near(a.y,sdk.y) && near(a.vx,sdk.vx) && near(a.vy,sdk.vy));
		CHECK(near(a.ax,sdk.ax) && near(a.alpha,sdk.alpha));
		CHECK(near(a.rms,sdk.rms) && near(a.peak,sdk.peak) && near(a.vrms,sdk.vrms) && near(a.vpeak,sdk.vpeak));
		return true;
	}
	if (isBlock(mode))
	{
		CHECK(multiCpu<CcdWorld>(mode,a) && multiCpu<CcdTreeWorld>(mode,b));
	}
	else
	{
		CHECK(contact?contactCpu<CcdWorld>(mode,a):fall<CcdWorld>(mode,a));
		CHECK(contact?contactCpu<CcdTreeWorld>(mode,b):fall<CcdTreeWorld>(mode,b));
	}
	for (auto* p:{&a,&b})
	{
		CHECK(near(p->x,sdk.x) && near(p->y,sdk.y));
		CHECK(near(p->vx,sdk.vx) && near(p->vy,sdk.vy) && near(p->w,sdk.w));
		CHECK(near(p->ax,sdk.ax) && near(p->ay,sdk.ay) && near(p->alpha,sdk.alpha));
		CHECK(p->active==sdk.active);
		CHECK(btFabs(p->rms-sdk.rms)<btScalar(.002) && btFabs(p->peak-sdk.peak)<btScalar(.002));
		CHECK(btFabs(p->vrms-sdk.vrms)<btScalar(.002) && btFabs(p->vpeak-sdk.vpeak)<btScalar(.002));
	}
	return true;
}
}
int main(int argc,char** argv)
{
	if (argc!=2) return 2;
	PxDefaultAllocator allocator;
	NativeErrors errors;
	auto* base=PxCreateFoundation(PX_PHYSICS_VERSION,allocator,errors);
	if (!base) return 3;
	const bool ok=compareCpu(*base,argv[1]);
	base->release();
	return ok && !errors.failed?0:1;
}
