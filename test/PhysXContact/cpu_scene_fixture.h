#ifndef BT_TEST_CPU_SCENE_H
#define BT_TEST_CPU_SCENE_H
#include "ccd_fixture.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPoint2PointConstraint.h"
#include <memory>
#include <vector>

namespace
{
btPhysXCpuSceneSettings policy(const std::string& mode)
{
	btPhysXCpuSceneSettings p;
	p.m_enabled=true;
	p.m_enableBodyAccelerations=mode!="disabled_accel" && mode!="link_accel";
	p.m_enableSolverResidualReporting=true;
	p.m_enableActiveActors=true;
	p.m_excludeKinematicsFromActiveActors=mode=="kinematic";
	p.m_enhancedDeterminism=mode=="deterministic" || mode=="repeat";
	p.m_externalForcesEveryIteration=mode!="once";
	if (mode=="split" || mode=="split_contacts" || mode=="batch_zero_velocity") p.m_solverBatchSize=1;
	if (mode=="tree_split") p.m_solverArticulationBatchSize=1;
	if (mode=="abp") p.m_broadPhase=BT_PHYSX_CPU_ABP;
	if (mode=="sap") p.m_broadPhase=BT_PHYSX_CPU_SAP;
	if (mode.find("mbp")==0)
	{
		p.m_broadPhase=BT_PHYSX_CPU_MBP;
		if (mode!="mbp_empty") p.m_regions.emplace_back(btVector3(-2,-2,-2),btVector3(2,2,2));
	}
	p.m_solveArticulationContactLast=mode=="link_last" || mode=="link_static_last";
	return p;
}
struct SampleCPU
{
	btScalar x=0,y=0,vx=0,vy=0,w=0,ax=0,ay=0,alpha=0,rms=0,peak=0,vrms=0,vpeak=0;
	int active=0;
	void print(const std::string& name) const
	{
		std::cout<<name<<" p "<<x<<" "<<y<<" v "<<vx<<" "<<vy<<" w "<<w<<" a "<<ax<<" "<<ay<<" "<<alpha
			<<" residual "<<rms<<" "<<peak<<" "<<vrms<<" "<<vpeak<<" active "<<active<<std::endl;
	}
};
bool iterationCount(Body& body,int n,int v)
{
	btPhysXTgsRigidBodySettings s;
	s.m_positionIterations=n;
	s.m_velocityIterations=v;
	return body.setPhysXTgsRigidBodySettings(s);
}
void arithmetic(btPhysXTgsDynamicsWorld& w) { w.setTgsNativeFloatArithmetic(true); }
void arithmetic(btPhysXArticulationDynamicsWorld&) {}
int bulletContacts(btPhysXTgsDynamicsWorld& w) { return w.getBulletPreparedContactRowCount(); }
int bulletContacts(btPhysXArticulationDynamicsWorld& w) { return w.getBulletContactRowCount(); }
int bulletJoints(btPhysXTgsDynamicsWorld& w) { return w.getBulletPreparedJointRowCount(); }
int bulletJoints(btPhysXArticulationDynamicsWorld& w) { return w.getBulletJointRowCount(); }

template<class World>
bool sampleCpu(World& w, Body& b,SampleCPU& out)
{
	const auto& cpu=w.getContactRouting().getCpuScene();
	const auto& s=cpu.statistics();
	btPhysXCpuBodyInfo info;
	CHECK(cpu.getBodyInfo(b,info));
	out.x=b.getCenterOfMassPosition().x();
	out.y=b.getCenterOfMassPosition().y();
	out.vx=b.getLinearVelocity().x();
	out.vy=b.getLinearVelocity().y();
	out.w=b.getAngularVelocity().z();
	out.ax=info.m_linearAcceleration.x();
	out.ay=info.m_linearAcceleration.y();
	out.alpha=info.m_angularAcceleration.z();
	out.rms=s.m_position.rms();
	out.peak=s.m_position.m_maxResidual;
	out.vrms=s.m_velocity.rms();
	out.vpeak=s.m_velocity.m_maxResidual;
	out.active=int(cpu.activeActors().size());
	return true;
}

template<class Fixture>
bool fall(const std::string& mode,SampleCPU& out)
{
	Fixture f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	auto p=policy(mode);
	CHECK(r.setCpuSceneSettings(p).isOk());
	w.setGravity(-8*Y);
	btSphereShape sphere(btScalar(.2));
	Body a(w,sphere,1,zero),b(w,sphere,1,5*X);
	const bool two=mode=="split" || mode=="batch" || mode=="batch_zero_velocity";
	if (!two) w.removeRigidBody(&b);
	CHECK(iterationCount(a,2,mode=="batch_zero_velocity"?0:1));
	if (two) CHECK(iterationCount(b,8,2));
	if (mode=="runtime")
	{
		CHECK(a.setPhysXRuntimeSettings(btPhysXRuntimeSettings()));
		btPhysXMotionSettings m;
		m.m_angularDamping=0;
		CHECK(a.setPhysXMotionSettings(m));
	}
	if (mode=="before_insert")
	{
		w.removeRigidBody(&a);
		a.setLinearVelocity(X);
		w.addRigidBody(&a);
	}
	if (mode=="locked") a.setLinearFactor(btVector3(0,1,1));
	if (mode=="damped") { a.setDamping(btScalar(.5),0); a.setLinearVelocity(X); }
	if (mode=="kinematic")
	{
		b.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
		w.addRigidBody(&b);
		CHECK(b.setPhysXKinematicTarget(pose(6*X)));
	}
	if (mode=="invalid")
	{
		p.m_solverBatchSize=0;
		CHECK(!r.setCpuSceneSettings(p).isOk());
		p=policy("mbp");
		p.m_regions.emplace_back(X,-X);
		CHECK(!r.setCpuSceneSettings(p).isOk());
		CHECK(r.getCpuScene().settings().m_solverBatchSize==128);
	}
	a.applyCentralForce(4*X);
	if (mode=="torque") a.applyTorque(2*Z);
	const int frames=mode=="repeat"?3:1;
	CHECK(w.stepSimulation(dt*frames,frames,dt)==frames && r.getStatus().isOk());
	const auto& cpu=r.getCpuScene();
	const auto& stats=cpu.statistics();
	CHECK(sampleCpu(w,a,out));
	out.print(mode);
	const int n=mode=="batch"?8:2;
	const btScalar factor=p.m_externalForcesEveryIteration?btScalar(n+1)/(2*n):1;
	const btScalar offset=frames*(frames-1)*btScalar(.5);
	CHECK(near(out.vy,-8*frames*dt) && near(out.y,-8*dt*dt*(factor*frames+offset)));
	CHECK(near(out.vx,mode=="locked"?0:4*dt*frames+(mode=="damped"?1-dt*btScalar(.5):mode=="before_insert"?1:0)));
	CHECK(near(out.w,mode=="torque"?2*dt:0));
	CHECK(near(out.ay,mode=="disabled_accel"?0:-8));
	CHECK(near(out.alpha,mode=="torque"?2:0));
	CHECK(stats.m_islands==(two?2:1) && stats.m_batches==(two && mode!="batch"?2:1));
	CHECK(out.active==(two?2:1));
	btPhysXCpuBodyInfo info;
	CHECK(cpu.getBodyInfo(a,info) && info.m_positions==n);
	CHECK(info.m_velocities==(mode=="batch"?2:mode=="batch_zero_velocity"?0:1));
	CHECK(stats.m_forceApplications==(mode=="once"?0:n+(two?8:0)));
	if (mode=="before_insert") CHECK(near(out.ax,68));
	if (mode=="detached")
	{
		w.removeRigidBody(&a);
		CHECK(!cpu.getBodyInfo(a,info) && cpu.activeActors().empty());
	}
	if (mode=="zero")
	{
		CHECK(w.stepSimulation(0,1,dt)==0 && !cpu.getBodyInfo(a,info));
		CHECK(cpu.activeActors().empty() && !cpu.statistics().m_batches);
	}
	return true;
}

template<class Fixture>
bool contactCpu(const std::string& mode,SampleCPU& out)
{
	Fixture f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	auto p=policy(mode);
	CHECK(r.setCpuSceneSettings(p).isOk());
	const bool sweep=mode=="ccd" || mode=="mbp_ccd" || mode=="mbp_ccd_out";
	CHECK(enableCcd(w,sweep?continuous():btPhysXContactSceneParameters()));
	btSphereShape sphere(btScalar(.2));
	btBoxShape wall(btVector3(.05,2,2));
	const bool outside=mode=="mbp_empty" || mode=="mbp_out" || mode=="mbp_reenter" || mode=="mbp_ccd_out";
	btVector3 offset=outside?6*Y:zero;
	Body a(w,sphere,1,offset+(sweep?-1:btScalar(-.4))*X);
	Body b(w,sweep?static_cast<btCollisionShape&>(wall):static_cast<btCollisionShape&>(sphere),0,offset);
	if (mode!="friction") { a.setFriction(0); b.setFriction(0); }
	a.setLinearVelocity(sweep?256*X:4*X);
	if (sweep) CHECK(r.setSceneCcdBodySettings(a,swept()).isOk());
	if (mode=="filter") a.setIgnoreCollisionCheck(&b,true);
	if (mode=="friction") a.setLinearVelocity(4*X+Y);
	const bool mixed=mode=="mixed";
	const bool extra=mode=="full" || mixed;
	Body c(w,sphere,0,extra?btScalar(-.4)*X+btScalar(.4)*Y:5*Y);
	if (extra) { c.setFriction(0); a.setLinearVelocity(4*X+2*Y); }
	if (mixed) CHECK(r.setPairBackend(a,c,BT_CONSTRAINT_BACKEND_BULLET).isOk());
	if (mode=="residual") CHECK(iterationCount(a,1,1));
	CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk());
	CHECK(sampleCpu(w,a,out));
	out.print(mode);
	const auto& cpu=r.getCpuScene();
	const auto& stats=cpu.statistics();
	if (outside || mode=="filter")
	{
		CHECK(near(out.vx,sweep?256:4) && !r.getPreparedNormalRowCount() && !bulletContacts(w));
		CHECK(!r.getSceneCcdContacts().size());
		if (outside) CHECK(stats.m_outOfBounds>=2);
		if (mode=="mbp_reenter")
		{
			a.move(btScalar(-.4)*X,4*X);
			b.move(zero);
			CHECK(w.stepSimulation(dt,0)==1 && near(a.getLinearVelocity().x(),0));
		}
		return true;
	}
	if (sweep) { CHECK(r.getSceneCcdContacts().size()==1 && near(out.vx,0)); return true; }
	CHECK(near(out.vx,0) && !r.getSceneFallbackPairCount());
	CHECK(stats.m_broadPhasePairs>=1 && stats.m_contactSweeps==(mode=="full"?10:mode=="residual"?2:5));
	CHECK(stats.m_position.m_count>0 && stats.m_velocity.m_count>0);
	CHECK(r.getPreparedNormalRowCount()==(mode=="full"?2:1));
	CHECK(mixed ? bulletContacts(w)>0 : bulletContacts(w)==0);
	if (extra) CHECK(btFabs(out.vy)<btScalar(.01));
	if (mode=="friction") CHECK(r.getPreparedFrictionRowCount()>0 && out.vy<1);
	if (mode=="removed")
	{
		w.removeRigidBody(&a);
		CHECK(cpu.activeActors().empty());
		CHECK(w.stepSimulation(dt,0)==1 && !r.getPreparedNormalRowCount());
	}
	if (mode=="switch")
	{
		CHECK(r.setCpuSceneSettings(btPhysXCpuSceneSettings()).isOk());
		a.move(btScalar(-.4)*X,4*X);
		CHECK(w.stepSimulation(dt,0)==1 && near(a.getLinearVelocity().x(),0) && !cpu.enabled());
	}
	return true;
}
bool treeCase(const std::string& mode,SampleCPU* out=nullptr)
{
	btPhysXArticulation tree,other;
	CcdTreeWorld scene;
	auto& w=scene.world;
	auto& r=w.getContactRouting();
	CHECK(r.setCpuSceneSettings(policy(mode)).isOk() && enableCcd(w,btPhysXContactSceneParameters()));
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(2);
	links[1].m_parentIndex=0;
	links[1].m_jointType=BT_CONSTRAINT_ART_PRISMATIC;
	links[1].m_motion[BT_CONSTRAINT_X]=BT_CONSTRAINT_FREE;
	CHECK(tree.initialize(51,true,links).isOk());
	tree.setUseNativeJointDefaults(false);
	if (mode=="asleep" || mode=="waking")
	{
		CHECK(tree.setRuntimeSettings(btPhysXRuntimeSettings()).isOk());
		btPhysXArticulationTgsInput sleeping;
		sleeping.m_positionIterations=7;
		CHECK(w.addArticulation(tree,sleeping).isOk());
		btSphereShape sphere(btScalar(.2));
		CHECK(w.setLinkCollisionShape(tree,1,&sphere).isOk());
		Body b(w,sphere,1,(mode=="asleep"?4:btScalar(.4))*X);
		b.setLinearVelocity(-X);
		CHECK(w.putArticulationToSleep(tree).isOk());
		CHECK(w.stepSimulation(dt,0)==1 && w.getArticulationStatus().isOk() && r.getStatus().isOk());
		btPhysXCpuBodyInfo info;
		CHECK(r.getCpuScene().getBodyInfo(*w.getLinkCollider(tree,1),info));
		if (mode=="asleep") CHECK(tree.isSleeping() && info.m_batch<0 && !r.getPreparedNormalRowCount());
		else CHECK(!tree.isSleeping() && info.m_positions==7 && info.m_batch==0 && r.getPreparedNormalRowCount()==1);
		CHECK(w.removeArticulation(tree).isOk());
		return true;
	}
	btPhysXArticulationTgsInput input;
	input.m_positionIterations=2;
	const bool free=mode.find("tree_")==0;
	if (free)
	{
		w.setGravity(8*X);
		CHECK(w.addArticulation(tree,input).isOk());
		if (mode!="tree_force")
		{
			CHECK(other.initialize(52,true,links).isOk());
			input.m_positionIterations=8;
			CHECK(w.addArticulation(other,input).isOk());
		}
		CHECK(w.stepSimulation(dt,0)==1 && w.getArticulationStatus().isOk());
		const auto stats=r.getCpuScene().statistics();
		const auto q=tree.getState().m_jointPosition[0];
		std::cout<<mode<<" batches="<<stats.m_batches<<" q="<<q<<std::endl;
		if (mode!="tree_force") CHECK(w.removeArticulation(other).isOk());
		CHECK(w.removeArticulation(tree).isOk());
		CHECK(stats.m_batches==(mode=="tree_split"?2:1));
		CHECK(near(q,8*dt*dt*(mode=="tree_batch"?btScalar(9)/16:btScalar(.75))));
		return true;
	}
	btPhysXArticulationJointParameters params;
	params.m_frictionCoefficient=0;
	auto& x=params.m_axes[BT_CONSTRAINT_X];
	x.m_driveType=BT_PHYSX_ART_DRIVE_FORCE;
	x.m_targetVelocity=3;
	x.m_maxForce=1000;
	x.m_damping=80;
	if (mode=="link_limit") x.m_maxVelocity=btScalar(.05);
	CHECK(tree.setJointParameters(1,params).isOk());
	CHECK(w.addArticulation(tree,input).isOk());
	btSphereShape sphere(btScalar(.2));
	CHECK(w.setLinkCollisionShape(tree,1,&sphere).isOk());
	const bool fixed=mode.find("link_static")==0;
	Body b(w,sphere,fixed?0:1,btScalar(.4)*X);
	Body c(w,sphere,0,btScalar(.4)*X+btScalar(.4)*Y);
	if (mode=="link_mixed")
	{
		b.setLinearVelocity(2*Y);
		CHECK(r.setPairBackend(b,c,BT_CONSTRAINT_BACKEND_BULLET).isOk());
	}
	else w.removeRigidBody(&c);
	btPhysXFixedConstraint joint(*w.getArticulationJointEndpoint(tree,1),b,pose(btScalar(.4)*X),I);
	if (mode=="link_joint") CHECK(w.addTgsConstraint(joint).isOk());
	const int result=w.stepSimulation(dt,0);
	const auto stats=r.getCpuScene().statistics();
	const auto speed=tree.getState().m_jointVelocity[0];
	btPhysXCpuBodyInfo info;
	CHECK(r.getCpuScene().getBodyInfo(*w.getLinkCollider(tree,1),info) && info.m_batch==0);
	if (out)
	{
		out->ax=info.m_linearAcceleration.x();
		out->alpha=info.m_angularAcceleration.z();
		out->vx=speed;
		out->x=tree.getState().m_jointPosition[0];
		out->vy=b.getLinearVelocity().x();
		out->y=b.getWorldTransform().getOrigin().x();
		out->rms=stats.m_position.rms();
		out->peak=stats.m_position.m_maxResidual;
		out->vrms=stats.m_velocity.rms();
		out->vpeak=stats.m_velocity.m_maxResidual;
	}
	std::cout<<mode<<" speed="<<speed<<" vx="<<b.getLinearVelocity().x()<<" contacts="<<stats.m_contactSweeps<<std::endl;
	if (mode=="link_joint") w.removeConstraint(&joint);
	CHECK(w.removeArticulation(tree).isOk());
	CHECK(result==1 && w.getArticulationStatus().isOk() && r.getStatus().isOk());
	CHECK(stats.m_contactSweeps==(fixed?3:5) && stats.m_islands==1);
	CHECK((bulletContacts(w)>0)==(mode=="link_mixed"));
	if (mode=="link_limit") CHECK(btFabs(speed)<=btScalar(.051));
	if (mode=="link_joint") CHECK(stats.m_jointSweeps==5);
	if (fixed) CHECK(btFabs(speed)<btScalar(.01));
	return true;
}

struct AverageObserver : btPhysXContactSceneCallbacks
{
	int edited=0;
	unsigned filterPair(const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,bool) override
	{
		return BT_PHYSX_SCENE_CONTACT_DEFAULT|BT_PHYSX_SCENE_MODIFY;
	}
	void modifyContacts(const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,btPhysXContactSceneEdit& e) override
	{
		edited=e.m_count;
		if (edited) e.m_points[0].m_hasMaxImpulse=true;
	}
};

template<class F>
bool multiCpu(const std::string& mode,SampleCPU& out)
{
	AverageObserver observer;
	F f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	auto settings=policy(mode);
	settings.m_enableAveragePoint=mode=="avg" || mode=="avg_modify";
	CHECK(r.setCpuSceneSettings(settings).isOk() && enableCcd(w,btPhysXContactSceneParameters()));
	if (mode=="avg_modify") r.setSceneCallbacks(&observer);
	bool fixed=mode=="fixed_lanes" || mode=="residual_joint";
	bool boxes=mode=="avg" || mode=="avg_modify" || mode=="no_avg";
	int count=mode=="lanes" || mode=="fixed_lanes"?4:1;
	btSphereShape sphere(btScalar(.2));
	btBoxShape box(btVector3(.2,.2,.2));
	std::vector<std::unique_ptr<Body> > bodies;
	std::vector<std::unique_ptr<btPhysXFixedConstraint> > joints;
	for (int i=0;i<count;++i)
	{
		btCollisionShape& shape=boxes ? static_cast<btCollisionShape&>(box):static_cast<btCollisionShape&>(sphere);
		const btVector3 at=2*i*Y-btScalar(.4)*X;
		bodies.emplace_back(new Body(w,shape,1,at));
		auto& body=*bodies.back();
		body.setFriction(0);
		CHECK(iterationCount(body,1,1));
		body.setLinearVelocity((i+1)*X);
		if (fixed)
		{
			joints.emplace_back(new btPhysXFixedConstraint(body,I,pose(at)));
			w.addConstraint(joints.back().get());
			CHECK(w.setConstraintBackend(joints.back().get(),BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
		}
		else
		{
			bodies.emplace_back(new Body(w,shape,0,2*i*Y));
			bodies.back()->setFriction(0);
		}
	}
	const int steps=w.stepSimulation(dt,0);
	const auto stats=r.getCpuScene().statistics();
	for (auto& joint:joints) w.removeConstraint(joint.get());
	CHECK(steps==1 && r.getStatus().isOk());
	CHECK(sampleCpu(w,*bodies[0],out));
	out.print(mode);
	if (count==4) CHECK(stats.m_fourWideHeaders==1 && stats.m_headers==1);
	if (boxes)
	{
		CHECK(r.getPreparedNormalRowCount()==(settings.m_enableAveragePoint?5:4));
		if (mode=="avg_modify") CHECK(observer.edited==5);
	}
	else for (int i=0;i<count;++i)
		CHECK(near(bodies[fixed?i:2*i]->getLinearVelocity().x(),0));
	CHECK(out.rms>0 && out.peak>=out.rms && !bulletJoints(w) && !bulletContacts(w));
	return true;
}
}
#endif
