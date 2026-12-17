#include "cpu_scene_fixture.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h"

namespace
{
// A unit inertia makes scaled solver motion indistinguishable from world
// angular motion. Use unequal moments and check the coupled speed under load.
bool scaledRack(bool native)
{
	CcdWorld f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	CHECK(r.setCpuSceneSettings(policy("once")).isOk());
	w.setTgsNativeFloatArithmetic(native);
	w.setTgsIterations(8,2);
	w.setGravity(zero);
	btSphereShape sphere(btScalar(.1));
	Body base(w,sphere,0,zero), pinion(w,sphere,1,X), rack(w,sphere,1,2*X);
	pinion.setMassProps(1,btVector3(.02,.03,.04));
	pinion.updateInertiaTensor();
	btPhysXRevoluteConstraint hinge(base,pinion,pose(X),I);
	btPhysXPrismaticConstraint slider(base,rack,pose(2*X),I);
	btPhysXRackAndPinionConstraint coupling(pinion,rack,I,I);
	CHECK(coupling.setJoints(&hinge,&slider).isOk() && coupling.setRatio(3).isOk());
	btTypedConstraint* constraints[]={&hinge,&slider,&coupling};
	for (auto* c:constraints)
	{
		w.addConstraint(c);
		CHECK(w.setConstraintBackend(c,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	}
	pinion.setAngularVelocity(X);
	for (int step=0;step<80;++step)
	{
		pinion.applyTorque(btScalar(.04)*X);
		CHECK(w.stepSimulation(btScalar(.01),0)==1 && w.getTgsStatus().isOk() && r.getStatus().isOk());
	}
	const btScalar error=pinion.getAngularVelocity().x()-3*rack.getLinearVelocity().x();
	const btScalar travel=slider.getPosition();
	for (auto* c:constraints) w.removeConstraint(c);
	std::cout<<"rack travel "<<travel<<" speed error "<<error<<std::endl;
	// I*w + v/ratio is conserved apart from the applied torque. Integrate
	// v with the load applied once at the beginning of each complete step.
	const btScalar expected=btScalar(3*(.02*.8+.04*.01*.01*80*81/2)/(1+9*.02));
	CHECK(btFabs(error)<btScalar(.02) && near(travel,expected));
	return true;
}
template<class Fixture>
bool joints(const std::string& mode)
{
	Fixture f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	auto p=policy(mode);
	p.m_enableStabilization=mode=="stabilize";
	CHECK(r.setCpuSceneSettings(p).isOk());
	CHECK(enableCcd(w,btPhysXContactSceneParameters()));
	if (mode=="source_float") arithmetic(w);
	btSphereShape sphere(btScalar(.2));
	Body a(w,sphere,1,zero),b(w,sphere,1,2*X);
	if (mode=="stabilize")
	{
		CHECK(a.setPhysXRuntimeSettings(btPhysXRuntimeSettings()));
		Body floor(w,sphere,0,-btScalar(.4)*Y), wall(w,sphere,0,-btScalar(.4)*X);
		for (int i=0;i<5;++i) CHECK(w.stepSimulation(dt,0)==1);
		CHECK(a.getPhysXRuntime().m_accelerationScale<1 && !a.getPhysXRuntime().m_settings.m_enableStabilization);
		return true;
	}
	if (mode=="overflow")
	{
		std::vector<std::unique_ptr<btPhysXFixedConstraint> > many;
		for (int i=0;i<66;++i)
		{
			auto* joint=new btPhysXFixedConstraint(a,b,pose(2*X),I);
			many.emplace_back(joint);
			w.addConstraint(joint);
			CHECK(w.setConstraintBackend(joint,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
		}
		CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk());
		const auto stats=r.getCpuScene().statistics();
		for (auto& joint : many) w.removeConstraint(joint.get());
		CHECK(stats.m_overflow==2 && stats.m_partitions==65 && stats.m_jointSweeps==330);
		return true;
	}
	Body wall(w,sphere,0,mode=="joint_contact"?btScalar(.4)*X:6*X);
	btPhysXFixedConstraint joint(a,b,pose(2*X),I);
	btPoint2PointConstraint native(a,zero);
	const bool mixed=mode=="joint_mixed";
	if (mixed)
	{
		w.addConstraint(&native);
		CHECK(w.setConstraintBackend(&native,BT_CONSTRAINT_BACKEND_BULLET).isOk());
	}
	if (mode=="break")
	{
		auto q=joint.getCommonParameters();
		q.m_breakForce=1;
		CHECK(joint.setCommonParameters(q).isOk());
	}
	w.addConstraint(&joint);
	CHECK(w.setConstraintBackend(&joint,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	CHECK(iterationCount(a,3,0) && iterationCount(b,6,2));
	a.setLinearVelocity(X*4);
	const int result=w.stepSimulation(dt,0);
	const auto stats=r.getCpuScene().statistics();
	const auto events=w.getConstraintLifecycle().getBreakEvents().size();
	w.removeConstraint(&joint);
	if (mixed) w.removeConstraint(&native);
	CHECK(result==1 && r.getStatus().isOk());
	CHECK(stats.m_islands==1 && stats.m_jointSweeps==8 && stats.m_position.m_count>=1);
	CHECK((bulletJoints(w)>0)==mixed);
	if (mode=="joint_contact") CHECK(stats.m_contactSweeps==8 && stats.m_partitions==2);
	else if (mode=="break") CHECK(joint.isBroken() && events==1);
	else if (!mixed) CHECK(near(a.getLinearVelocity().x(),2) && near(b.getLinearVelocity().x(),2));
	return true;
}

template<class Fixture>
bool blocks(const std::string& mode)
{
	Fixture f;
	auto& w=f.world;
	auto& r=w.getContactRouting();
	CHECK(r.setCpuSceneSettings(policy(mode)).isOk() && enableCcd(w,btPhysXContactSceneParameters()));
	btSphereShape sphere(btScalar(.2));
	std::vector<std::unique_ptr<Body> > bodies;
	for (int i=0;i<4;++i)
	{
		bodies.emplace_back(new Body(w,sphere,1,i*Y));
		CHECK(iterationCount(*bodies.back(),i+1,1));
		bodies.back()->setLinearVelocity(2*X);
		bodies.emplace_back(new Body(w,sphere,0,i*Y+btScalar(.4)*X));
	}
	CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk());
	const auto& s=r.getCpuScene().statistics();
	CHECK(s.m_islands==4 && r.getPreparedNormalRowCount()==4);
	if (mode=="four") CHECK(s.m_batches==1 && s.m_fourWideHeaders==1 && s.m_contactSweeps==20);
	else CHECK(s.m_batches==4 && !s.m_fourWideHeaders && s.m_contactSweeps==14);
	for (const auto& b:bodies) CHECK(near(b->getLinearVelocity().x(),0));
	return true;
}
template<class F>
bool replay()
{
	btVector3 reference[4];
	for (int run=0;run<2;++run)
	{
		F f;
		auto& w=f.world;
		auto& r=w.getContactRouting();
		CHECK(r.setCpuSceneSettings(policy("deterministic")).isOk());
		CHECK(enableCcd(w,btPhysXContactSceneParameters()));
		btSphereShape sphere(btScalar(.2));
		Body a(w,sphere,1,zero), wall(w,sphere,0,btScalar(.4)*X);
		Body extra(w,sphere,1,10*Y), floor(w,sphere,0,btScalar(.4)*Y);
		if (!run) w.removeRigidBody(&extra); // swap-removes the last proxy
		a.setLinearVelocity(4*X+2*Y+Z);
		for (int step=0;step<3;++step)
		{
			CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk());
			if (!step) CHECK(r.getPreparedNormalRowCount()==2);
		}
		const btVector3 result[]={a.getLinearVelocity(),a.getAngularVelocity(),a.getCenterOfMassPosition(),
			a.getCenterOfMassTransform().getBasis().getRow(0)};
		for (int i=0;i<4;++i)
			if (!run) reference[i]=result[i];
			else CHECK(reference[i]==result[i]);
	}
	return true;
}
template<class F>
bool run(const std::string& m)
{
	SampleCPU out;
	if (m=="replay") return replay<F>();
	if (m=="avg" || m=="no_avg" || m=="avg_modify" || m=="lanes" || m=="fixed_lanes" || m=="residual_joint")
		return multiCpu<F>(m,out);
	if (m=="four" || m=="split_contacts") return blocks<F>(m);
	if (m.find("joint")==0 || m=="source_float" || m=="break" || m=="overflow" || m=="stabilize") return joints<F>(m);
	if (m=="mixed" || m=="full" || m=="friction" || m=="ccd" || m=="abp" || m=="pabp" || m=="sap" || m=="residual" ||
		m.find("mbp")==0 || m=="filter" || m=="removed" || m=="switch")
		return contactCpu<F>(m,out);
	return fall<F>(m,out);
}
}
int main(int argc,char** argv)
{
	if (argc!=3) return 2;
	const std::string w=argv[1],m=argv[2];
	if (m=="scaled_rack" || m=="scaled_rack_float") return scaledRack(m=="scaled_rack_float")?0:1;
	return (w=="art"?treeCase(m):(w=="rigid"?run<CcdWorld>(m):run<CcdTreeWorld>(m)))?0:1;
}
