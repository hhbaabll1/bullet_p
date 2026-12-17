#include "articulation_hybrid_fixture.h"
#include "articulation_state_fixture.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamics.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXJointGeometry.h"
#include "BulletDynamics/ConstraintSolver/btPhysXExtendedJointTgs.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXSphericalConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h"
#include "BulletDynamics/ConstraintSolver/btDistanceConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPoint2PointConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"
#include "BulletDynamics/Featherstone/btMultiBodyJointMotor.h"
#include "BulletDynamics/ConstraintSolver/btPhysXOrdinaryJointArchive.h"
#include "LinearMath/btIDebugDraw.h"
#include <string>
#include <memory>

#define CHECK(x) do { if (!(x)) { std::cerr << __LINE__ << " failed " << #x << '\n'; return false; } } while (0)
namespace
{
using namespace ArticulationHybridFixture;
using ArticulationStateFixture::slider;
const btTransform I = btTransform::getIdentity();
const btVector3 X(1,0,0), one(1,1,1);
bool near(btScalar a, btScalar b, btScalar tol = btScalar(3e-5)) { return btFabs(a-b) < tol; }


struct Data
{
	btScalar target, scale;
	unsigned count, flags;
	int hint;
	Data() : target(0), scale(1), count(1), flags(BT_PX_1D_OUTPUT_FORCE), hint(BT_TGS_HINT_NONE) {}
};
static int calls;
static bool extended;
static unsigned capacitySeen;
static btTransform poseA, poseB;
unsigned prep(btPhysX1DConstraint* rows, btVector3& offset, unsigned capacity,
	btPhysXConstraintInvMassScale& mass, const void* block, const btTransform& a, const btTransform& b,
	bool limits, btVector3& anchorA, btVector3& anchorB)
{
	++calls;
	capacitySeen = capacity;
	extended = limits;
	poseA = a;
	poseB = b;
	anchorA = a.getOrigin();
	anchorB = b.getOrigin();
	offset.setZero();
	const Data d = block ? *static_cast<const Data*>(block) : Data();
	mass.linear1 = d.scale;
	for (unsigned i = 0; i < d.count && i < capacity; ++i)
	{
		rows[i].linear0 = rows[i].linear1 = X;
		rows[i].velocityTarget = d.target;
		rows[i].flags = d.flags;
		rows[i].stiffness = 120;
		rows[i].damping = 8;
		rows[i].solveHint = d.hint;
		if (d.flags & BT_PX_1D_HAS_DRIVE_LIMIT)
		{
			rows[i].minImpulse = -6;
			rows[i].maxImpulse = 6;
		}
	}
	return d.count;
}

struct Connector : btPhysXConstraintConnector, btPhysXConstraintBreakListener
{
	Data data;
	btPhysXCustomConstraint* joint = 0;
	unsigned size = sizeof(Data);
	int reads = 0, releases = 0, connects = 0, shifts = 0, com = -1, breaks = 0;
	bool locked = false, reported = false;
	void connectToConstraint(btPhysXCustomConstraint& c) override { joint = &c; ++connects; }
	const void* prepareData(unsigned& n) override { ++reads; n = size; return n ? &data : 0; }
	void onConstraintRelease() override { ++releases; joint = 0; }
	void onComShift(unsigned i) override { com = int(i); }
	void onOriginShift(const btVector3& shift) override { if (shift == X) ++shifts; }
	void* getExternalReference(unsigned& type) override { type = 71; return this; }
	void onConstraintBreak(const btPhysXConstraintBreak* events, int n) override
	{
		breaks += n;
		locked = joint && !joint->release().isOk() && !joint->setActors(0,0).isOk() &&
			!joint->markDirty().isOk() && !joint->repair().isOk();
		reported = n == 1 && events[0].constraint == joint && events[0].typeId == 71 &&
			events[0].externalReference == this && events[0].id == 91 && !events[0].substep &&
			joint && joint->isBroken() && joint->getPhysXTgsFeedback().m_linearImpulse.length() > 0;
	}
};

struct Debug : btIDebugDraw
{
	int lines = 0;
	void drawLine(const btVector3&, const btVector3&, const btVector3&) override { ++lines; }
	void drawContactPoint(const btVector3&,const btVector3&,btScalar,int,const btVector3&) override {}
	void reportErrorWarning(const char*) override {}
	void draw3dText(const btVector3&,const char*) override {}
	void setDebugMode(int) override {}
	int getDebugMode() const override { return 0; }
};

void drawRow(btIDebugDraw& draw, const void* block, const btTransform& a, const btTransform& b, unsigned flags)
{
	if (block && flags == 3) draw.drawLine(a.getOrigin(),b.getOrigin(),X);
}
const btPhysXConstraintShaderTable shaders = {prep,drawRow,0};

const auto TGS = BT_CONSTRAINT_BACKEND_PHYSX_TGS;
const auto SI = BT_CONSTRAINT_BACKEND_BULLET;
struct Rigid
{
	btDefaultCollisionConfiguration config;
	btCollisionDispatcher dispatcher;
	btDbvtBroadphase broadphase;
	btPhysXTgsDynamicsWorld m_world;
	Rigid() : dispatcher(&config), m_world(&dispatcher,&broadphase,&config) { m_world.setGravity(kZero); }
	bool step(int n = 1)
	{
		const int result = m_world.stepSimulation(n*kDt,n,kDt);
		if (!m_world.getTgsStatus().isOk()) std::cerr << m_world.getTgsStatus().m_message << '\n';
		return result == n && m_world.getTgsStatus().isOk();
	}
};

void useFloat(Rigid& s) { s.m_world.setTgsNativeFloatArithmetic(true); }
void useFloat(Scene&) {}

template<typename World>
bool rigid(const std::string& mode)
{
	btSphereShape shape(btScalar(.1));
	btRigidBody a(1,0,&shape,one), b(1,0,&shape,one), c(1,0,&shape,one), outsider(1,0,&shape,one);
	Connector connector, extra;
	World scene;
	auto& w = scene.m_world;
	auto& api = w.getConstraintLifecycle();
	w.addRigidBody(&a,1,0);
	w.addRigidBody(&b,1,0);
	w.addRigidBody(&c,1,0);
	const auto backend = mode.find("_si") == std::string::npos ? TGS : SI;
	btPhysXCustomConstraint* j = 0;
	CHECK(api.createConstraint(91,&a,&b,connector,shaders,sizeof(Data),backend,j).isOk());
	CHECK(j && connector.joint == j && connector.connects == 1 && api.find(91) == j && j->isValid());
	CHECK(!a.checkCollideWith(&b) && !b.checkCollideWith(&a));
	const int registered = w.getNumConstraints();
	w.addConstraint(j);
	CHECK(w.getNumConstraints() == registered);
	CHECK(!w.stepSimulation(0,1,kDt) && !connector.reads && !calls);
	a.setLinearVelocity(X*2);
	if (mode.find("disabled_")==0)
	{
		CHECK(api.setSimulationDisabled(b,true).isOk() && !api.isConstraintInSimulation(*j));
		CHECK(j->markDirty().isOk() && scene.step() && !calls && !connector.reads);
		CHECK(api.find(91)==j && !connector.releases && j->isValid() && j->isEnabled());
		CHECK(near(a.getLinearVelocity().x(),2) && b.getLinearVelocity()==kZero);
		CHECK(api.setSimulationDisabled(b,false).isOk() && api.isConstraintInSimulation(*j));
		b.activate(true);
		CHECK(scene.step() && calls==1 && connector.reads==1 && connector.connects==1);
		CHECK(near(a.getLinearVelocity().x(),1) && near(b.getLinearVelocity().x(),1));
		CHECK(api.setSimulationDisabled(b,true).isOk());
	}
	else if (mode == "replace")
	{
		CHECK(scene.step() && connector.reads == 1);
		const auto flags = j->getFlags();
		btPhysXConstraintShaderTable table = {0,0,BT_PX_DISABLE_CONSTRAINT};
		CHECK(!j->setConstraintFunctions(extra,table).isOk() && !extra.connects);
		extra.data.target = 1;
		table.solverPrep = prep;
		CHECK(j->setConstraintFunctions(extra,table).isOk() && extra.joint == j && !connector.releases);
		CHECK(j->getFlags() == flags && !j->getConstantBlock() && scene.step());
		CHECK(extra.reads == 1 && connector.reads == 1 && near((a.getLinearVelocity()-b.getLinearVelocity()).x(),1));
		CHECK(j->setConstraintFunctions(connector,shaders).isOk() && connector.connects == 2);
	}
	else if (mode == "residual_si" || mode == "residual_tgs" || mode == "residual_float")
	{
		CHECK(api.setSolverResidualReporting(true).isOk());
		w.getSolverInfo().m_numIterations = 1;
		if (mode == "residual_float") useFloat(scene);
		if (mode != "residual_si")
		{
			connector.data.flags = BT_PX_1D_SPRING;
			connector.data.target = 1;
		}
		CHECK(scene.step());
		const auto residual = j->getSolverResidual();
		if (mode == "residual_si") CHECK(near(residual.velocityIterationResidual,4));
		else CHECK(residual.positionIterationResidual > 0);
		CHECK(api.setSolverResidualReporting(false).isOk() && j->getSolverResidual().positionIterationResidual == 0);
	}
	else if (mode == "visualize")
	{
		Debug draw;
		CHECK(j->visualize(draw,3).isOk() && !draw.lines && !connector.reads);
		CHECK(j->setFlag(BT_PX_VISUALIZATION,true).isOk());
		CHECK(j->visualize(draw,3).isOk() && draw.lines == 1 && connector.reads == 1);
		CHECK(scene.step() && calls == 1 && connector.reads == 1);
	}
	else if (mode == "threshold" || mode == "threshold_si")
	{
		CHECK(j->setMinResponseThreshold(3).isOk() && scene.step());
		// DyTGSContactPrep.cpp solve1DStep recomputes the rigid response
		// against zero. Extended rows use the thresholded prep reciprocal.
		if (mode == "threshold_si") CHECK(a.getLinearVelocity() == X*2 && b.getLinearVelocity() == kZero);
		else CHECK(near(a.getLinearVelocity().x(),1) && near(b.getLinearVelocity().x(),1));
	}
	else if (mode == "invalid")
	{
		btPhysXCustomConstraint* other = 0;
		btPhysXConstraintShaderTable bad = {0,0,0};
		CHECK(!api.createConstraint(92,&a,&b,extra,bad,0,TGS,other).isOk());
		CHECK(!api.createConstraint(91,&a,&b,extra,shaders,0,TGS,other).isOk());
		CHECK(!api.createConstraint(92,0,0,extra,shaders,0,TGS,other).isOk());
		CHECK(!j->setActors(&a,&a).isOk() && !j->setActors(&a,&outsider).isOk());
		CHECK(!j->setBreakForce(-1,1).isOk() && !j->setMinResponseThreshold(-1).isOk());
		CHECK(!j->setFlag(BT_PX_BROKEN,true).isOk() && !j->setFlags(2).isOk());
		CHECK(!extra.connects && !other && api.getNbConstraints() == 1 && !a.checkCollideWith(&b));
	}
	else if (mode == "invalid_rows")
	{
		for (int k = 0; k < 7; ++k)
		{
			connector.size = sizeof(Data);
			connector.data = Data();
			if (k == 0) connector.size--;
			if (k == 1) connector.data.count = 21;
			if (k == 2) connector.data.flags = BT_PX_1D_RESTITUTION | BT_PX_1D_SPRING;
			if (k == 3) connector.data.scale = -1;
			if (k == 4) connector.data.flags = 128;
			if (k == 5) connector.data.flags = BT_PX_1D_ACCELERATION_SPRING;
			if (k == 6) connector.data.hint = 123;
			CHECK(j->markDirty().isOk() && w.stepSimulation(kDt,0) < 1);
			CHECK(!api.getStatus().isOk() && a.getLinearVelocity() == X*2 && a.getCenterOfMassPosition() == kZero);
		}
		connector.data = Data();
		connector.data.count = 20;
		CHECK(j->markDirty().isOk() && scene.step() && capacitySeen == 20);
	}
	else if (mode == "constants")
	{
		CHECK(scene.step(3) && calls == 3 && connector.reads == 1);
		CHECK(j->getConstantBlock() != &connector.data && !(uintptr_t(j->getConstantBlock()) & 15));
		connector.data.target = 1;
		CHECK(scene.step() && connector.reads == 1 && near(a.getLinearVelocity().x(),1));
		CHECK(j->markDirty().isOk() && scene.step() && connector.reads == 2);
		CHECK(near(a.getLinearVelocity().x()-b.getLinearVelocity().x(),1));
		CHECK(j->setFlag(BT_PX_ALWAYS_UPDATE,true).isOk() && scene.step(2));
		CHECK(connector.reads == 4 && calls == 7);
	}
	else if (mode == "disabled")
	{
		CHECK(j->setFlag(BT_PX_DISABLE_CONSTRAINT,true).isOk() && scene.step());
		CHECK(!calls && !connector.reads && a.getLinearVelocity() == X*2);
		CHECK(j->setFlag(BT_PX_DISABLE_CONSTRAINT,false).isOk() && scene.step() && calls == 1);
		j->setEnabled(false);
		CHECK(scene.step() && calls == 1 && j->getPhysXTgsFeedback().m_linearImpulse == kZero);
	}
	else if (mode == "flags")
	{
		connector.data.flags |= BT_PX_1D_HAS_DRIVE_LIMIT;
		CHECK(j->setFlags(BT_PX_ENABLE_EXTENDED_LIMITS | BT_PX_DISABLE_PREPROCESSING |
			BT_PX_DRIVE_LIMITS_ARE_FORCES | BT_PX_COLLISION_ENABLED).isOk());
		CHECK(j->setMinResponseThreshold(btScalar(1e-6)).isOk() && j->getPhysXTgsSettings().m_disablePreprocessing);
		CHECK(a.checkCollideWith(&b) && scene.step() && extended && near(a.getLinearVelocity().x(),btScalar(1.9)));
	}
	else if (mode == "collision")
	{
		btPhysXCustomConstraint* second = 0;
		CHECK(api.createConstraint(92,&a,&b,extra,shaders,0,SI,second).isOk());
		CHECK(j->setActors(&a,&c).isOk() && !a.checkCollideWith(&b) && !a.checkCollideWith(&c));
		CHECK(second->release().isOk() && a.checkCollideWith(&b) && !a.checkCollideWith(&c));
		CHECK(j->setFlag(BT_PX_COLLISION_ENABLED,true).isOk() && a.checkCollideWith(&c));
	}
	else if (mode == "release")
	{
		w.removeConstraint(j);
		CHECK(!api.find(91) && connector.releases == 1 && a.checkCollideWith(&b));
		CHECK(api.createConstraint(91,0,&a,connector,shaders,0,backend,j).isOk());
		w.removeRigidBody(&a);
		CHECK(!api.find(91) && connector.releases == 2);
		w.removeRigidBody(&b);
		w.removeRigidBody(&c);
		return true;
	}
	else if (mode == "notifications")
	{
		CHECK(j->setActors(0,&c).isOk());
		btRigidBody *first, *second;
		j->getActors(first,second);
		CHECK(!first && second == &c && api.find(91) == j && a.checkCollideWith(&b));
		setRigidPose(c,X);
		CHECK(api.notifyComShift(c,I).isOk() && api.notifyOriginShift(X).isOk() && scene.step());
		CHECK(connector.shifts == 1 && connector.com == 1 && poseA == I && poseB.getOrigin() == X);
		CHECK(j->setActors(&c,0).isOk() && scene.step() && poseB == I);
	}
	else if (mode == "break_si" || mode == "break_tgs")
	{
		CHECK(api.setBreakListener(&connector).isOk() && j->setBreakForce(1,1).isOk());
		CHECK(scene.step(3) && connector.breaks == 1 && connector.locked && connector.reported);
		CHECK(a.checkCollideWith(&b) && j->getFlags() & BT_PX_BROKEN);
		CHECK(scene.step(2) && calls == 1 && api.getBreakEvents().size() == 0 && connector.breaks == 1);
		CHECK(j->repair().isOk() && !a.checkCollideWith(&b));
		a.setLinearVelocity(X*3);
		CHECK(scene.step() && connector.breaks == 2);
	}
	else if (mode == "mixed")
	{
		btPoint2PointConstraint bullet(b,c,kZero,kZero);
		w.addConstraint(&bullet);
		CHECK(w.setConstraintBackend(&bullet,SI).isOk() && scene.step());
		CHECK(c.getLinearVelocity().x() > 0 && b.getLinearVelocity().x() > 0 && calls == 1);
		w.removeConstraint(&bullet);
	}
	else
	{
		connector.data.scale = 3;
		CHECK(scene.step() && calls == 1 && capacitySeen == 20);
		btVector3 force, torque;
		j->getForce(force,torque);
		std::cout << mode << " vA=" << a.getLinearVelocity().x() << " vB=" << b.getLinearVelocity().x()
			<< " force=" << force.x() << '\n';
		CHECK(near(a.getLinearVelocity().x(),btScalar(1.5)) && near(b.getLinearVelocity().x(),btScalar(1.5)));
		CHECK(near(force.x(),-30,btScalar(.001)) && torque == kZero);
		CHECK(w.setConstraintBackend(j,backend == SI ? TGS : SI).isOk());
		CHECK(j->setActors(&a,&c).isOk() && scene.step() && c.getLinearVelocity().x() > 0);
	}
	CHECK(j->release().isOk() && connector.releases == 1 && !api.find(91) && !api.getBreakEvents().size());
	w.removeRigidBody(&a);
	w.removeRigidBody(&b);
	w.removeRigidBody(&c);
	return true;
}

bool link(const std::string& mode)
{
	btPhysXArticulation tree, other;
	auto defs = slider(2);
	if (mode == "same") { defs.resize(3); defs[2] = defs[1]; }
	CHECK(tree.initialize(10,true,defs).isOk());
	auto state = tree.getState();
	state.m_jointVelocity[0] = 2;
	CHECK(tree.setState(state).isOk());
	btSphereShape shape(btScalar(.1));
	btRigidBody a(2,0,&shape,one), b(2,0,&shape,one);
	Connector connector;
	Scene scene;
	auto& w = scene.m_world;
	auto& api = w.getConstraintLifecycle();
	w.addRigidBody(&a,1,0);
	w.addRigidBody(&b,1,0);
	btPhysXArticulationTgsInput input;
	input.m_linkCfmScales.resize(defs.size(),0);
	CHECK(w.addArticulation(tree,input).isOk());
	btRigidBody* first = w.getArticulationJointEndpoint(tree,1);
	btRigidBody* second = &b;
	if (mode == "same") second = w.getArticulationJointEndpoint(tree,2);
	if (mode == "cross")
	{
		CHECK(other.initialize(11,true,defs).isOk() && w.addArticulation(other,input).isOk());
		second = w.getArticulationJointEndpoint(other,1);
	}
	btPhysXCustomConstraint* j;
	CHECK(!api.createConstraint(91,first,second,connector,shaders,sizeof(Data),SI,j).isOk());
	CHECK(api.createConstraint(91,&a,&b,connector,shaders,sizeof(Data),TGS,j).isOk());
	CHECK(j->setActors(first,second).isOk() && !w.setConstraintBackend(j,SI).isOk());
	if (mode == "residual_link")
	{
		CHECK(api.setSolverResidualReporting(true).isOk());
		connector.data.flags = BT_PX_1D_SPRING;
	}
	if (mode == "threshold_link") CHECK(j->setMinResponseThreshold(3).isOk());
	if (mode == "break_link") CHECK(api.setBreakListener(&connector).isOk() && j->setBreakForce(1,1).isOk());
	btPoint2PointConstraint native(a,b,kZero,kZero);
	if (mode == "link_mixed")
	{
		// Bullet runs first. A second sweep imports the first TGS correction.
		w.getSolverInfo().m_numIterations = 5;
		w.addConstraint(&native);
	}
	CHECK(scene.step() && w.getPreparedExtendedJointRowCount() == 1 && calls == 1);
	if (mode == "link_mixed")
	{
		CHECK(w.getBulletJointRowCount() && a.getLinearVelocity().x() > 0);
		w.removeConstraint(&native);
	}
	else if (mode == "residual_link") CHECK(j->getSolverResidual().positionIterationResidual > 0);
	else if (mode == "threshold_link") CHECK(near(tree.getState().m_jointVelocity[0],2) && b.getLinearVelocity() == kZero);
	else CHECK(near(tree.getState().m_jointVelocity[0],1));
	if (mode == "break_link") CHECK(connector.reported && connector.locked && connector.breaks == 1);
	if (mode == "link")
	{
		CHECK(j->setActors(&a,&b).isOk() && scene.step() && w.getPreparedRigidJointRowCount() == 1);
		CHECK(j->setActors(0,first).isOk() && scene.step());
	}
	CHECK(w.removeArticulation(tree).isOk() && connector.releases == 1 && !api.getNbConstraints());
	w.removeRigidBody(&a);
	w.removeRigidBody(&b);
	return true;
}

bool treeFrames(bool mixed)
{
    btPhysXArticulation tree;
    auto defs=slider(2);
    CHECK(tree.initialize(130,true,defs).isOk());
    auto state=tree.getState();
    state.m_jointPosition[0]=btScalar(.5);
    state.m_jointVelocity[0]=1;
    CHECK(tree.setState(state).isOk());
    btPhysXArticulationJointParameters params;
    params.m_axes[BT_CONSTRAINT_X].m_maxVelocity=4;
    CHECK(tree.setJointParameters(1,params).isOk());
    btSphereShape shape(btScalar(.02));
    btRigidBody a(1,0,&shape,one), b(1,0,&shape,one);
    Scene scene;
    auto& w=scene.m_world;
    CHECK(w.addArticulation(tree).isOk() && w.setLinkCollisionShape(tree,1,&shape).isOk());
    auto* body=w.getArticulationJointEndpoint(tree,1);
    auto* view=w.getArticulationView(tree);
    auto* collider=w.getLinkCollider(tree,1);
    CHECK(body && view && collider);
    w.addRigidBody(&a,1,0);
    w.addRigidBody(&b,1,0);
    btPhysXFixedConstraint j(*body,a,I,I);
    btPoint2PointConstraint point(a,b,kZero,kZero);
    btPhysXSphericalConstraint sphere(a,b,I,I);
    CHECK(w.addTgsConstraint(j).isOk());
    if (mixed) w.addConstraint(&point);
    else CHECK(w.addTgsConstraint(sphere).isOk());

    btPhysXArticulationCache cache;
    btPhysXArticulationDynamics query;
    CHECK(tree.createCache(cache).isOk() && w.commonInit(tree,query).isOk());
    const auto id=tree.getDefinitionVersion();
    btTransform invalid=I;
    invalid.getBasis()[1][0]=2;
    CHECK(!w.setArticulationJointFrames(tree,1,I,invalid).isOk());
    CHECK(!w.setArticulationJointFrames(tree,0,I,I).isOk() && query.computeDenseJacobian(cache).isOk());
    const btVector3 y(0,1,0);
    const btTransform parent(btQuaternion(btVector3(0,0,1),SIMD_HALF_PI),X);
    const btTransform child(btQuaternion(X,btScalar(.45)),btVector3(.2,0,0));
    CHECK(w.setArticulationJointFrames(tree,1,parent,child).isOk());
    CHECK(tree.getDefinitionVersion()==id && !query.computeDenseJacobian(cache).isOk());
    CHECK(w.commonInit(tree,query).isOk() && query.computeDenseJacobian(cache).isOk());
    CHECK(view==w.getArticulationView(tree) && collider==w.getLinkCollider(tree,1));
    CHECK(tree.copyInternalStateToCache(cache).isOk() && cache.m_jointVelocity[0]==1);
    CHECK(tree.getJointParameters(1)->m_axes[BT_CONSTRAINT_X].m_maxVelocity==4);
    const auto& link=*tree.getLinkState(1);
    CHECK((link.m_linearVelocity-y).length()<1e-5);
    CHECK((link.m_comWorld.getOrigin()-btVector3(1,.3,0)).length()<1e-5);
    CHECK((view->getLink(0).m_cachedWorldTransform.getOrigin()-link.m_comWorld.getOrigin()).length()<1e-5);
    CHECK((body->getCenterOfMassPosition()-link.m_comWorld.getOrigin()).length()<1e-5);
    CHECK((collider->getWorldTransform().getOrigin()-link.m_comWorld.getOrigin()).length()<1e-5);
    btAlignedObjectArray<unsigned char> bytes;
    btPhysXArticulation copy;
    CHECK(tree.writeBinary(bytes).isOk() && copy.readBinary(&bytes[0],bytes.size()).isOk());
    CHECK((copy.getLinkState(1)->m_comWorld.getOrigin()-link.m_comWorld.getOrigin()).length()<1e-5);
    a.setCenterOfMassTransform(link.m_comWorld);
    b.setCenterOfMassTransform(link.m_comWorld);
    for (int k=0;k<8;++k)
        CHECK(w.stepSimulation(btScalar(1)/128,0)==1 && w.getArticulationStatus().isOk());
    CHECK(b.getLinearVelocity().y()>btScalar(.02) && btFabs(b.getLinearVelocity().x())<btScalar(.001));
    CHECK(w.getArticulationJointEndpoint(tree,1)==body);
    w.removeConstraint(&j);
    if (mixed) w.removeConstraint(&point);
    else w.removeConstraint(&sphere);
    w.removeRigidBody(&b);
    w.removeRigidBody(&a);
    CHECK(w.removeArticulation(tree).isOk());
    return true;
}

bool frameCheck(btTypedConstraint& joint)
{
    const btVector3 v(1,2,-1), spin(0,0,2);
    auto& a = joint.getRigidBodyA();
    auto& b = joint.getRigidBodyB();
    a.setAngularVelocity(spin);
    b.setLinearVelocity(v);
    const btVector3 anchor(0,1,0), axis(2,0,0);
    btPhysXJointKinematics f;
    CHECK(f.setGlobalFrame(joint, &anchor, &axis) && f.read(joint));
    CHECK((f.m_world[0].getOrigin()-anchor).length()<1e-5);
    CHECK(f.m_relativeTransform.getOrigin().length()<1e-5);
    CHECK((f.m_relativeLinearVelocity-btVector3(3,-1,-2)).length()<1e-5);
    CHECK((f.m_relativeAngularVelocity-btVector3(0,-2,0)).length()<1e-5);
    CHECK(!f.setLocalPose(joint,2,I) && !f.setGlobalFrame(joint,&anchor,&kZero));
    btTransform invalid = I;
    invalid.getBasis()[1][1] = 5;
    CHECK(!f.setLocalPose(joint,0,invalid) && f.read(joint));
    CHECK((f.m_world[0].getOrigin()-anchor).length()<1e-5);
    CHECK(f.setLocalPose(joint,1,I) && f.read(joint));
    CHECK(f.m_localPose[1]==I && (f.m_world[0].getOrigin()-anchor).length()<1e-5);
    btPoint2PointConstraint bullet(a,b,kZero,kZero);
    CHECK(!f.read(bullet) && !f.setGlobalFrame(bullet,&anchor,0));
    return true;
}

bool linkFrames(bool mixed)
{
    btPhysXArticulation tree;
    auto defs = slider(2);
    CHECK(tree.initialize(128,true,defs).isOk());
    auto state = tree.getState();
    state.m_jointVelocity[0] = 1;
    CHECK(tree.setState(state).isOk());
    btSphereShape shape(btScalar(.1));
    btRigidBody a(1,0,&shape,one), b(2,0,&shape,one);
    Scene scene;
    auto& w = scene.m_world;
    btPhysXArticulationTgsInput input;
    CHECK(w.addArticulation(tree,input).isOk());
    auto* link = w.getArticulationJointEndpoint(tree,1);
    CHECK(link);
    w.addRigidBody(&a,1,0);
    w.addRigidBody(&b,1,0);
    btPhysXFixedConstraint j(*link,a,I,I);
    btPoint2PointConstraint point(a,b,kZero,kZero);
    btPhysXSphericalConstraint sphere(a,b,I,I);
    CHECK(w.addTgsConstraint(j).isOk());
    if (mixed) w.addConstraint(&point);
    else CHECK(w.addTgsConstraint(sphere).isOk());
    btPhysXJointKinematics f;
    CHECK(f.setGlobalFrame(j,&kZero,0) && f.read(j));
    CHECK((f.m_relativeLinearVelocity+X).length()<1e-5);
    for (int k=0;k<12;++k)
    {
        CHECK(w.stepSimulation(btScalar(1)/120,0)==1 && w.getArticulationStatus().isOk());
        CHECK(f.read(j));
        const auto& tip=*tree.getLinkState(1);
        CHECK((f.m_world[0].getOrigin()-tip.m_comWorld.getOrigin()).length()<1e-5);
        CHECK((f.m_relativeLinearVelocity-(a.getLinearVelocity()-tip.m_linearVelocity)).length()<1e-5);
    }
    CHECK(b.getLinearVelocity().x()>btScalar(.01));
    w.removeConstraint(&j);
    if (mixed) w.removeConstraint(&point);
    else w.removeConstraint(&sphere);
    w.removeRigidBody(&b);
    w.removeRigidBody(&a);
    w.removeArticulation(tree);
    return true;
}

bool ordinary(const std::string& mode, bool frames = false)
{
	btSphereShape shape(btScalar(.1));
	btRigidBody a(1,0,&shape,one), b(1,0,&shape,one), c(1,0,&shape,one);
	Rigid scene;
	auto& w = scene.m_world;
	auto& api = w.getConstraintLifecycle();
	w.addRigidBody(&a,1,0);
	w.addRigidBody(&b,1,0);
	w.addRigidBody(&c,1,0);
	std::unique_ptr<btTypedConstraint> holder;
	if (mode=="distance") holder.reset(new btDistanceConstraint(a,b,X,kZero));
	if (mode=="fixed" || mode=="break_builtin" || mode=="break_builtin_si") holder.reset(new btPhysXFixedConstraint(a,b,I,I));
	if (mode=="spherical") holder.reset(new btPhysXSphericalConstraint(a,b,I,I));
	if (mode=="revolute") holder.reset(new btPhysXRevoluteConstraint(a,b,I,I));
	if (mode=="prismatic") holder.reset(new btPhysXPrismaticConstraint(a,b,I,I));
	if (mode=="d6") holder.reset(new btPhysXD6Constraint(a,b,I,I));
	if (mode=="gear") holder.reset(new btPhysXGearConstraint(a,b,I,I));
	if (mode=="rack") holder.reset(new btPhysXRackAndPinionConstraint(a,b,I,I));
	CHECK(holder);
	btTypedConstraint& j = *holder;
	if (frames) return frameCheck(j);
	w.addConstraint(&j,true);
	btTransform offset = I;
	offset.setOrigin(X*btScalar(.2));
	CHECK(api.notifyComShift(a,offset).isOk());
	CHECK(api.setActors(j,&c,&a).isOk() && &j.getRigidBodyA()==&c && &j.getRigidBodyB()==&a);
	if (mode=="fixed") CHECK(static_cast<btPhysXFixedConstraint&>(j).getActorToCom(1)==offset);
	CHECK(!b.getNumConstraintRefs() && a.getNumConstraintRefs()==1 && c.getNumConstraintRefs()==1);
	CHECK(!api.setActors(j,&c,&c).isOk() && &j.getRigidBodyB()==&a);
	w.removeRigidBody(&b);
	if (mode=="break_builtin" || mode=="break_builtin_si")
	{
		if (mode=="break_builtin_si") CHECK(w.setConstraintBackend(&j,SI).isOk());
		auto& fixed = static_cast<btPhysXFixedConstraint&>(j);
		auto params = fixed.getCommonParameters();
		params.m_breakForce = 1;
		CHECK(fixed.setCommonParameters(params).isOk());
		c.setLinearVelocity(X*2);
		CHECK(scene.step(2) && api.getBreakEvents().size()==1 && api.getBreakEvents()[0].constraint==&j);
		CHECK(scene.step() && !api.getBreakEvents().size());
	}
	else
	{
		CHECK(scene.step() && api.setActors(j,&c,0).isOk() && scene.step());
		CHECK(w.setConstraintBackend(&j,SI).isOk() && api.setActors(j,&a,&c).isOk() && scene.step());
	}
	w.removeConstraint(&j);
	w.removeRigidBody(&a);
	w.removeRigidBody(&c);
	return true;
}

struct Resolver : btPhysXOrdinaryJointResolver
{
	btRigidBody* items[3];
	btRigidBody* resolve(const btConstraintObjectRef& r) const override { return r.m_id && r.m_id<=3 ? items[r.m_id-1] : 0; }
};

bool dependency()
{
	btSphereShape shape(btScalar(.1));
	btRigidBody a(1,0,&shape,one), b(1,0,&shape,one), c(1,0,&shape,one);
	Rigid scene;
	auto& w = scene.m_world;
	auto& api = w.getConstraintLifecycle();
	w.addRigidBody(&a,1,0);
	w.addRigidBody(&b,1,0);
	w.addRigidBody(&c,1,0);
	btPhysXRevoluteConstraint first(a,I,I), second(b,I,I);
	btPhysXGearConstraint gear(a,b,I,I);
	CHECK(gear.setGearRatio(2).isOk() && gear.setHinges(&first,&second,1,2).isOk());
	w.addConstraint(&first);
	w.addConstraint(&second);
	w.addConstraint(&gear);
	CHECK(!api.setActors(first,&c,0).isOk() && &first.getRigidBodyA()==&a);
	CHECK(!api.setActors(gear,&a,&c).isOk() && &gear.getRigidBodyB()==&b);
	CHECK(api.setActors(first,&a,&c).isOk() && scene.step());
	w.removeConstraint(&gear);
	w.removeConstraint(&second);
	w.removeConstraint(&first);
	w.removeRigidBody(&a);
	w.removeRigidBody(&b);
	w.removeRigidBody(&c);
	return true;
}

bool factory()
{
	btSphereShape shape(btScalar(.1));
	btRigidBody a(1,0,&shape,one), b(1,0,&shape,one), c(1,0,&shape,one);
	Rigid scene;
	auto& w = scene.m_world;
	Resolver resolver;
	resolver.items[0]=&a; resolver.items[1]=&b; resolver.items[2]=&c;
	for (auto* p : resolver.items) w.addRigidBody(p,1,0);
	btPhysXOrdinaryJointFactory manager(w,resolver);
	btPhysXOrdinaryJointRecord record;
	const btConstraintObjectRef ra(1,BT_CONSTRAINT_RIGID_BODY), rb(2,BT_CONSTRAINT_RIGID_BODY), rc(3,BT_CONSTRAINT_RIGID_BODY);
	btPhysXFixedConstraint prototype(a,b,I,I);
	CHECK(prototype.writeDescription(51,ra,rb,record.m_description).isOk());
	CHECK(manager.create(record).isOk());
	auto* j = manager.find(51);
	CHECK(j && !w.getConstraintLifecycle().setActors(*j,&a,&c).isOk());
	CHECK(!manager.setActors(51,rc,rc).isOk() && !a.checkCollideWith(&b));
	CHECK(manager.setActors(51,ra,rc).isOk() && manager.find(51)==j);
	CHECK(a.checkCollideWith(&b) && !a.checkCollideWith(&c));
	manager.removeObject(rb);
	btConstraintValueArray<btPhysXOrdinaryJointRecord> records;
	CHECK(manager.capture(records).isOk() && records.size()==1 && records[0].m_description.m_objects[1]==rc);
	manager.remove(51);
	CHECK(manager.restore(records).isOk() && &manager.find(51)->getRigidBodyB()==&c && scene.step());
	manager.removeObject(rc);
	CHECK(!manager.find(51) && a.checkCollideWith(&c));
	for (auto* p : resolver.items) w.removeRigidBody(p);
	return true;
}

bool shutdown()
{
	Connector connector;
	connector.size = 0;
	btSphereShape shape(btScalar(.1));
	btRigidBody a(1,0,&shape,one);
	{
		Rigid scene;
		scene.m_world.addRigidBody(&a);
		btPhysXCustomConstraint* j;
		CHECK(scene.m_world.getConstraintLifecycle().createConstraint(1,&a,0,connector,shaders,0,SI,j).isOk());
		CHECK(scene.step() && calls==1);
	}
	CHECK(connector.releases==1 && !connector.joint);
	return true;
}
}

int main(int argc, char** argv)
{
	if (argc != 2) return 2;
	const std::string mode = argv[1];
	if (mode=="tree_frames_mixed" || mode=="tree_frames_full") return treeFrames(mode=="tree_frames_mixed")?0:1;
	if (mode=="frames_link_mixed" || mode=="frames_link_full") return linkFrames(mode=="frames_link_mixed")?0:1;
	if (mode.compare(0,7,"frames_")==0) return ordinary(mode.substr(7),true)?0:1;
	if (mode=="dependency") return dependency()?0:1;
	if (mode=="factory") return factory()?0:1;
	if (mode=="shutdown") return shutdown()?0:1;
	if (mode=="hybrid_si" || mode=="hybrid_tgs" || mode.find("disabled_hybrid_")==0) return rigid<Scene>(mode)?0:1;
	if (mode=="same" || mode=="cross" || mode.find("link")!=std::string::npos) return link(mode)?0:1;
	if (mode=="distance" || mode=="fixed" || mode=="spherical" || mode=="revolute" || mode=="prismatic" ||
		mode=="d6" || mode=="gear" || mode=="rack" || mode=="break_builtin" || mode=="break_builtin_si") return ordinary(mode)?0:1;
	return rigid<Rigid>(mode)?0:1;
}
