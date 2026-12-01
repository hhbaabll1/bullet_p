/* PhysX Revolute category integration tests. Distributed under Bullet zlib. */
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/Featherstone/btPhysXMultiBodyRevoluteConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h"
#include "BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletCollision/BroadphaseCollision/btDbvtBroadphase.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include <cstdio>
#include <cstring>
#include <limits>
#define CHECK(x) do{if(!(x)){std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x);return false;}}while(0)
static bool near(btScalar a,btScalar b,btScalar eps=btScalar(2e-2)){return btFabs(a-b)<=eps;}
static btTransform tr(const btVector3& p=btVector3(0,0,0),const btQuaternion& q=btQuaternion::getIdentity())
{return btTransform(q,p);}
static btQuaternion qx(btScalar angle){return btQuaternion(btVector3(1,0,0),angle);}
struct RigidWorld
{
	btDefaultCollisionConfiguration config;btCollisionDispatcher dispatcher;btDbvtBroadphase broad;btSequentialImpulseConstraintSolver solver;
	btDiscreteDynamicsWorld world;btSphereShape shape;
	RigidWorld():dispatcher(&config),world(&dispatcher,&broad,&solver,&config),shape(btScalar(.1)){world.setGravity(btVector3(0,0,0));}
};
struct MultiWorld
{
	btDefaultCollisionConfiguration config;btCollisionDispatcher dispatcher;btDbvtBroadphase broad;btMultiBodyConstraintSolver solver;
	btMultiBodyDynamicsWorld world;btSphereShape shape;
	MultiWorld():dispatcher(&config),world(&dispatcher,&broad,&solver,&config),shape(btScalar(.1)){world.setGravity(btVector3(0,0,0));}
};
static btRigidBody* body(btCollisionShape& shape,btScalar mass,const btVector3& p,const btQuaternion& q=btQuaternion::getIdentity())
{
	btVector3 inertia(0,0,0);if(mass>0)shape.calculateLocalInertia(mass,inertia);
	btRigidBody::btRigidBodyConstructionInfo ci(mass,0,&shape,inertia);btRigidBody* r=new btRigidBody(ci);
	r->setWorldTransform(tr(p,q));r->setDamping(0,0);return r;
}
static void initBase(MultiWorld& w,btMultiBody& m,btMultiBodyLinkCollider& c,const btVector3& p)
{
	m.finalizeMultiDof();m.setLinearDamping(0);m.setAngularDamping(0);m.setBaseWorldTransform(tr(p));
	c.setCollisionShape(&w.shape);c.setWorldTransform(m.getBaseWorldTransform());m.setBaseCollider(&c);
	w.world.addMultiBody(&m);w.world.addCollisionObject(&c,1,0);
}
static bool rows()
{
	btPhysXRevoluteParameters p;btPhysXRevoluteRow r[8];
	CHECK(p.validate().isOk()&&!p.m_limitEnabled&&!p.m_driveEnabled&&p.m_driveLimitsAreForces);
	CHECK(btBuildPhysXRevoluteRows(tr(),tr(),btVector3(0,0,0),btVector3(0,0,0),p,0,r)==5);
	for(int i=0;i<3;++i)CHECK(!r[i].m_angular&&near(r[i].m_linearA[i],1)&&near(r[i].m_linearB[i],-1));
	CHECK(r[3].m_angular&&r[4].m_angular&&near(r[3].m_angularA.y(),btScalar(.5))&&near(r[4].m_angularA.z(),btScalar(.5)));
	CHECK(btBuildPhysXRevoluteRows(tr(),tr(btVector3(0,0,0),qx(btScalar(.7))),btVector3(0,0,0),btVector3(0,0,0),p,btScalar(.7),r)==5);
	CHECK(near(r[3].m_error,0)&&near(r[4].m_error,0));
	CHECK(btBuildPhysXRevoluteRows(tr(btVector3(0,1,0)),tr(btVector3(1,2,0)),btVector3(0,0,0),btVector3(1,0,0),p,0,r)==5);
	CHECK(near(r[0].m_angularA.z(),-1)&&near(r[0].m_angularB.z(),2));
	return true;
}
static bool limit_rows()
{
	btPhysXRevoluteParameters p;btPhysXRevoluteRow r[8];p.m_limitEnabled=true;p.m_lower=btScalar(-.5);p.m_upper=btScalar(.5);
	CHECK(btBuildPhysXRevoluteRows(tr(),tr(),btVector3(0,0,0),btVector3(0,0,0),p,0,r)==7);
	CHECK(r[5].m_limit&&r[6].m_limit&&near(r[5].m_error,btScalar(.5))&&near(r[6].m_error,btScalar(.5)));
	CHECK(near(r[5].m_angularA.x(),-1)&&near(r[6].m_angularA.x(),1)&&near(r[5].m_lower,0));
	CHECK(btBuildPhysXRevoluteRows(tr(),tr(),btVector3(0,0,0),btVector3(0,0,0),p,btScalar(.8),r)==7);
	CHECK(r[6].m_error<0);
	p.m_stiffness=20;p.m_damping=2;
	CHECK(btBuildPhysXRevoluteRows(tr(),tr(),btVector3(0,0,0),btVector3(0,0,0),p,0,r)==5);
	CHECK(btBuildPhysXRevoluteRows(tr(),tr(),btVector3(0,0,0),btVector3(0,0,0),p,btScalar(.8),r)==6&&r[5].m_soft);
	p.m_lower=p.m_upper=0;p.m_driveEnabled=true;
	CHECK(btBuildPhysXRevoluteRows(tr(),tr(),btVector3(0,0,0),btVector3(0,0,0),p,0,r)==6);
	CHECK(!r[5].m_drive&&r[5].m_angular&&near(r[5].m_angularA.x(),btScalar(.5)));
	return true;
}
static bool coefficients()
{
	btPhysXRevoluteParameters p;btPhysXRevoluteRow r[8];p.m_driveEnabled=true;p.m_freeSpin=true;
	p.m_driveVelocity=2;p.m_driveForceLimit=3;p.m_driveGearRatio=4;
	CHECK(btBuildPhysXRevoluteRows(tr(),tr(),btVector3(0,0,0),btVector3(0,0,0),p,0,r)==6);
	CHECK(r[5].m_drive&&near(r[5].m_angularA.x(),-1)&&near(r[5].m_angularB.x(),4));
	CHECK(near(r[5].m_lower,0)&&near(r[5].m_upper,3)&&near(r[5].m_targetVelocity,2));
	p.m_driveVelocity=-2;CHECK(btBuildPhysXRevoluteRows(tr(),tr(),btVector3(0,0,0),btVector3(0,0,0),p,0,r)==6);
	CHECK(near(r[5].m_lower,-3)&&near(r[5].m_upper,0));
	btScalar diagonal,rhs,cfm;p.m_driveEnabled=false;p.m_limitEnabled=true;p.m_restitution=btScalar(.5);p.m_bounceThreshold=btScalar(.1);
	CHECK(btBuildPhysXRevoluteRows(tr(),tr(),btVector3(0,0,0),btVector3(0,0,0),p,btScalar(2),r)==7);
	CHECK(!r[5].m_drive&&r[5].m_limit&&!r[5].m_soft);
	CHECK(btCompletePhysXRevoluteRow(r[6],2,-3,btScalar(.1),btScalar(.2),0,diagonal,rhs,cfm).isOk());
	CHECK(near(diagonal,btScalar(.5))&&rhs>btScalar(.7)&&near(cfm,0));
	p.m_stiffness=20;p.m_damping=2;
	CHECK(btBuildPhysXRevoluteRows(tr(),tr(),btVector3(0,0,0),btVector3(0,0,0),p,btScalar(2),r)==6);
	CHECK(btCompletePhysXRevoluteRow(r[5],2,0,btScalar(.1),btScalar(.2),1,diagonal,rhs,cfm).isOk());
	CHECK(diagonal>0&&rhs>0&&cfm>0);
	return true;
}
static bool rigid_free()
{
	RigidWorld w;btRigidBody* a=body(w.shape,2,btVector3(0,0,0),qx(btScalar(.6)));w.world.addRigidBody(a);
	btPhysXRevoluteConstraint c(tr(),*a,tr());w.world.addConstraint(&c);
	btTypedConstraint::btConstraintInfo1 info;c.getInfo1(&info);CHECK(info.m_numConstraintRows==5&&near(c.getAngle(),btScalar(.6)));
	w.world.stepSimulation(btScalar(.1),0,btScalar(.1));CHECK(c.getStatus().isOk()&&near(a->getAngularVelocity().x(),0));
	a->setWorldTransform(tr(btVector3(0,0,0),btQuaternion(btVector3(0,1,0),btScalar(.5))));
	w.world.stepSimulation(btScalar(.1),0,btScalar(.1));CHECK(a->getAngularVelocity().y()<0);
	w.world.removeConstraint(&c);w.world.removeRigidBody(a);delete a;return true;
}
static bool rigid_limit(bool upper)
{
	RigidWorld w;btRigidBody* a=body(w.shape,2,btVector3(0,0,0),qx(upper?btScalar(1):btScalar(-1)));w.world.addRigidBody(a);
	btPhysXRevoluteConstraint c(tr(),*a,tr());btPhysXRevoluteParameters p;p.m_limitEnabled=true;p.m_lower=btScalar(-.5);p.m_upper=btScalar(.5);
	CHECK(c.setParameters(p).isOk());w.world.addConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&(upper?a->getAngularVelocity().x()<0:a->getAngularVelocity().x()>0));
	w.world.removeConstraint(&c);w.world.removeRigidBody(a);delete a;return true;
}
static bool rigid_upper(){return rigid_limit(true);}static bool rigid_lower(){return rigid_limit(false);}
static bool rigid_soft()
{
	RigidWorld w;btRigidBody* a=body(w.shape,2,btVector3(0,0,0),qx(btScalar(1)));w.world.addRigidBody(a);
	btPhysXRevoluteConstraint c(tr(),*a,tr());btPhysXRevoluteParameters p;p.m_limitEnabled=true;p.m_upper=btScalar(.5);p.m_stiffness=50;p.m_damping=4;
	CHECK(c.setParameters(p).isOk());w.world.addConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&a->getAngularVelocity().x()<0);
	CHECK(near(c.getVelocity(),a->getAngularVelocity().length()));
	w.world.removeConstraint(&c);w.world.removeRigidBody(a);delete a;return true;
}
static bool rigid_drive()
{
	RigidWorld w;btRigidBody* a=body(w.shape,2,btVector3(0,0,0));w.world.addRigidBody(a);
	btPhysXRevoluteConstraint c(*a,tr(),tr());btPhysXRevoluteParameters p;p.m_driveEnabled=true;p.m_driveVelocity=1;p.m_driveForceLimit=10;
	CHECK(c.setParameters(p).isOk());w.world.addConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&a->getAngularVelocity().x()<0);
	a->setAngularVelocity(btVector3(-2,0,0));p.m_freeSpin=true;CHECK(c.setParameters(p).isOk());
	w.world.stepSimulation(btScalar(.1),0,btScalar(.1));CHECK(a->getAngularVelocity().x()<btScalar(-1.8));
	w.world.removeConstraint(&c);w.world.removeRigidBody(a);delete a;return true;
}
static bool rigid_pair()
{
	RigidWorld w;btRigidBody* a=body(w.shape,2,btVector3(0,0,0));btRigidBody* b=body(w.shape,3,btVector3(0,0,0));
	w.world.addRigidBody(a);w.world.addRigidBody(b);btPhysXRevoluteConstraint c(*a,*b,tr(),tr());btPhysXRevoluteParameters p;
	p.m_driveEnabled=true;p.m_driveVelocity=1;p.m_driveGearRatio=2;p.m_driveForceLimit=10;
	CHECK(c.setParameters(p).isOk());w.world.addConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&a->getAngularVelocity().x()<0&&b->getAngularVelocity().x()>0);
	w.world.removeConstraint(&c);w.world.removeRigidBody(a);w.world.removeRigidBody(b);delete a;delete b;return true;
}
static bool rigid_break()
{
	RigidWorld w;btRigidBody* b=body(w.shape,2,btVector3(0,0,0),qx(btScalar(1)));w.world.addRigidBody(b);
	btPhysXRevoluteConstraint c(tr(),*b,tr());btPhysXRevoluteParameters p;p.m_limitEnabled=true;p.m_upper=btScalar(.5);
	CHECK(c.setParameters(p).isOk());btConstraintCommonParameters common=c.getCommonParameters();common.m_breakTorque=btScalar(.01);
	CHECK(c.setCommonParameters(common).isOk());w.world.addConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.isBroken()&&c.getRevoluteFeedback().m_appliedTorqueBodyB.length()>0);
	btTypedConstraint::btConstraintInfo1 info;c.getInfo1(&info);CHECK(info.m_numConstraintRows==0);
	c.repair();c.getInfo1(&info);CHECK(info.m_numConstraintRows==7);
	w.world.removeConstraint(&c);w.world.removeRigidBody(b);delete b;return true;
}
static bool extended_limits()
{
	RigidWorld w;btRigidBody* b=body(w.shape,2,btVector3(0,0,0));w.world.addRigidBody(b);
	btPhysXRevoluteConstraint c(tr(),*b,tr());btPhysXRevoluteParameters p;p.m_extendedLimits=true;
	CHECK(c.setParameters(p).isOk());btTypedConstraint::btConstraintInfo1 info;
	c.getInfo1(&info);b->setWorldTransform(tr(btVector3(0,0,0),qx(btScalar(2))));c.getInfo1(&info);
	CHECK(near(c.getAngle(),btScalar(2)));
	b->setWorldTransform(tr(btVector3(0,0,0),qx(btScalar(4))));c.getInfo1(&info);
	CHECK(near(c.getAngle(),btScalar(4)));
	p.m_extendedLimits=false;CHECK(c.setParameters(p).isOk());c.getInfo1(&info);
	CHECK(near(c.getAngle(),btScalar(4)-SIMD_2_PI));
	w.world.removeRigidBody(b);delete b;return true;
}
static btScalar driveStep(bool forceUnits)
{
	RigidWorld w;btRigidBody* b=body(w.shape,2,btVector3(0,0,0));w.world.addRigidBody(b);
	btPhysXRevoluteConstraint c(tr(),*b,tr());btPhysXRevoluteParameters p;
	p.m_driveEnabled=true;p.m_driveVelocity=100;p.m_driveForceLimit=btScalar(.01);p.m_driveLimitsAreForces=forceUnits;
	c.setParameters(p);w.world.addConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	const btScalar speed=b->getAngularVelocity().x();w.world.removeConstraint(&c);w.world.removeRigidBody(b);delete b;
	return speed;
}
static bool drive_units()
{
	const btScalar impulseSpeed=driveStep(false),forceSpeed=driveStep(true);
	CHECK(impulseSpeed>btScalar(.5)&&forceSpeed>0);
	CHECK(near(forceSpeed,impulseSpeed*btScalar(.1),btScalar(.02)));
	return true;
}
static bool multibody_world()
{
	MultiWorld w;btMultiBody mb(0,2,btVector3(1,1,1),false,false);btMultiBodyLinkCollider col(&mb,-1);initBase(w,mb,col,btVector3(1,0,0));
	btPhysXMultiBodyRevoluteConstraint c(btPhysXRevoluteEndpoint(&mb,-1),btPhysXRevoluteEndpoint(),tr(),tr());
	w.world.addMultiBodyConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&mb.getBaseVel().x()<0);
	w.world.removeMultiBodyConstraint(&c);w.world.removeCollisionObject(&col);w.world.removeMultiBody(&mb);mb.setBaseCollider(0);return true;
}
static bool multibody_drive()
{
	MultiWorld w;btMultiBody mb(0,2,btVector3(1,1,1),false,false);btMultiBodyLinkCollider col(&mb,-1);
	initBase(w,mb,col,btVector3(0,0,0));
	btPhysXMultiBodyRevoluteConstraint c(btPhysXRevoluteEndpoint(),btPhysXRevoluteEndpoint(&mb,-1),tr(),tr());
	btPhysXRevoluteParameters p;p.m_driveEnabled=true;p.m_driveVelocity=1;p.m_driveForceLimit=10;
	CHECK(c.setParameters(p).isOk());w.world.addMultiBodyConstraint(&c);
	w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&mb.getBaseOmega().x()>0&&near(c.getVelocity(),mb.getBaseOmega().length()));
	w.world.removeMultiBodyConstraint(&c);w.world.removeCollisionObject(&col);w.world.removeMultiBody(&mb);mb.setBaseCollider(0);return true;
}
static bool multibody_limit()
{
	MultiWorld w;btMultiBody mb(0,2,btVector3(1,1,1),false,false);btMultiBodyLinkCollider col(&mb,-1);
	initBase(w,mb,col,btVector3(0,0,0));
	mb.setBaseWorldTransform(tr(btVector3(0,0,0),qx(btScalar(1))));col.setWorldTransform(mb.getBaseWorldTransform());
	btPhysXMultiBodyRevoluteConstraint c(btPhysXRevoluteEndpoint(),btPhysXRevoluteEndpoint(&mb,-1),tr(),tr());
	btPhysXRevoluteParameters p;p.m_limitEnabled=true;p.m_lower=btScalar(-.5);p.m_upper=btScalar(.5);
	CHECK(c.setParameters(p).isOk());w.world.addMultiBodyConstraint(&c);
	w.world.stepSimulation(btScalar(.1),0,btScalar(.1));CHECK(c.getStatus().isOk()&&mb.getBaseOmega().x()<0);
	w.world.removeMultiBodyConstraint(&c);w.world.removeCollisionObject(&col);w.world.removeMultiBody(&mb);mb.setBaseCollider(0);return true;
}
static bool multibody_mixed()
{
	MultiWorld w;btMultiBody mb(0,2,btVector3(1,1,1),false,false);btMultiBodyLinkCollider col(&mb,-1);initBase(w,mb,col,btVector3(1,0,0));
	btRigidBody* rb=body(w.shape,3,btVector3(0,0,0));w.world.addRigidBody(rb);
	btPhysXMultiBodyRevoluteConstraint c(btPhysXRevoluteEndpoint(rb),btPhysXRevoluteEndpoint(&mb,-1),tr(),tr());
	w.world.addMultiBodyConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&mb.getBaseVel().x()<0&&rb->getLinearVelocity().x()>0);
	w.world.removeMultiBodyConstraint(&c);w.world.removeRigidBody(rb);delete rb;
	w.world.removeCollisionObject(&col);w.world.removeMultiBody(&mb);mb.setBaseCollider(0);return true;
}
static bool multibody_cross_tree()
{
	MultiWorld w;btMultiBody a(0,2,btVector3(1,1,1),false,false),b(0,3,btVector3(1,1,1),false,false);
	btMultiBodyLinkCollider ca(&a,-1),cb(&b,-1);initBase(w,a,ca,btVector3(1,0,0));initBase(w,b,cb,btVector3(0,0,0));
	btPhysXMultiBodyRevoluteConstraint c(btPhysXRevoluteEndpoint(&a,-1),btPhysXRevoluteEndpoint(&b,-1),tr(),tr());
	w.world.addMultiBodyConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&a.getBaseVel().x()<0&&b.getBaseVel().x()>0);
	w.world.removeMultiBodyConstraint(&c);w.world.removeCollisionObject(&ca);w.world.removeCollisionObject(&cb);
	w.world.removeMultiBody(&a);w.world.removeMultiBody(&b);a.setBaseCollider(0);b.setBaseCollider(0);return true;
}
static bool multibody_same_tree()
{
	MultiWorld w;btMultiBody mb(2,0,btVector3(0,0,0),true,false);
	mb.setupPrismatic(0,2,btVector3(1,1,1),-1,btQuaternion::getIdentity(),btVector3(1,0,0),btVector3(0,0,0),btVector3(0,0,0),true);
	mb.setupPrismatic(1,3,btVector3(1,1,1),-1,btQuaternion::getIdentity(),btVector3(1,0,0),btVector3(0,0,0),btVector3(0,0,0),true);
	mb.finalizeMultiDof();mb.setLinearDamping(0);mb.setAngularDamping(0);
	btMultiBodyLinkCollider ca(&mb,0),cb(&mb,1);ca.setCollisionShape(&w.shape);cb.setCollisionShape(&w.shape);
	ca.setWorldTransform(tr());cb.setWorldTransform(tr());mb.getLink(0).m_collider=&ca;mb.getLink(1).m_collider=&cb;
	w.world.addMultiBody(&mb);w.world.addCollisionObject(&ca,1,0);w.world.addCollisionObject(&cb,1,0);
	btPhysXMultiBodyRevoluteConstraint c(btPhysXRevoluteEndpoint(&mb,0),btPhysXRevoluteEndpoint(&mb,1),tr(),tr(btVector3(1,0,0)));
	w.world.addMultiBodyConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&mb.getJointVel(0)*mb.getJointVel(1)<0);
	w.world.removeMultiBodyConstraint(&c);w.world.removeCollisionObject(&ca);w.world.removeCollisionObject(&cb);w.world.removeMultiBody(&mb);
	mb.getLink(0).m_collider=0;mb.getLink(1).m_collider=0;return true;
}
struct Resolver:btPhysXRevoluteResolver
{
	btRigidBody* rb;btMultiBody* mb;
	Resolver(btRigidBody* b=0,btMultiBody* m=0):rb(b),mb(m){}
	virtual btConstraintStatus resolve(const btConstraintObjectRef& r,btPhysXRevoluteEndpoint& e) const
	{
		if(r.m_id==1&&r.m_domain==BT_CONSTRAINT_RIGID_BODY&&rb)e=btPhysXRevoluteEndpoint(rb);
		else if(r.m_id==2&&r.m_domain==BT_CONSTRAINT_MULTIBODY_LINK&&mb)e=btPhysXRevoluteEndpoint(mb,r.m_link);
		else return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE,"endpoint missing");
		return btConstraintStatus();
	}
};
static bool factory()
{
	RigidWorld w;btRigidBody* rb=body(w.shape,2,btVector3(0,0,0));w.world.addRigidBody(rb);Resolver resolver(rb);btPhysXRevoluteFactory f(w.world,resolver);
	btPhysXRevoluteConstraint proto(tr(),*rb,tr());btPhysXRevoluteParameters p;p.m_driveEnabled=true;p.m_driveVelocity=1;p.m_driveGearRatio=2;
	CHECK(proto.setParameters(p).isOk());btConstraintDescription d;
	CHECK(proto.writeDescription(51,btConstraintObjectRef(),btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY),d).isOk());
	CHECK(d.m_payload.size()==75&&f.create(d).isOk()&&f.find(51));
	btConstraintDescriptionGraph graph;graph.m_objects.push_back(d.m_objects[0]);graph.m_objects.push_back(d.m_objects[1]);graph.m_constraints.push_back(d);
	btAlignedObjectArray<unsigned char> bytes;CHECK(btConstraintDescriptionImporter::writeBinary(graph,bytes).isOk());
	btConstraintDescriptionGraph loaded;CHECK(btConstraintDescriptionImporter::readBinary(&bytes[0],bytes.size(),loaded).isOk());
	CHECK(loaded.m_constraints[0].m_category==BT_CONSTRAINT_CATEGORY_REVOLUTE);
	d.m_common.m_inverseInertiaScale[1]=0;CHECK(f.update(51,d).isOk());
	CHECK(near(f.find(51)->getCommonParameters().m_inverseInertiaScale[1],0));
	d.m_common.m_inverseInertiaScale[1]=1;CHECK(f.update(51,d).isOk());
	w.world.stepSimulation(btScalar(.1),0,btScalar(.1));CHECK(rb->getAngularVelocity().x()>0);
	f.removeObject(btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY));CHECK(!f.find(51));
	w.world.removeRigidBody(rb);delete rb;return true;
}
static bool invalid()
{
	btPhysXRevoluteParameters p;p.m_lower=1;p.m_upper=-1;CHECK(!p.validate().isOk());
	p=btPhysXRevoluteParameters();p.m_driveGearRatio=0;CHECK(!p.validate().isOk());
	p=btPhysXRevoluteParameters();p.m_restitution=2;CHECK(!p.validate().isOk());
	RigidWorld w;btRigidBody* rb=body(w.shape,2,btVector3(0,0,0));w.world.addRigidBody(rb);Resolver resolver(rb);btPhysXRevoluteFactory f(w.world,resolver);
	btPhysXRevoluteConstraint proto(*rb,tr(),tr());btConstraintDescription d;
	CHECK(proto.writeDescription(52,btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY),btConstraintObjectRef(),d).isOk());
	d.m_payload[0]=2;CHECK(!f.canCreate(d).isOk());d.m_payload[0]=1;
	d.m_objects[1]=d.m_objects[0];CHECK(!f.canCreate(d).isOk());
	w.world.removeRigidBody(rb);delete rb;return true;
}
int main(int argc,char** argv)
{
	if(argc!=2)return 2;
	struct Case{const char* name;bool(*run)();} cases[]={
		{"rows",rows},{"limit_rows",limit_rows},{"coefficients",coefficients},{"rigid_free",rigid_free},
		{"rigid_upper",rigid_upper},{"rigid_lower",rigid_lower},{"rigid_soft",rigid_soft},{"rigid_drive",rigid_drive},
		{"rigid_pair",rigid_pair},{"rigid_break",rigid_break},{"extended_limits",extended_limits},{"drive_units",drive_units},
		{"multibody_world",multibody_world},{"multibody_drive",multibody_drive},{"multibody_limit",multibody_limit},
		{"multibody_mixed",multibody_mixed},
		{"multibody_cross_tree",multibody_cross_tree},{"multibody_same_tree",multibody_same_tree},{"factory",factory},{"invalid",invalid}};
	for(unsigned i=0;i<sizeof(cases)/sizeof(cases[0]);++i)if(std::strcmp(argv[1],cases[i].name)==0)
	{if(!cases[i].run())return 1;std::printf("PASS %s (%s)\n",argv[1],sizeof(btScalar)==8?"double":"float");return 0;}
	return 2;
}
