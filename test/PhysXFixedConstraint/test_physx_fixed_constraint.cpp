/* PhysX Fixed category integration tests. Distributed under Bullet zlib. */
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include "BulletDynamics/Featherstone/btPhysXMultiBodyFixedConstraint.h"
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
#include <cmath>
#include <limits>
#define CHECK(x) do{if(!(x)){std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x);return false;}}while(0)
static bool near(btScalar a,btScalar b,btScalar eps=btScalar(2e-2)){return btFabs(a-b)<=eps;}
static btTransform tr(const btVector3& p=btVector3(0,0,0),const btQuaternion& q=btQuaternion::getIdentity())
{return btTransform(q,p);}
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
	btPhysXFixedRow r[6];btBuildPhysXFixedRows(tr(),tr(btVector3(1,2,3)),btVector3(0,0,0),btVector3(1,2,3),r);
	for(int i=0;i<3;++i)
	{
		CHECK(!r[i].m_angular&&near(r[i].m_error,btScalar(-i-1)));
		CHECK(near(r[i].m_linearA[i],1)&&near(r[i].m_linearB[i],-1));
		CHECK(near(r[i].m_angularB.length(),0));
		CHECK(r[i+3].m_angular&&near(r[i+3].m_error,0)&&near(r[i+3].m_angularA[i],btScalar(.5)));
	}
	CHECK(near(r[0].m_angularA.length(),0));
	btBuildPhysXFixedRows(tr(btVector3(0,1,0)),tr(btVector3(1,2,0)),btVector3(0,0,0),btVector3(1,0,0),r);
	CHECK(near(r[0].m_angularA.z(),-1)&&near(r[0].m_angularB.z(),2));
	const btQuaternion q(btVector3(0,0,1),SIMD_HALF_PI);
	btBuildPhysXFixedRows(tr(),tr(btVector3(0,0,0),q),btVector3(0,0,0),btVector3(0,0,0),r);
	CHECK(r[5].m_error<btScalar(-.7)&&r[5].m_angularA.z()>btScalar(.3));
	btBuildPhysXFixedRows(tr(),tr(btVector3(0,0,0),-q),btVector3(0,0,0),btVector3(0,0,0),r);
	CHECK(r[5].m_error<btScalar(-.7)); // quaternion double-cover chooses the same neighborhood
	btPhysXFixedEndpoint endpoint;endpoint.m_actorToCom=tr(btVector3(btScalar(.5),0,0));
	btConstraintLocalFrame actorFrame;actorFrame.m_space=BT_CONSTRAINT_ACTOR_FRAME;actorFrame.m_transform=tr(btVector3(btScalar(.25),0,0));
	CHECK(near(endpoint.frameWorld(actorFrame).getOrigin().x(),btScalar(.75)));
	actorFrame.m_space=BT_CONSTRAINT_WORLD_FRAME;CHECK(near(endpoint.frameWorld(actorFrame).getOrigin().x(),btScalar(.25)));
	return true;
}
static bool rigid()
{
	RigidWorld w;btRigidBody* a=body(w.shape,2,btVector3(1,0,0),btQuaternion(btVector3(0,0,1),btScalar(.5)));w.world.addRigidBody(a);
	btPhysXFixedConstraint c(*a,tr(),tr());w.world.addConstraint(&c);
	btTypedConstraint::btConstraintInfo1 info;c.getInfo1(&info);CHECK(info.m_numConstraintRows==6);
	w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&a->getLinearVelocity().x()<0&&a->getAngularVelocity().z()<0);
	CHECK(c.getFixedFeedback().m_appliedForceBodyA.x()<0&&c.getFixedFeedback().m_appliedTorqueBodyA.z()<0);
	w.world.removeConstraint(&c);w.world.removeRigidBody(a);delete a;return true;
}
static bool rigid_pair_and_break()
{
	RigidWorld w;btRigidBody* a=body(w.shape,2,btVector3(1,0,0));btRigidBody* b=body(w.shape,3,btVector3(0,0,0));
	w.world.addRigidBody(a);w.world.addRigidBody(b);
	btPhysXFixedConstraint c(*a,*b,tr(),tr());btConstraintCommonParameters common;
	common.m_outputForce=true;common.m_inverseMassScale[0]=0;common.m_inverseInertiaScale[0]=0;common.m_breakForce=1;
	CHECK(c.setCommonParameters(common).isOk());w.world.addConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(near(a->getLinearVelocity().x(),0)&&b->getLinearVelocity().x()>0&&c.isBroken());
	btTypedConstraint::btConstraintInfo1 info;c.getInfo1(&info);CHECK(info.m_numConstraintRows==0);
	btConstraintDescription brokenDescription;
	CHECK(c.writeDescription(61,btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY),btConstraintObjectRef(2,BT_CONSTRAINT_RIGID_BODY),brokenDescription).isOk());
	CHECK(brokenDescription.m_payload.size()==2&&brokenDescription.m_payload[1]==1);
	c.repair();c.getInfo1(&info);CHECK(info.m_numConstraintRows==6);
	common.m_enabled=false;CHECK(c.setCommonParameters(common).isOk());c.getInfo1(&info);CHECK(info.m_numConstraintRows==0);
	w.world.removeConstraint(&c);w.world.removeRigidBody(a);w.world.removeRigidBody(b);delete a;delete b;return true;
}
static bool rigid_offset()
{
	RigidWorld w;btRigidBody* a=body(w.shape,2,btVector3(1,0,0));w.world.addRigidBody(a);
	btPhysXFixedConstraint c(*a,tr(btVector3(0,1,0)),tr(btVector3(0,1,0)));
	btPhysXFixedRow rows[6];btBuildPhysXFixedRows(a->getCenterOfMassTransform()*tr(btVector3(0,1,0)),
		tr(btVector3(0,1,0)),a->getCenterOfMassPosition(),btVector3(0,0,0),rows);
	CHECK(near(rows[0].m_angularA.z(),-1));
	w.world.addConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&a->getLinearVelocity().x()<0);
	CHECK(c.getFixedFeedback().m_appliedForceBodyA.x()<0);
	w.world.removeConstraint(&c);w.world.removeRigidBody(a);delete a;return true;
}
static bool rigid_residual()
{
	RigidWorld w;btRigidBody* a=body(w.shape,2,btVector3(1,0,0),btQuaternion(btVector3(0,0,1),btScalar(.5)));w.world.addRigidBody(a);
	btPhysXFixedConstraint c(*a,tr(),tr());w.world.addConstraint(&c);
	for(int i=0;i<80;++i)w.world.stepSimulation(btScalar(.01),0,btScalar(.01));
	CHECK(c.getStatus().isOk()&&a->getCenterOfMassPosition().length()<btScalar(.05));
	CHECK(btFabs(a->getOrientation().getAngle())<btScalar(.1));
	w.world.removeConstraint(&c);w.world.removeRigidBody(a);delete a;return true;
}
static bool angular_break()
{
	RigidWorld w;btRigidBody* a=body(w.shape,2,btVector3(0,0,0),btQuaternion(btVector3(0,0,1),btScalar(.5)));w.world.addRigidBody(a);
	btPhysXFixedConstraint c(*a,tr(),tr());btConstraintCommonParameters common;common.m_breakTorque=btScalar(.001);
	CHECK(c.setCommonParameters(common).isOk());w.world.addConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&c.isBroken()&&near(c.getFixedFeedback().m_appliedForceBodyA.length(),0));
	w.world.removeConstraint(&c);w.world.removeRigidBody(a);delete a;return true;
}
static bool multibody_world()
{
	MultiWorld w;btMultiBody mb(0,2,btVector3(1,1,1),false,false);btMultiBodyLinkCollider col(&mb,-1);
	initBase(w,mb,col,btVector3(1,0,0));
	btPhysXMultiBodyFixedConstraint c(btPhysXFixedEndpoint(&mb,-1),btPhysXFixedEndpoint(),tr(),tr());
	w.world.addMultiBodyConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&mb.getBaseVel().x()<0);
	w.world.removeMultiBodyConstraint(&c);w.world.removeCollisionObject(&col);w.world.removeMultiBody(&mb);mb.setBaseCollider(0);return true;
}
static bool multibody_mixed()
{
	MultiWorld w;btMultiBody mb(0,2,btVector3(1,1,1),false,false);btMultiBodyLinkCollider col(&mb,-1);
	initBase(w,mb,col,btVector3(1,0,0));btRigidBody* rb=body(w.shape,3,btVector3(0,0,0));w.world.addRigidBody(rb);
	btPhysXMultiBodyFixedConstraint c(btPhysXFixedEndpoint(rb),btPhysXFixedEndpoint(&mb,-1),tr(),tr());
	w.world.addMultiBodyConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&mb.getBaseVel().x()<0&&rb->getLinearVelocity().x()>0);
	w.world.removeMultiBodyConstraint(&c);w.world.removeRigidBody(rb);delete rb;
	w.world.removeCollisionObject(&col);w.world.removeMultiBody(&mb);mb.setBaseCollider(0);return true;
}
static bool multibody_cross_tree()
{
	MultiWorld w;btMultiBody a(0,2,btVector3(1,1,1),false,false),b(0,3,btVector3(1,1,1),false,false);
	btMultiBodyLinkCollider ca(&a,-1),cb(&b,-1);initBase(w,a,ca,btVector3(1,0,0));initBase(w,b,cb,btVector3(0,0,0));
	btPhysXMultiBodyFixedConstraint c(btPhysXFixedEndpoint(&a,-1),btPhysXFixedEndpoint(&b,-1),tr(),tr());
	w.world.addMultiBodyConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&a.getBaseVel().x()<0&&b.getBaseVel().x()>0);
	CHECK(near(a.getBaseVel().x()*2+b.getBaseVel().x()*3,0,btScalar(.02)));
	w.world.removeMultiBodyConstraint(&c);w.world.removeCollisionObject(&ca);w.world.removeCollisionObject(&cb);
	w.world.removeMultiBody(&a);w.world.removeMultiBody(&b);a.setBaseCollider(0);b.setBaseCollider(0);return true;
}
static bool multibody_link()
{
	MultiWorld w;btMultiBody mb(1,0,btVector3(0,0,0),true,false);
	mb.setupPrismatic(0,2,btVector3(1,1,1),-1,btQuaternion::getIdentity(),btVector3(1,0,0),btVector3(0,0,0),btVector3(0,0,0),true);
	mb.finalizeMultiDof();mb.setLinearDamping(0);mb.setAngularDamping(0);
	btMultiBodyLinkCollider col(&mb,0);col.setCollisionShape(&w.shape);col.setWorldTransform(tr());mb.getLink(0).m_collider=&col;
	w.world.addMultiBody(&mb);w.world.addCollisionObject(&col,1,0);
	btPhysXMultiBodyFixedConstraint c(btPhysXFixedEndpoint(&mb,0),btPhysXFixedEndpoint(),tr(),tr(btVector3(1,0,0)));
	w.world.addMultiBodyConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&mb.getJointVel(0)>0);
	w.world.removeMultiBodyConstraint(&c);w.world.removeCollisionObject(&col);w.world.removeMultiBody(&mb);mb.getLink(0).m_collider=0;return true;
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
	btPhysXMultiBodyFixedConstraint c(btPhysXFixedEndpoint(&mb,0),btPhysXFixedEndpoint(&mb,1),tr(),tr(btVector3(1,0,0)));
	w.world.addMultiBodyConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&mb.getJointVel(0)*mb.getJointVel(1)<0);
	CHECK(near(2*mb.getJointVel(0)+3*mb.getJointVel(1),0,btScalar(.03)));
	w.world.removeMultiBodyConstraint(&c);w.world.removeCollisionObject(&ca);w.world.removeCollisionObject(&cb);w.world.removeMultiBody(&mb);
	mb.getLink(0).m_collider=0;mb.getLink(1).m_collider=0;return true;
}
static bool multibody_scale_break()
{
	MultiWorld w;btMultiBody a(0,2,btVector3(1,1,1),false,false),b(0,3,btVector3(1,1,1),false,false);
	btMultiBodyLinkCollider ca(&a,-1),cb(&b,-1);initBase(w,a,ca,btVector3(1,0,0));initBase(w,b,cb,btVector3(0,0,0));
	btPhysXMultiBodyFixedConstraint c(btPhysXFixedEndpoint(&a,-1),btPhysXFixedEndpoint(&b,-1),tr(),tr());
	btConstraintCommonParameters common;common.m_inverseMassScale[0]=0;common.m_inverseInertiaScale[0]=0;common.m_breakForce=btScalar(.1);
	CHECK(c.setCommonParameters(common).isOk());w.world.addMultiBodyConstraint(&c);w.world.stepSimulation(btScalar(.1),0,btScalar(.1));
	CHECK(c.getStatus().isOk()&&near(a.getBaseVel().x(),0)&&b.getBaseVel().x()>0&&c.isBroken());
	w.world.removeMultiBodyConstraint(&c);w.world.removeCollisionObject(&ca);w.world.removeCollisionObject(&cb);
	w.world.removeMultiBody(&a);w.world.removeMultiBody(&b);a.setBaseCollider(0);b.setBaseCollider(0);return true;
}
struct Resolver:btPhysXFixedResolver
{
	btRigidBody* a;btRigidBody* b;btMultiBody* mb;
	Resolver(btRigidBody* aa=0,btRigidBody* bb=0,btMultiBody* m=0):a(aa),b(bb),mb(m){}
	virtual btConstraintStatus resolve(const btConstraintObjectRef& r,btPhysXFixedEndpoint& e) const
	{
		if(r.m_id==1&&r.m_domain==BT_CONSTRAINT_RIGID_BODY&&a)e=btPhysXFixedEndpoint(a);
		else if(r.m_id==2&&r.m_domain==BT_CONSTRAINT_RIGID_BODY&&b)e=btPhysXFixedEndpoint(b);
		else if(r.m_id==3&&r.m_domain==BT_CONSTRAINT_MULTIBODY_LINK&&mb)e=btPhysXFixedEndpoint(mb,r.m_link);
		else return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE,"test endpoint missing");
		return btConstraintStatus();
	}
};
static bool factory()
{
	RigidWorld w;btRigidBody* a=body(w.shape,2,btVector3(1,0,0));btRigidBody* b=body(w.shape,3,btVector3(0,0,0));
	w.world.addRigidBody(a);w.world.addRigidBody(b);Resolver resolver(a,b);btPhysXFixedFactory f(w.world,resolver);
	btPhysXFixedConstraint proto(*a,*b,tr(),tr());btConstraintDescription d;
	CHECK(proto.writeDescription(41,btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY),btConstraintObjectRef(2,BT_CONSTRAINT_RIGID_BODY),d).isOk());
	CHECK(d.m_category==BT_CONSTRAINT_CATEGORY_FIXED&&d.m_payload.size()==2);
	CHECK(f.create(d).isOk()&&f.find(41)&&!a->checkCollideWith(b));
	btConstraintDescriptionGraph graph;graph.m_objects.push_back(d.m_objects[0]);graph.m_objects.push_back(d.m_objects[1]);graph.m_constraints.push_back(d);
	btAlignedObjectArray<unsigned char> bytes;CHECK(btConstraintDescriptionImporter::writeBinary(graph,bytes).isOk());
	btConstraintDescriptionGraph loaded;CHECK(btConstraintDescriptionImporter::readBinary(&bytes[0],bytes.size(),loaded).isOk());
	CHECK(loaded.m_constraints[0].m_category==BT_CONSTRAINT_CATEGORY_FIXED);
	d.m_common.m_collisionEnabled=true;CHECK(f.update(41,d).isOk()&&a->checkCollideWith(b));
	w.world.stepSimulation(btScalar(.1),0,btScalar(.1));CHECK(a->getLinearVelocity().x()<0);
	f.removeObject(btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY));CHECK(!f.find(41));
	btConstraintDescription reversed;
	CHECK(proto.writeDescription(43,btConstraintObjectRef(),btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY),reversed).isOk());
	reversed.m_common.m_inverseMassScale[0]=1;reversed.m_common.m_inverseMassScale[1]=0;
	reversed.m_common.m_inverseInertiaScale[0]=1;reversed.m_common.m_inverseInertiaScale[1]=0;
	CHECK(f.create(reversed).isOk()&&near(f.find(43)->getCommonParameters().m_inverseMassScale[0],0));
	CHECK(near(f.find(43)->getCommonParameters().m_inverseInertiaScale[0],0));
	reversed.m_common.m_inverseMassScale[1]=1;reversed.m_common.m_inverseInertiaScale[1]=1;
	CHECK(f.update(43,reversed).isOk()&&near(f.find(43)->getCommonParameters().m_inverseMassScale[0],1));
	f.removeObject(btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY));CHECK(!f.find(43));
	w.world.removeRigidBody(a);w.world.removeRigidBody(b);delete a;delete b;return true;
}
static bool factory_multibody()
{
	MultiWorld w;btMultiBody mb(1,2,btVector3(1,1,1),false,false);
	mb.setupPrismatic(0,1,btVector3(1,1,1),-1,btQuaternion::getIdentity(),btVector3(1,0,0),btVector3(0,0,0),btVector3(0,0,0),true);
	mb.finalizeMultiDof();mb.setLinearDamping(0);mb.setAngularDamping(0);mb.setBaseWorldTransform(tr(btVector3(1,0,0)));
	Resolver resolver(0,0,&mb);btPhysXFixedFactory f(w.world,resolver);
	btPhysXMultiBodyFixedConstraint base(btPhysXFixedEndpoint(&mb,-1),btPhysXFixedEndpoint(),tr(),tr());
	btPhysXMultiBodyFixedConstraint link(btPhysXFixedEndpoint(&mb,0),btPhysXFixedEndpoint(),tr(),tr());
	btConstraintDescription baseDesc,linkDesc;
	CHECK(base.writeDescription(51,btConstraintObjectRef(),btConstraintObjectRef(3,BT_CONSTRAINT_MULTIBODY_LINK,-1),baseDesc).isOk());
	CHECK(link.writeDescription(52,btConstraintObjectRef(3,BT_CONSTRAINT_MULTIBODY_LINK,0),btConstraintObjectRef(),linkDesc).isOk());
	baseDesc.m_common.m_inverseMassScale[0]=1;baseDesc.m_common.m_inverseMassScale[1]=0;
	baseDesc.m_common.m_inverseInertiaScale[0]=1;baseDesc.m_common.m_inverseInertiaScale[1]=0;
	CHECK(f.canCreate(baseDesc).m_code==BT_CONSTRAINT_MISSING_REFERENCE);
	w.world.addMultiBody(&mb);
	CHECK(f.canCreate(baseDesc).m_code==BT_CONSTRAINT_UNSUPPORTED);
	btMultiBodyLinkCollider baseCol(&mb,-1),linkCol(&mb,0);baseCol.setCollisionShape(&w.shape);linkCol.setCollisionShape(&w.shape);
	baseCol.setWorldTransform(mb.getBaseWorldTransform());linkCol.setWorldTransform(tr());
	mb.setBaseCollider(&baseCol);mb.getLink(0).m_collider=&linkCol;
	w.world.addCollisionObject(&baseCol,1,0);w.world.addCollisionObject(&linkCol,1,0);
	CHECK(f.create(baseDesc).isOk()&&f.create(linkDesc).isOk());
	CHECK(near(f.find(51)->getCommonParameters().m_inverseMassScale[0],0));
	baseDesc.m_common.m_inverseMassScale[1]=1;baseDesc.m_common.m_inverseInertiaScale[1]=1;
	CHECK(f.update(51,baseDesc).isOk()&&near(f.find(51)->getCommonParameters().m_inverseMassScale[0],1));
	f.removeObject(btConstraintObjectRef(3,BT_CONSTRAINT_MULTIBODY_LINK,0));
	CHECK(f.find(51)!=0&&f.find(52)==0);
	w.world.stepSimulation(btScalar(.1),0,btScalar(.1));CHECK(mb.getBaseVel().x()<0);
	f.removeObject(btConstraintObjectRef(3,BT_CONSTRAINT_MULTIBODY_LINK,-1));CHECK(f.find(51)==0);
	w.world.removeCollisionObject(&baseCol);w.world.removeCollisionObject(&linkCol);w.world.removeMultiBody(&mb);
	mb.setBaseCollider(0);mb.getLink(0).m_collider=0;return true;
}
static bool invalid()
{
	RigidWorld w;btRigidBody* a=body(w.shape,2,btVector3(0,0,0));w.world.addRigidBody(a);Resolver resolver(a);
	btPhysXFixedFactory f(w.world,resolver);btPhysXFixedConstraint proto(*a,tr(),tr());btConstraintDescription d;
	CHECK(proto.writeDescription(42,btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY),btConstraintObjectRef(),d).isOk());
	d.m_payload[0]=2;CHECK(!f.canCreate(d).isOk());d.m_payload[0]=1;
	d.m_objects[1]=d.m_objects[0];CHECK(!f.canCreate(d).isOk());d.m_objects[1]=btConstraintObjectRef();
	btConstraintLocalFrame bad;bad.m_transform.setOrigin(btVector3(std::numeric_limits<btScalar>::quiet_NaN(),0,0));
	CHECK(!proto.setFrames(bad,btConstraintLocalFrame()).isOk());
	w.world.removeRigidBody(a);delete a;return true;
}
int main(int argc,char** argv)
{
	if(argc!=2)return 2;
	struct Case{const char* name;bool(*run)();} cases[]={{"rows",rows},{"rigid",rigid},{"rigid_pair_and_break",rigid_pair_and_break},
		{"rigid_offset",rigid_offset},{"rigid_residual",rigid_residual},{"angular_break",angular_break},
		{"multibody_world",multibody_world},{"multibody_mixed",multibody_mixed},{"multibody_cross_tree",multibody_cross_tree},
		{"multibody_link",multibody_link},{"multibody_same_tree",multibody_same_tree},{"multibody_scale_break",multibody_scale_break},
		{"factory",factory},{"factory_multibody",factory_multibody},{"invalid",invalid}};
	for(unsigned i=0;i<sizeof(cases)/sizeof(cases[0]);++i)if(std::strcmp(argv[1],cases[i].name)==0)
	{if(!cases[i].run())return 1;std::printf("PASS %s (%s)\n",argv[1],sizeof(btScalar)==8?"double":"float");return 0;}
	return 2;
}
