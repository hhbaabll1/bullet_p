/* Ordinary-joint regression tests. Bullet zlib license. */
#include "BulletDynamics/ConstraintSolver/btPhysXOrdinaryJointArchive.h"
#include "BulletDynamics/ConstraintSolver/btDistanceConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXSphericalConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h"
#include "BulletDynamics/ConstraintSolver/btFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPoint2PointConstraint.h"
#include "BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletCollision/BroadphaseCollision/btDbvtBroadphase.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include <cstdio>
#include <cstring>
#define CHECK(x) do{if(!(x)){std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);return false;}}while(0)
static btTransform pose(btScalar x=0,btScalar y=0,btScalar z=0){return btTransform(btQuaternion::getIdentity(),btVector3(x,y,z));}
struct Scene : btPhysXOrdinaryJointResolver
{
    btDefaultCollisionConfiguration config;btCollisionDispatcher dispatcher;btDbvtBroadphase broadphase;
    btPhysXTgsDynamicsWorld world;btSphereShape shape;btAlignedObjectArray<btRigidBody*> bodies;
    Scene():dispatcher(&config),world(&dispatcher,&broadphase,&config),shape(btScalar(.1)){world.setGravity(btVector3(0,0,0));world.setTgsIterations(8,2);}
    ~Scene(){for(int i=bodies.size()-1;i>=0;--i){world.removeRigidBody(bodies[i]);delete bodies[i];}}
    btRigidBody* add(btScalar x=0){btRigidBody::btRigidBodyConstructionInfo info(1,0,&shape,btVector3(.02,.03,.04));btRigidBody* b=new btRigidBody(info);b->setCenterOfMassTransform(pose(x));b->setDamping(0,0);b->setFlags(0);b->setActivationState(DISABLE_DEACTIVATION);world.addRigidBody(b,1,0);bodies.push_back(b);return b;}
    btRigidBody* resolve(const btConstraintObjectRef& ref) const {return ref.m_id>0&&ref.m_id<=uint64_t(bodies.size())?bodies[int(ref.m_id)-1]:0;}
    bool step(){return world.stepSimulation(btScalar(.01),0)==1&&world.getTgsStatus().isOk();}
};
static btTypedConstraint* joint(int type,btRigidBody& body)
{
    if(type==0){btDistanceConstraint* c=new btDistanceConstraint(body,btVector3(0,0,0),btVector3(0,0,0));btDistanceConstraintParameters p;p.m_maxDistance=btScalar(.2);c->setParameters(p);return c;}
    if(type==1)return new btPhysXFixedConstraint(body,pose(),pose());
    if(type==2){btPhysXRevoluteConstraint* c=new btPhysXRevoluteConstraint(pose(),body,pose());btPhysXRevoluteParameters p;p.m_driveEnabled=true;p.m_driveVelocity=2;p.m_driveForceLimit=2;c->setParameters(p);return c;}
    if (type == 4)
    {
        btPhysXSphericalConstraint* c = new btPhysXSphericalConstraint(pose(), body, pose());
        btPhysXSphericalParameters p;
        p.m_limitEnabled = true;
        p.m_yAngle = btScalar(.3);
        p.m_zAngle = btScalar(.6);
        c->setParameters(p);
        return c;
    }
    btPhysXPrismaticConstraint* c=new btPhysXPrismaticConstraint(pose(),body,pose());btPhysXPrismaticParameters p;p.m_limitEnabled=true;p.m_lower=-.2;p.m_upper=.2;c->setParameters(p);return c;
}
static bool metadata()
{
    Scene s;btRigidBody* body=s.add(.3);btTypedConstraint* c=joint(2,*body);btPhysXTgsJointRows rows;CHECK(c->getPhysXTgsJointRows(rows));CHECK(rows.m_rows.size()==6);CHECK(!rows.m_rows[5].m_outputForce);CHECK(rows.m_rows[5].m_solveHint==BT_TGS_HINT_NONE);delete c;
    c=joint(3,*body);btPhysXPrismaticParameters p=static_cast<btPhysXPrismaticConstraint*>(c)->getParameters();p.m_stiffness=100;p.m_damping=2;static_cast<btPhysXPrismaticConstraint*>(c)->setParameters(p);CHECK(c->getPhysXTgsJointRows(rows));CHECK(rows.m_rows[5].m_solveHint==BT_TGS_HINT_NONE);CHECK(rows.m_rows[5].m_outputForce);delete c;
    c=joint(0,*body);CHECK(c->getPhysXTgsJointRows(rows));CHECK(rows.m_rows[0].m_solveHint==BT_TGS_HINT_NONE);CHECK(rows.m_anchorA==rows.m_anchorB);delete c;return true;
}
static bool mixed()
{
    for(int type=0;type<5;++type)for(int backend=0;backend<2;++backend){Scene s;btRigidBody* b=s.add(.3);btRigidBody* follower=s.add(.5);btTypedConstraint* c=joint(type,*b);btFixedConstraint fixed(*b,*follower,pose(.2),pose());s.world.addConstraint(c);s.world.addConstraint(&fixed);CHECK(s.world.setConstraintBackend(c,btConstraintSolverBackend(backend)).isOk());CHECK(s.world.setConstraintBackend(&fixed,BT_CONSTRAINT_BACKEND_BULLET).isOk());
        for(int i=0;i<200;++i)CHECK(s.step());CHECK(btConstraintScalarFinite(b->getLinearVelocity().length2()));CHECK((b->getCenterOfMassTransform()*btVector3(.2,0,0)-follower->getCenterOfMassPosition()).length()<.05);
        CHECK(s.world.setConstraintBackend(c,btConstraintSolverBackend(1-backend)).isOk());CHECK(s.step());s.world.removeConstraint(&fixed);s.world.removeConstraint(c);delete c;}return true;
}
static bool kinematic()
{
    Scene s;btRigidBody* driver=s.add(),*body=s.add();driver->setMassProps(0,btVector3(0,0,0));driver->setCollisionFlags(driver->getCollisionFlags()|btCollisionObject::CF_KINEMATIC_OBJECT);driver->setInterpolationWorldTransform(pose(-.01));driver->setLinearVelocity(btVector3(1,0,0));
    btPhysXFixedConstraint c(*driver,*body,pose(),pose());s.world.addConstraint(&c);CHECK(s.step());CHECK(body->getLinearVelocity().x()>.9);s.world.removeConstraint(&c);return true;
}
static bool failure()
{
    Scene s;btRigidBody* b=s.add();b->applyCentralForce(btVector3(10,0,0));btPoint2PointConstraint c(*b,btVector3(0,0,0));s.world.addConstraint(&c);const btTransform before=b->getCenterOfMassTransform();const btVector3 velocity=b->getLinearVelocity(),force=b->getTotalForce();CHECK(s.world.stepSimulation(.01,0)==-1);CHECK(b->getCenterOfMassTransform()==before);CHECK(b->getLinearVelocity()==velocity);CHECK(b->getTotalForce()==force);s.world.removeConstraint(&c);return true;
}
static bool feedback()
{
    Scene s;btRigidBody* b=s.add();btTypedConstraint* c=joint(2,*b);btConstraintCommonParameters p;p.m_breakTorque=btScalar(.001);p.m_outputForce=true;static_cast<btPhysXRevoluteConstraint*>(c)->setCommonParameters(p);s.world.addConstraint(c);CHECK(s.step());CHECK(!static_cast<btPhysXRevoluteConstraint*>(c)->isBroken());CHECK(c->getPhysXTgsFeedback().m_angularImpulse.length()<1e-6);CHECK(b->getAngularVelocity().x()>0);s.world.removeConstraint(c);delete c;
    b->setCenterOfMassTransform(pose(.2));btPhysXFixedConstraint fixed(*b,pose(),pose());p.m_breakForce=.001;fixed.setCommonParameters(p);s.world.addConstraint(&fixed);CHECK(s.step());CHECK(fixed.isBroken());fixed.repair();CHECK(!fixed.isBroken());s.world.removeConstraint(&fixed);return true;
}
static bool archive()
{
    Scene s;btConstraintValueArray<btPhysXOrdinaryJointRecord> input;
    for(int type=0;type<5;++type){btRigidBody* b=s.add(.3);btTypedConstraint* c=joint(type,*b);btPhysXOrdinaryJointRecord r;btConstraintObjectRef body(type+1,BT_CONSTRAINT_RIGID_BODY),world;
        btConstraintStatus status;
        if(type==0)status=static_cast<btDistanceConstraint*>(c)->writeDescription(type+1,body,world,r.m_description);
        else if(type==1)status=static_cast<btPhysXFixedConstraint*>(c)->writeDescription(type+1,body,world,r.m_description);
        else if(type==2)status=static_cast<btPhysXRevoluteConstraint*>(c)->writeDescription(type+1,world,body,r.m_description);
        else if(type==3)status=static_cast<btPhysXPrismaticConstraint*>(c)->writeDescription(type+1,world,body,r.m_description);
        else status=static_cast<btPhysXSphericalConstraint*>(c)->writeDescription(type+1,world,body,r.m_description);
        CHECK(status.isOk());delete c;r.m_settings.m_disablePreprocessing=(type==1);r.m_settings.m_minResponseThreshold=.0001;r.m_actorToCom[0]=pose(.01);r.m_actorToCom[1]=pose(.01);if(r.m_description.m_objects[0].m_domain!=BT_CONSTRAINT_WORLD)r.m_description.m_frameA.m_space=BT_CONSTRAINT_ACTOR_FRAME;if(r.m_description.m_objects[1].m_domain!=BT_CONSTRAINT_WORLD)r.m_description.m_frameB.m_space=BT_CONSTRAINT_ACTOR_FRAME;input.push_back(r);}
    btPhysXOrdinaryJointFactory factory(s.world,s);CHECK(factory.restore(input).isOk());for(int i=0;i<100;++i)CHECK(s.step());
    btConstraintValueArray<btPhysXOrdinaryJointRecord> records,decoded;CHECK(factory.capture(records).isOk());CHECK(records[2].m_description.m_payloadVersion==2);
    btAlignedObjectArray<unsigned char> bytes;CHECK(btPhysXOrdinaryJointArchive::writeBinary(records,bytes).isOk());CHECK(btPhysXOrdinaryJointArchive::readBinary(&bytes[0],bytes.size(),decoded).isOk());
    btTransform poses[5],expected[5];btVector3 velocities[5],angular[5],expectedVelocity[5],expectedAngular[5];
    for(int i=0;i<5;++i){poses[i]=s.bodies[i]->getCenterOfMassTransform();velocities[i]=s.bodies[i]->getLinearVelocity();angular[i]=s.bodies[i]->getAngularVelocity();}
    CHECK(s.step());for(int i=0;i<5;++i){expected[i]=s.bodies[i]->getCenterOfMassTransform();expectedVelocity[i]=s.bodies[i]->getLinearVelocity();expectedAngular[i]=s.bodies[i]->getAngularVelocity();factory.remove(i+1);}
    for(int i=0;i<5;++i){s.bodies[i]->setCenterOfMassTransform(poses[i]);s.bodies[i]->setLinearVelocity(velocities[i]);s.bodies[i]->setAngularVelocity(angular[i]);}
    CHECK(factory.restore(decoded).isOk());CHECK(factory.find(2)->getPhysXTgsSettings().m_disablePreprocessing);CHECK(s.step());
    for(int i=0;i<5;++i){CHECK((s.bodies[i]->getCenterOfMassPosition()-expected[i].getOrigin()).length()<1e-5);CHECK((s.bodies[i]->getLinearVelocity()-expectedVelocity[i]).length()<1e-5);CHECK((s.bodies[i]->getAngularVelocity()-expectedAngular[i]).length()<1e-5);const btQuaternion actual=s.bodies[i]->getOrientation(),saved=expected[i].getRotation();CHECK(btMin((actual-saved).length(),(actual+saved).length())<1e-5);}
    const btPhysXSphericalConstraint* spherical=static_cast<btPhysXSphericalConstraint*>(factory.find(5));
    CHECK(spherical->getParameters().m_limitEnabled);
    CHECK(btFabs(spherical->getParameters().m_zAngle-btScalar(.6))<1e-6);
    CHECK((spherical->getActorToCom(1).getOrigin() - pose(.01).getOrigin()).length() < 1e-8);
    const int count=decoded.size();CHECK(!btPhysXOrdinaryJointArchive::readBinary(&bytes[0],bytes.size()-1,decoded).isOk());CHECK(decoded.size()==count);
    factory.removeObject(btConstraintObjectRef(3,BT_CONSTRAINT_RIGID_BODY));CHECK(!factory.find(3));return true;
}

// Synthetic mixed linear/angular row verifies the extension contract. This is
// NOT a migrated Gear or Rack class and is never registered in production.
class ContractJoint : public btTypedConstraint
{
public:
    btConstraintDescription description;
    ContractJoint(btRigidBody& a,btRigidBody& b):btTypedConstraint(ROW_DESCRIPTOR_CONSTRAINT_TYPE,a,b){}
    virtual void getInfo1(btConstraintInfo1* info){info->m_numConstraintRows=0;info->nub=0;}
    virtual void getInfo2(btConstraintInfo2*){}
    virtual void setParam(int,btScalar,int=-1){}
    virtual btScalar getParam(int,int=-1)const{return 0;}
    virtual bool getPhysXTgsJointRows(btPhysXTgsJointRows& rows){rows.m_owner=this;rows.m_anchorA=m_rbA.getCenterOfMassPosition();rows.m_anchorB=m_rbB.getCenterOfMassPosition();btPhysXTgs1DRow row;row.m_linearA=btVector3(1,0,0);row.m_angularB=btVector3(1,0,0);row.m_angular=true;row.m_solveHint=BT_TGS_HINT_NONE;rows.m_rows.push_back(row);return true;}
};
struct ContractCodec : btPhysXOrdinaryJointCodec
{
    btConstraintCategoryId category()const{return BT_CONSTRAINT_CATEGORY_GEAR;}
    btConstraintStatus validate(const btConstraintDescription& d)const{return d.m_payloadVersion==1&&d.m_payload.size()==1&&d.m_payload[0]==91&&d.m_objects.size()==2?btConstraintStatus():btConstraintStatus(BT_CONSTRAINT_INVALID_FORMAT,"contract codec payload");}
    btTypedConstraint* create(btRigidBody& a,btRigidBody& b,const btConstraintDescription&,const btPhysXOrdinaryJointFactory&)const{return new ContractJoint(a,b);}
    btConstraintStatus read(btTypedConstraint& c,const btConstraintDescription& d)const{static_cast<ContractJoint&>(c).description=d;return btConstraintStatus();}
    btConstraintStatus write(const btTypedConstraint& c,uint64_t,const btConstraintObjectRef&,const btConstraintObjectRef&,btConstraintDescription& d)const{d=static_cast<const ContractJoint&>(c).description;return btConstraintStatus();}
    btConstraintStatus setActorToCom(btTypedConstraint&,int,const btTransform& t)const{return t.getOrigin().x()>10?btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"contract codec rejects actor offset"):btConstraintStatus();}
    btTransform getActorToCom(const btTypedConstraint&,int)const{return btTransform::getIdentity();}
};
static bool extension()
{
    Scene s;btRigidBody* a=s.add(),*b=s.add();ContractCodec codec;btPhysXOrdinaryJointFactory factory(s.world,s);CHECK(factory.registerCodec(codec).isOk());
    btPhysXOrdinaryJointRecord base,coupled;btPhysXRevoluteConstraint hinge(pose(),*a,pose());CHECK(hinge.writeDescription(10,btConstraintObjectRef(),btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY),base.m_description).isOk());
    coupled.m_description.m_id=20;coupled.m_description.m_category=BT_CONSTRAINT_CATEGORY_GEAR;coupled.m_description.m_objects.push_back(btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY));coupled.m_description.m_objects.push_back(btConstraintObjectRef(2,BT_CONSTRAINT_RIGID_BODY));coupled.m_description.m_constraintReferences.push_back(10);coupled.m_description.m_payloadVersion=1;coupled.m_description.m_payload.push_back(91);
    btConstraintValueArray<btPhysXOrdinaryJointRecord> records;records.push_back(coupled);records.push_back(base);btAlignedObjectArray<unsigned char> bytes;CHECK(btPhysXOrdinaryJointArchive::writeBinary(records,bytes).isOk());CHECK(factory.restore(records).isOk());
    btPhysXOrdinaryJointRecord rejected=coupled;rejected.m_actorToCom[0]=pose(11);rejected.m_description.m_common.m_breakForce=5;
    CHECK(!factory.update(rejected).isOk());CHECK(static_cast<ContractJoint*>(factory.find(20))->description.m_common.m_breakForce==coupled.m_description.m_common.m_breakForce);
    b->setAngularVelocity(btVector3(1,0,0));CHECK(s.step());CHECK(btFabs(a->getLinearVelocity().x()+b->getAngularVelocity().x())<.001);
    btConstraintValueArray<btPhysXOrdinaryJointRecord> saved;CHECK(factory.capture(saved).isOk());CHECK(saved.size()==2);factory.remove(10);CHECK(!factory.find(10)&&!factory.find(20));return true;
}

static bool sleeping()
{
    Scene s;btRigidBody* active=s.add(.3),*asleep=s.add(3);btTypedConstraint* c=joint(0,*active);s.world.addConstraint(c);asleep->forceActivationState(ISLAND_SLEEPING);const btVector3 before=asleep->getCenterOfMassPosition();s.world.setGravity(btVector3(0,-9.81,0));CHECK(s.step());CHECK(asleep->getCenterOfMassPosition()==before);CHECK(asleep->getLinearVelocity().length2()==0);s.world.removeConstraint(c);delete c;return true;
}
static bool zeroResponseSpring()
{
    Scene s;btRigidBody* b=s.add(.5);btDistanceConstraint c(*b,btVector3(0,0,0),btVector3(0,0,0));btDistanceConstraintParameters p;p.m_maxDistance=.3;p.m_tolerance=0;p.m_flags|=BT_DISTANCE_SPRING_ENABLED;p.m_stiffness=40;c.setParameters(p);btConstraintCommonParameters common;common.m_inverseMassScale[0]=common.m_inverseMassScale[1]=common.m_inverseInertiaScale[0]=common.m_inverseInertiaScale[1]=0;c.setCommonParameters(common);s.world.addConstraint(&c);CHECK(s.step());CHECK(btFabs(b->getCenterOfMassPosition().x()-.5)<1e-6);CHECK(btFabs(c.getPhysXTgsFeedback().m_linearImpulse.length()-.08)<1e-5);s.world.removeConstraint(&c);return true;
}
static bool wakeChain()
{
    Scene s;btRigidBody* active=s.add(),*asleep=s.add();
    btPhysXFixedConstraint c(*active,*asleep,pose(),pose());s.world.addConstraint(&c);
    asleep->forceActivationState(ISLAND_SLEEPING);active->setLinearVelocity(btVector3(1,0,0));
    CHECK(s.step());CHECK(asleep->isActive());CHECK(asleep->getLinearVelocity().x()>.4);
    CHECK((active->getCenterOfMassPosition()-asleep->getCenterOfMassPosition()).length()<.002);
    s.world.removeConstraint(&c);
    active->setMassProps(0,btVector3(0,0,0));active->setCollisionFlags(active->getCollisionFlags()|btCollisionObject::CF_KINEMATIC_OBJECT);
    active->setCenterOfMassTransform(pose());active->setInterpolationWorldTransform(pose(-.01));
    asleep->setCenterOfMassTransform(pose());asleep->setLinearVelocity(btVector3(0,0,0));asleep->forceActivationState(ISLAND_SLEEPING);
    s.world.addConstraint(&c);CHECK(s.step());CHECK(asleep->isActive());CHECK(asleep->getLinearVelocity().x()>.9);
    s.world.removeConstraint(&c);return true;
}
static bool collisionLifecycle()
{
    Scene s;btRigidBody* a=s.add(),*b=s.add(1);btPhysXFixedConstraint fixed(*a,*b,pose(),pose());
    btPhysXOrdinaryJointRecord record;CHECK(fixed.writeDescription(1,btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY),btConstraintObjectRef(2,BT_CONSTRAINT_RIGID_BODY),record.m_description).isOk());
    record.m_description.m_common.m_collisionEnabled=false;
    {btPhysXOrdinaryJointFactory factory(s.world,s);CHECK(factory.create(record).isOk());CHECK(!a->checkCollideWith(b));
     record.m_description.m_common.m_collisionEnabled=true;CHECK(factory.update(record).isOk());CHECK(a->checkCollideWith(b));
     record.m_description.m_common.m_collisionEnabled=false;CHECK(factory.update(record).isOk());factory.remove(1);CHECK(a->checkCollideWith(b));}
    a->setIgnoreCollisionCheck(b,true);b->setIgnoreCollisionCheck(a,true);
    {btPhysXOrdinaryJointFactory factory(s.world,s);CHECK(factory.create(record).isOk());factory.remove(1);CHECK(!a->checkCollideWith(b));}
    a->setIgnoreCollisionCheck(b,false);b->setIgnoreCollisionCheck(a,false);
    {btPhysXOrdinaryJointFactory factory(s.world,s);CHECK(factory.create(record).isOk());btPhysXOrdinaryJointRecord second=record;second.m_description.m_id=2;CHECK(factory.create(second).isOk());CHECK(a->getNumObjectsWithoutCollision()==1&&b->getNumObjectsWithoutCollision()==1);factory.remove(1);CHECK(!a->checkCollideWith(b));factory.remove(2);CHECK(a->checkCollideWith(b)&&b->checkCollideWith(a));}
    a->setIgnoreCollisionCheck(b,true);
    {btPhysXOrdinaryJointFactory factory(s.world,s);CHECK(factory.create(record).isOk());factory.remove(1);CHECK(!a->checkCollideWith(b));CHECK(b->checkCollideWith(a));}
    a->setIgnoreCollisionCheck(b,false);return true;
}
static bool sphericalRows()
{
    Scene scene;
    btRigidBody* body = scene.add();
    btPhysXSphericalConstraint joint(pose(), *body, pose());
    btPhysXSphericalParameters parameters;
    btPhysXTgsJointRows rows;
    CHECK(joint.getPhysXTgsJointRows(rows));
    CHECK(rows.m_rows.size() == 3);
    CHECK(parameters.m_bounceThreshold == btScalar(.5));
    parameters.m_limitEnabled = true;
    parameters.m_yAngle = btScalar(.35);
    parameters.m_zAngle = btScalar(.75);
    parameters.m_restitution = btScalar(.4);
    CHECK(joint.setParameters(parameters).isOk());

    btTransform initial = pose();
    initial.setRotation(btQuaternion(btVector3(0, 1, 0), btScalar(.5)) *
        btQuaternion(btVector3(1, 0, 0), btScalar(1.2)));
    body->setCenterOfMassTransform(initial);
    CHECK(btFabs(joint.getSwingYAngle() - btScalar(.5)) < 1e-6);
    CHECK(btFabs(joint.getSwingZAngle()) < 1e-6);
    CHECK(joint.getPhysXTgsJointRows(rows));
    CHECK(rows.m_rows.size() == 4);
    CHECK(rows.m_rows[0].m_solveHint == BT_TGS_HINT_INEQUALITY);
    CHECK(rows.m_rows[0].m_restitutionEnabled && !rows.m_rows[0].m_keepBias);
    CHECK(btFabs(rows.m_rows[0].m_geometricError + btSin(btScalar(.15))) < 1e-5);
    CHECK(rows.m_rows[0].m_angularA.y() > btScalar(.99));
    for (int i = 1; i < 4; ++i)
        CHECK(rows.m_rows[i].m_solveHint == BT_TGS_HINT_EQUALITY && rows.m_rows[i].m_outputForce);

    body->setCenterOfMassTransform(pose());
    CHECK(joint.getPhysXTgsJointRows(rows));
    CHECK(rows.m_rows[0].m_geometricError > 0 && rows.m_rows[0].m_keepBias);
    parameters.m_stiffness = 25;
    CHECK(joint.setParameters(parameters).isOk());
    CHECK(joint.getPhysXTgsJointRows(rows));
    CHECK(rows.m_rows.size() == 4 && rows.m_rows[0].m_spring);
    CHECK(rows.m_rows[0].m_solveHint == BT_TGS_HINT_NONE && !rows.m_rows[0].m_restitutionEnabled);

    parameters.m_yAngle = 0;
    CHECK(!joint.setParameters(parameters).isOk());
    CHECK(joint.getParameters().m_yAngle == btScalar(.35));
    return true;
}

static bool fiveJointWorld()
{
    Scene scene;
    btRigidBody* base = scene.add();
    btRigidBody* middle = scene.add(1);
    btRigidBody* slider = scene.add(2);
    btRigidBody* ball = scene.add(3);
    btRigidBody* last = scene.add(4);
    btPhysXFixedConstraint fixed(*base, pose(), pose());
    btPhysXRevoluteConstraint hinge(*base, *middle, pose(1), pose());
    btPhysXPrismaticConstraint prism(*middle, *slider, pose(1), pose());
    btPhysXSphericalConstraint sphere(*slider, *ball, pose(1), pose());
    btDistanceConstraint distance(*ball, *last, btVector3(0,0,0), btVector3(0,0,0));
    btDistanceConstraintParameters distanceParameters;
    distanceParameters.m_maxDistance = 1;
    CHECK(distance.setParameters(distanceParameters).isOk());
    btPhysXSphericalParameters cone;
    cone.m_limitEnabled = true;
    cone.m_yAngle = btScalar(.3);
    cone.m_zAngle = btScalar(.6);
    CHECK(sphere.setParameters(cone).isOk());
    btTypedConstraint* migrated[] = {&fixed, &hinge, &prism, &sphere, &distance};
    for (btTypedConstraint* joint : migrated)
    {
        scene.world.addConstraint(joint);
        CHECK(scene.world.setConstraintBackend(joint, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
    }
    for (int i = 0; i < 60; ++i)
    {
        ball->applyTorque(btVector3(0, btScalar(.25), 0));
        last->applyCentralForce(btVector3(1, 0, 0));
        CHECK(scene.step());
        CHECK(scene.world.getTgsPreparedRowCount() >= 20);
        CHECK(scene.world.getBulletPreparedJointRowCount() == 0);
    }
    btFixedConstraint bullet(*ball, *last, pose(1), pose());
    scene.world.addConstraint(&bullet);
    CHECK(scene.world.setConstraintBackend(&bullet, BT_CONSTRAINT_BACKEND_BULLET).isOk());
    for (int i = 0; i < 80; ++i)
    {
        ball->applyTorque(btVector3(0, btScalar(.25), 0));
        CHECK(scene.step());
        CHECK(scene.world.getTgsPreparedRowCount() >= 20);
        CHECK(scene.world.getBulletPreparedJointRowCount() > 0);
        CHECK(scene.world.getInterleavedIterationCount() > 0);
    }
    CHECK((slider->getCenterOfMassTransform()*btVector3(1,0,0)-ball->getCenterOfMassPosition()).length()<.015);
    CHECK(btFabs(sphere.getSwingYAngle()) < btScalar(.33));
    scene.world.removeConstraint(&bullet);
    for (btTypedConstraint* joint : migrated) scene.world.removeConstraint(joint);
    return true;
}

static bool sphericalBreak()
{
    for (int backend = 0; backend < 2; ++backend)
    {
        Scene scene;
        btRigidBody* body = scene.add();
        btTransform initial = pose();
        initial.setRotation(btQuaternion(btVector3(0,0,1), btScalar(.8)));
        body->setCenterOfMassTransform(initial);
        body->setAngularVelocity(btVector3(0, 0, 3));
        btPhysXSphericalConstraint joint(pose(), *body, pose());
        btPhysXSphericalParameters cone;
        cone.m_limitEnabled = true;
        cone.m_zAngle = btScalar(.3);
        CHECK(joint.setParameters(cone).isOk());
        btConstraintCommonParameters common;
        common.m_breakTorque = btScalar(.001);
        common.m_outputForce = true;
        CHECK(joint.setCommonParameters(common).isOk());
        scene.world.addConstraint(&joint);
        CHECK(scene.world.setConstraintBackend(&joint, btConstraintSolverBackend(backend)).isOk());
        CHECK(scene.step());
        if (!joint.isBroken())
            std::fprintf(stderr, "backend=%d torque=%g omega=%g rows=%d/%d\n", backend,
                double(joint.getSphericalFeedback().m_appliedTorqueBodyB.length()),
                double(body->getAngularVelocity().length()),
                scene.world.getBulletPreparedJointRowCount(), scene.world.getTgsPreparedRowCount());
        CHECK(joint.isBroken());
        CHECK(joint.getSphericalFeedback().m_appliedTorqueBodyB.length() > btScalar(.001));
        btPhysXTgsJointRows rows;
        CHECK(joint.getPhysXTgsJointRows(rows) && rows.m_rows.size() == 0);
        btPhysXOrdinaryJointRecord record;
        record.m_backend = btConstraintSolverBackend(backend);
        CHECK(joint.writeDescription(1, btConstraintObjectRef(),
            btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY), record.m_description).isOk());
        scene.world.removeConstraint(&joint);

        btPhysXOrdinaryJointFactory factory(scene.world, scene);
        CHECK(factory.create(record).isOk());
        auto* restored = static_cast<btPhysXSphericalConstraint*>(factory.find(1));
        CHECK(restored && restored->isBroken());
        CHECK(scene.world.getConstraintBackend(restored) == record.m_backend);
        restored->repair();
        CHECK(!restored->isBroken());
        record.m_description.m_payload[1] = 2;
        CHECK(!factory.update(record).isOk());
        CHECK(!restored->isBroken());
    }
    return true;
}

static bool d6Rows()
{
    Scene scene;
    btRigidBody* body=scene.add();
    btPhysXD6Constraint joint(pose(),*body,pose());
    btPhysXTgsJointRows rows;
    CHECK(joint.getPhysXTgsJointRows(rows) && rows.m_rows.size()==6);
    for(int i=0;i<6;++i)CHECK(rows.m_rows[i].m_solveHint==BT_TGS_HINT_EQUALITY);

    btPhysXD6Parameters p;
    for(auto& motion:p.m_motion)motion=BT_CONSTRAINT_FREE;
    CHECK(joint.setParameters(p).isOk());
    CHECK(joint.getPhysXTgsJointRows(rows) && rows.m_rows.size()==0);
    p.m_motion[0]=p.m_motion[1]=p.m_motion[3]=p.m_motion[4]=p.m_motion[5]=BT_CONSTRAINT_LIMITED;
    p.m_useLinear=p.m_useDistance=p.m_useCone=p.m_usePyramid=true;
    p.m_distance.m_upper=.4;
    p.m_linear[0].m_lower=-.1;
    p.m_linear[0].m_upper=.3;
    p.m_cone.m_lower=.3;
    p.m_cone.m_upper=.6;
    body->setCenterOfMassTransform(pose(.2,.1));
    CHECK(joint.setParameters(p).isOk());
    CHECK(joint.getPhysXTgsJointRows(rows) && rows.m_rows.size()==12);

    p.m_motion[5]=BT_CONSTRAINT_FREE;
    CHECK(!joint.setParameters(p).isOk());
    p.m_usePyramid=false;
    CHECK(joint.setParameters(p).isOk());
    CHECK(joint.getPhysXTgsJointRows(rows) && rows.m_rows.size()==9);
    p.m_motion[4]=BT_CONSTRAINT_LOCKED;
    CHECK(joint.setParameters(p).isOk());
    CHECK(joint.getPhysXTgsJointRows(rows) && rows.m_rows.size()==8);

    for(auto& motion:p.m_motion) motion=BT_CONSTRAINT_FREE;
    btPhysXD6Drive drive;
    drive.m_damping=2;
    drive.m_forceLimit=.5;
    drive.m_acceleration=true;
    drive.m_outputForce=true;
    CHECK(!p.m_driveLimitsAreForces);
    p.m_driveLimitsAreForces=true;
    CHECK(p.setDrive(BT_D6_DRIVE_X,drive).isOk());
    CHECK(p.setDrive(BT_D6_DRIVE_SLERP,drive).isOk());
    CHECK(joint.setParameters(p).isOk());
    CHECK(joint.getPhysXTgsJointRows(rows) && rows.m_rows.size()==4);
    CHECK(rows.m_rows[0].m_accelerationSpring && rows.m_rows[0].m_driveLimitIsForce);
    for(int i=1;i<4;++i)CHECK(rows.m_rows[i].m_solveHint==BT_TGS_HINT_SLERP_SPRING);
    CHECK(p.setAngularDriveConfig(BT_D6_SWING_TWIST).isOk());
    CHECK(!p.setDrive(BT_D6_DRIVE_SLERP,drive).isOk());
    CHECK(!p.getDrive(BT_D6_DRIVE_TWIST)->active());
    CHECK(p.setDrive(BT_D6_DRIVE_SWING1,drive).isOk());
    CHECK(p.setDrive(BT_D6_DRIVE_SWING2,drive).isOk());
    CHECK(joint.setParameters(p).isOk());
    CHECK(joint.getPhysXTgsJointRows(rows) && rows.m_rows.size()==3);

    // Bullet stores matrices. Verify the extended-limit hemisphere is
    // continuous when the current twist crosses pi.
    btPhysXD6Parameters extended;
    for (auto& motion : extended.m_motion) motion=BT_CONSTRAINT_FREE;
    extended.m_motion[3]=BT_CONSTRAINT_LIMITED;
    extended.m_extendedLimits=true;
    extended.m_twist.m_lower=-.4;
    extended.m_twist.m_upper=3.8;
    CHECK(joint.setParameters(extended).isOk());
    btTransform rotated=pose();
    rotated.setRotation(btQuaternion(btVector3(1,0,0),btScalar(2.9)));
    body->setCenterOfMassTransform(rotated);
    CHECK(joint.getPhysXTgsJointRows(rows) && rows.m_rows.size()==2);
    rotated.setRotation(btQuaternion(btVector3(1,0,0),btScalar(3.3)));
    body->setCenterOfMassTransform(rotated);
    CHECK(joint.getPhysXTgsJointRows(rows) && rows.m_rows.size()==2);
    CHECK(btFabs(rows.m_rows[1].m_geometricError-btScalar(.5))<1e-5);
    CHECK(btFabs(joint.getTwistAngle()-btScalar(3.3))<1e-5);
    return true;
}

static bool eightJointWorld(bool nativeFloatArithmetic = false)
{
    Scene scene;
    scene.world.setTgsNativeFloatArithmetic(nativeFloatArithmetic);
    btRigidBody* base=scene.add();
    btRigidBody* pinion=scene.add(1);
    btRigidBody* rack=scene.add(2);
    btRigidBody* ball=scene.add(3);
    btRigidBody* second=scene.add(4);
    btPhysXFixedConstraint fixed(*base,pose(),pose());
    btPhysXRevoluteConstraint hinge(*base,*pinion,pose(1),pose());
    btPhysXPrismaticConstraint slider(*base,*rack,pose(2),pose());
    btPhysXSphericalConstraint sphere(*rack,*ball,pose(1),pose());
    btDistanceConstraint distance(*ball,*second,btVector3(0,0,0),btVector3(0,0,0));
    btDistanceConstraintParameters dp;
    dp.m_maxDistance=1.15;
    CHECK(distance.setParameters(dp).isOk());
    btPhysXD6Constraint d6(*base,*second,pose(4),pose());
    btPhysXD6Parameters d6p;
    d6p.m_motion[3]=BT_CONSTRAINT_FREE;
    CHECK(d6.setParameters(d6p).isOk());
    btPhysXGearConstraint gear(*pinion,*second,pose(),pose());
    CHECK(gear.setHinges(&hinge,&d6).isOk());
    CHECK(gear.setGearRatio(2).isOk());
    btPhysXRackAndPinionConstraint rackConstraint(*pinion,*rack,pose(),pose());
    CHECK(rackConstraint.setJoints(&hinge,&slider).isOk());
    CHECK(rackConstraint.setRatio(3).isOk());
    btTypedConstraint* migrated[]={&fixed,&hinge,&slider,&sphere,&distance,&d6,&gear,&rackConstraint};
    for(auto* c:migrated)scene.world.addConstraint(c);

    pinion->setAngularVelocity(btVector3(1,0,0));
    for(int i=0;i<80;++i)
    {
        pinion->applyTorque(btVector3(.04,0,0));
        CHECK(scene.step());
        CHECK(scene.world.getTgsPreparedRowCount()>=26);
        CHECK(scene.world.getBulletPreparedJointRowCount()==0);
    }
    CHECK(btFabs(2*pinion->getAngularVelocity().x()+second->getAngularVelocity().x())<.02);
    CHECK(btFabs(pinion->getAngularVelocity().x()-3*rack->getLinearVelocity().x())<.02);
    CHECK(btFabs(slider.getPosition())>.008);

    // An existing Bullet constraint shares the same rack body.
    btRigidBody* payload=scene.add(rack->getCenterOfMassPosition().x()+1);
    btFixedConstraint bullet(*rack,*payload,pose(1),pose());
    scene.world.addConstraint(&bullet);
    CHECK(scene.world.setConstraintBackend(&bullet,BT_CONSTRAINT_BACKEND_BULLET).isOk());
    for(int i=0;i<50;++i)
    {
        pinion->applyTorque(btVector3(.04,0,0));
        CHECK(scene.step());
        CHECK(scene.world.getInterleavedIterationCount()>0);
        CHECK(scene.world.getBulletPreparedJointRowCount()>0);
    }
    btTypedConstraint* switched[]={&gear,&rackConstraint,&d6};
    for(auto* c:switched)
        CHECK(scene.world.setConstraintBackend(c,BT_CONSTRAINT_BACKEND_BULLET).isOk());
    for(int i=0;i<30;++i)CHECK(scene.step() && scene.world.getInterleavedIterationCount()>0);
    CHECK(btFabs(2*pinion->getAngularVelocity().x()+second->getAngularVelocity().x())<.02);
    CHECK(btFabs(pinion->getAngularVelocity().x()-3*rack->getLinearVelocity().x())<.02);
    scene.world.removeConstraint(&bullet);
    for(auto* c:migrated)scene.world.removeConstraint(c);
    return true;
}

static bool couplingArchive()
{
    Scene scene;
    btRigidBody* a=scene.add();
    btRigidBody* b=scene.add();
    btPhysXRevoluteConstraint hinge(pose(),*a,pose());
    btPhysXD6Constraint d6(pose(),*b,pose());
    btPhysXD6Parameters d6Params;
    for(auto& motion:d6Params.m_motion)motion=BT_CONSTRAINT_FREE;
    d6Params.m_extendedLimits=true;
    CHECK(d6Params.setAngularDriveConfig(BT_D6_SWING_TWIST).isOk());
    CHECK(d6.setParameters(d6Params).isOk());
    btPhysXGearConstraint gear(*a,*b,pose(),pose());
    btPhysXRackAndPinionConstraint rack(*a,*b,pose(),pose());
    CHECK(gear.setHinges(&hinge,&d6,1,2).isOk());
    CHECK(gear.setGearRatio(-2).isOk());
    CHECK(rack.setJoints(&hinge,&d6,1,2).isOk());
    CHECK(rack.setData(20,10,4).isOk());
    CHECK(!rack.setData(0,10,4).isOk());
    CHECK(btFabs(rack.getRatio()-SIMD_PI)<1e-6);
    const btConstraintObjectRef wa,refA(1,BT_CONSTRAINT_RIGID_BODY),refB(2,BT_CONSTRAINT_RIGID_BODY);
    btPhysXOrdinaryJointRecord record[4];
    CHECK(hinge.writeDescription(1,wa,refA,record[0].m_description).isOk());
    CHECK(d6.writeDescription(2,wa,refB,record[1].m_description).isOk());
    CHECK(gear.writeDescription(3,refA,refB,record[2].m_description).isOk());
    CHECK(rack.writeDescription(4,refA,refB,record[3].m_description).isOk());
    btConstraintValueArray<btPhysXOrdinaryJointRecord> input;
    for(int i=3;i>=0;--i)input.push_back(record[i]);
    btPhysXOrdinaryJointFactory factory(scene.world,scene);
    CHECK(factory.restore(input).isOk());
    a->setAngularVelocity(btVector3(12,0,0));
    for(int i=0;i<180;++i)CHECK(scene.step());
    auto* savedGear=static_cast<btPhysXGearConstraint*>(factory.find(3));
    auto* savedRack=static_cast<btPhysXRackAndPinionConstraint*>(factory.find(4));
    CHECK(savedGear->getReference(1)==factory.find(2));
    CHECK(!savedGear->setHinges(nullptr,nullptr).isOk());
    CHECK(savedGear->getReference(1)==factory.find(2));
    btPhysXTgsJointRows beforeGear,beforeRack,afterGear,afterRack;
    CHECK(savedGear->getPhysXTgsJointRows(beforeGear));
    CHECK(savedRack->getPhysXTgsJointRows(beforeRack));
    btConstraintValueArray<btPhysXOrdinaryJointRecord> records,decoded;
    btAlignedObjectArray<unsigned char> bytes;
    CHECK(factory.capture(records).isOk());
    CHECK(btPhysXOrdinaryJointArchive::writeBinary(records,bytes).isOk());
    CHECK(btPhysXOrdinaryJointArchive::readBinary(&bytes[0],bytes.size(),decoded).isOk());
    factory.remove(2);
    CHECK(!factory.find(2) && !factory.find(3) && !factory.find(4) && factory.find(1));
    factory.remove(1);
    CHECK(factory.restore(decoded).isOk());
    CHECK(factory.find(3)->getPhysXTgsJointRows(afterGear));
    CHECK(factory.find(4)->getPhysXTgsJointRows(afterRack));
    CHECK(btFabs(afterGear.m_rows[0].m_geometricError-beforeGear.m_rows[0].m_geometricError)<1e-6);
    CHECK(btFabs(afterRack.m_rows[0].m_geometricError-beforeRack.m_rows[0].m_geometricError)<1e-6);
    CHECK(scene.step());
    return true;
}

static bool rackPhaseAndReferences()
{
    Scene scene;
    btRigidBody* pinion=scene.add();
    btRigidBody* slider=scene.add();
    btTransform rackWorld=pose(0,0,.2);
    const btTransform rackLocal(btQuaternion(btVector3(0,0,1),SIMD_HALF_PI),btVector3(0,0,0));
    rackWorld.setRotation(rackLocal.getRotation());
    slider->setCenterOfMassTransform(pose(0,.125,.2));

    // Reverse both coordinate references. A's X axis and the rack's +Y
    // axis are separated in +Z, so X cross delta points against the rack.
    btPhysXRevoluteConstraint hinge(*pinion,pose(),pose());
    btPhysXPrismaticConstraint slide(*slider,rackLocal,rackWorld);
    btPhysXRackAndPinionConstraint rack(*pinion,*slider,pose(),rackLocal);
    CHECK(rack.setRatio(-2).isOk());
    CHECK(rack.setJoints(&hinge,&slide,10,20).isOk());
    btPhysXTgsJointRows rows;
    CHECK(rack.getPhysXTgsJointRows(rows));
    CHECK(rows.m_rows.size()==1);
    CHECK((rows.m_rows[0].m_linearB-btVector3(0,-2,0)).length()<1e-5);
    CHECK(btFabs(rows.m_rows[0].m_geometricError+btScalar(.25))<1e-6);

    // The rack source uses the current linear coordinate and accumulates
    // angular increments over a full turn, crossing the quaternion branch.
    const btScalar turn=btScalar(6.6);
    for(int sample=1;sample<=12;++sample)
    {
        btTransform transform=pose();
        transform.setRotation(btQuaternion(btVector3(1,0,0),turn*sample/12));
        pinion->setCenterOfMassTransform(transform);
        CHECK(rack.getPhysXTgsJointRows(rows));
        CHECK(btFabs(rows.m_rows[0].m_geometricError-(turn*sample/12-btScalar(.25)))<4e-5);
    }
    const btScalar beforeDetach=rows.m_rows[0].m_geometricError;
    CHECK(rack.getPhysXTgsJointRows(rows));
    CHECK(rows.m_rows[0].m_geometricError==beforeDetach);

    const btConstraintObjectRef world,a(1,BT_CONSTRAINT_RIGID_BODY),b(2,BT_CONSTRAINT_RIGID_BODY);
    btPhysXOrdinaryJointRecord hingeRecord,sliderRecord,rackRecord;
    CHECK(hinge.writeDescription(10,a,world,hingeRecord.m_description).isOk());
    CHECK(slide.writeDescription(20,b,world,sliderRecord.m_description).isOk());
    CHECK(rack.writeDescription(30,a,b,rackRecord.m_description).isOk());

    // Old payloads reconstruct the input cache from their phase and live
    // coordinates. Exercise the original format through the public factory.
    CHECK(rackRecord.m_description.m_payloadVersion==3);
    btPhysXOrdinaryJointRecord legacy=rackRecord;
    legacy.m_description.m_payloadVersion=2;
    legacy.m_description.m_payload.resize(41);
    {
        btConstraintValueArray<btPhysXOrdinaryJointRecord> oldRecords;
        oldRecords.push_back(legacy);
        oldRecords.push_back(hingeRecord);
        oldRecords.push_back(sliderRecord);
        btAlignedObjectArray<unsigned char> oldBytes;
        btConstraintValueArray<btPhysXOrdinaryJointRecord> decoded;
        CHECK(btPhysXOrdinaryJointArchive::writeBinary(oldRecords,oldBytes).isOk());
        CHECK(btPhysXOrdinaryJointArchive::readBinary(&oldBytes[0],oldBytes.size(),decoded).isOk());
        btPhysXOrdinaryJointFactory factory(scene.world,scene);
        CHECK(factory.restore(decoded).isOk());
        CHECK(factory.find(30)->getPhysXTgsJointRows(rows));
        CHECK(btFabs(rows.m_rows[0].m_geometricError-beforeDetach)<1e-6);
    }

    CHECK(rack.setJoints(&hinge,nullptr,10,0).isOk());
    slider->setCenterOfMassTransform(pose(0,.42,.2));
    CHECK(rack.getPhysXTgsJointRows(rows));
    CHECK(btFabs(rows.m_rows[0].m_geometricError-beforeDetach)<1e-6);
    CHECK(rack.setRatio(-4).isOk());
    CHECK(rack.getPhysXTgsJointRows(rows));
    const btScalar cached=rows.m_rows[0].m_geometricError;
    CHECK(btFabs(cached-(beforeDetach-btScalar(.25)))<1e-6);
    CHECK(rack.writeDescription(30,a,b,rackRecord.m_description).isOk());
    CHECK(rackRecord.m_description.m_payload.size()==57);
    CHECK(rackRecord.m_description.m_constraintReferences.size()==1);

    btConstraintValueArray<btPhysXOrdinaryJointRecord> records,decoded;
    records.push_back(rackRecord);
    records.push_back(hingeRecord);
    btAlignedObjectArray<unsigned char> bytes;
    CHECK(btPhysXOrdinaryJointArchive::writeBinary(records,bytes).isOk());
    CHECK(btPhysXOrdinaryJointArchive::readBinary(&bytes[0],bytes.size(),decoded).isOk());
    btPhysXOrdinaryJointFactory factory(scene.world,scene);
    CHECK(factory.restore(decoded).isOk());
    auto* restored=static_cast<btPhysXRackAndPinionConstraint*>(factory.find(30));
    CHECK(restored && restored->getReference(0)==factory.find(10) && !restored->getReference(1));
    CHECK(restored->getPhysXTgsJointRows(rows));
    CHECK(btFabs(rows.m_rows[0].m_geometricError-cached)<1e-6);
    factory.remove(10);
    CHECK(!factory.find(30));
    return true;
}

int main(int argc,char** argv){if(argc!=2)return 2;
    if (!std::strcmp(argv[1], "rack_phase_and_references")) return rackPhaseAndReferences()?0:1;
    if (!std::strcmp(argv[1], "d6_rows")) return d6Rows()?0:1;
    if (!std::strcmp(argv[1], "eight_joint_world")) return eightJointWorld()?0:1;
    if (!std::strcmp(argv[1], "eight_joint_world_native_float")) return eightJointWorld(true)?0:1;
    if (!std::strcmp(argv[1], "coupling_archive")) return couplingArchive()?0:1;
    if (!std::strcmp(argv[1], "spherical_rows")) return sphericalRows() ? 0 : 1;
    if (!std::strcmp(argv[1], "five_joint_world")) return fiveJointWorld() ? 0 : 1;
    if (!std::strcmp(argv[1], "spherical_break")) return sphericalBreak() ? 0 : 1;
    bool ok=!std::strcmp(argv[1],"wake_chain")?wakeChain():!std::strcmp(argv[1],"collision_lifecycle")?collisionLifecycle():!std::strcmp(argv[1],"sleeping")?sleeping():!std::strcmp(argv[1],"zero_response_spring")?zeroResponseSpring():!std::strcmp(argv[1],"extension")?extension():!std::strcmp(argv[1],"metadata")?metadata():!std::strcmp(argv[1],"mixed")?mixed():!std::strcmp(argv[1],"kinematic")?kinematic():!std::strcmp(argv[1],"failure")?failure():!std::strcmp(argv[1],"feedback")?feedback():!std::strcmp(argv[1],"archive")?archive():false;return ok?0:1;}
