/* Ordinary rigid joint lifecycle/archive, 2026. Bullet zlib license. */
#include "btPhysXOrdinaryJointArchive.h"
#include "btDistanceConstraint.h"
#include "btPhysXFixedConstraint.h"
#include "btPhysXRevoluteConstraint.h"
#include "btPhysXPrismaticConstraint.h"
#include "btPhysXSphericalConstraint.h"
#include "btPhysXD6Constraint.h"
#include "btPhysXCouplingConstraint.h"
#include <cstring>
namespace {
btConstraintStatus bad(const char* message){return btConstraintStatus(BT_CONSTRAINT_INVALID_FORMAT,message);}
bool frameValid(const btTransform& t)
{
    for(int i=0;i<3;++i){if(!btConstraintScalarFinite(t.getOrigin()[i])||!btConstraintScalarFinite(t.getBasis()[i].length2())||btFabs(t.getBasis()[i].length2()-1)>btScalar(1e-4))return false;
        for(int j=0;j<i;++j)if(btFabs(t.getBasis()[i].dot(t.getBasis()[j]))>btScalar(1e-4))return false;}
    return btFabs(t.getBasis().determinant()-1)<btScalar(1e-4);
}
// Built-in payloads take precedence over caller-registered legacy codecs.
bool usesBuiltinPayload(const btConstraintDescription& d)
{
    return d.m_payloadVersion==2 ||
        (d.m_category==BT_CONSTRAINT_CATEGORY_RACK_AND_PINION && d.m_payloadVersion==3);
}

btConstraintStatus categoryValid(const btConstraintDescription& d)
{
    switch(d.m_category){
    case BT_CONSTRAINT_CATEGORY_DISTANCE:return btDistanceConstraintState::validateDescription(d);
    case BT_CONSTRAINT_CATEGORY_FIXED:return btPhysXFixedState::validateDescription(d);
    case BT_CONSTRAINT_CATEGORY_REVOLUTE:return btPhysXRevoluteState::validateDescription(d);
    case BT_CONSTRAINT_CATEGORY_PRISMATIC:return btPhysXPrismaticConstraint::validateDescription(d);
    case BT_CONSTRAINT_CATEGORY_SPHERICAL:return btPhysXSphericalConstraint::validateDescription(d);
    case BT_CONSTRAINT_CATEGORY_D6:
        if(d.m_payloadVersion==2)return btPhysXD6Constraint::validateDescription(d);
        return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"D6 extension payload");
    case BT_CONSTRAINT_CATEGORY_GEAR:
    case BT_CONSTRAINT_CATEGORY_RACK_AND_PINION:
        if(usesBuiltinPayload(d))return btPhysXCouplingConstraint::validateDescription(d);
        return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"coupling extension payload");
    default:return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"ordinary joint category has no codec");}
}
btConstraintStatus readJoint(btTypedConstraint* c,const btConstraintDescription& d)
{
    switch(d.m_category){
    case BT_CONSTRAINT_CATEGORY_DISTANCE:return static_cast<btDistanceConstraint*>(c)->readDescription(d);
    case BT_CONSTRAINT_CATEGORY_FIXED:return static_cast<btPhysXFixedConstraint*>(c)->readDescription(d);
    case BT_CONSTRAINT_CATEGORY_REVOLUTE:return static_cast<btPhysXRevoluteConstraint*>(c)->readDescription(d);
    case BT_CONSTRAINT_CATEGORY_PRISMATIC:return static_cast<btPhysXPrismaticConstraint*>(c)->readDescription(d);
    case BT_CONSTRAINT_CATEGORY_SPHERICAL:return static_cast<btPhysXSphericalConstraint*>(c)->readDescription(d);
    case BT_CONSTRAINT_CATEGORY_D6:return static_cast<btPhysXD6Constraint*>(c)->readDescription(d);
    case BT_CONSTRAINT_CATEGORY_GEAR:
    case BT_CONSTRAINT_CATEGORY_RACK_AND_PINION:return static_cast<btPhysXCouplingConstraint*>(c)->readDescription(d);
    default:return categoryValid(d);}
}
btConstraintStatus writeJoint(btTypedConstraint* c,const btPhysXOrdinaryJointRecord& record,btConstraintDescription& d)
{
    const uint64_t id=record.m_description.m_id;
    const btConstraintObjectRef& a=record.m_description.m_objects[0];const btConstraintObjectRef& b=record.m_description.m_objects[1];
    switch(record.m_description.m_category){
    case BT_CONSTRAINT_CATEGORY_DISTANCE:return static_cast<btDistanceConstraint*>(c)->writeDescription(id,a,b,d);
    case BT_CONSTRAINT_CATEGORY_FIXED:return static_cast<btPhysXFixedConstraint*>(c)->writeDescription(id,a,b,d);
    case BT_CONSTRAINT_CATEGORY_REVOLUTE:return static_cast<btPhysXRevoluteConstraint*>(c)->writeDescription(id,a,b,d);
    case BT_CONSTRAINT_CATEGORY_PRISMATIC:return static_cast<btPhysXPrismaticConstraint*>(c)->writeDescription(id,a,b,d);
    case BT_CONSTRAINT_CATEGORY_SPHERICAL:return static_cast<btPhysXSphericalConstraint*>(c)->writeDescription(id,a,b,d);
    case BT_CONSTRAINT_CATEGORY_D6:return static_cast<btPhysXD6Constraint*>(c)->writeDescription(id,a,b,d);
    case BT_CONSTRAINT_CATEGORY_GEAR:
    case BT_CONSTRAINT_CATEGORY_RACK_AND_PINION:return static_cast<btPhysXCouplingConstraint*>(c)->writeDescription(id,a,b,d);
    default:return categoryValid(record.m_description);}
}
btConstraintStatus actorFrame(btTypedConstraint* c,btConstraintCategoryId category,int endpoint,const btTransform& t)
{
    switch(category){
    case BT_CONSTRAINT_CATEGORY_DISTANCE:return static_cast<btDistanceConstraint*>(c)->setActorToCom(endpoint,t);
    case BT_CONSTRAINT_CATEGORY_FIXED:return static_cast<btPhysXFixedConstraint*>(c)->setActorToCom(endpoint,t);
    case BT_CONSTRAINT_CATEGORY_REVOLUTE:return static_cast<btPhysXRevoluteConstraint*>(c)->setActorToCom(endpoint,t);
    case BT_CONSTRAINT_CATEGORY_PRISMATIC:return static_cast<btPhysXPrismaticConstraint*>(c)->setActorToCom(endpoint,t);
    case BT_CONSTRAINT_CATEGORY_SPHERICAL:return static_cast<btPhysXSphericalConstraint*>(c)->setActorToCom(endpoint,t);
    case BT_CONSTRAINT_CATEGORY_D6:return static_cast<btPhysXD6Constraint*>(c)->setActorToCom(endpoint,t);
    case BT_CONSTRAINT_CATEGORY_GEAR:
    case BT_CONSTRAINT_CATEGORY_RACK_AND_PINION:return static_cast<btPhysXCouplingConstraint*>(c)->setActorToCom(endpoint,t);
    default:return bad("invalid category");}
}
btTransform getActorFrame(btTypedConstraint* c,btConstraintCategoryId category,int endpoint)
{
    switch(category){
    case BT_CONSTRAINT_CATEGORY_DISTANCE:return static_cast<btDistanceConstraint*>(c)->getActorToCom(endpoint);
    case BT_CONSTRAINT_CATEGORY_FIXED:return static_cast<btPhysXFixedConstraint*>(c)->getActorToCom(endpoint);
    case BT_CONSTRAINT_CATEGORY_REVOLUTE:return static_cast<btPhysXRevoluteConstraint*>(c)->getActorToCom(endpoint);
    case BT_CONSTRAINT_CATEGORY_PRISMATIC:return static_cast<btPhysXPrismaticConstraint*>(c)->getActorToCom(endpoint);
    case BT_CONSTRAINT_CATEGORY_SPHERICAL:return static_cast<btPhysXSphericalConstraint*>(c)->getActorToCom(endpoint);
    case BT_CONSTRAINT_CATEGORY_D6:return static_cast<btPhysXD6Constraint*>(c)->getActorToCom(endpoint);
    case BT_CONSTRAINT_CATEGORY_GEAR:
    case BT_CONSTRAINT_CATEGORY_RACK_AND_PINION:return static_cast<btPhysXCouplingConstraint*>(c)->getActorToCom(endpoint);
    default:return btTransform::getIdentity();}
}
void put(btAlignedObjectArray<unsigned char>& out,uint64_t value){for(int i=0;i<8;++i)out.push_back(static_cast<unsigned char>(value>>(8*i)));}
void scalar(btAlignedObjectArray<unsigned char>& out,btScalar value){double v=double(value);uint64_t bits;std::memcpy(&bits,&v,8);put(out,bits);}
struct Reader
{
    const unsigned char* data;int size,position;bool ok;
    Reader(const unsigned char* p,int n):data(p),size(n),position(0),ok(p&&n>=0){}
    uint64_t get(){if(!ok||size-position<8){ok=false;return 0;}uint64_t value=0;for(int i=0;i<8;++i)value|=uint64_t(data[position++])<<(8*i);return value;}
    btScalar number(){uint64_t bits=get();double value;std::memcpy(&value,&bits,8);btScalar result=btScalar(value);if(!btConstraintScalarFinite(result))ok=false;return result;}
};
}
btConstraintStatus btPhysXOrdinaryJointArchive::writeBinary(const btConstraintValueArray<btPhysXOrdinaryJointRecord>& records,btAlignedObjectArray<unsigned char>& bytes)
{
    if(records.size()>4096)return bad("archive record limit");
    btConstraintDescriptionGraph graph;
    for(int i=0;i<records.size();++i){
        const btPhysXOrdinaryJointRecord& r=records[i];btConstraintStatus status=categoryValid(r.m_description);if(!status.isOk()&&(status.m_code!=BT_CONSTRAINT_UNSUPPORTED||r.m_description.m_category<BT_CONSTRAINT_CATEGORY_FIXED||r.m_description.m_category>BT_CONSTRAINT_CATEGORY_RACK_AND_PINION))return status;
        if(!frameValid(r.m_actorToCom[0])||!frameValid(r.m_actorToCom[1])||!btConstraintScalarFinite(r.m_settings.m_minResponseThreshold)||r.m_settings.m_minResponseThreshold<0||(r.m_backend!=BT_CONSTRAINT_BACKEND_BULLET&&r.m_backend!=BT_CONSTRAINT_BACKEND_PHYSX_TGS))return bad("invalid archive settings");
        graph.m_constraints.push_back(r.m_description);
        for(int j=0;j<r.m_description.m_objects.size();++j){const btConstraintObjectRef& ref=r.m_description.m_objects[j];bool found=false;for(int k=0;k<graph.m_objects.size();++k)if(graph.m_objects[k]==ref)found=true;if(!found)graph.m_objects.push_back(ref);}
    }
    btAlignedObjectArray<unsigned char> body;btConstraintStatus status=btConstraintDescriptionImporter::writeBinary(graph,body);if(!status.isOk())return status;
    btAlignedObjectArray<unsigned char> next;put(next,UINT64_C(0x325647534a544242));put(next,body.size());for(int i=0;i<body.size();++i)next.push_back(body[i]);
    for(int i=0;i<records.size();++i){const btPhysXOrdinaryJointRecord& r=records[i];put(next,(r.m_enabled?1u:0u)|(r.m_settings.m_disablePreprocessing?2u:0u)|(uint64_t(r.m_backend)<<2));scalar(next,r.m_settings.m_minResponseThreshold);
        for(int endpoint=0;endpoint<2;++endpoint){const btTransform& t=r.m_actorToCom[endpoint];for(int a=0;a<3;++a)scalar(next,t.getOrigin()[a]);for(int a=0;a<3;++a)for(int b=0;b<3;++b)scalar(next,t.getBasis()[a][b]);}}
    bytes=next;return btConstraintStatus();
}
btConstraintStatus btPhysXOrdinaryJointArchive::readBinary(const unsigned char* bytes,int size,btConstraintValueArray<btPhysXOrdinaryJointRecord>& records)
{
    if(size<16||size>20*1024*1024||!bytes)return bad("invalid archive size");Reader reader(bytes,size);if(reader.get()!=UINT64_C(0x325647534a544242))return bad("invalid archive magic/version");
    const uint64_t count=reader.get();if(count>uint64_t(size-16))return bad("truncated graph");btConstraintDescriptionGraph graph;
    btConstraintStatus status=btConstraintDescriptionImporter::readBinary(bytes+16,int(count),graph);if(!status.isOk())return status;reader.position+=int(count);
    btConstraintValueArray<btPhysXOrdinaryJointRecord> next;
    for(int i=0;i<graph.m_constraints.size();++i){btPhysXOrdinaryJointRecord r;r.m_description=graph.m_constraints[i];uint64_t flags=reader.get();if(flags>7)return bad("invalid archive flags");r.m_enabled=(flags&1)!=0;r.m_settings.m_disablePreprocessing=(flags&2)!=0;r.m_backend=btConstraintSolverBackend(flags>>2);r.m_settings.m_minResponseThreshold=reader.number();
        for(int e=0;e<2;++e){btVector3 p;btMatrix3x3 b;for(int a=0;a<3;++a)p[a]=reader.number();for(int a=0;a<3;++a)for(int c=0;c<3;++c)b[a][c]=reader.number();r.m_actorToCom[e]=btTransform(b,p);}
        if(!reader.ok)return bad("truncated/nonfinite archive record");next.push_back(r);}
    if(reader.position!=size)return bad("trailing archive data");btAlignedObjectArray<unsigned char> check;status=writeBinary(next,check);if(!status.isOk())return status;records=next;return status;
}
btPhysXOrdinaryJointFactory::~btPhysXOrdinaryJointFactory(){while(m_entries.size())remove(m_entries[m_entries.size()-1].record.m_description.m_id);}
btTypedConstraint* btPhysXOrdinaryJointFactory::find(uint64_t id) const {for(int i=0;i<m_entries.size();++i)if(m_entries[i].record.m_description.m_id==id)return m_entries[i].joint;return 0;}
btConstraintStatus btPhysXOrdinaryJointFactory::validate(const btPhysXOrdinaryJointRecord& record,btRigidBody* (&bodies)[2]) const
{
    const btPhysXOrdinaryJointCodec* extension=(usesBuiltinPayload(record.m_description)?nullptr:codec(record.m_description.m_category));
    btConstraintStatus status=extension?extension->validate(record.m_description):categoryValid(record.m_description);if(!status.isOk())return status;
    if(record.m_description.m_objects.size()!=2||!frameValid(record.m_actorToCom[0])||!frameValid(record.m_actorToCom[1])||!btConstraintScalarFinite(record.m_settings.m_minResponseThreshold)||record.m_settings.m_minResponseThreshold<0||(record.m_backend!=BT_CONSTRAINT_BACKEND_BULLET&&record.m_backend!=BT_CONSTRAINT_BACKEND_PHYSX_TGS))return bad("invalid ordinary record");
    for(int i=0;i<2;++i){const btConstraintObjectRef& ref=record.m_description.m_objects[i];if(ref.m_domain==BT_CONSTRAINT_WORLD)bodies[i]=&btTypedConstraint::getFixedBody();
        else {if(ref.m_domain!=BT_CONSTRAINT_RIGID_BODY)return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"ordinary TGS factory supports rigid endpoints");bodies[i]=m_resolver.resolve(ref);bool present=false;for(int j=0;j<m_world.getNumCollisionObjects();++j)if(m_world.getCollisionObjectArray()[j]==bodies[i])present=true;if(!bodies[i]||!present)return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE,"rigid endpoint not in world");}}
    if(bodies[0]==bodies[1]||(bodies[0]->isStaticObject()&&bodies[1]->isStaticObject()))return bad("invalid endpoint pair");return btConstraintStatus();
}
void btPhysXOrdinaryJointFactory::refreshCollision(btRigidBody* a,btRigidBody* b)
{
    if(a==&btTypedConstraint::getFixedBody()||b==&btTypedConstraint::getFixedBody())return;
    int pair=-1;for(int i=0;i<m_collisionPairs.size();++i)if((m_collisionPairs[i].a==a&&m_collisionPairs[i].b==b)||(m_collisionPairs[i].a==b&&m_collisionPairs[i].b==a))pair=i;
    if(pair<0){CollisionPair state={a,b,false};m_collisionPairs.push_back(state);pair=m_collisionPairs.size()-1;}
    bool ignore=false,managed=false;
    for(int i=0;i<m_entries.size();++i){btTypedConstraint* c=m_entries[i].joint;if((&c->getRigidBodyA()==a&& &c->getRigidBodyB()==b)||(&c->getRigidBodyA()==b&& &c->getRigidBodyB()==a)){managed=true;if(!m_entries[i].record.m_description.m_common.m_collisionEnabled)ignore=true;}}
    // Bullet does not deduplicate ignore entries. Own exactly one entry in
    // each direction while any managed joint disables this pair. Removing
    // our entry preserves even an asymmetric, pre-existing external ignore.
    if(ignore!=m_collisionPairs[pair].ownedIgnore)
    {a->setIgnoreCollisionCheck(b,ignore);b->setIgnoreCollisionCheck(a,ignore);m_collisionPairs[pair].ownedIgnore=ignore;}
    if(!managed)m_collisionPairs.removeAtIndex(pair);
}
btConstraintStatus btPhysXOrdinaryJointFactory::create(const btPhysXOrdinaryJointRecord& record)
{
    if(m_world.getConstraintLifecycle().busy()) return bad("factory mutation during simulation");
    if(find(record.m_description.m_id))return btConstraintStatus(BT_CONSTRAINT_DUPLICATE_ID,"ordinary joint ID exists");btRigidBody* b[2];btConstraintStatus status=validate(record,b);if(!status.isOk())return status;
    btConstraintValueArray<btPhysXOrdinaryJointRecord> graph;status=capture(graph);if(!status.isOk())return status;graph.push_back(record);btAlignedObjectArray<unsigned char> graphBytes;status=btPhysXOrdinaryJointArchive::writeBinary(graph,graphBytes);if(!status.isOk())return status;
    const btPhysXOrdinaryJointCodec* extension=(usesBuiltinPayload(record.m_description)?nullptr:codec(record.m_description.m_category));
    for(int i=0;i<record.m_description.m_constraintReferences.size();++i)if(!find(record.m_description.m_constraintReferences[i]))return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE,"joint reference not created");
    btTypedConstraint* c=extension?extension->create(*b[0],*b[1],record.m_description,*this):0;
    if(!extension)switch(record.m_description.m_category){
    case BT_CONSTRAINT_CATEGORY_DISTANCE:c=new btDistanceConstraint(*b[0],*b[1],btVector3(0,0,0),btVector3(0,0,0));break;
    case BT_CONSTRAINT_CATEGORY_FIXED:c=new btPhysXFixedConstraint(*b[0],*b[1],btTransform::getIdentity(),btTransform::getIdentity());break;
    case BT_CONSTRAINT_CATEGORY_REVOLUTE:c=new btPhysXRevoluteConstraint(*b[0],*b[1],btTransform::getIdentity(),btTransform::getIdentity());break;
    case BT_CONSTRAINT_CATEGORY_PRISMATIC:c=new btPhysXPrismaticConstraint(*b[0],*b[1],btTransform::getIdentity(),btTransform::getIdentity());break;
    case BT_CONSTRAINT_CATEGORY_SPHERICAL:c=new btPhysXSphericalConstraint(*b[0],*b[1],btTransform::getIdentity(),btTransform::getIdentity());break;
    case BT_CONSTRAINT_CATEGORY_D6:c=new btPhysXD6Constraint(*b[0],*b[1],btTransform::getIdentity(),btTransform::getIdentity());break;
    case BT_CONSTRAINT_CATEGORY_GEAR:c=new btPhysXGearConstraint(*b[0],*b[1],btTransform::getIdentity(),btTransform::getIdentity());break;
    case BT_CONSTRAINT_CATEGORY_RACK_AND_PINION:c=new btPhysXRackAndPinionConstraint(*b[0],*b[1],btTransform::getIdentity(),btTransform::getIdentity());break;
    default:return categoryValid(record.m_description);}
    if(!c)return bad("codec could not create joint");
    if(!extension && (record.m_description.m_category==BT_CONSTRAINT_CATEGORY_GEAR ||
        record.m_description.m_category==BT_CONSTRAINT_CATEGORY_RACK_AND_PINION))
    {
        status=static_cast<btPhysXCouplingConstraint*>(c)->bindReferences(record.m_description,*this);
        if(!status.isOk()){delete c;return status;}
    }
    status=extension?extension->read(*c,record.m_description):readJoint(c,record.m_description);if(!status.isOk()){delete c;return status;}
    for(int i=0;i<2;++i){status=extension?extension->setActorToCom(*c,i,record.m_actorToCom[i]):actorFrame(c,record.m_description.m_category,i,record.m_actorToCom[i]);if(!status.isOk()){delete c;return status;}}c->setEnabled(record.m_enabled);c->setPhysXTgsSettings(record.m_settings);
    c->m_physXFactory=this;
    c->m_physXFactoryId=record.m_description.m_id;
    m_world.addConstraint(c);m_world.setConstraintBackend(c,record.m_backend);Entry entry;entry.joint=c;entry.record=record;m_entries.push_back(entry);refreshCollision(b[0],b[1]);return btConstraintStatus();
}
void btPhysXOrdinaryJointFactory::remove(uint64_t id)
{
    if(m_world.getConstraintLifecycle().busy()) return;
    for(int i=m_entries.size()-1;i>=0;--i) {
        const btConstraintDescription& d=m_entries[i].record.m_description;
        for(int j=0;j<d.m_constraintReferences.size();++j)if(d.m_constraintReferences[j]==id){remove(d.m_id);break;}
    }
    for(int i=0;i<m_entries.size();++i)if(m_entries[i].record.m_description.m_id==id){btTypedConstraint* c=m_entries[i].joint;btRigidBody* a=&c->getRigidBodyA();btRigidBody* b=&c->getRigidBodyB();m_world.removeConstraint(c);m_entries.removeAtIndex(i);refreshCollision(a,b);delete c;return;}
}
void btPhysXOrdinaryJointFactory::removeObject(const btConstraintObjectRef& ref)
{
    if(m_world.getConstraintLifecycle().busy()) return;
    for(int i=m_entries.size()-1;i>=0;--i)for(int j=0;j<2;++j)if(m_entries[i].record.m_description.m_objects[j]==ref){remove(m_entries[i].record.m_description.m_id);break;}}
btConstraintStatus btPhysXOrdinaryJointFactory::update(const btPhysXOrdinaryJointRecord& record)
{
    if(m_world.getConstraintLifecycle().busy()) return bad("factory mutation during simulation");
    for(int i=0;i<m_entries.size();++i)if(m_entries[i].record.m_description.m_id==record.m_description.m_id){Entry& e=m_entries[i];
        if(e.record.m_description.m_category!=record.m_description.m_category||record.m_description.m_objects.size()!=2||!(e.record.m_description.m_objects[0]==record.m_description.m_objects[0])||!(e.record.m_description.m_objects[1]==record.m_description.m_objects[1]))return bad("update cannot change type/endpoints");
        if(e.record.m_description.m_constraintReferences.size()!=record.m_description.m_constraintReferences.size())return bad("update cannot change joint references");for(int k=0;k<record.m_description.m_constraintReferences.size();++k)if(e.record.m_description.m_constraintReferences[k]!=record.m_description.m_constraintReferences[k])return bad("update cannot change joint references");
        btRigidBody* b[2];btConstraintStatus status=validate(record,b);if(!status.isOk())return status;
        const btPhysXOrdinaryJointCodec* extension=(usesBuiltinPayload(record.m_description)?nullptr:codec(record.m_description.m_category));
        btPhysXOrdinaryJointRecord previous=e.record;
        status=extension?extension->write(*e.joint,previous.m_description.m_id,previous.m_description.m_objects[0],previous.m_description.m_objects[1],previous.m_description):writeJoint(e.joint,previous,previous.m_description);
        if(!status.isOk())return status;
        for(int k=0;k<2;++k)previous.m_actorToCom[k]=extension?extension->getActorToCom(*e.joint,k):getActorFrame(e.joint,record.m_description.m_category,k);
        status=extension?extension->read(*e.joint,record.m_description):readJoint(e.joint,record.m_description);
        for(int k=0;k<2&&status.isOk();++k)status=extension?extension->setActorToCom(*e.joint,k,record.m_actorToCom[k]):actorFrame(e.joint,record.m_description.m_category,k,record.m_actorToCom[k]);
        if(!status.isOk())
        {
            // A codec must accept its own captured state. Roll back category
            // state and frames before exposing a failed update to the caller.
            if(extension)extension->read(*e.joint,previous.m_description);else readJoint(e.joint,previous.m_description);
            for(int k=0;k<2;++k){if(extension)extension->setActorToCom(*e.joint,k,previous.m_actorToCom[k]);else actorFrame(e.joint,record.m_description.m_category,k,previous.m_actorToCom[k]);}
            return status;
        }
        e.joint->setPhysXTgsSettings(record.m_settings);e.joint->setEnabled(record.m_enabled);m_world.setConstraintBackend(e.joint,record.m_backend);e.record=record;refreshCollision(b[0],b[1]);return status;}
    return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE,"joint not found");
}
btConstraintStatus btPhysXOrdinaryJointFactory::capture(btConstraintValueArray<btPhysXOrdinaryJointRecord>& records) const
{
    btConstraintValueArray<btPhysXOrdinaryJointRecord> next;for(int i=0;i<m_entries.size();++i){btPhysXOrdinaryJointRecord r=m_entries[i].record;btTypedConstraint* c=m_entries[i].joint;const btPhysXOrdinaryJointCodec* extension=(usesBuiltinPayload(r.m_description)?nullptr:codec(r.m_description.m_category));btConstraintStatus status=extension?extension->write(*c,r.m_description.m_id,r.m_description.m_objects[0],r.m_description.m_objects[1],r.m_description):writeJoint(c,r,r.m_description);if(!status.isOk())return status;r.m_settings=c->getPhysXTgsSettings();r.m_enabled=c->isEnabled();r.m_backend=m_world.getConstraintBackend(c);for(int k=0;k<2;++k)r.m_actorToCom[k]=extension?extension->getActorToCom(*c,k):getActorFrame(c,r.m_description.m_category,k);next.push_back(r);}records=next;return btConstraintStatus();
}
btConstraintStatus btPhysXOrdinaryJointFactory::restore(const btConstraintValueArray<btPhysXOrdinaryJointRecord>& records)
{
    if(m_world.getConstraintLifecycle().busy()) return bad("factory mutation during simulation");
    for(int i=0;i<records.size();++i){if(find(records[i].m_description.m_id))return btConstraintStatus(BT_CONSTRAINT_DUPLICATE_ID,"restore ID already exists");for(int j=0;j<i;++j)if(records[j].m_description.m_id==records[i].m_description.m_id)return btConstraintStatus(BT_CONSTRAINT_DUPLICATE_ID,"duplicate restore ID");btRigidBody* b[2];btConstraintStatus status=validate(records[i],b);if(!status.isOk())return status;}
    btConstraintValueArray<btPhysXOrdinaryJointRecord> complete;btConstraintStatus status=capture(complete);if(!status.isOk())return status;
    for(int i=0;i<records.size();++i)complete.push_back(records[i]);btAlignedObjectArray<unsigned char> check;status=btPhysXOrdinaryJointArchive::writeBinary(complete,check);if(!status.isOk())return status;
    btAlignedObjectArray<uint64_t> added;btAlignedObjectArray<int> done;for(int i=0;i<records.size();++i)done.push_back(0);
    while(added.size()<records.size()){
        bool progress=false;
        for(int i=0;i<records.size();++i)if(!done[i]){const btConstraintDescription& d=records[i].m_description;bool ready=true;for(int j=0;j<d.m_constraintReferences.size();++j)if(!find(d.m_constraintReferences[j]))ready=false;
            if(!ready)continue;status=create(records[i]);if(!status.isOk()){for(int k=added.size()-1;k>=0;--k)remove(added[k]);return status;}added.push_back(d.m_id);done[i]=1;progress=true;}
        if(!progress){for(int k=added.size()-1;k>=0;--k)remove(added[k]);return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE,"cyclic ordinary joint references");}
    }
    return btConstraintStatus();
}
const btPhysXOrdinaryJointCodec* btPhysXOrdinaryJointFactory::codec(btConstraintCategoryId category) const
{for(int i=0;i<m_codecs.size();++i)if(m_codecs[i]->category()==category)return m_codecs[i];return 0;}
btConstraintStatus btPhysXOrdinaryJointFactory::registerCodec(const btPhysXOrdinaryJointCodec& value)
{
    const btConstraintCategoryId category=value.category();
    if(category!=BT_CONSTRAINT_CATEGORY_D6&&category!=BT_CONSTRAINT_CATEGORY_GEAR&&category!=BT_CONSTRAINT_CATEGORY_RACK_AND_PINION)return bad("built-in or non-ordinary category");
    if(codec(category))return btConstraintStatus(BT_CONSTRAINT_DUPLICATE_ID,"codec already registered");m_codecs.push_back(&value);return btConstraintStatus();
}

btConstraintStatus btPhysXOrdinaryJointFactory::setActors(uint64_t id, const btConstraintObjectRef& a,
    const btConstraintObjectRef& b, const btTransform& frameA, const btTransform& frameB)
{
    btTypedConstraint* joint = find(id);
    if (!joint) return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE, "joint not found");
    if (m_world.getConstraintLifecycle().busy()) return bad("factory mutation during simulation");
    btConstraintValueArray<btPhysXOrdinaryJointRecord> records;
    btConstraintStatus status = capture(records);
    if (!status.isOk()) return status;
    for (int i = 0; i < records.size(); ++i)
    {
        btPhysXOrdinaryJointRecord& record = records[i];
        if (record.m_description.m_id != id) continue;
        record.m_description.m_objects[0] = a;
        record.m_description.m_objects[1] = b;
        record.m_actorToCom[0] = frameA;
        record.m_actorToCom[1] = frameB;
        btRigidBody* bodies[2];
        status = validate(record,bodies);
        if (!status.isOk()) return status;
        btAlignedObjectArray<unsigned char> check;
        status = btPhysXOrdinaryJointArchive::writeBinary(records,check);
        if (!status.isOk()) return status;
        btRigidBody* oldA = &joint->getRigidBodyA();
        btRigidBody* oldB = &joint->getRigidBodyB();
        status = m_world.getConstraintLifecycle().rebind(*joint,bodies[0],bodies[1],record.m_actorToCom,this);
        if (!status.isOk()) return status;
        for (int k = 0; k < m_entries.size(); ++k)
            if (m_entries[k].joint == joint) m_entries[k].record = record;
        refreshCollision(oldA,oldB);
        refreshCollision(bodies[0],bodies[1]);
        return status;
    }
    return bad("missing joint record");
}
