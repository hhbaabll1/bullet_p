/* Ordinary rigid joint lifecycle/archive, 2026. Bullet zlib license.
 * This is a Bullet extension, not an upstream PhysX source file. */
#ifndef BT_PHYSX_ORDINARY_JOINT_ARCHIVE_H
#define BT_PHYSX_ORDINARY_JOINT_ARCHIVE_H
#include "btConstraintExtension.h"
#include "btPhysXTgsJointRows.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"

struct btPhysXOrdinaryJointRecord
{
    BT_DECLARE_ALIGNED_ALLOCATOR();
    btConstraintDescription m_description;
    btPhysXTgsSettings m_settings;
    btTransform m_actorToCom[2];
    btConstraintSolverBackend m_backend;
    bool m_enabled;
    btPhysXOrdinaryJointRecord() : m_backend(BT_CONSTRAINT_BACKEND_PHYSX_TGS),m_enabled(true)
    {m_actorToCom[0].setIdentity();m_actorToCom[1].setIdentity();}
};
class btPhysXOrdinaryJointResolver
{
public:
    virtual ~btPhysXOrdinaryJointResolver() {}
    virtual btRigidBody* resolve(const btConstraintObjectRef& reference) const = 0;
};
// Portable graph + solver options + actor offsets. Bodies are application-owned;
// restore body poses/velocities before restoring these safe-step joint records.
class btPhysXOrdinaryJointArchive
{
public:
    static btConstraintStatus writeBinary(const btConstraintValueArray<btPhysXOrdinaryJointRecord>& records,
        btAlignedObjectArray<unsigned char>& bytes);
    static btConstraintStatus readBinary(const unsigned char* bytes,int size,
        btConstraintValueArray<btPhysXOrdinaryJointRecord>& records);
};
class btPhysXOrdinaryJointFactory;
// Future ordinary categories add one codec and a row provider. They reuse
// archive framing, reference ordering, collision ownership and the TGS backend.
class btPhysXOrdinaryJointCodec
{
public:
    virtual ~btPhysXOrdinaryJointCodec() {}
    virtual btConstraintCategoryId category() const = 0;
    virtual btConstraintStatus validate(const btConstraintDescription&) const = 0;
    virtual btTypedConstraint* create(btRigidBody&,btRigidBody&,const btConstraintDescription&,
        const btPhysXOrdinaryJointFactory&) const = 0;
    virtual btConstraintStatus read(btTypedConstraint&,const btConstraintDescription&) const = 0;
    virtual btConstraintStatus write(const btTypedConstraint&,uint64_t,const btConstraintObjectRef&,
        const btConstraintObjectRef&,btConstraintDescription&) const = 0;
    virtual btConstraintStatus setActorToCom(btTypedConstraint&,int,const btTransform&) const = 0;
    virtual btTransform getActorToCom(const btTypedConstraint&,int) const = 0;
};
class btPhysXOrdinaryJointFactory
{
    struct Entry {btTypedConstraint* joint;btPhysXOrdinaryJointRecord record;};
    btPhysXTgsDynamicsWorld& m_world;
    const btPhysXOrdinaryJointResolver& m_resolver;
    struct CollisionPair {btRigidBody* a;btRigidBody* b;bool ownedIgnore;};
    btAlignedObjectArray<CollisionPair> m_collisionPairs;
    btConstraintValueArray<Entry> m_entries;
    btAlignedObjectArray<const btPhysXOrdinaryJointCodec*> m_codecs;
    const btPhysXOrdinaryJointCodec* codec(btConstraintCategoryId category) const;
    btConstraintStatus validate(const btPhysXOrdinaryJointRecord&,btRigidBody* (&bodies)[2]) const;
    void refreshCollision(btRigidBody* a,btRigidBody* b);
public:
    btPhysXOrdinaryJointFactory(btPhysXTgsDynamicsWorld& world,const btPhysXOrdinaryJointResolver& resolver)
        :m_world(world),m_resolver(resolver) {}
    ~btPhysXOrdinaryJointFactory();
    btConstraintStatus registerCodec(const btPhysXOrdinaryJointCodec& codec);
    btConstraintStatus create(const btPhysXOrdinaryJointRecord& record);
    btConstraintStatus setActors(uint64_t id, const btConstraintObjectRef& a, const btConstraintObjectRef& b,
        const btTransform& actorToComA = btTransform::getIdentity(),
        const btTransform& actorToComB = btTransform::getIdentity());
    btConstraintStatus update(const btPhysXOrdinaryJointRecord& record);
    void remove(uint64_t id);
    void removeObject(const btConstraintObjectRef& reference);
    btTypedConstraint* find(uint64_t id) const;
    btConstraintStatus capture(btConstraintValueArray<btPhysXOrdinaryJointRecord>& records) const;
    // Atomic addition: validates first, rolls back all new joints on failure.
    btConstraintStatus restore(const btConstraintValueArray<btPhysXOrdinaryJointRecord>& records);
private:
    btPhysXOrdinaryJointFactory(const btPhysXOrdinaryJointFactory&);
    btPhysXOrdinaryJointFactory& operator=(const btPhysXOrdinaryJointFactory&);
};
#endif
