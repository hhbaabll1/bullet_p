/* Opt-in PhysX Fixed category adapted to Bullet. Distributed under Bullet zlib. */
#ifndef BT_PHYSX_FIXED_CONSTRAINT_H
#define BT_PHYSX_FIXED_CONSTRAINT_H
#include "btTypedConstraint.h"
#include "btConstraintExtension.h"

class btMultiBody;
class btDiscreteDynamicsWorld;
class btMultiBodyDynamicsWorld;
class btIDebugDraw;

struct btPhysXFixedEndpoint
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btRigidBody* m_rigidBody;
	btMultiBody* m_multiBody;
	int m_link;
	btTransform m_actorToCom;
	btPhysXFixedEndpoint() : m_rigidBody(0), m_multiBody(0), m_link(-1), m_actorToCom(btTransform::getIdentity()) {}
	explicit btPhysXFixedEndpoint(btRigidBody* body) : m_rigidBody(body), m_multiBody(0), m_link(-1), m_actorToCom(btTransform::getIdentity()) {}
	btPhysXFixedEndpoint(btMultiBody* body, int link) : m_rigidBody(0), m_multiBody(body), m_link(link), m_actorToCom(btTransform::getIdentity()) {}
	btTransform comWorld() const;
	btTransform frameWorld(const btConstraintLocalFrame& frame) const;
	btCollisionObject* collider() const;
	void wake() const;
	bool valid() const;
	bool sameObject(const btPhysXFixedEndpoint& other) const;
};

struct btPhysXFixedRow
{
	btVector3 m_linearA, m_angularA, m_linearB, m_angularB;
	btScalar m_error;
	bool m_angular;
};

// Six equality rows: three frame-A translation axes and three quaternion axes.
// The linear-row Jacobian uses each body's own joint anchor, matching
// PhysX ExtConstraintHelper::prepareLockedAxes(..., 7, 7, ...).
void btBuildPhysXFixedRows(const btTransform& frameA, const btTransform& frameB,
	const btVector3& comA, const btVector3& comB, btPhysXFixedRow rows[6]);

class btPhysXFixedState
{
	btPhysXFixedState(const btPhysXFixedState&);
	btPhysXFixedState& operator=(const btPhysXFixedState&);
protected:
	btPhysXFixedEndpoint m_endpoints[2];
	btConstraintLocalFrame m_frames[2];
	btConstraintCommonParameters m_common;
	btConstraintStatus m_status;
	btPhysXFixedRow m_rows[6];
	btJointFeedback m_feedback;
	btVector3 m_linearImpulse, m_angularImpulse, m_jointOffset;
	int m_rowCount;
	bool m_broken;
	int prepareFixed();
	void finishFixedRow(int index, btScalar impulse, btScalar dt);
public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXFixedState(const btPhysXFixedEndpoint& a, const btPhysXFixedEndpoint& b,
		const btTransform& frameA, const btTransform& frameB);
	virtual ~btPhysXFixedState() {}
	btConstraintStatus setActorToCom(int endpoint, const btTransform& transform);
    const btTransform& getActorToCom(int endpoint) const { return m_endpoints[endpoint].m_actorToCom; }
    btConstraintStatus setFrames(const btConstraintLocalFrame& a, const btConstraintLocalFrame& b);
	btConstraintStatus setCommonParameters(const btConstraintCommonParameters& common);
	const btConstraintCommonParameters& getCommonParameters() const { return m_common; }
	const btConstraintStatus& getStatus() const { return m_status; }
	const btJointFeedback& getFixedFeedback() const { return m_feedback; }
	bool isBroken() const { return m_broken; }
	void repair();
	void debugDrawFixed(btIDebugDraw* drawer) const;
	btConstraintStatus writeDescription(uint64_t id, const btConstraintObjectRef& a,
		const btConstraintObjectRef& b, btConstraintDescription& description) const;
	btConstraintStatus readDescription(const btConstraintDescription& description);
	static btConstraintStatus validateDescription(const btConstraintDescription& description);
};

class btPhysXFixedConstraint : public btTypedConstraint, public btPhysXFixedState
{
public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXFixedConstraint(btRigidBody& a, btRigidBody& b,
		const btTransform& frameA, const btTransform& frameB);
	btPhysXFixedConstraint(btRigidBody& a,
		const btTransform& frameA, const btTransform& worldFrame);
	virtual void getInfo1(btConstraintInfo1* info);
	virtual void getInfo2(btConstraintInfo2* info);
	bool isPhysXBroken() const override { return m_broken; }
    bool supportsPhysXRebinding() const override { return true; }
protected:
    const btConstraintLocalFrame* physXLocalFrames() const override { return m_frames; }
	bool replacePhysXLocalFrames(const btConstraintLocalFrame& a, const btConstraintLocalFrame& b) override
	{ return setFrames(a, b).isOk(); }
	btTransform physXActorFrame(int slot) const override { return getActorToCom(slot); }
    void onPhysXActorsChanged(btRigidBody*, btRigidBody*, const btTransform*) override;
    void onPhysXOriginShift(const btVector3&) override;
public:
    bool bindPhysXTgsLinkFrame(int index, const btTransform& frame) override
    { return setActorToCom(index, frame).isOk(); }
    virtual bool getPhysXTgsJointRows(btPhysXTgsJointRows& rows);
    virtual void onPhysXTgsFeedback(const btPhysXTgsFeedback& value)
    {
        btTypedConstraint::onPhysXTgsFeedback(value);
        if(m_common.m_outputForce){m_feedback.m_appliedForceBodyA=value.m_forceA; m_feedback.m_appliedForceBodyB=value.m_forceB;
        m_feedback.m_appliedTorqueBodyA=value.m_torqueA; m_feedback.m_appliedTorqueBodyB=value.m_torqueB;}
        if(value.m_broken) m_broken=true;
    }
	virtual bool finalizeExtensionRow(btSolverConstraint& row, int index, const btContactSolverInfo& info,
		const btSolverBody& a, const btSolverBody& b);
	virtual void onExtensionRowSolved(int index, btScalar impulse, btScalar dt);
	virtual void setParam(int, btScalar, int = -1);
	virtual btScalar getParam(int, int = -1) const;
};

class btPhysXFixedResolver
{
public:
	virtual ~btPhysXFixedResolver() {}
	virtual btConstraintStatus resolve(const btConstraintObjectRef& reference, btPhysXFixedEndpoint& endpoint) const = 0;
};

class btPhysXFixedFactory : public btConstraintRuntimeFactory
{
	struct Entry
	{
		uint64_t m_id;
		btPhysXFixedState* m_state;
		btTypedConstraint* m_rigid;
		class btPhysXMultiBodyFixedConstraint* m_multi;
		btConstraintObjectRef m_refs[2];
		btCollisionObject* m_colliders[2];
		bool m_ignored, m_swapped;
	};
	btDiscreteDynamicsWorld& m_world;
	btMultiBodyDynamicsWorld* m_multiWorld;
	const btPhysXFixedResolver& m_resolver;
	btAlignedObjectArray<Entry> m_entries;
	btConstraintStatus resolveDescription(const btConstraintDescription&, btPhysXFixedEndpoint (&)[2]) const;
	void updateCollision(Entry& entry, bool enabled);
	btPhysXFixedFactory(const btPhysXFixedFactory&);
	btPhysXFixedFactory& operator=(const btPhysXFixedFactory&);
public:
	btPhysXFixedFactory(btDiscreteDynamicsWorld& world, const btPhysXFixedResolver& resolver);
	btPhysXFixedFactory(btMultiBodyDynamicsWorld& world, const btPhysXFixedResolver& resolver);
	virtual ~btPhysXFixedFactory();
	virtual btConstraintStatus canCreate(const btConstraintDescription& description) const;
	virtual btConstraintStatus create(const btConstraintDescription& description);
	virtual void remove(uint64_t id);
	void removeObject(const btConstraintObjectRef& reference);
	btConstraintStatus update(uint64_t id, const btConstraintDescription& description);
	btPhysXFixedState* find(uint64_t id) const;
};
#endif
