/* Opt-in PhysX Revolute category adapted to Bullet. Distributed under Bullet zlib. */
#ifndef BT_PHYSX_REVOLUTE_CONSTRAINT_H
#define BT_PHYSX_REVOLUTE_CONSTRAINT_H
#include "btTypedConstraint.h"
#include "btConstraintExtension.h"

class btMultiBody;
class btDiscreteDynamicsWorld;
class btMultiBodyDynamicsWorld;
class btIDebugDraw;

struct btPhysXRevoluteEndpoint
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btRigidBody* m_rigidBody;
	btMultiBody* m_multiBody;
	int m_link;
	btTransform m_actorToCom;
	btPhysXRevoluteEndpoint() : m_rigidBody(0), m_multiBody(0), m_link(-1), m_actorToCom(btTransform::getIdentity()) {}
	explicit btPhysXRevoluteEndpoint(btRigidBody* body) : m_rigidBody(body), m_multiBody(0), m_link(-1), m_actorToCom(btTransform::getIdentity()) {}
	btPhysXRevoluteEndpoint(btMultiBody* body, int link) : m_rigidBody(0), m_multiBody(body), m_link(link), m_actorToCom(btTransform::getIdentity()) {}
	btTransform comWorld() const;
	btTransform frameWorld(const btConstraintLocalFrame& frame) const;
	btVector3 angularVelocityWorld() const;
	btCollisionObject* collider() const;
	void wake() const;
	bool valid() const;
	bool sameObject(const btPhysXRevoluteEndpoint& other) const;
};

struct btPhysXRevoluteRow
{
	btVector3 m_linearA, m_angularA, m_linearB, m_angularB;
	btScalar m_error, m_targetVelocity, m_lower, m_upper;
	btScalar m_stiffness, m_damping, m_restitution, m_bounceThreshold;
	bool m_angular, m_soft, m_limit, m_drive;
	btPhysXRevoluteRow() : m_error(0), m_targetVelocity(0), m_lower(-SIMD_INFINITY), m_upper(SIMD_INFINITY),
		m_stiffness(0), m_damping(0), m_restitution(0), m_bounceThreshold(0),
		m_angular(false), m_soft(false), m_limit(false), m_drive(false) {}
};

struct btPhysXRevoluteParameters
{
	btScalar m_lower, m_upper, m_restitution, m_bounceThreshold, m_stiffness, m_damping;
	btScalar m_driveVelocity, m_driveForceLimit, m_driveGearRatio;
	bool m_limitEnabled, m_driveEnabled, m_freeSpin, m_driveLimitsAreForces, m_extendedLimits;
	btPhysXRevoluteParameters();
	btConstraintStatus validate() const;
};

// PhysX hinge frame X is the free axis: 3 linear + 2 swing lock rows, then
// optional drive and limit rows. Equal enabled bounds lock the sixth axis.
int btBuildPhysXRevoluteRows(const btTransform& frameA, const btTransform& frameB,
	const btVector3& comA, const btVector3& comB, const btPhysXRevoluteParameters& parameters,
	btScalar angle, btPhysXRevoluteRow rows[8]);

btConstraintStatus btCompletePhysXRevoluteRow(const btPhysXRevoluteRow& row, btScalar unitResponse,
	btScalar velocity, btScalar dt, btScalar erp, btScalar solverDamping,
	btScalar& diagonal, btScalar& rhs, btScalar& cfm);

class btPhysXRevoluteState
{
	btPhysXRevoluteState(const btPhysXRevoluteState&);
	btPhysXRevoluteState& operator=(const btPhysXRevoluteState&);
protected:
	btPhysXRevoluteEndpoint m_endpoints[2];
	btConstraintLocalFrame m_frames[2];
	btConstraintCommonParameters m_common;
	btPhysXRevoluteParameters m_parameters;
	btConstraintStatus m_status;
	btPhysXRevoluteRow m_rows[8];
	btJointFeedback m_feedback;
	btVector3 m_linearImpulse, m_angularImpulse, m_jointOffset;
	btScalar m_angle, m_lastWrappedAngle;
	int m_rowCount;
	bool m_broken, m_angleInitialized;
	int prepareRevolute();
	void refreshAngle();
	void finishRevoluteRow(int index, btScalar impulse, btScalar dt);
public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXRevoluteState(const btPhysXRevoluteEndpoint& a, const btPhysXRevoluteEndpoint& b,
		const btTransform& frameA, const btTransform& frameB);
	virtual ~btPhysXRevoluteState() {}
	btConstraintStatus setActorToCom(int endpoint, const btTransform& transform);
    const btTransform& getActorToCom(int endpoint) const { return m_endpoints[endpoint].m_actorToCom; }
    btConstraintStatus setFrames(const btConstraintLocalFrame& a, const btConstraintLocalFrame& b);
	btConstraintStatus setParameters(const btPhysXRevoluteParameters& parameters);
	const btPhysXRevoluteParameters& getParameters() const { return m_parameters; }
	btConstraintStatus setCommonParameters(const btConstraintCommonParameters& common);
	const btConstraintCommonParameters& getCommonParameters() const { return m_common; }
	const btConstraintStatus& getStatus() const { return m_status; }
	const btJointFeedback& getRevoluteFeedback() const { return m_feedback; }
	btScalar getAngle() const { return m_angle; }
	// Current wrapped geometry, independent of solver order and cached angle.
	btScalar getCurrentWrappedAngle() const;
	btScalar getCouplingAngle() const;
	btScalar getVelocity() const;
	bool isBroken() const { return m_broken; }
	void repair();
	void debugDrawRevolute(btIDebugDraw* drawer) const;
	btConstraintStatus writeDescription(uint64_t id, const btConstraintObjectRef& a,
		const btConstraintObjectRef& b, btConstraintDescription& description) const;
	btConstraintStatus readDescription(const btConstraintDescription& description);
	static btConstraintStatus validateDescription(const btConstraintDescription& description);
};

class btPhysXRevoluteConstraint : public btTypedConstraint, public btPhysXRevoluteState
{
public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXRevoluteConstraint(btRigidBody& a, btRigidBody& b,
		const btTransform& frameA, const btTransform& frameB);
	btPhysXRevoluteConstraint(btRigidBody& a,
		const btTransform& frameA, const btTransform& worldFrame);
	btPhysXRevoluteConstraint(const btTransform& worldFrame, btRigidBody& b,
		const btTransform& frameB);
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
	virtual void onPhysXTgsStepComplete();
	virtual bool finalizeExtensionRow(btSolverConstraint& row, int index, const btContactSolverInfo& info,
		const btSolverBody& a, const btSolverBody& b);
	virtual void onExtensionRowSolved(int index, btScalar impulse, btScalar dt);
	virtual void setParam(int, btScalar, int = -1);
	virtual btScalar getParam(int, int = -1) const;
};

class btPhysXRevoluteResolver
{
public:
	virtual ~btPhysXRevoluteResolver() {}
	virtual btConstraintStatus resolve(const btConstraintObjectRef& reference, btPhysXRevoluteEndpoint& endpoint) const = 0;
};

class btPhysXRevoluteFactory : public btConstraintRuntimeFactory
{
	struct Entry
	{
		uint64_t m_id;
		btPhysXRevoluteState* m_state;
		btTypedConstraint* m_rigid;
		class btPhysXMultiBodyRevoluteConstraint* m_multi;
		btConstraintObjectRef m_refs[2];
		btCollisionObject* m_colliders[2];
		bool m_ignored;
	};
	btDiscreteDynamicsWorld& m_world;
	btMultiBodyDynamicsWorld* m_multiWorld;
	const btPhysXRevoluteResolver& m_resolver;
	btAlignedObjectArray<Entry> m_entries;
	btConstraintStatus resolveDescription(const btConstraintDescription&, btPhysXRevoluteEndpoint (&)[2]) const;
	void updateCollision(Entry& entry, bool enabled);
	btPhysXRevoluteFactory(const btPhysXRevoluteFactory&);
	btPhysXRevoluteFactory& operator=(const btPhysXRevoluteFactory&);
public:
	btPhysXRevoluteFactory(btDiscreteDynamicsWorld& world, const btPhysXRevoluteResolver& resolver);
	btPhysXRevoluteFactory(btMultiBodyDynamicsWorld& world, const btPhysXRevoluteResolver& resolver);
	virtual ~btPhysXRevoluteFactory();
	virtual btConstraintStatus canCreate(const btConstraintDescription& description) const;
	virtual btConstraintStatus create(const btConstraintDescription& description);
	virtual void remove(uint64_t id);
	void removeObject(const btConstraintObjectRef& reference);
	btConstraintStatus update(uint64_t id, const btConstraintDescription& description);
	btPhysXRevoluteState* find(uint64_t id) const;
};
#endif
