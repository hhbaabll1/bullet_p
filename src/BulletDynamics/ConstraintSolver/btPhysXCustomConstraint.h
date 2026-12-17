/* CPU constraint callbacks for Bullet, adapted from the PhysX 5.6.1
 * constraint contracts. No dependency on PxPhysics or a native scene. */
#ifndef BT_PHYSX_CUSTOM_CONSTRAINT_H
#define BT_PHYSX_CUSTOM_CONSTRAINT_H

#include "btPhysXOrdinaryRigidJoint.h"

class btIDebugDraw;
class btPhysXConstraintLifecycle;
class btPhysXCustomConstraint;

enum btPhysXConstraintFlag
{
	BT_PX_BROKEN = 1,
	BT_PX_COLLISION_ENABLED = 1 << 3,
	BT_PX_VISUALIZATION = 1 << 4,
	BT_PX_DRIVE_LIMITS_ARE_FORCES = 1 << 5,
	BT_PX_IMPROVED_SLERP = 1 << 7,
	BT_PX_DISABLE_PREPROCESSING = 1 << 8,
	BT_PX_ENABLE_EXTENDED_LIMITS = 1 << 9,
	BT_PX_ALWAYS_UPDATE = 1 << 11,
	BT_PX_DISABLE_CONSTRAINT = 1 << 12
};

enum btPhysX1DFlag
{
	BT_PX_1D_SPRING = 1,
	BT_PX_1D_ACCELERATION_SPRING = 1 << 1,
	BT_PX_1D_RESTITUTION = 1 << 2,
	BT_PX_1D_KEEP_BIAS = 1 << 3,
	BT_PX_1D_OUTPUT_FORCE = 1 << 4,
	BT_PX_1D_HAS_DRIVE_LIMIT = 1 << 5,
	BT_PX_1D_ANGULAR = 1 << 6
};

// Callback convention is J0*v0 - J1*v1. Conversion into signed solver
// rows happens once, at the boundary of the category-independent adapter.
struct btPhysX1DConstraint
{
	btVector3 linear0, angular0, linear1, angular1;
	btScalar geometricError, velocityTarget, minImpulse, maxImpulse;
	btScalar stiffness, damping, restitution, velocityThreshold;
	unsigned flags;
	int solveHint;
	btPhysX1DConstraint() : linear0(0,0,0), angular0(0,0,0), linear1(0,0,0), angular1(0,0,0),
		geometricError(0), velocityTarget(0), minImpulse(-SIMD_INFINITY), maxImpulse(SIMD_INFINITY),
		stiffness(0), damping(0), restitution(0), velocityThreshold(0), flags(0), solveHint(BT_TGS_HINT_NONE) {}
};

struct btPhysXConstraintInvMassScale
{
	btScalar linear0, angular0, linear1, angular1;
	btPhysXConstraintInvMassScale() : linear0(1), angular0(1), linear1(1), angular1(1) {}
};

typedef unsigned (*btPhysXConstraintSolverPrep)(btPhysX1DConstraint* rows, btVector3& body0WorldOffset,
	unsigned capacity, btPhysXConstraintInvMassScale& scales, const void* constants,
	const btTransform& bodyA, const btTransform& bodyB, bool extendedLimits, btVector3& anchorA, btVector3& anchorB);
typedef void (*btPhysXConstraintVisualize)(btIDebugDraw&, const void*, const btTransform&, const btTransform&, unsigned);

struct btPhysXConstraintShaderTable
{
	btPhysXConstraintSolverPrep solverPrep;
	btPhysXConstraintVisualize visualize;
	unsigned flags;
};

// The connector is borrowed through onConstraintRelease. prepareData returns
// a readable, trivially copyable block. The solver owns the aligned copy.
class btPhysXConstraintConnector
{
public:
	virtual ~btPhysXConstraintConnector() {}
	virtual void connectToConstraint(btPhysXCustomConstraint&) {}
	virtual const void* prepareData(unsigned& bytes) = 0;
	virtual void onConstraintRelease() {}
	virtual void onComShift(unsigned) {}
	virtual void onOriginShift(const btVector3&) {}
	virtual void* getExternalReference(unsigned& typeId) { typeId = 0; return this; }
};

class btPhysXCustomConstraint : public btPhysXOrdinaryRigidJoint
{
	friend class btPhysXConstraintLifecycle;
	btPhysXConstraintLifecycle& m_scene;
	btPhysXConstraintConnector* m_connector;
	btPhysXConstraintResidual m_siResidual;
	int m_siIteration = -1;
	btPhysXConstraintShaderTable m_shaders;
	const uint64_t m_id;
	const unsigned m_size;
	btAlignedObjectArray<unsigned char> m_block;
	unsigned m_flags;
	btScalar m_lastDt;
	bool m_dirty, m_preparedForStep, m_inCallback;
	btCollisionObject* m_ignored[2];
	btPhysXCustomConstraint(btPhysXConstraintLifecycle&, uint64_t, btRigidBody&, btRigidBody&,
		btPhysXConstraintConnector&, const btPhysXConstraintShaderTable&, unsigned);
	~btPhysXCustomConstraint() override {}
	void prepareRows() override;
	void onPhysXActorsChanged(btRigidBody*, btRigidBody*, const btTransform*) override;
	void onPhysXOriginShift(const btVector3&) override;
	btConstraintStatus refreshConstants();
	void buildShaderRows();
	void updateCollision(bool attached);
	static bool validFlags(unsigned flags);
	btTransform bodyPose(int i) const;

public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	enum { MaxRows = 20 };
	uint64_t getId() const { return m_id; }
	btPhysXConstraintLifecycle& getScene() const { return m_scene; }
	// As in PxConstraint, function replacement retains the existing flags,
	// actors and allocation size. The previously borrowed connector is detached.
	btConstraintStatus setConstraintFunctions(btPhysXConstraintConnector&, const btPhysXConstraintShaderTable&);
	btPhysXConstraintResidual getSolverResidual() const;
	void onExtensionRowResidual(int iteration, btScalar residual) override;
	btConstraintStatus release();
	btConstraintStatus repair();
	void getActors(btRigidBody*& a, btRigidBody*& b) const;
	btConstraintStatus setActors(btRigidBody* a, btRigidBody* b);
	bool isValid() const;
	btConstraintStatus markDirty();
	unsigned getFlags() const { return m_flags | (m_broken ? unsigned(BT_PX_BROKEN) : 0u); }
	btConstraintStatus setFlags(unsigned flags);
	btConstraintStatus setFlag(btPhysXConstraintFlag flag, bool enabled);
	btConstraintStatus setBreakForce(btScalar force, btScalar torque);
	void getBreakForce(btScalar& force, btScalar& torque) const;
	btConstraintStatus setMinResponseThreshold(btScalar threshold);
	btScalar getMinResponseThreshold() const { return getPhysXTgsSettings().m_minResponseThreshold; }
	void getForce(btVector3& linear, btVector3& angular) const;
	void* getExternalReference(unsigned& type) { return m_connector->getExternalReference(type); }
	const void* getConstantBlock() const { return m_block.size() ? &m_block[0] : 0; }
	unsigned getConstantBlockSize() const { return m_size; }
	btPhysXConstraintSolverPrep getPrep() const { return m_shaders.solverPrep; }
	btConstraintStatus visualize(btIDebugDraw& draw, unsigned flags);
private:
	btPhysXCustomConstraint(const btPhysXCustomConstraint&) = delete;
	btPhysXCustomConstraint& operator=(const btPhysXCustomConstraint&) = delete;
};
#endif
