/* Opt-in PhysX Fixed category on Bullet MultiBody. Distributed under Bullet zlib. */
#ifndef BT_PHYSX_MULTIBODY_FIXED_CONSTRAINT_H
#define BT_PHYSX_MULTIBODY_FIXED_CONSTRAINT_H
#include "btMultiBodyConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"

class btPhysXMultiBodyFixedConstraint : public btMultiBodyConstraint, public btPhysXFixedState
{
public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXMultiBodyFixedConstraint(const btPhysXFixedEndpoint& a,const btPhysXFixedEndpoint& b,
		const btTransform& frameA,const btTransform& frameB);
	virtual void finalizeMultiDof();
	virtual int getIslandIdA() const;
	virtual int getIslandIdB() const;
	virtual void createConstraintRows(btMultiBodyConstraintArray& rows,btMultiBodyJacobianData& data,const btContactSolverInfo& info);
	virtual void onExtensionRowSolved(int index,btScalar impulse,btScalar dt);
	virtual void debugDraw(btIDebugDraw* drawer){debugDrawFixed(drawer);}
};
#endif
