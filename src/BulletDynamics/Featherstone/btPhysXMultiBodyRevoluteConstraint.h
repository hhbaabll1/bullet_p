/* Opt-in PhysX Revolute category on Bullet MultiBody. Distributed under Bullet zlib. */
#ifndef BT_PHYSX_MULTIBODY_REVOLUTE_CONSTRAINT_H
#define BT_PHYSX_MULTIBODY_REVOLUTE_CONSTRAINT_H
#include "btMultiBodyConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"

class btPhysXMultiBodyRevoluteConstraint : public btMultiBodyConstraint, public btPhysXRevoluteState
{
public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXMultiBodyRevoluteConstraint(const btPhysXRevoluteEndpoint& a,const btPhysXRevoluteEndpoint& b,
		const btTransform& frameA,const btTransform& frameB);
	virtual void finalizeMultiDof();
	virtual int getIslandIdA() const;
	virtual int getIslandIdB() const;
	virtual void createConstraintRows(btMultiBodyConstraintArray& rows,btMultiBodyJacobianData& data,const btContactSolverInfo& info);
	virtual void onExtensionRowSolved(int index,btScalar impulse,btScalar dt);
	virtual void debugDraw(btIDebugDraw* drawer){debugDrawRevolute(drawer);}
};
#endif
