#include <PxConstraintDesc.h>
#include <foundation/PxTransform.h>
#include <foundation/PxVecMath.h>
static_assert(sizeof(void*)==8,"x86-64");
static_assert(sizeof(physx::PxReal)==4,"fixed original precision");
static_assert(alignof(physx::Px1DConstraint)==16,"row alignment");
static_assert(alignof(physx::PxConstraintInvMassScale)==16,"response alignment");
static_assert(alignof(physx::PxTransformPadded)==16,"padded transform alignment");
static_assert(alignof(physx::aos::PX_VECTORF32)==16,"trig alignment");
