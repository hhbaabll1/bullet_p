// Narrow permission for eliding the legacy empty joint callback.
// No type-enum shortcut. No cache survives setup or a shared-library change.
#include <type_traits>
#include <BulletDynamics/ConstraintSolver/btPoint2PointConstraint.h>
#include <BulletDynamics/ConstraintSolver/btFixedConstraint.h>
#include <BulletDynamics/ConstraintSolver/btHingeConstraint.h>
#include <BulletDynamics/ConstraintSolver/btSliderConstraint.h>
#include <BulletDynamics/ConstraintSolver/btGeneric6DofConstraint.h>
#include <BulletDynamics/ConstraintSolver/btGeneric6DofSpringConstraint.h>
#include <BulletDynamics/ConstraintSolver/btGeneric6DofSpring2Constraint.h>
#include <BulletDynamics/ConstraintSolver/btGearConstraint.h>
#include <BulletDynamics/ConstraintSolver/btDistanceConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXSphericalConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h>

namespace btIdle {
template<class T> static inline bool exactJoint(const std::type_info* p) {
    static_assert(std::is_same<decltype(&T::solveConstraintObsolete),
                               decltype(&btTypedConstraint::solveConstraintObsolete)>::value,
                  "Legacy callback requires the generic sweep");
    static_assert(!std::is_base_of<btBackendPreparation,T>::value,
                  "External programs require dispatch");
    return p == &typeid(T);
}
static inline bool knownJoint(const btTypedConstraint& c) {
    auto* p=&typeid(c);
    return exactJoint<btPoint2PointConstraint>(p) || exactJoint<btHingeConstraint>(p)
        || exactJoint<btPhysXD6Constraint>(p) || exactJoint<btFixedConstraint>(p)
        || exactJoint<btSliderConstraint>(p) || exactJoint<btGeneric6DofConstraint>(p)
        || exactJoint<btGeneric6DofSpringConstraint>(p) || exactJoint<btGeneric6DofSpring2Constraint>(p)
        || exactJoint<btGearConstraint>(p) || exactJoint<btDistanceConstraint>(p)
        || exactJoint<btPhysXFixedConstraint>(p) || exactJoint<btPhysXRevoluteConstraint>(p)
        || exactJoint<btPhysXPrismaticConstraint>(p) || exactJoint<btPhysXSphericalConstraint>(p)
        || exactJoint<btPhysXGearConstraint>(p) || exactJoint<btPhysXRackAndPinionConstraint>(p);
}
// Setup already initialized both solver bodies for each nonempty range.
// Reject empty, disabled, foreign, remapped or custom rows before doing any work.
template<class Sizes,class Rows,class Order>
static bool plainJoints(btTypedConstraint** constraints,int count,const Sizes& sizes,
                        const Rows& rows,const Order& order) {
    if(count<=0 || sizes.size()!=count || rows.size()!=order.size())return false;
    int pos=0;
    for(int i=0;i<count;++i){
        const int n=sizes[i].m_numConstraintRows;
        auto* c=constraints[i];
        if(n<=0 || n>rows.size()-pos || !c || !c->isEnabled() ||
           c->getConstraintType()==PHYSX_CUSTOM_CONSTRAINT_TYPE || !knownJoint(*c))return false;
        const int end=pos+n;
        for(;pos<end;++pos)
            if(order[pos]!=pos || rows[pos].m_originalContactPoint!=c)return false;
    }
    return pos==rows.size();
}
}
#ifdef D6_PGS_PROFILE
extern int pgsLevel;
extern unsigned long long pgsHits;
#define PGS_LEVEL pgsLevel
#define PGS_HIT() (++pgsHits)
#else
#define PGS_LEVEL 3
#define PGS_HIT() ((void)0)
#endif
