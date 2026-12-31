#pragma once
#include <d6r/host.h>
#include <BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h>
namespace d6r {
unsigned variant(btSequentialImpulseConstraintSolver&);
btScalar apply(btSequentialImpulseConstraintSolver&,btSolverBody&,btSolverBody&,
               const btSolverConstraint&,int,btScalar,btScalar);
}
