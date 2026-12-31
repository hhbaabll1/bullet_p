// Isolated external row kernel. No install into Bullet's global callback table.
#include "d6r/detail.hpp"
#include <cmath>
#include <stdexcept>
#include "btPhysXStoredImpulseKernels.h"
namespace d6r {
namespace {
struct Scale { btScalar linear0,linear1; };
#include "source.inc"
}
unsigned variant(btSequentialImpulseConstraintSolver& solver) {
    auto native=solver.getActiveConstraintRowSolverGeneric();
    if(native==solver.getScalarConstraintRowSolverGeneric())return D6R_SCALAR;
#ifdef USE_SIMD
    if(native==solver.getSSE2ConstraintRowSolverGeneric())return D6R_SSE2;
#ifdef BT_ALLOW_SSE4
    if(native==solver.getSSE4_1ConstraintRowSolverGeneric())return D6R_FMA;
#endif
#endif
    return D6R_CUSTOM;
}
btScalar apply(btSequentialImpulseConstraintSolver& solver,btSolverBody& a,btSolverBody& b,
               const btSolverConstraint& row,int mode,btScalar scaleA,btScalar scaleB) {
    if(mode==D6R_SCALED)return scaledRow(a,b,row,{scaleA,scaleB});
    auto native=solver.getActiveConstraintRowSolverGeneric();
    if(mode==D6R_NATIVE && native)return native(a,b,row);
    if(mode==D6R_STORED)switch(variant(solver)){
        case D6R_SCALAR:return storedScalarReplay(a,b,row,native);
#ifdef USE_SIMD
        case D6R_SSE2:return storedImpulseSse2(a,b,row);
#ifdef BT_ALLOW_SSE4
        case D6R_FMA:return storedImpulseFma(a,b,row);
#endif
#endif
    }
    throw std::runtime_error("Unrecognized PGS update kernel");
}
}
