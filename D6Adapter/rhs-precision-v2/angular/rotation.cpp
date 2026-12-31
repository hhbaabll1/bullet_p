// A private copy of the exact scalar getRotation operation, with no public
// Bullet type crossing the adapter boundary. The caller handles quaternion sign.
#ifdef BT_USE_DOUBLE_PRECISION
#undef BT_USE_DOUBLE_PRECISION
#endif
#include <cmath>
#include <cfloat>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <cassert>
#include <new>
#include <algorithm>
#include <limits>
namespace {
#include <LinearMath/btMatrix3x3.h>
static_assert(sizeof(btScalar)==4,"original rotation reader needs float");
}
extern "C" void d6rhsGetRotation(const double* m,float* q){
    btMatrix3x3 b{float(m[0]),float(m[1]),float(m[2]),float(m[3]),float(m[4]),float(m[5]),float(m[6]),float(m[7]),float(m[8])};
    btQuaternion r;
    b.getRotation(r);
    for(int i=0;i<4;++i)q[i]=r[i];
}
