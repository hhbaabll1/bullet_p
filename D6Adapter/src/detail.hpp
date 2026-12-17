#pragma once
#include "d6adapter/joint.hpp"
#include "provider.hpp"
#include <cmath>
#include <limits>

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
namespace detail {
D6Status basic(const Session&,const D6InputV1&,btPhysX1DConstraint*,unsigned,
               btPhysXConstraintInvMassScale&,btVector3&,btVector3&,btVector3&,D6BatchV1&,bool privateOutput=false) noexcept;
D6Status shaderRows(const D6InputV1&,const D6BatchV1&,btPhysX1DConstraint*,
                    btPhysXConstraintInvMassScale&,btVector3&,btVector3&,btVector3&);
D6Status scaled(const Session&,const D6InputV1&,btPhysX1DConstraint*,unsigned,
                btPhysXConstraintInvMassScale&,btVector3&,btVector3&,btVector3&,
                const D6MetricV1&,D6PolicyPlanV1&,const D6BatchV1*) noexcept;
void publicRows(btPhysXTgsJointRows& out,const btPhysX1DConstraint* rows,unsigned n,
                const btPhysXConstraintInvMassScale& mass,bool forceLimits);
D6Status snapshot(const D6InputV1& input,const D6BatchV1& batch,btPhysXTgsJointRows& out);
inline btVector3 vec(D6Vec3 v) { return btVector3(v.x,v.y,v.z); }
inline btQuaternion quat(D6Quat q) { return btQuaternion(q.x,q.y,q.z,q.w); }
inline float narrow(btScalar x) {
    return std::abs(x)>std::numeric_limits<float>::max()
        ? std::numeric_limits<float>::quiet_NaN() : static_cast<float>(x);
}
inline D6Vec3 pack(const btVector3& v) { return {narrow(v.x()),narrow(v.y()),narrow(v.z())}; }
inline D6Quat pack(const btQuaternion& q) { return {narrow(q.x()),narrow(q.y()),narrow(q.z()),narrow(q.w())}; }
inline bool finite(D6Vec3 v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
inline bool valid(D6Pose v) {
    const auto q=v.q;
    return finite(v.p) && std::fabs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.f)<2e-4f;
}
inline bool nonnegative(float v) { return v>=0 && std::isfinite(v); }
inline bool valid(D6Limit l) {
    return nonnegative(l.stiffness) && nonnegative(l.damping) && nonnegative(l.restitution)
        && l.restitution<=1 && nonnegative(l.bounce_threshold);
}
inline bool valid(D6Drive d) {
    return nonnegative(d.stiffness) && nonnegative(d.damping) && nonnegative(d.force_limit)
        && d.acceleration<=1 && d.output_force<=1;
}
inline D6Status header(const Parameters& p) {
    if (p.version!=D6PREP_ABI_V1) return D6_ABI_MISMATCH;
    for (unsigned i=0;i<2;++i)
        if (p.space[i]>FrameSpace::World || !valid(p.desc.frame[i])) return D6_INVALID;
    return D6_OK;
}
}
}
}
