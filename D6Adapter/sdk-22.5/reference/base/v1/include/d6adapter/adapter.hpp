#pragma once
#include "module.hpp"
#include <BulletDynamics/ConstraintSolver/btPhysXCustomConstraint.h>
#ifndef D6_HOST_BYTES
#error "Use the D6::Adapter CMake target or set D6_HOST_BYTES for the correct host ABI."
#endif
static_assert(sizeof(btScalar)==D6_HOST_BYTES,"Bullet precision mismatch");
namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
// A btTransform only represents orientation. For signed quaternion history
// supply the D6InputV1 body poses directly instead.
D6Pose pose(const btTransform& transform);
// Set these global flags when registering a host shader. Per-row bits are independent.
unsigned shaderFlags(const D6DescV1& desc) noexcept;

class BulletAdapter {
    Session session_;
public:
    explicit BulletAdapter(const Session& session) : session_(session) {}
    D6Status defaults(D6InputV1& out) const noexcept { return session_.defaults(out); }
    const D6PolicyApiV1* policy() const noexcept { return session_.policy(); }
    // With an advanced session pass explicit preparation-time COM response.
    // The raw batch is unchanged. Only plan.active.count rows are sent downstream.
    D6Status prepareScaled(const D6InputV1&,btPhysX1DConstraint*,unsigned,
                           btPhysXConstraintInvMassScale&,btVector3&,btVector3&,btVector3&,
                           const D6MetricV1&,D6PolicyPlanV1&) const noexcept;
    // The caller supplies COM poses and COM-relative frames, including static endpoints.
    // The batch retains geometric frames, row IDs and masks. anchorA is the
    // solver anchor after lock projection. No row is committed on failure.
    D6Status prepare(const D6InputV1& input,btPhysX1DConstraint* rows,unsigned capacity,
                     btPhysXConstraintInvMassScale& mass,btVector3& offset,
                     btVector3& anchorA,btVector3& anchorB,D6BatchV1& batch) const noexcept;
};
}
}
