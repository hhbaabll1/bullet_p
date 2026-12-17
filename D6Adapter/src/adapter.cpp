#include "detail.hpp"

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
static_assert(btPhysXCustomConstraint::MaxRows==D6PREP_MAX_ROWS,"different row budgets");
static_assert(unsigned(BT_PX_1D_SPRING)==D6_SPRING &&
              unsigned(BT_PX_1D_ACCELERATION_SPRING)==D6_ACCELERATION &&
              unsigned(BT_PX_1D_RESTITUTION)==D6_RESTITUTION &&
              unsigned(BT_PX_1D_KEEP_BIAS)==D6_KEEP_BIAS &&
              unsigned(BT_PX_1D_OUTPUT_FORCE)==D6_OUTPUT_FORCE &&
              unsigned(BT_PX_1D_HAS_DRIVE_LIMIT)==D6_DRIVE_LIMIT &&
              unsigned(BT_PX_1D_ANGULAR)==D6_ANGULAR,"different host row semantics");
using detail::vec;
D6Pose pose(const btTransform& t) {
    return {detail::pack(t.getOrigin()),detail::pack(t.getRotation())};
}

unsigned shaderFlags(const D6DescV1& desc) noexcept {
    unsigned flags=0;
    if (desc.limits_are_forces) flags|=BT_PX_DRIVE_LIMITS_ARE_FORCES;
    if (desc.extended_limits) flags|=BT_PX_ENABLE_EXTENDED_LIMITS;
    return flags;
}

namespace detail {
// Used for typed D6 and cached snapshots. The stock connector provides
// its own private translation for the same unsigned shader input.
void append(btPhysXTgsJointRows& output,const btPhysX1DConstraint& x,bool forceLimits) {
    btPhysXTgs1DRow row;
    row.m_linearA=x.linear0;
    row.m_angularA=x.angular0;
    row.m_linearB=-x.linear1;
    row.m_angularB=-x.angular1;
    row.m_geometricError=x.geometricError;
    row.m_velocityTarget=x.velocityTarget;
    row.m_minImpulse=x.minImpulse;
    row.m_maxImpulse=x.maxImpulse;
    row.m_solveHint=x.solveHint;
    row.m_equality=x.solveHint==BT_TGS_HINT_EQUALITY;
    row.m_drive=(x.flags&D6_DRIVE_LIMIT)!=0;
    row.m_driveLimitIsForce=row.m_drive && forceLimits;
    row.m_spring=(x.flags&D6_SPRING)!=0;
    row.m_angular=(x.flags&D6_ANGULAR)!=0;
    row.m_accelerationSpring=(x.flags&D6_ACCELERATION)!=0;
    row.m_restitutionEnabled=(x.flags&D6_RESTITUTION)!=0;
    row.m_keepBias=!row.m_spring && (x.flags&D6_KEEP_BIAS);
    row.m_outputForce=(x.flags&D6_OUTPUT_FORCE)!=0;
    row.m_stiffness=x.stiffness;
    row.m_damping=x.damping;
    row.m_restitution=x.restitution;
    row.m_bounceThreshold=x.velocityThreshold;
    output.m_rows.push_back(row);
}

D6Status shaderRows(const D6InputV1& in,const D6BatchV1& next,btPhysX1DConstraint* rows,
    btPhysXConstraintInvMassScale& mass,btVector3& offset,btVector3& a,btVector3& b) {
    if (((next.locked|next.limited)&~63u) || (next.locked&next.limited) ||
        (next.driving&~255u)) return D6_UNSUPPORTED;
    const auto& scales=next.mass_scale;
    if (!detail::finite(next.anchor[0]) || !detail::finite(next.anchor[1]) ||
        !detail::finite(next.body0_world_offset) || !detail::nonnegative(scales.linear0) ||
        !detail::nonnegative(scales.linear1) || !detail::nonnegative(scales.angular0) ||
        !detail::nonnegative(scales.angular1)) return D6_INVALID;
    // Project only locked translations onto A, as in prepareLockedAxes.
    // Keep the original geometric frames in the diagnostic C batch.
    const btVector3 target=vec(next.anchor[1]),delta=target-vec(next.anchor[0]);
    btVector3 correction(0,0,0);
    if (next.locked&7u) {
        const auto x=in.body[0].q,y=in.desc.frame[0].q;
        const btMatrix3x3 axes(btQuaternion(x.x,x.y,x.z,x.w)*btQuaternion(y.x,y.y,y.z,y.w));
        for (int i=0;i<3;++i) if (next.locked&(1u<<i)) {
            const btVector3 axis=axes.getColumn(i);
            correction-=axis*axis.dot(delta);
        }
    }
    const btVector3 projected=target+correction;
    for (int i=0;i<3;++i) if (!std::isfinite(projected[i])) return D6_INVALID;
    for (unsigned i=0;i<next.count;++i) {
        const auto& x=next.rows[i];
        if (!detail::finite(x.linear0) || !detail::finite(x.angular0) ||
            !detail::finite(x.linear1) || !detail::finite(x.angular1) ||
            !std::isfinite(x.geometric_error) || !std::isfinite(x.velocity_target) ||
            !std::isfinite(x.min_impulse) || !std::isfinite(x.max_impulse) || x.min_impulse>x.max_impulse ||
            ((x.flags&(D6_SPRING|D6_RESTITUTION)) &&
             (!detail::nonnegative(x.mod0) || !detail::nonnegative(x.mod1))) ||
            ((x.flags&D6_RESTITUTION) && x.mod0>1)) return D6_INVALID;
        switch (x.solve_hint) {
            case BT_TGS_HINT_NONE: case BT_TGS_HINT_SLERP_SPRING:
            case BT_TGS_HINT_ACCELERATION1: case BT_TGS_HINT_ACCELERATION2:
            case BT_TGS_HINT_ACCELERATION3: case BT_TGS_HINT_EQUALITY: case BT_TGS_HINT_INEQUALITY: break;
            default: return D6_UNSUPPORTED;
        }
        if ((x.flags & ~127u) || x.kind>D6_ROW_DISTANCE || x.axis< -1 || x.axis>5 ||
            ((x.flags&D6_SPRING) && (x.flags&D6_RESTITUTION)) ||
            ((x.flags&D6_ACCELERATION) && !(x.flags&D6_SPRING))) return D6_UNSUPPORTED;
    }
    for (unsigned i=0;i<next.count;++i) {
        const auto& x=next.rows[i]; auto& y=rows[i];
        y.linear0=vec(x.linear0); y.angular0=vec(x.angular0);
        // The host performs the negation of the second endpoint exactly once.
        y.linear1=vec(x.linear1); y.angular1=vec(x.angular1);
        y.geometricError=x.geometric_error; y.velocityTarget=x.velocity_target;
        y.minImpulse=x.min_impulse; y.maxImpulse=x.max_impulse;
        y.flags=x.flags; y.solveHint=int(x.solve_hint);
        y.stiffness=y.damping=y.restitution=y.velocityThreshold=0;
        if (x.flags&D6_SPRING) { y.stiffness=x.mod0; y.damping=x.mod1; }
        else if (x.flags&D6_RESTITUTION) { y.restitution=x.mod0; y.velocityThreshold=x.mod1; }
    }
    mass.linear0=next.mass_scale.linear0; mass.angular0=next.mass_scale.angular0;
    mass.linear1=next.mass_scale.linear1; mass.angular1=next.mass_scale.angular1;
    a=projected; b=target; offset=vec(next.body0_world_offset);
    return D6_OK;
}
}
namespace detail {
void publicRows(btPhysXTgsJointRows& out,const btPhysX1DConstraint* rows,unsigned n,
                const btPhysXConstraintInvMassScale& mass,bool forceLimits) {
    out.m_rows.resize(0);
    out.m_linearMassScaleA=mass.linear0;
    out.m_linearMassScaleB=mass.linear1;
    out.m_angularMassScaleA=mass.angular0;
    out.m_angularMassScaleB=mass.angular1;
    out.m_rows.reserve(int(n));
    for (unsigned i=0;i<n;++i) append(out,rows[i],forceLimits);
}
D6Status snapshot(const D6InputV1& input,const D6BatchV1& batch,btPhysXTgsJointRows& out) {
    btPhysX1DConstraint rows[D6PREP_MAX_ROWS];
    btPhysXConstraintInvMassScale mass;
    const auto rc=shaderRows(input,batch,rows,mass,out.m_body0WorldOffset,out.m_anchorA,out.m_anchorB);
    if (rc!=D6_OK) return rc;
    publicRows(out,rows,batch.count,mass,input.desc.limits_are_forces!=0);
    return D6_OK;
}
}

D6Status BulletAdapter::prepareScaled(const D6InputV1& in,btPhysX1DConstraint* rows,unsigned capacity,
    btPhysXConstraintInvMassScale& mass,btVector3& offset,btVector3& a,btVector3& b,
    const D6MetricV1& metric,D6PolicyPlanV1& plan) const noexcept {
    D6PolicyPlanV1 next;
    const auto rc=detail::scaled(session_,in,rows,capacity,mass,offset,a,b,metric,next,nullptr);
    if (rc==D6_OK) plan=next;
    return rc;
}
D6Status detail::scaled(const Session& s,const D6InputV1& in,btPhysX1DConstraint* rows,unsigned capacity,
    btPhysXConstraintInvMassScale& mass,btVector3& offset,btVector3& a,btVector3& b,
    const D6MetricV1& metric,D6PolicyPlanV1& next,const D6BatchV1* hit) noexcept {
    const auto* api=s.policy();
    if (!api || in.desc.allow_pair_reduction) return D6_UNSUPPORTED; // MLCP only
    if (!rows && capacity) return D6_INVALID;
    if (capacity>D6PREP_MAX_ROWS) return D6_CAPACITY;
    D6BatchV1 scratch;
    if (!hit) {
        const auto rc=ProviderAccess::write(s,in,scratch,D6PREP_MAX_ROWS);
        if (rc!=D6_OK) return rc;
    }
    const auto& raw=hit?*hit:scratch;
    const auto rc=api->transform(&raw,&metric,in.desc.preprocessing,in.desc.omit_zero_equalities,
                      in.desc.limits_are_forces,&next);
    if (rc!=D6_OK) return rc;
    if (next.version!=D6PREP_ABI_V1 || next.size!=sizeof(next) || next.active.count>raw.count ||
        next.source.count!=raw.count) return D6_ABI_MISMATCH;
    if (next.active.count>capacity) return D6_CAPACITY;
    return shaderRows(in,next.active,rows,mass,offset,a,b);
}

D6Status BulletAdapter::prepare(const D6InputV1& in,btPhysX1DConstraint* rows,unsigned capacity,
    btPhysXConstraintInvMassScale& mass,btVector3& offset,btVector3& a,btVector3& b,D6BatchV1& batch) const noexcept {
    return detail::basic(session_,in,rows,capacity,mass,offset,a,b,batch);
}
D6Status detail::basic(const Session& s,const D6InputV1& in,btPhysX1DConstraint* rows,unsigned capacity,
    btPhysXConstraintInvMassScale& mass,btVector3& offset,btVector3& a,btVector3& b,D6BatchV1& batch,bool privateOutput) noexcept {
    if (!rows && capacity) return D6_INVALID;
    const auto& options=in.desc;
    // These policies require explicit support in a backend, never silently drop them.
    if (options.preprocessing!=D6_PRE_LEGACY || options.allow_pair_reduction ||
        options.omit_zero_equalities || options.allow_small_spring || options.allow_small_scaled_response)
        return D6_UNSUPPORTED;
    // During a physical step diag.hasLastBatch is false until commit, so
    // the private joint batch is already a valid transactional staging area.
    D6BatchV1 scratch;
    auto& next=privateOutput?batch:scratch;
    const D6Status rc=ProviderAccess::write(s,in,next,capacity);
    if (rc!=D6_OK) return rc;
    const auto status=shaderRows(in,next,rows,mass,offset,a,b);
    if (status!=D6_OK) return status;
    if (!privateOutput) batch=next;
    return D6_OK;
}
}
}
