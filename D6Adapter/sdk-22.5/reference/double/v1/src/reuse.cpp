#include "policy_rows.hpp"
#include "PhysXPreparedImpulseReuse.h"
#include "PhysXMixedImpulseBasis.h"
#include <climits>
#include <type_traits>

namespace {
namespace px=physxbridge;
using Status=px::D6ReuseStatus;
static_assert(std::is_trivially_copyable<D6CacheV1>::value &&
              std::is_trivially_copyable<D6CandidateV1>::value,"reuse buffers must be POD");
static_assert(px::D6DriveRows::Capacity==D6PREP_MAX_ROWS,"row capacity mismatch");
static_assert(int(Status::Ready)==D6_REUSE_READY && int(Status::InvalidInput)==D6_REUSE_INVALID_INPUT &&
              int(Status::UnsupportedPreprocessing)==D6_REUSE_UNSUPPORTED_PREPROCESSING &&
              int(Status::IdentityChanged)==D6_REUSE_IDENTITY_CHANGED &&
              int(Status::NonconsecutiveStep)==D6_REUSE_NONCONSECUTIVE_STEP &&
              int(Status::ParametersChanged)==D6_REUSE_PARAMETERS_CHANGED &&
              int(Status::TimeStepChanged)==D6_REUSE_TIME_STEP_CHANGED &&
              int(Status::SolverPolicyChanged)==D6_REUSE_SOLVER_POLICY_CHANGED &&
              int(Status::MassChanged)==D6_REUSE_MASS_CHANGED &&
              int(Status::TopologyChanged)==D6_REUSE_TOPOLOGY_CHANGED &&
              int(Status::BasisChanged)==D6_REUSE_BASIS_CHANGED &&
              int(Status::RowSemanticsChanged)==D6_REUSE_ROW_SEMANTICS_CHANGED &&
              int(Status::LimitStateChanged)==D6_REUSE_LIMIT_STATE_CHANGED &&
              int(Status::UnsupportedTransform)==D6_REUSE_UNSUPPORTED_TRANSFORM &&
              int(Status::NoHistory)==D6_REUSE_NO_HISTORY &&
              int(Status::ExternalPoseChanged)==D6_REUSE_EXTERNAL_POSE_CHANGED &&
              int(Status::SingularTransform)==D6_REUSE_SINGULAR_TRANSFORM &&
              int(Status::IllConditionedTransform)==D6_REUSE_ILL_CONDITIONED_TRANSFORM &&
              int(Status::TransformMismatch)==D6_REUSE_TRANSFORM_MISMATCH &&
              int(Status::PreparedLayoutChanged)==D6_REUSE_PREPARED_LAYOUT_CHANGED,"reuse status mismatch");

physx::PxVec3 vectorOf(D6Vec3 v) { return physx::PxVec3(v.x,v.y,v.z); }
physx::PxMat33 matrixOf(const D6Vec3* col) {
    return physx::PxMat33(vectorOf(col[0]),vectorOf(col[1]),vectorOf(col[2]));
}

// Convert only the caller's previously prepared data. Neither capture nor
// prediction invokes the D6 shader, sorts rows or preprocesses a second time.
struct Input {
    px::D6DriveRows source={},active={};
    px::D6RowTransform transform={};
    px::D6ReuseContext context;

    bool read(const D6PolicyPlanV1& p,const D6ReuseContextV1& in) {
        constexpr uint32_t known=(D6_REUSE_ANISOTROPIC_ROLLING_FRICTION<<1)-1;
        if (in.version!=D6PREP_ABI_V1 || in.size!=sizeof(in) || (in.flags&~known) ||
            in.position_iterations>INT_MAX || in.velocity_iterations>INT_MAX ||
            p.mode>D6_PRE_IMPROVED_SLERP || p.limits_are_forces>1 ||
            !policy::unpack(p,source,active,transform)) return false;
        auto& c=context;
        c.owner=in.owner; c.epoch=in.epoch; c.parameterRevision=in.revision;
        c.substep=in.substep; c.dt=in.dt;
        c.positionIterations=int(in.position_iterations);
        c.velocityIterations=int(in.velocity_iterations);
        c.preprocessing=static_cast<px::PreprocessMode>(p.mode);
        c.limitsAreForces=p.limits_are_forces!=0;
        c.invMass0=p.metric.inverse_mass[0]; c.invMass1=p.metric.inverse_mass[1];
        c.invInertia0=matrixOf(p.metric.inertia[0]); c.invInertia1=matrixOf(p.metric.inertia[1]);
        c.localInvInertia0=vectorOf(p.metric.local[0]); c.localInvInertia1=vectorOf(p.metric.local[1]);
        const auto& s=p.source.mass_scale;
        c.massScale.linear0=s.linear0; c.massScale.angular0=s.angular0;
        c.massScale.linear1=s.linear1; c.massScale.angular1=s.angular1;
        c.restartVelocity=in.flags&D6_REUSE_RESTART_VELOCITY;
        c.warmStartPgs=in.flags&D6_REUSE_WARM_START;
        c.allowScaledPgsWarmStart=in.flags&D6_REUSE_ALLOW_SCALED;
        c.useStoredPgsImpulseDelta=in.flags&D6_REUSE_STORED_DELTA;
        c.allowMixedPreprocessCache=in.flags&D6_REUSE_ALLOW_MIXED;
        c.allowPreparedRowCache=in.flags&D6_REUSE_ALLOW_PREPARED;
        c.allowPreparedBasisChange=in.flags&D6_REUSE_ALLOW_BASIS_CHANGE;
        c.allowMovingPgsWarmStart=in.flags&D6_REUSE_ALLOW_MOVING;
        c.allowMovingMixedPgsWarmStart=in.flags&D6_REUSE_ALLOW_MOVING_MIXED;
        c.allowKinematicPgsAnchors=in.flags&D6_REUSE_KINEMATIC_ANCHORS;
        c.allowPgsContacts=in.flags&D6_REUSE_CONTACTS;
        c.allowKinematicPgsContacts=in.flags&D6_REUSE_KINEMATIC_CONTACTS;
        c.allowTorsionalPgsFriction=in.flags&D6_REUSE_TORSIONAL_FRICTION;
        c.allowPgsContactMotion=in.flags&D6_REUSE_CONTACT_MOTION;
        c.allowAnisotropicPgsFriction=in.flags&D6_REUSE_ANISOTROPIC_FRICTION;
        c.allowAnisotropicPgsRollingFriction=in.flags&D6_REUSE_ANISOTROPIC_ROLLING_FRICTION;
        return true;
    }

    bool snapshot(const float* position,const float* velocity,px::D6ImpulseSnapshot& s) const {
        if (!px::buildD6ImpulseSnapshot(source,active,transform,position,velocity,
                                       context.dt,context.parameterRevision,s)) return false;
        s.substep=context.substep;
        return true;
    }
};

D6ReuseResult capture(const D6PolicyPlanV1* plan,const D6ReuseContextV1* info,
                      const float* position,const float* velocity,uint32_t count,D6CacheV1* out) noexcept try {
    if (!plan || !info || !out || count>D6PREP_MAX_ROWS || count!=plan->active.count ||
        (count && !velocity)) return D6_REUSE_INVALID_INPUT;
    Input input;
    if (!input.read(*plan,*info)) return D6_REUSE_INVALID_INPUT;
    const float zero[D6PREP_MAX_ROWS]={};
    if (info->flags&D6_REUSE_SINGLE_STAGE) {
        if (position) return D6_REUSE_INVALID_INPUT;
        position=zero;
    }
    px::D6ImpulseSnapshot snapshot;
    if (!input.snapshot(position,velocity,snapshot)) return D6_REUSE_INVALID_INPUT;
    px::D6ImpulseCache cache;
    const auto& c=input.context;
    const bool rectangular=input.active.count<input.source.count;
    if (!rectangular) {
        // The native square capture trusts the transform. At the ABI boundary
        // the plan is caller-owned, so verify its representation explicitly.
        const auto cert=px::inspectD6ImpulseTransform(input.source,input.active,input.transform);
        if (cert!=Status::Ready) return int(cert);
    }
    auto rc=rectangular && c.allowPreparedRowCache
        ? px::captureD6PreparedImpulseCache(snapshot,input.source,input.active,input.transform,
                                            position,velocity,c,cache)
        : px::captureD6ImpulseCache(snapshot,input.source,c,cache);
    if (rc!=Status::Ready) return int(rc);
    D6CacheV1 result={};
    result.version=D6PREP_ABI_V1; result.size=sizeof(result);
    result.valid=cache.valid; result.prepared=cache.hasPreparedHistory;
    result.context=*info; result.plan=*plan;
    for (uint32_t i=0;i<count;++i) {
        result.position[i]=position[i]; result.velocity[i]=velocity[i];
    }
    for (int i=0;i<snapshot.sourceCount;++i) {
        const auto& e=cache.snapshot.entries[i];
        result.source_position[i]=e.positionImpulse;
        result.source_velocity[i]=e.velocityImpulse;
    }
    *out=result;
    return D6_REUSE_READY;
} catch (...) { return D6_REUSE_INVALID_INPUT; }

bool decode(const D6CacheV1& data,px::D6ImpulseCache& cache) {
    Input old;
    if (data.version!=D6PREP_ABI_V1 || data.size!=sizeof(data) || data.valid!=1 ||
        !old.read(data.plan,data.context) || data.prepared!=uint32_t(old.active.count<old.source.count) ||
        !old.snapshot(data.position,data.velocity,cache.snapshot)) return false;
    // Reject accidental changes to either representation of the phase totals.
    for (int i=0;i<old.source.count;++i) {
        const auto& e=cache.snapshot.entries[i];
        if (data.source_position[i]!=e.positionImpulse || data.source_velocity[i]!=e.velocityImpulse) return false;
    }
    cache.valid=true; cache.context=old.context; cache.source=old.source;
    if (data.prepared) {
        cache.hasPreparedHistory=true;
        cache.prepared=old.active;
        cache.preparedTransform=old.transform;
    }
    for (int i=0;i<old.active.count;++i) {
        if ((data.context.flags&D6_REUSE_SINGLE_STAGE) && data.position[i]!=0) return false;
        if (data.prepared) {
            cache.preparedPosition[i]=data.position[i];
            cache.preparedVelocity[i]=data.velocity[i];
        }
    }
    return true;
}

D6ReuseResult predict(const D6CacheV1* history,const D6PolicyPlanV1* plan,
                      const D6ReuseContextV1* info,D6CandidateV1* out) noexcept try {
    if (!history || !plan || !info || !out) return D6_REUSE_INVALID_INPUT;
    Input next;
    if (!next.read(*plan,*info)) return D6_REUSE_INVALID_INPUT;
    if (!history->valid) return D6_REUSE_NO_HISTORY;
    px::D6ImpulseCache cache;
    if (!decode(*history,cache)) return D6_REUSE_INVALID_INPUT;
    if ((history->context.flags^info->flags)&D6_REUSE_SINGLE_STAGE) return D6_REUSE_SOLVER_POLICY_CHANGED;
    px::D6WarmStartCandidate candidate;
    const auto& c=next.context;
    // Match the original joint's dispatch, including rectangular -> square.
    const bool prepared=cache.hasPreparedHistory || (c.allowPreparedRowCache && next.active.count<next.source.count);
    const auto rc=prepared
        ? px::prepareD6PreparedWarmStart(cache,next.source,next.active,next.transform,c,candidate)
        : px::prepareD6WarmStart(cache,next.source,next.active,next.transform,c,candidate);
    if (rc!=Status::Ready) return int(rc);
    D6CandidateV1 result={};
    result.version=D6PREP_ABI_V1; result.size=sizeof(result); result.substep=candidate.substep;
    result.count=uint32_t(candidate.count);
    result.position_clamped=candidate.positionClamped;
    result.velocity_clamped=candidate.velocityClamped;
    result.basis_inverted=candidate.basisInverted;
    result.prepared_rows_reused=candidate.preparedRowsReused;
    result.prepared_basis_changed=candidate.preparedBasisChanged;
    result.moving_basis_predicted=candidate.movingBasisPredicted;
    result.basis_condition=candidate.basisCondition;
    result.prepared_basis_condition=candidate.preparedBasisCondition;
    for (int i=0;i<candidate.count;++i) {
        result.position[i]=candidate.position[i]; result.velocity[i]=candidate.velocity[i];
    }
    *out=result;
    return D6_REUSE_READY;
} catch (...) { return D6_REUSE_INVALID_INPUT; }
}

D6ReuseApiV1 reuseApi() noexcept {
    return {D6PREP_ABI_V1,sizeof(D6ReuseApiV1),sizeof(D6ReuseContextV1),
            sizeof(D6CacheV1),sizeof(D6CandidateV1),capture,predict};
}
