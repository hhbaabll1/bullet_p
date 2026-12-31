// Only this translation unit converts between the C ABI and the external D6 types.
#include "d6adapter/prep.h"
#include "PhysXD6DrivePrep.h"
#include "foundation/PxSIMDHelpers.h"
#include <cmath>
#include <cstring>
#include <type_traits>

namespace {
using namespace physx;
namespace px = physxbridge;
static_assert(px::D6DriveRows::Capacity == D6PREP_MAX_ROWS, "unexpected row capacity");
static_assert(sizeof(PxReal)==4 && sizeof(float)==4, "external D6 requires float");
static_assert(std::is_trivially_copyable<D6BatchV1>::value, "ABI must be POD");
static_assert(sizeof(D6RowV1)==88 && sizeof(D6BatchV1)==1836, "unexpected packing");
static_assert(sizeof(D6InputV1)==592 && sizeof(D6DescV1)==528, "unexpected input packing");
static_assert(sizeof(((Px1DConstraint*)0)->mods)==8, "unsupported row modifiers");
// V1 exposes the original mask/row values. Fail at compile time if a new
// source version changes a meaning, even when the final enum value is unchanged.
using Kind=px::D6DriveRowKind;
static_assert(unsigned(Kind::Drive)==D6_ROW_DRIVE && unsigned(Kind::Upper)==D6_ROW_UPPER &&
              unsigned(Kind::Lower)==D6_ROW_LOWER && unsigned(Kind::LinearLock)==D6_ROW_LINEAR_LOCK &&
              unsigned(Kind::AngularLock)==D6_ROW_ANGULAR_LOCK &&
              unsigned(Kind::AngularLower)==D6_ROW_ANGULAR_LOWER &&
              unsigned(Kind::AngularUpper)==D6_ROW_ANGULAR_UPPER && unsigned(Kind::Cone)==D6_ROW_CONE &&
              unsigned(Kind::PyramidLower)==D6_ROW_PYRAMID_LOWER &&
              unsigned(Kind::PyramidUpper)==D6_ROW_PYRAMID_UPPER &&
              unsigned(Kind::AngularDrive)==D6_ROW_ANGULAR_DRIVE &&
              unsigned(Kind::SlerpDrive)==D6_ROW_SLERP && unsigned(Kind::Distance)==D6_ROW_DISTANCE,
              "source row identity mismatch");
static_assert(unsigned(px::LinearMotion::Free)==D6_FREE && unsigned(px::LinearMotion::Limited)==D6_LIMITED &&
              unsigned(px::LinearMotion::Locked)==D6_LOCKED &&
              unsigned(px::AngularDriveConfig::Legacy)==D6_LEGACY &&
              unsigned(px::AngularDriveConfig::SwingTwist)==D6_SWING_TWIST &&
              unsigned(px::AngularDriveConfig::Slerp)==D6_SLERP &&
              unsigned(px::PreprocessMode::Legacy)==D6_PRE_LEGACY &&
              unsigned(px::PreprocessMode::SortOnly)==D6_PRE_SORT &&
              unsigned(px::PreprocessMode::HardOrthogonalize)==D6_PRE_ORTHOGONAL &&
              unsigned(px::PreprocessMode::ImprovedSlerp)==D6_PRE_IMPROVED_SLERP,"source options mismatch");
static_assert(unsigned(Px1DConstraintFlag::eSPRING)==D6_SPRING &&
              unsigned(Px1DConstraintFlag::eACCELERATION_SPRING)==D6_ACCELERATION &&
              unsigned(Px1DConstraintFlag::eRESTITUTION)==D6_RESTITUTION &&
              unsigned(Px1DConstraintFlag::eKEEPBIAS)==D6_KEEP_BIAS &&
              unsigned(Px1DConstraintFlag::eOUTPUT_FORCE)==D6_OUTPUT_FORCE &&
              unsigned(Px1DConstraintFlag::eHAS_DRIVE_LIMIT)==D6_DRIVE_LIMIT &&
              unsigned(Px1DConstraintFlag::eANGULAR_CONSTRAINT)==D6_ANGULAR,"source flag mismatch");
static_assert(unsigned(PxConstraintSolveHint::eNONE)==0 &&
              unsigned(PxConstraintSolveHint::eACCELERATION1)==256 &&
              unsigned(PxConstraintSolveHint::eSLERP_SPRING)==258 &&
              unsigned(PxConstraintSolveHint::eACCELERATION2)==512 &&
              unsigned(PxConstraintSolveHint::eACCELERATION3)==768 &&
              unsigned(PxConstraintSolveHint::eEQUALITY)==2048 &&
              unsigned(PxConstraintSolveHint::eINEQUALITY)==2049,"source hint mismatch");

PxVec3 vec(D6Vec3 v) { return PxVec3(v.x,v.y,v.z); }
D6Vec3 pack(const PxVec3& v) { return {v.x,v.y,v.z}; }
PxQuat quat(D6Quat q) { return PxQuat(q.x,q.y,q.z,q.w); }
PxTransform transform(const D6Pose& t) { return PxTransform(vec(t.p),quat(t.q)); }
bool flag(uint32_t v) { return v<=1; }
bool valid(const D6Pose& t) { return vec(t.p).isFinite() && quat(t.q).isUnit(); }
bool drive(const D6Drive& in,px::AngularDrive& out) {
    if (!flag(in.acceleration) || !flag(in.output_force)) return false;
    out.stiffness=in.stiffness; out.damping=in.damping; out.forceLimit=in.force_limit;
    out.acceleration=in.acceleration; out.outputForce=in.output_force;
    return true;
}
void limit(const D6Limit& in,px::AngularLimit& out) {
    out.stiffness=in.stiffness; out.damping=in.damping;
    out.restitution=in.restitution; out.bounceThreshold=in.bounce_threshold;
}
bool convert(const D6DescV1& in,px::D6Drive& d) {
    if (!valid(in.frame[0]) || !valid(in.frame[1]) ||
        in.angular_config>D6_SLERP || in.preprocessing>D6_PRE_IMPROVED_SLERP ||
        ((in.angular_locked|in.angular_limited)&~7u) ||
        !flag(in.extended_limits) || !flag(in.limits_are_forces) ||
        !flag(in.cone_enabled) || !flag(in.pyramid_enabled) ||
        !flag(in.distance_enabled) || !flag(in.linear_intervals_enabled) ||
        !flag(in.allow_pair_reduction) || !flag(in.omit_zero_equalities) ||
        !flag(in.allow_small_spring) || !flag(in.allow_small_scaled_response)) return false;
    d.frame0=transform(in.frame[0]); d.frame1=transform(in.frame[1]);
    d.useExtendedLimits=in.extended_limits; d.limitsAreForces=in.limits_are_forces;
    for (int i=0;i<3;++i) {
        const auto& a=in.axis[i]; auto& b=d.axes[i];
        if (a.motion>D6_LOCKED || !flag(a.drive.acceleration) || !flag(a.drive.output_force)) return false;
        b.motion=static_cast<px::LinearMotion>(a.motion);
        b.targetPosition=a.target_position; b.targetVelocity=a.target_velocity;
        b.driveStiffness=a.drive.stiffness; b.driveDamping=a.drive.damping; b.forceLimit=a.drive.force_limit;
        b.acceleration=a.drive.acceleration; b.driveOutputForce=a.drive.output_force;
        b.lower=a.lower; b.upper=a.upper;
        b.limitStiffness=a.limit.stiffness; b.limitDamping=a.limit.damping;
        b.restitution=a.limit.restitution; b.bounceThreshold=a.limit.bounce_threshold;
    }
    d.massScale.linear0=in.mass_scale.linear0; d.massScale.angular0=in.mass_scale.angular0;
    d.massScale.linear1=in.mass_scale.linear1; d.massScale.angular1=in.mass_scale.angular1;
    d.angularLocked=in.angular_locked; d.angularLimited=in.angular_limited;
    d.twistLower=in.twist_lower; d.twistUpper=in.twist_upper;
    d.swingY=in.swing_y; d.swingZ=in.swing_z;
    limit(in.twist_limit,d.twistLimit); limit(in.swing_limit,d.swingLimit);
    d.coneEnabled=in.cone_enabled; d.pyramidEnabled=in.pyramid_enabled;
    d.pyramidYLower=in.pyramid_y_lower; d.pyramidYUpper=in.pyramid_y_upper;
    d.pyramidZLower=in.pyramid_z_lower; d.pyramidZUpper=in.pyramid_z_upper;
    limit(in.pyramid_limit,d.pyramidLimit);
    d.angularConfig=static_cast<px::AngularDriveConfig>(in.angular_config);
    d.angularTarget=quat(in.angular_target); d.angularVelocity=vec(in.angular_velocity);
    d.distanceEnabled=in.distance_enabled; d.linearIntervalsEnabled=in.linear_intervals_enabled;
    d.distance=in.distance; d.toleranceLength=in.tolerance_length; limit(in.distance_limit,d.distanceLimit);
    d.preprocessing=static_cast<px::PreprocessMode>(in.preprocessing);
    d.allowPreprocessedPairReduction=in.allow_pair_reduction;
    d.omitSatisfiedZeroEqualities=in.omit_zero_equalities;
    d.allowSmallSpringCoefficients=in.allow_small_spring;
    d.allowSmallScaledResponse=in.allow_small_scaled_response;
    return drive(in.twist,d.twistDrive) && drive(in.swing,d.swingDrive) &&
           drive(in.swing1,d.swing1Drive) && drive(in.swing2,d.swing2Drive) &&
           drive(in.slerp,d.slerpDrive);
}
D6Status defaults(D6InputV1* out,uint32_t bytes) noexcept {
    if (!out) return D6_INVALID;
    if (bytes!=sizeof(*out)) return D6_BUFFER_SIZE;
    D6InputV1 v={};
    v.version=D6PREP_ABI_V1; v.size=sizeof(v);
    auto& d=v.desc;
    for (int i=0;i<2;++i) v.body[i].q.w=d.frame[i].q.w=1;
    d.angular_target.w=1;
    d.mass_scale={1,1,1,1}; d.limits_are_forces=d.cone_enabled=d.linear_intervals_enabled=1;
    for (auto& a:d.axis) {
        a.drive.force_limit=1000; a.lower=-1; a.upper=1; a.limit.bounce_threshold=1;
    }
    d.twist_lower=d.pyramid_y_lower=d.pyramid_z_lower=-.5f;
    d.twist_upper=d.swing_y=d.swing_z=d.pyramid_y_upper=d.pyramid_z_upper=.5f;
    d.twist_limit.bounce_threshold=d.swing_limit.bounce_threshold=.5f;
    d.pyramid_limit.bounce_threshold=d.distance_limit.bounce_threshold=.5f;
    d.twist.force_limit=d.swing.force_limit=d.swing1.force_limit=d.swing2.force_limit=d.slerp.force_limit=1000;
    d.distance=d.tolerance_length=1;
    *out=v;
    return D6_OK;
}
D6Status prepare(const D6InputV1* in,uint32_t bytes,D6BatchV1* out,uint32_t outBytes,uint32_t capacity) noexcept {
    if (!in || !out) return D6_INVALID;
    if (bytes!=sizeof(*in) || outBytes!=sizeof(*out) || in->size!=bytes) return D6_BUFFER_SIZE;
    if (in->version!=D6PREP_ABI_V1) return D6_ABI_MISMATCH;
    if (capacity>D6PREP_MAX_ROWS) return D6_CAPACITY;
    try {
        px::D6Drive d;
        if (!valid(in->body[0]) || !valid(in->body[1]) || !convert(in->desc,d)) return D6_INVALID;
        const PxTransform a=transform(in->body[0]),b=transform(in->body[1]);
        px::D6DriveRows rows={};
        if (!px::prepareD6Drive(d,a,b,rows)) return D6_SOURCE_REJECTED;
        if (rows.count<0 || uint32_t(rows.count)>capacity) return D6_CAPACITY;
        const D6MassScale scales=in->desc.mass_scale;
        const PxTransform32 ba(a),bb(b),fa(d.frame0),fb(d.frame1);
        PxTransform32 ca,cb;
        aos::transformMultiply<true,true>(ca,ba,fa);
        aos::transformMultiply<true,true>(cb,bb,fb);
        if (!ca.p.isFinite() || !cb.p.isFinite() || !(cb.p-a.p).isFinite()) return D6_INVALID;
        // All failing checks and input reads precede publication. Fill the
        // active prefix directly, retaining deterministic zeroes in the tail.
        auto& batch=*out;
        batch.version=D6PREP_ABI_V1; batch.size=sizeof(batch); batch.count=uint32_t(rows.count);
        batch.locked=rows.locked; batch.limited=rows.limited; batch.driving=rows.driving;
        batch.mass_scale=scales;
        if (batch.count<D6PREP_MAX_ROWS)
            std::memset(batch.rows+batch.count,0,(D6PREP_MAX_ROWS-batch.count)*sizeof(D6RowV1));
        batch.anchor[0]=pack(ca.p); batch.anchor[1]=pack(cb.p); batch.body0_world_offset=pack(cb.p-a.p);
        // The position in this array is the source ordinal. No row filtering,
        // normalisation, endpoint negation, hint rewrite or backend sorting here.
        for (int i=0;i<rows.count;++i) {
            const auto& r=rows.rows[i]; auto& v=batch.rows[i];
            v.axis=rows.ids[i].axis; v.kind=static_cast<uint32_t>(rows.ids[i].kind);
            v.linear0=pack(r.linear0); v.angular0=pack(r.angular0);
            v.linear1=pack(r.linear1); v.angular1=pack(r.angular1);
            v.geometric_error=r.geometricError; v.velocity_target=r.velocityTarget;
            v.min_impulse=r.minImpulse; v.max_impulse=r.maxImpulse;
            float mods[2];
            std::memcpy(mods,&r.mods,sizeof(mods));
            v.mod0=mods[0]; v.mod1=mods[1];
            v.flags=r.flags; v.solve_hint=r.solveHint;
        }
        return D6_OK;
    } catch (...) { return D6_INTERNAL; }
}
}
extern "C" D6PrepareFn d6pure_query(uint32_t version) {
    return version==D6PREP_ABI_V1 ? &prepare : nullptr;
}
extern "C" D6Status d6prep_query(uint32_t version,uint32_t bytes,D6PrepApiV1* out) {
    if (!out) return D6_INVALID;
    if (version!=D6PREP_ABI_V1) return D6_ABI_MISMATCH;
    if (bytes!=sizeof(*out)) return D6_BUFFER_SIZE;
    D6PrepApiV1 v={};
    v.version=version; v.size=sizeof(v); v.input_bytes=sizeof(D6InputV1);
    v.batch_bytes=sizeof(D6BatchV1); v.row_bytes=sizeof(D6RowV1);
    v.scalar_bytes=sizeof(PxReal); v.max_rows=D6PREP_MAX_ROWS;
    static_assert(sizeof(D6_SOURCE_REVISION)==sizeof(v.source_revision),"bad source id");
    std::memcpy(v.source_revision,D6_SOURCE_REVISION,sizeof(v.source_revision));
    v.defaults=defaults; v.prepare=prepare;
    *out=v;
    return D6_OK;
}
