// Compile the frozen adapter's conversion and complete D6 entry once in this
// private translation unit. The source directory on the angle-bracket include
// path is D6Adapter/src. This extension never includes host Bullet headers.
#include <d6b/prep.h>
#include <prep.cpp>
#include "PhysXLimitPrep.h"

namespace {
uint32_t familyCapacity(uint32_t family) noexcept {
    switch(family) {
    case D6B_DRIVE: case D6B_HARD: return 1;
    case D6B_LIMIT: return 2;
    case D6B_LINEAR3: return px::Linear3Rows::Capacity;
    case D6B_D6_LOCK: return px::D6LockRows::Capacity;
    case D6B_D6_LIMIT: return px::D6LimitRows::Capacity;
    case D6B_D6_DRIVE: return px::D6DriveRows::Capacity;
    default: return 0;
    }
}
bool selector(uint32_t family,uint32_t axis) noexcept {
    return familyCapacity(family) && (family<=D6B_LIMIT ? axis<3 : axis==0);
}
D6Status familyDefaults(uint32_t family,uint32_t axis,D6InputV1* out,uint32_t bytes) noexcept {
    if (!selector(family,axis)) return D6_INVALID;
    const auto status=defaults(out,bytes);
    if (status!=D6_OK) return status;
    auto& a=out->desc.axis[axis];
    if (family==D6B_DRIVE) {
        const px::LinearDrive p;
        a.target_position=p.targetPosition; a.target_velocity=p.targetVelocity;
        a.drive={p.stiffness,p.damping,p.forceLimit,uint32_t(p.acceleration),0};
        out->desc.limits_are_forces=uint32_t(p.limitsAreForces);
    } else if (family==D6B_HARD) {
        a.motion=D6_LOCKED;
    } else if (family==D6B_LIMIT) {
        const px::LinearLimit p;
        a.motion=D6_LIMITED; a.lower=p.lower; a.upper=p.upper;
        a.limit.restitution=p.restitution; a.limit.bounce_threshold=p.bounceThreshold;
    }
    return D6_OK;
}

// The fixed V1 descriptor consists entirely of 132 four-byte words. Start
// with canonical defaults and copy only fields represented by the family.
// This rejects unsupported settings even if a full D6 could accept them.
bool inFamily(uint32_t f,uint32_t axis,const D6DescV1& x) noexcept {
    D6InputV1 canonical;
    if (familyDefaults(f,axis,&canonical,sizeof canonical)!=D6_OK) return false;
    auto& d=canonical.desc;
    d.frame[0]=x.frame[0]; d.frame[1]=x.frame[1];
    auto& a=d.axis[axis]; const auto& s=x.axis[axis];
    if (f==D6B_DRIVE) {
        a.target_position=s.target_position; a.target_velocity=s.target_velocity;
        a.drive=s.drive; a.drive.output_force=0;
        d.limits_are_forces=x.limits_are_forces;
    } else if (f==D6B_LIMIT) {
        a.lower=s.lower; a.upper=s.upper;
        a.limit.restitution=s.limit.restitution; a.limit.bounce_threshold=s.limit.bounce_threshold;
    } else if (f>=D6B_LINEAR3) {
        for (int k=0;k<3;++k) d.axis[k]=x.axis[k];
        d.limits_are_forces=x.limits_are_forces;
        if (f>=D6B_D6_LOCK) {
            d.angular_locked=x.angular_locked; d.extended_limits=x.extended_limits;
        }
        if (f==D6B_D6_LIMIT) {
            d.angular_limited=x.angular_limited;
            d.twist_lower=x.twist_lower; d.twist_upper=x.twist_upper;
            d.swing_y=x.swing_y; d.swing_z=x.swing_z;
            d.twist_limit=x.twist_limit; d.swing_limit=x.swing_limit;
            d.cone_enabled=x.cone_enabled; d.pyramid_enabled=x.pyramid_enabled;
            d.pyramid_y_lower=x.pyramid_y_lower; d.pyramid_y_upper=x.pyramid_y_upper;
            d.pyramid_z_lower=x.pyramid_z_lower; d.pyramid_z_upper=x.pyramid_z_upper;
            d.pyramid_limit=x.pyramid_limit;
        }
    }
    return std::memcmp(&d,&x,sizeof d)==0;
}

void storeRow(D6RowV1& dst,const Px1DConstraint& src,int axis,uint32_t kind) noexcept {
    dst.axis=axis; dst.kind=kind;
    dst.linear0=pack(src.linear0); dst.angular0=pack(src.angular0);
    dst.linear1=pack(src.linear1); dst.angular1=pack(src.angular1);
    dst.geometric_error=src.geometricError; dst.velocity_target=src.velocityTarget;
    dst.min_impulse=src.minImpulse; dst.max_impulse=src.maxImpulse;
    float mods[2];
    std::memcpy(mods,&src.mods,sizeof mods);
    dst.mod0=mods[0]; dst.mod1=mods[1];
    dst.flags=src.flags; dst.solve_hint=src.solveHint;
}

// These three source enums are prefixes of the common public row identity.
template<class K> constexpr bool linearKinds() {
    return uint32_t(K::Drive)==D6_ROW_DRIVE && uint32_t(K::Upper)==D6_ROW_UPPER &&
           uint32_t(K::Lower)==D6_ROW_LOWER;
}
template<class K> constexpr bool lockedKinds() {
    return linearKinds<K>() && uint32_t(K::LinearLock)==D6_ROW_LINEAR_LOCK &&
           uint32_t(K::AngularLock)==D6_ROW_ANGULAR_LOCK;
}
using LK=px::D6LimitRowKind;
static_assert(linearKinds<px::LinearRowKind>() &&
              uint32_t(px::LinearRowKind::Lock)==D6_ROW_LINEAR_LOCK &&
              lockedKinds<px::D6LockRowKind>() && lockedKinds<LK>() &&
              uint32_t(LK::AngularLower)==D6_ROW_ANGULAR_LOWER &&
              uint32_t(LK::AngularUpper)==D6_ROW_ANGULAR_UPPER &&
              uint32_t(LK::Cone)==D6_ROW_CONE &&
              uint32_t(LK::PyramidLower)==D6_ROW_PYRAMID_LOWER &&
              uint32_t(LK::PyramidUpper)==D6_ROW_PYRAMID_UPPER,
              "source family row identities changed");

template<class Params,class Rows>
bool multi(bool (*build)(const Params&,const PxTransform&,const PxTransform&,Rows&),
           const px::D6Drive& d,const PxTransform& a,const PxTransform& b,D6BatchV1& result) {
    static_assert(Rows::Capacity<=D6PREP_MAX_ROWS,"family exceeds V1 batch");
    Rows rows={};
    if (!build(d,a,b,rows) || rows.count<0 || rows.count>Rows::Capacity) return false;
    result.count=uint32_t(rows.count);
    result.locked=rows.locked; result.limited=rows.limited; result.driving=rows.driving;
    for (int i=0;i<rows.count;++i)
        storeRow(result.rows[i],rows.rows[i],rows.ids[i].axis,uint32_t(rows.ids[i].kind));
    return true;
}

bool buildFamily(uint32_t f,uint32_t axis,const px::D6Drive& d,
                 const PxTransform& a,const PxTransform& b,D6BatchV1& result) {
    const auto& s=d.axes[axis];
    const auto bit=1u<<axis;
    switch (f) {
    case D6B_DRIVE: {
        px::LinearDrive p;
        p.frame0=d.frame0; p.frame1=d.frame1; p.axis=int(axis);
        p.targetPosition=s.targetPosition; p.targetVelocity=s.targetVelocity;
        p.stiffness=s.driveStiffness; p.damping=s.driveDamping; p.forceLimit=s.forceLimit;
        p.acceleration=s.acceleration; p.limitsAreForces=d.limitsAreForces;
        Px1DConstraint row={}; int count=0;
        if (!px::prepareLinearDrive(p,a,b,row,count) || count<0 || count>1) return false;
        if (count) {
            result.count=1; result.driving=bit;
            storeRow(result.rows[0],row,int(axis),D6_ROW_DRIVE);
        }
        return true;
    }
    case D6B_HARD: {
        px::LinearLock p;
        p.frame0=d.frame0; p.frame1=d.frame1; p.axis=int(axis);
        Px1DConstraint row={};
        if (!px::prepareLinearLock(p,a,b,row)) return false;
        result.count=1; result.locked=bit;
        storeRow(result.rows[0],row,int(axis),D6_ROW_LINEAR_LOCK);
        return true;
    }
    case D6B_LIMIT: {
        px::LinearLimit p;
        p.frame0=d.frame0; p.frame1=d.frame1; p.axis=int(axis);
        p.lower=s.lower; p.upper=s.upper;
        p.restitution=s.restitution; p.bounceThreshold=s.bounceThreshold;
        Px1DConstraint rows[2]={};
        if (!px::prepareLinearLimit(p,a,b,rows)) return false;
        result.count=2; result.limited=bit;
        storeRow(result.rows[0],rows[0],int(axis),D6_ROW_UPPER);
        storeRow(result.rows[1],rows[1],int(axis),D6_ROW_LOWER);
        return true;
    }
    case D6B_LINEAR3: return multi(px::prepareLinear3,d,a,b,result);
    case D6B_D6_LOCK: return multi(px::prepareD6Lock,d,a,b,result);
    case D6B_D6_LIMIT: return multi(px::prepareD6Limit,d,a,b,result);
    default: return false;
    }
}

D6Status familyPrepare(uint32_t family,uint32_t axis,const D6InputV1* in,uint32_t bytes,
                       D6BatchV1* out,uint32_t outBytes,uint32_t capacity) noexcept {
    if (!selector(family,axis)) return D6_INVALID;
    if (family==D6B_D6_DRIVE) return prepare(in,bytes,out,outBytes,capacity);
    if (!in || !out) return D6_INVALID;
    if (bytes!=sizeof(*in) || outBytes!=sizeof(*out) || in->size!=bytes) return D6_BUFFER_SIZE;
    if (in->version!=D6PREP_ABI_V1) return D6_ABI_MISMATCH;
    if (capacity>D6PREP_MAX_ROWS) return D6_CAPACITY;
    try {
        if (!inFamily(family,axis,in->desc)) return D6_UNSUPPORTED;
        px::D6Drive d;
        if (!valid(in->body[0]) || !valid(in->body[1]) || !convert(in->desc,d)) return D6_INVALID;
        const PxTransform a=transform(in->body[0]),b=transform(in->body[1]);
        D6BatchV1 batch={};
        if (!buildFamily(family,axis,d,a,b,batch)) return D6_SOURCE_REJECTED;
        if (batch.count>capacity) return D6_CAPACITY;
        // Match each entry's multiplication order even for an empty batch.
        PxVec3 anchorA,anchorB;
        if (family<=D6B_LIMIT) {
            anchorA=(a*d.frame0).p; anchorB=(b*d.frame1).p;
        } else {
            const PxTransform32 ba(a),bb(b),fa(d.frame0),fb(d.frame1);
            PxTransform32 ca,cb;
            aos::transformMultiply<true,true>(ca,ba,fa);
            aos::transformMultiply<true,true>(cb,bb,fb);
            anchorA=ca.p; anchorB=cb.p;
        }
        const PxVec3 offset=anchorB-a.p;
        if (!anchorA.isFinite() || !anchorB.isFinite() || !offset.isFinite()) return D6_INVALID;
        batch.version=D6PREP_ABI_V1; batch.size=sizeof batch;
        batch.mass_scale=in->desc.mass_scale;
        batch.anchor[0]=pack(anchorA); batch.anchor[1]=pack(anchorB);
        batch.body0_world_offset=pack(offset);
        *out=batch;
        return D6_OK;
    } catch (...) { return D6_INTERNAL; }
}
}

extern "C" D6Status d6b_query(uint32_t version,uint32_t bytes,D6BApiV2* out) {
    if (!out) return D6_INVALID;
    if (version!=D6B_ABI_V2) return D6_ABI_MISMATCH;
    if (bytes!=sizeof(*out)) return D6_BUFFER_SIZE;
    D6BApiV2 api={};
    api.version=version; api.size=sizeof api;
    api.input_bytes=sizeof(D6InputV1); api.batch_bytes=sizeof(D6BatchV1);
    api.max_rows=D6PREP_MAX_ROWS;
    api.capacity=familyCapacity; api.defaults=familyDefaults; api.prepare=familyPrepare;
    *out=api;
    return D6_OK;
}
