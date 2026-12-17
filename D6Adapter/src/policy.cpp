// The optional policy ABI lives in the same DSO as the original row shader.
// Only this side of the ABI sees the pinned PhysX headers.
#include "policy_rows.hpp"
#include "PhysXZeroRows.h"
#include "PhysXRowResponse.h"
#include "PhysXSpringAssembly.h"
#include <cmath>
#include <cstring>
#include <limits>

namespace policy {
using namespace physx;
using namespace physxbridge;
namespace {
PxVec3 asVec(D6Vec3 v) { return PxVec3(v.x,v.y,v.z); }
D6Vec3 pack(PxVec3 v) { return {v.x,v.y,v.z}; }
PxMat33 matrix(const D6Vec3 (&m)[3]) { return PxMat33(asVec(m[0]),asVec(m[1]),asVec(m[2])); }
bool validRow(const D6RowV1& v) {
    if (v.axis< -1 || v.axis>5 || v.kind>D6_ROW_DISTANCE || v.flags>127 ||
        v.solve_hint>65535 || (v.flags&D6_ACCELERATION && !(v.flags&D6_SPRING)) ||
        ((v.flags&D6_RESTITUTION) && (v.flags&D6_SPRING))) return false;
    return asVec(v.linear0).isFinite() && asVec(v.linear1).isFinite() &&
           asVec(v.angular0).isFinite() && asVec(v.angular1).isFinite() &&
           std::isfinite(v.geometric_error) && std::isfinite(v.velocity_target) &&
           std::isfinite(v.min_impulse) && std::isfinite(v.max_impulse) && v.min_impulse<=v.max_impulse &&
           (!(v.flags&(D6_SPRING|D6_RESTITUTION)) ||
            (std::isfinite(v.mod0) && std::isfinite(v.mod1) && v.mod0>=0 && v.mod1>=0));
}
void copy(const D6RowV1& v,Px1DConstraint& r) {
    r.linear0=asVec(v.linear0); r.linear1=asVec(v.linear1);
    r.angular0=asVec(v.angular0); r.angular1=asVec(v.angular1);
    r.geometricError=v.geometric_error; r.velocityTarget=v.velocity_target;
    r.minImpulse=v.min_impulse; r.maxImpulse=v.max_impulse;
    r.flags=PxU16(v.flags); r.solveHint=PxU16(v.solve_hint);
    const float mods[]={v.mod0,v.mod1};
    std::memcpy(&r.mods,mods,sizeof(mods));
}
bool decode(const D6BatchV1& b,D6DriveRows& r) {
    if (b.version!=D6PREP_ABI_V1 || b.size!=sizeof(b) || b.count>D6PREP_MAX_ROWS) return false;
    r.count=int(b.count); r.locked=b.locked; r.limited=b.limited; r.driving=b.driving;
    for (int i=0;i<r.count;++i) {
        const auto& v=b.rows[i];
        if (!validRow(v)) return false;
        copy(v,r.rows[i]);
        r.ids[i].axis=v.axis; r.ids[i].kind=static_cast<D6DriveRowKind>(v.kind);
    }
    return true;
}

float response(const Px1DConstraint& r,const D6MetricV1& m,const JointMassScale& s) {
    const float l0=r.linear0.magnitudeSquared()*m.inverse_mass[0]*s.linear0;
    const float l1=r.linear1.magnitudeSquared()*m.inverse_mass[1]*s.linear1;
    const float a0=r.angular0.dot(matrix(m.inertia[0])*r.angular0)*s.angular0;
    const float a1=r.angular1.dot(matrix(m.inertia[1])*r.angular1)*s.angular1;
    return l0+l1+a0+a1;
}
D6Status transform(const D6BatchV1* raw,const D6MetricV1* m,uint32_t mode,uint32_t omit,
                   uint32_t forces,D6PolicyPlanV1* out) noexcept try {
    if (!raw || !m || !out || mode>D6_PRE_IMPROVED_SLERP || omit>1 || forces>1) return D6_INVALID;
    D6DriveRows source={},active={};
    if (!decode(*raw,source)) return D6_INVALID;
    for (unsigned i=0;i<2;++i) {
        const auto d=asVec(m->local[i]);
        if (!d.isFinite() || d.x<0 || d.y<0 || d.z<0) return D6_INVALID;
        for (const auto& v:m->inertia[i]) if (!asVec(v).isFinite()) return D6_INVALID;
    }
    PreprocessMass mass;
    mass.invMass0=m->inverse_mass[0]; mass.invMass1=m->inverse_mass[1];
    mass.sqrtInvInertia0=matrix(m->root[0]); mass.sqrtInvInertia1=matrix(m->root[1]);
    const auto& s=raw->mass_scale;
    mass.scales.linear0=s.linear0; mass.scales.angular0=s.angular0;
    mass.scales.linear1=s.linear1; mass.scales.angular1=s.angular1;
    D6RowTransform t={};
    if (!preprocessD6Rows(source,mass,static_cast<PreprocessMode>(mode),active,t))
        return D6_SOURCE_REJECTED;
    D6RowSelection selection;
    if (omit && !compactD6ZeroEqualities(source,active,t,active,t,selection)) return D6_SOURCE_REJECTED;
    D6PolicyPlanV1 result={};
    result.version=D6PREP_ABI_V1; result.size=sizeof(result);
    result.mode=mode; result.metric=*m; result.limits_are_forces=forces;
    result.omitted=selection.omittedMask;
    result.source=*raw;
    result.active=*raw; result.active.count=uint32_t(active.count);
    for (int i=0;i<active.count;++i) {
        const auto& r=active.rows[i];
        const int k=t.sourceIndex[i];
        result.origin[i]=k;
        result.index[i]=omit?uint32_t(selection.originalIndex[i]):uint32_t(i);
        auto& v=result.active.rows[i];
        v=raw->rows[k];
        v.linear0=pack(r.linear0); v.linear1=pack(r.linear1);
        v.angular0=pack(r.angular0); v.angular1=pack(r.angular1);
        v.geometric_error=r.geometricError; v.velocity_target=r.velocityTarget;
        for (int j=0;j<source.count;++j) result.weights[i][j]=t.weights[i][j];
        result.response[i]=response(r,*m,mass.scales);
        result.unscaled[i]=response(r,*m,JointMassScale());
        result.classification[i]=uint32_t(inspectRowResponse(r,result.response[i],std::numeric_limits<float>::epsilon()));
    }
    *out=result;
    return D6_OK;
} catch (...) { return D6_INTERNAL; }

D6Status coefficients(const D6RowV1* v,float dt,float response,float speed,
                      uint32_t allow,D6CoefficientsV1* out) noexcept try {
    if (!v || !out || !validRow(*v) || allow>1 || !std::isfinite(dt) || dt<=0 ||
        !std::isfinite(response) || response<=0 || !std::isfinite(speed)) return D6_INVALID;
    Px1DConstraint r={}; copy(*v,r);
    SpringConstants c;
    if (!computeD6DriveConstants(r,dt,response,speed,c)) return D6_SOURCE_REJECTED;
    const bool tiny=-c.velMultiplier<=std::numeric_limits<float>::epsilon();
    if (tiny) {
        SpringAssemblyRatios ratios;
        if (!allow || !inspectSpringAssembly(r,c,response,ratios)) return D6_SOURCE_REJECTED;
    }
    *out={c.constant,c.unbiasedConstant,-c.velMultiplier,1-c.impulseMultiplier,uint32_t(tiny)};
    return D6_OK;
} catch (...) { return D6_INTERNAL; }
}
bool unpack(const D6PolicyPlanV1& p,D6DriveRows& source,D6DriveRows& active,D6RowTransform& t) {
    if (p.version!=D6PREP_ABI_V1 || p.size!=sizeof(p) || p.mode>D6_PRE_IMPROVED_SLERP ||
        p.limits_are_forces>1 || !decode(p.source,source) || !decode(p.active,active) ||
        active.count>source.count) return false;
    unsigned seen=0;
    for (int i=0;i<active.count;++i) {
        const int k=p.origin[i];
        if (k<0 || k>=source.count || seen&(1u<<k) ||
            active.ids[i].kind!=source.ids[k].kind || active.ids[i].axis!=source.ids[k].axis) return false;
        seen|=1u<<k; t.sourceIndex[i]=k;
        for (int j=0;j<source.count;++j) {
            if (!std::isfinite(p.weights[i][j])) return false;
            t.weights[i][j]=p.weights[i][j];
        }
    }
    return true;
}
}

extern "C" D6Status d6policy_query(uint32_t version,uint32_t bytes,D6PolicyApiV1* out) {
    if (!out) return D6_INVALID;
    if (version!=D6PREP_ABI_V1) return D6_ABI_MISMATCH;
    if (bytes!=sizeof(*out)) return D6_BUFFER_SIZE;
    *out={version,bytes,sizeof(D6MetricV1),sizeof(D6PolicyPlanV1),sizeof(D6CoefficientsV1),
          policy::transform,policy::coefficients,reuseApi()};
    return D6_OK;
}
