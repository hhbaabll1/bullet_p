#include <d6p/map.h>
#include "policy_rows.hpp"
#include "PhysXMixedImpulseBasis.h"
#include "PhysXRowResponse.h"
#include "PhysXZeroRows.h"
#include <cmath>
#include <algorithm>
#include <limits>

namespace {
namespace px = physxbridge;
static_assert(D6PREP_MAX_ROWS == px::D6DriveRows::Capacity && D6PREP_MAX_ROWS < 32u);

bool finite3(const D6Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
bool same3(const D6Vec3& a,const D6Vec3& b) {
    return finite3(a) && a.x==b.x && a.y==b.y && a.z==b.z;
}
bool nonnegative(float v) { return std::isfinite(v) && v>=0; }

bool validMetadata(const D6PolicyPlanV1& p,const px::D6DriveRows& active) {
    const auto& s=p.source;
    const auto& a=p.active;
    if ((s.locked|s.limited)>63 || (s.locked&s.limited) || s.driving>255 ||
        a.locked!=s.locked || a.limited!=s.limited || a.driving!=s.driving ||
        !same3(a.body0_world_offset,s.body0_world_offset)) return false;
    const auto& x=s.mass_scale;
    const auto& y=a.mass_scale;
    if (!nonnegative(x.linear0) || !nonnegative(x.linear1) ||
        !nonnegative(x.angular0) || !nonnegative(x.angular1) ||
        x.linear0!=y.linear0 || x.linear1!=y.linear1 ||
        x.angular0!=y.angular0 || x.angular1!=y.angular1) return false;
    const auto& m=p.metric;
    for (unsigned i=0;i<2;++i) {
        const auto& d=m.local[i];
        if (!same3(s.anchor[i],a.anchor[i]) || !nonnegative(m.inverse_mass[i]) ||
            !finite3(d) || d.x<0 || d.y<0 || d.z<0) return false;
        for (unsigned j=0;j<3;++j)
            if (!finite3(m.inertia[i][j]) || !finite3(m.root[i][j])) return false;
    }
    for (unsigned i=0;i<a.count;++i) {
        if (!nonnegative(p.response[i]) || !nonnegative(p.unscaled[i])) return false;
        const auto status=px::inspectRowResponse(active.rows[i],p.response[i],
                                                 std::numeric_limits<float>::epsilon());
        if (status==px::RowResponseStatus::Invalid || p.classification[i]!=uint32_t(status))
            return false;
    }
    return true;
}

// Only recover ordinals here. The provider has already prepared J, T and
// certified any omitted equalities. No second orthogonalization or compaction.
bool indices(const D6PolicyPlanV1& p,const D6PInputV2& in,D6PResultV2& out) {
    const unsigned n=p.source.count,m=p.active.count;
    if ((p.omitted>>n) || in.count!=m) return false;
    for (unsigned k=0;k<D6PREP_MAX_ROWS;++k) {
        out.sorted_to_source[k]=out.sorted_to_active[k]=-1;
        out.backend_to_active[k]=out.active_to_backend[k]=-1;
    }
    for (unsigned j=0;j<n;++j) {
        unsigned k=j;
        if (p.mode!=D6_PRE_LEGACY)
            while (k && p.source.rows[j].solve_hint <
                         p.source.rows[out.sorted_to_source[k-1]].solve_hint) {
                out.sorted_to_source[k]=out.sorted_to_source[k-1];
                --k;
            }
        out.sorted_to_source[k]=int32_t(j);
    }
    unsigned i=0;
    for (unsigned k=0;k<n;++k) {
        const int32_t origin=out.sorted_to_source[k];
        if (p.omitted&(1u<<k)) {
            const auto& r=p.source.rows[origin];
            constexpr float limit=std::numeric_limits<float>::max();
            if (r.solve_hint!=physx::PxConstraintSolveHint::eEQUALITY ||
                (r.flags!=D6_OUTPUT_FORCE && r.flags!=(D6_OUTPUT_FORCE|D6_ANGULAR)) ||
                r.min_impulse!=-limit || r.max_impulse!=limit || r.velocity_target!=0) return false;
            out.omitted_source_mask|=1u<<origin;
            continue;
        }
        if (i>=m || p.index[i]!=k || p.origin[i]!=origin) return false;
        out.sorted_to_active[k]=int32_t(i);
        unsigned terms=0;
        for (unsigned j=0;j<n;++j) {
            const float w=p.weights[i][j];
            if (p.mode<=D6_PRE_SORT && w!=(int32_t(j)==origin?1.f:0.f)) return false;
            if (w==0) continue;
            ++terms;
            if ((p.active.rows[i].flags^p.source.rows[j].flags)&D6_ANGULAR)
                out.cross_kind_mask|=1u<<i;
        }
        if (terms>1) out.mixed_mask|=1u<<i;
        ++i;
    }
    if (i!=m) return false;
    for (unsigned b=0;b<m;++b) {
        const unsigned a=in.backend_to_active[b];
        if (a>=m || out.active_to_backend[a]!=-1) return false;
        out.active_to_backend[a]=int32_t(b);
        out.backend_to_active[b]=int32_t(a);
    }
    return true;
}

// A forward projection does not need an invertible, reusable basis.
// In particular a component of a row that cancels in successive float
// projections can be tiny even when its final T column is exactly zero.
// Keep the original reuse verdict. For that case check the same immutable
// metadata and a normwise reconstruction bound per row (J, error, target).
bool forwardOnly(const D6PolicyPlanV1& p,double& residual) {
    if(p.mode<D6_PRE_ORTHOGONAL)return false;
    auto component=[](const D6RowV1& r,unsigned k)->double {
        if(k==12)return r.geometric_error;
        if(k==13)return r.velocity_target;
        const auto& v=k<3?r.linear0:k<6?r.angular0:k<9?r.linear1:r.angular1;
        return k%3==0?v.x:k%3==1?v.y:v.z;
    };
    for(unsigned i=0;i<p.active.count;++i) {
        const auto& a=p.active.rows[i];
        const auto& o=p.source.rows[p.origin[i]];
        if(a.flags!=o.flags || a.solve_hint!=o.solve_hint || a.min_impulse!=o.min_impulse ||
           a.max_impulse!=o.max_impulse || a.mod0!=o.mod0 || a.mod1!=o.mod1)return false;
        // Improved SLERP applies two consecutive 3x3 rotations. Its final
        // coefficient can cancel in T while intermediate products round
        // independently. Bound each component using only its SLERP group.
        const bool slerp=p.mode==D6_PRE_IMPROVED_SLERP &&
                          a.solve_hint==physx::PxConstraintSolveHint::eSLERP_SPRING;
        for(unsigned start=0;start<14;start+=(!slerp && !start)?12:1) {
            double err=0,scale=0;
            for(unsigned k=start;k<((start||slerp)?start+1:12);++k) {
                double sum=0,mag=0;
                for(unsigned j=0;j<p.source.count;++j) {
                    const double c=component(p.source.rows[j],k);
                    if(slerp) {
                        if(p.source.rows[j].solve_hint==a.solve_hint)scale=std::max(scale,std::abs(c));
                        else if(p.weights[i][j]!=0)return false;
                    }
                    const double term=p.weights[i][j]*c;
                    sum+=term;mag+=std::abs(term);
                }
                scale=std::max(scale,mag);
                err=std::max(err,std::abs(component(a,k)-sum));
            }
            if(err>16.*std::numeric_limits<float>::denorm_min()) {
                if(!scale || err>32.*(slerp?3:p.source.count)*std::numeric_limits<float>::epsilon()*scale)return false;
                residual=std::max(residual,err/scale);
            }
        }
    }
    return true;
}

D6Status project(const D6PolicyPlanV1* p,uint32_t pb,const D6PInputV2* in,uint32_t ib,
                 D6PResultV2* out,uint32_t ob) noexcept try {
    if (!p || !in || !out) return D6_INVALID;
    if (pb!=sizeof(*p) || ib!=sizeof(*in) || ob!=sizeof(*out)) return D6_BUFFER_SIZE;
    if (p->version!=D6PREP_ABI_V1 || p->source.version!=D6PREP_ABI_V1 ||
        p->active.version!=D6PREP_ABI_V1 || in->version!=D6P_ABI_V2) return D6_ABI_MISMATCH;
    if (p->size!=pb || in->size!=ib || p->source.size!=sizeof(p->source) ||
        p->active.size!=sizeof(p->active)) return D6_BUFFER_SIZE;
    if ((in->phases&~7u) || (!in->phases && in->count)) return D6_INVALID;
    px::D6DriveRows source{},active{};
    px::D6RowTransform t{};
    D6PResultV2 result{};
    if (!policy::unpack(*p,source,active,t) || !validMetadata(*p,active) ||
        !indices(*p,*in,result)) return D6_INVALID;
    const auto verdict=px::inspectD6ImpulseTransform(source,active,t);
    result.transform_status=uint32_t(verdict);
    if (verdict!=px::D6ReuseStatus::Ready &&
        (verdict!=px::D6ReuseStatus::TransformMismatch || !forwardOnly(*p,result.forward_residual)))
        return D6_SOURCE_REJECTED;
    result.version=D6P_ABI_V2;
    result.size=sizeof(result);
    result.source_count=p->source.count;
    result.active_count=p->active.count;
    result.phases=in->phases;
    for (unsigned phase=0;phase<3;++phase) {
        if (!(in->phases&(1u<<phase))) continue;
        float filtered[D6PREP_MAX_ROWS]={};
        for (unsigned a=0;a<in->count;++a) {
            const double v=in->total[phase][result.active_to_backend[a]];
            if (!std::isfinite(v) || std::abs(v)>std::numeric_limits<float>::max())
                return D6_INVALID;
            const float value=float(v);
            if (v!=0 && value==0) return D6_INVALID;
            result.active[phase][a]=value;
            if (p->active.rows[a].flags&D6_OUTPUT_FORCE) filtered[a]=value;
        }
        // Generalized impulses use T^t, even for rectangular or singular T.
        // Filtering source columns afterwards would discard mixed contributions.
        if (!px::mapD6SourceImpulses(source,active,t,result.active[phase],result.source[phase]) ||
            !px::mapD6SourceImpulses(source,active,t,filtered,result.filtered[phase]))
            return D6_SOURCE_REJECTED;
    }
    *out=result;
    return D6_OK;
} catch (...) { return D6_INTERNAL; }
}

extern "C" D6Status d6p_query(uint32_t version,uint32_t bytes,D6PApiV2* out) {
    if (!out) return D6_INVALID;
    if (version!=D6P_ABI_V2) return D6_ABI_MISMATCH;
    if (bytes!=sizeof(*out)) return D6_BUFFER_SIZE;
    *out={version,bytes,sizeof(D6PolicyPlanV1),sizeof(D6PInputV2),sizeof(D6PResultV2),project};
    return D6_OK;
}
