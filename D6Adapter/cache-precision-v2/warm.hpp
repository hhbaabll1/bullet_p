#pragma once
#include <d6w/host.h>
#include "ordered.hpp"
#include <algorithm>
#include <cstring>
#include <limits>
namespace d6w {
constexpr int Capacity=D6PREP_MAX_ROWS;
using Vector=double[Capacity];
using Pair=Vector[2];
inline bool wide(unsigned policy){return policy!=D6J_SOURCE32;}
inline bool narrowable(double x){return std::isfinite(x) && std::abs(x)<=std::numeric_limits<float>::max();}
inline void reset(D6WTraceV2& t,unsigned policy,double dt){
    t={};t.version=D6W_ABI_V2;t.size=sizeof t;t.policy=policy;t.dt=dt;
    t.cache_bytes=wide(policy)?8:4;t.legacy_candidate=1;
    t.capture=t.admission=D6_REUSE_NO_HISTORY;
}
// Validate plan, permutation, certificates and the compatibility view through
// the frozen provider. High-precision totals never come from that view.
inline bool project(const D6PApiV2& api,const D6PolicyPlanV1& p,const D6PInputV2& x,
                    D6PResultV2& compat,D6WTraceV2& t){
    if(!api.project || !d6n::environment() || x.count!=p.active.count || x.count>Capacity ||
       p.source.count>Capacity || x.count>p.source.count)return false;
    bool fits=true;
    for(unsigned f=0;f<3;++f)for(unsigned b=0;b<x.count;++b){
        const auto z=x.total[f][b];
        if(!std::isfinite(z))return false;
        if(x.phases&(1u<<f))fits &= narrowable(z);
    }
    auto verify=[&](const D6PInputV2& a){
        return api.project(&p,sizeof p,&a,sizeof a,&compat,sizeof compat)==D6_OK;
    };
    t.legacy_snapshot=fits && verify(x);
    if(!t.legacy_snapshot){
        if(!wide(t.policy))return false;
        auto shape=x;
        std::memset(shape.total,0,sizeof shape.total);
        if(!verify(shape))return false;
    }
    t.phases=x.phases;t.count=x.count;t.source_count=p.source.count;
    for(unsigned f=0;f<3;++f)if(x.phases&(1u<<f)){
        if(!wide(t.policy)){
            for(unsigned i=0;i<x.count;++i)t.active[f][i]=compat.active[f][i];
            for(unsigned j=0;j<p.source.count;++j){
                t.source[f][j]=compat.source[f][j];t.filtered[f][j]=compat.filtered[f][j];
            }
            continue;
        }
        for(unsigned i=0;i<x.count;++i){
            const unsigned b=compat.active_to_backend[i];
            if(b>=x.count)return false;
            const double u=t.active[f][i]=x.total[f][b];
            const bool feedback=p.active.rows[i].flags&D6_OUTPUT_FORCE;
            for(unsigned j=0;j<p.source.count;++j){
                const double term=double(p.weights[i][j])*u;
                t.source[f][j]+=term;
                if(feedback)t.filtered[f][j]+=term;
                if(!std::isfinite(t.source[f][j]) || !std::isfinite(t.filtered[f][j]))return false;
            }
        }
    }
    return true;
}
// Factorizations are generated from the two pinned original source files.
// Their rank floor, pivot order and infinity-norm condition limit stay intact.
inline D6ReuseResult solve(const D6PolicyPlanV1& t,bool prepared,const Pair& raw,Pair& out,double& cond){
    const int n=int(t.source.count),m=int(t.active.count);
    if(prepared){
#include "prepared64.inc"
        cond=condition;
        for(int phase=0;phase<2;++phase)for(int j=m-1;j>=0;--j){
            double z=0;
            for(int i=0;i<n;++i)z+=q[i][j]*raw[phase][i];
            for(int k=j+1;k<m;++k)z-=r[j][k]*out[phase][k];
            out[phase][j]=z/r[j][j];
        }
    }else{
        if(n!=m)return D6_REUSE_UNSUPPORTED_TRANSFORM;
#include "mixed64.inc"
        cond=condition;
        for(int phase=0;phase<2;++phase)for(int i=0;i<n;++i)
            for(int j=0;j<n;++j)out[phase][i]+=inverse[i][j]*raw[phase][j];
    }
    // Reconstruct BOTH phases before clamping. Use the stored impulse width,
    // not the geometry certificate's FP32 tolerance or a unit-sized floor.
    for(int f=0;f<2;++f)for(int i=0;i<n;++i){
        double z=0,mag=std::abs(raw[f][i]);
        for(int j=0;j<m;++j){
            const double term=double(t.weights[j][i])*out[f][j];
            z+=term;mag+=std::abs(term);
        }
        if(!std::isfinite(mag)||!std::isfinite(z))return D6_REUSE_INVALID_INPUT;
        const double tolerance=32.*std::max(1,m)*std::numeric_limits<double>::epsilon()*mag
                               +16.*std::numeric_limits<double>::denorm_min();
        if(std::abs(z-raw[f][i])>tolerance)return prepared?D6_REUSE_TRANSFORM_MISMATCH:D6_REUSE_ILL_CONDITIONED_TRANSFORM;
    }
    return D6_REUSE_READY;
}
inline D6ReuseResult predict(const D6ReuseApiV1& api,const D6CacheV1& history,
    const D6PolicyPlanV1& p,const D6ReuseContextV1& c,const D6WTraceV2& saved,
    D6CandidateV1& meta,D6WTraceV2& next){
    if(!d6n::environment() || !history.valid || !api.predict || saved.policy!=next.policy ||
       saved.count!=history.plan.active.count || saved.source_count!=history.plan.source.count)
        return D6_REUSE_INVALID_INPUT;
    // For wide arithmetic ask the original provider for structural admission
    // only. A rounded impulse must neither approve nor veto image membership.
    D6ReuseResult rc;
    if(wide(next.policy)){
        D6CacheV1 structural=history;
        for(int i=0;i<Capacity;++i)
            structural.position[i]=structural.velocity[i]=structural.source_position[i]=structural.source_velocity[i]=0;
        rc=api.predict(&structural,&p,&c,&meta);
    }else rc=api.predict(&history,&p,&c,&meta);
    if(rc!=D6_REUSE_READY)return rc;
    const unsigned n=p.source.count,m=p.active.count;
    if(m>n || n>Capacity || meta.count!=m || saved.source_count!=n)return D6_REUSE_INVALID_INPUT;
    next.candidate_count=m;next.basis_inverted=meta.basis_inverted;
    next.prepared_rows_reused=meta.prepared_rows_reused;next.prepared_basis_changed=meta.prepared_basis_changed;
    next.moving_basis_predicted=meta.moving_basis_predicted;
    next.condition=meta.prepared_basis_changed?meta.prepared_basis_condition:meta.basis_inverted?meta.basis_condition:1;
    if(!wide(next.policy)){
        next.position_clamped=meta.position_clamped;next.velocity_clamped=meta.velocity_clamped;
        for(unsigned i=0;i<m;++i){next.candidate[0][i]=meta.position[i];next.candidate[1][i]=meta.velocity[i];}
        return D6_REUSE_READY;
    }
    const bool single=saved.phases==D6P_SINGLE;
    const int vel=single?0:((saved.phases&D6P_VELOCITY)?2:1);
    Pair raw{},result{};
    if(meta.prepared_rows_reused){
        if(m!=saved.count)return D6_REUSE_TOPOLOGY_CHANGED;
        for(unsigned i=0;i<m;++i){
            result[0][i]=single?0:saved.active[1][i];result[1][i]=saved.active[vel][i];
        }
    }else{
        for(unsigned i=0;i<n;++i){
            const auto& row=p.source.rows[i];
            unsigned j=0;
            for(;j<n;++j){
                const auto& old=history.plan.source.rows[j];
                if(old.kind==row.kind && old.axis==row.axis)break;
            }
            if(j==n)return D6_REUSE_TOPOLOGY_CHANGED;
            raw[0][i]=single?0:saved.source[1][j];raw[1][i]=saved.source[vel][j];
        }
        if(meta.basis_inverted || meta.prepared_basis_changed){
            rc=solve(p,meta.prepared_basis_changed,raw,result,next.condition);
            if(rc!=D6_REUSE_READY)return rc;
        }else for(unsigned i=0;i<m;++i){
            const unsigned j=p.origin[i];
            if(j>=n)return D6_REUSE_UNSUPPORTED_TRANSFORM;
            for(int f=0;f<2;++f)result[f][i]=raw[f][j];
        }
    }
    meta.position_clamped=meta.velocity_clamped=0;
    for(unsigned i=0;i<m;++i){
        const auto& a=p.active.rows[i];
        const bool force=p.limits_are_forces && (a.flags&D6_DRIVE_LIMIT);
        auto bound=[&](float v)->double{
            if(!force)return v;
            return next.policy==D6J_HOST64?double(v)*next.dt:double(v*c.dt);
        };
        const double lo=bound(a.min_impulse),hi=bound(a.max_impulse);
        if(!std::isfinite(lo)||!std::isfinite(hi)||lo>hi)return D6_REUSE_INVALID_INPUT;
        for(int f=0;f<2;++f){
            const double u=result[f][i];
            if(!std::isfinite(u))return D6_REUSE_INVALID_INPUT;
            const double z=next.candidate[f][i]=std::max(lo,std::min(hi,u));
            if(u!=z)(f?meta.velocity_clamped:meta.position_clamped)|=1u<<i;
            if(narrowable(z))(f?meta.velocity:meta.position)[i]=float(z);
            else next.legacy_candidate=0;
        }
    }
    next.position_clamped=meta.position_clamped;next.velocity_clamped=meta.velocity_clamped;
    return D6_REUSE_READY;
}
}
