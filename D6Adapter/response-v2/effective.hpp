#pragma once
#include <d6e/host.h>
#include "numeric.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace d6e {
constexpr double threshold=std::numeric_limits<float>::epsilon();
inline bool positive(double v){return std::isfinite(v)&&v>0;}
inline bool nonnegative(double v){return std::isfinite(v)&&v>=0;}
inline bool scales(const D6MassScale& s){
    return nonnegative(s.linear0)&&nonnegative(s.linear1)&&nonnegative(s.angular0)&&nonnegative(s.angular1);
}
inline bool scaled(const D6MassScale& s){
    return s.linear0!=1 || s.linear1!=1 || s.angular0!=1 || s.angular1!=1;
}
// Sum the actual two endpoint responses. World inverse tensors and all
// intermediate products remain binary64. No use of the V1 plan's response.
struct Metric {
    double response=0,unscaled=0;
    void add(double linear,double angular,double linScale,double angScale) {
        unscaled+=linear+angular;
        response+=linear*linScale+angular*angScale;
    }
};
inline bool valid(const D6RowV1& r){
    if(r.axis< -1 || r.axis>5 || r.kind>D6_ROW_DISTANCE || r.flags>127 || r.solve_hint>65535 ||
       !std::isfinite(r.geometric_error) || !std::isfinite(r.velocity_target) ||
       !std::isfinite(r.min_impulse) || !std::isfinite(r.max_impulse) || r.min_impulse>r.max_impulse)return false;
    const unsigned bits=r.flags&~unsigned(D6_ANGULAR);
    if(bits&D6_SPRING)return !(bits&~unsigned(D6_SPRING|D6_ACCELERATION|D6_OUTPUT_FORCE|D6_DRIVE_LIMIT)) &&
        nonnegative(r.mod0) && nonnegative(r.mod1);
    if(!(bits&D6_OUTPUT_FORCE) || r.velocity_target!=0)return false;
    if(r.solve_hint==2048)return bits==D6_OUTPUT_FORCE;
    return r.solve_hint==2049 && !(bits&~unsigned(D6_OUTPUT_FORCE|D6_RESTITUTION|D6_KEEP_BIAS)) &&
        (!(bits&D6_RESTITUTION) || (nonnegative(r.mod0) && r.mod0<=1 && nonnegative(r.mod1)));
}
// Same physical laws as PhysX{Joint,Hard,Limit}Prep. Do not reconstruct CFM
// from the rounded impulse multiplier or recompute a spring via ERP.
inline bool coefficients(const D6RowV1& r,const D6MassScale& sc,const Metric& m,double dt,
                         double speed,bool forces,bool smallSpring,bool smallResponse,D6EResultV2& o){
    const double g=m.response;
    if(!valid(r)||!scales(sc)||!positive(dt)||!std::isfinite(speed)||!positive(g)||
       !std::isnormal(g)||!positive(m.unscaled)||!positive(1/g))return false;
    if(g<=threshold && (!smallResponse || !scaled(sc) || !(m.unscaled>threshold)))return false;
    o.version=D6E_ABI_V2;o.size=sizeof o;o.response=g;o.unscaled=m.unscaled;
    const double error=r.geometric_error;
    if(r.flags&D6_SPRING){
        const double k=r.mod0,d=r.mod1;
        const double a=dt*dt*k+dt*d;
        const double b=dt*(d*double(r.velocity_target)-k*error);
        const bool acceleration=(r.flags&D6_ACCELERATION)!=0;
        const double x=1/(1+(acceleration?a:a*g));
        const double factor=acceleration?x/g:x;
        o.inverse_diagonal=factor*a;
        o.position_rhs=o.velocity_rhs=factor*b-speed*o.inverse_diagonal;
        o.cfm=x;
        if(!positive(x)||x>1)return false;
    }else{
        o.inverse_diagonal=1/g;
        const double bounce=(r.flags&D6_RESTITUTION)?-double(r.mod0)*speed:0;
        const bool hit=(r.flags&D6_RESTITUTION) && -speed>double(r.mod1) && bounce*error<=0 && bounce!=0;
        const double bias=(hit?bounce:-error/dt)*o.inverse_diagonal;
        const double initial=-speed*o.inverse_diagonal;
        o.position_rhs=bias+initial;
        o.velocity_rhs=(hit || (r.flags&D6_KEEP_BIAS))?o.position_rhs:initial;
        o.cfm=0;
    }
    const double diag=o.inverse_diagonal;
    if(!positive(diag)||!std::isnormal(diag)||!std::isfinite(o.position_rhs)||!std::isfinite(o.velocity_rhs))return false;
    if(diag<=threshold && (!smallSpring || !(r.flags&D6_SPRING) ||
       !std::isfinite(o.position_rhs/diag) || !std::isfinite(o.velocity_rhs/diag) ||
       !positive(g+o.cfm/diag)))return false;
    const double step=(forces && (r.flags&D6_DRIVE_LIMIT))?dt:1.;
    o.lower=double(r.min_impulse)*step;o.upper=double(r.max_impulse)*step;
    return std::isfinite(o.lower)&&std::isfinite(o.upper)&&o.lower<=o.upper;
}
// Validate the caller's inertia before evaluating J I^-1 J^T. Normalize only
// for the principal-minor checks. Keep the supplied values for evaluation.
inline bool tensor(const double (&a)[3][3]){
    double scale=0;
    for(int i=0;i<3;++i){
        if(!nonnegative(a[i][i]))return false;
        for(int j=0;j<3;++j){
            if(!std::isfinite(a[i][j]))return false;
            scale=std::max(scale,std::abs(a[i][j]));
        }
    }
    if(!scale)return true;
    const double eps=64*std::numeric_limits<double>::epsilon();
    double b[3][3];
    for(int i=0;i<3;++i)for(int j=0;j<3;++j){
        if(std::abs(a[i][j]-a[j][i])>eps*scale)return false;
        b[i][j]=a[i][j]/scale;
    }
    for(int i=0;i<3;++i)for(int j=0;j<i;++j)
        if(b[i][i]*b[j][j]+eps<b[i][j]*b[i][j])return false;
    const double det=b[0][0]*(b[1][1]*b[2][2]-b[1][2]*b[2][1])-
        b[0][1]*(b[1][0]*b[2][2]-b[1][2]*b[2][0])+b[0][2]*(b[1][0]*b[2][1]-b[1][1]*b[2][0]);
    return det>=-eps;
}
inline bool evaluate(const D6EInputV2& x,D6EResultV2& o){
    double dt;float shader;
    if(x.limits_are_forces>1 || x.allow_small_spring>1 || x.allow_small_scaled_response>1 ||
       !d6n::step(x.dt,dt,shader))return false;
    Metric m;
    for(int k=0;k<2;++k){
        const auto& t=x.inverse_inertia[k];
        if(!nonnegative(x.inverse_mass[k]) || !tensor(t))return false;
        const auto l=k?x.row.linear1:x.row.linear0;
        const auto a=k?x.row.angular1:x.row.angular0;
        const double u[3]={l.x,l.y,l.z},v[3]={a.x,a.y,a.z};
        double linear=0,angular=0;
        for(int i=0;i<3;++i){
            linear+=u[i]*u[i];
            angular+=v[i]*(t[i][0]*v[0]+t[i][1]*v[1]+t[i][2]*v[2]);
        }
        m.add(linear*x.inverse_mass[k],angular,k?x.scale.linear1:x.scale.linear0,k?x.scale.angular1:x.scale.angular0);
    }
    return coefficients(x.row,x.scale,m,dt,x.speed,x.limits_are_forces,x.allow_small_spring,x.allow_small_scaled_response,o);
}
}
