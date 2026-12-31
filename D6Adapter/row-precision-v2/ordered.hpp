#pragma once
#include <d6j/host.h>
#include "numeric.hpp"
#include <cmath>
#include <limits>
#ifdef __FAST_MATH__
#error Strict PGS rows require IEEE arithmetic
#endif

namespace d6j {
inline bool policy(unsigned v){return v>=D6J_SOURCE32 && v<=D6J_HOST64;}
// Source mode narrows calculated inputs once, allowing gradual underflow.
// No host math setting is changed by the adapter.
template<class T> inline T value(double v) {
    return (std::isfinite(v) && std::abs(v)<=std::numeric_limits<T>::max())?
        T(v):std::numeric_limits<T>::quiet_NaN();
}
template<class T> inline T bound(double v,bool lower) {
    if(!std::isfinite(v))return std::numeric_limits<T>::quiet_NaN();
    constexpr T max=std::numeric_limits<T>::max();
    if(lower && v < -double(max))return -max;
    if(!lower && v > double(max))return max;
    T t=value<T>(v);
    if((lower && double(t)<v) || (!lower && double(t)>v))
        t=std::nextafter(t,lower?max:-max);
    return t;
}
// The linked original scalar row uses the double literal 1. for the
// reciprocal. In scaled mode it uses direct division in btScalar instead.
template<class T,bool Trace>
inline bool run(const D6JInputV2& x,D6JResultV2& y){
    const T prev=value<T>(x.previous),rhs=value<T>(x.rhs),cfm=value<T>(x.cfm);
    const T diag=value<T>(x.inverse_diagonal),lo=bound<T>(x.lower,true),hi=bound<T>(x.upper,false);
    if(!(diag>0) || !(lo<=hi) || !std::isfinite(lo) || !std::isfinite(hi))return false;
    const T softness=prev*cfm;
    const T begin=rhs-softness;
    T projected[2];
    for(unsigned k=0;k<2;++k){
        T d[2];
        for(unsigned n=0;n<2;++n){
            const auto& jac=n?x.angular[k]:x.linear[k];
            const auto& vel=n?x.delta_angular[k]:x.delta_linear[k];
            const T a=value<T>(jac[0])*value<T>(vel[0]);
            const T b=value<T>(jac[1])*value<T>(vel[1]);
            const T c=value<T>(jac[2])*value<T>(vel[2]);
            const T xy=a+b;
            d[n]=xy+c;
            if constexpr(Trace){
                y.products[k][n][0]=a;y.products[k][n][1]=b;y.products[k][n][2]=c;
                y.xy[k][n]=xy;y.projection[k][n]=d[n];
            }
        }
        projected[k]=d[0]+d[1];
    }
    const T a=projected[0]*diag,afterA=begin-a;
    const T b=projected[1]*diag,raw=afterA-b;
    const T candidate=prev+raw;
    if(!std::isfinite(candidate))return false;
    // Equal to a bound is not a clamp. Stored and scaled kernels always
    // respond to the represented change, even when the raw increment is lost.
    const bool low=candidate<lo,high=candidate>hi;
    const T total=low?lo:(high?hi:candidate);
    const T stored=total-prev;
    const T applied=x.mode==D6R_NATIVE && !low && !high?raw:stored;
    const T residual=x.mode==D6R_SCALED ? T(applied/diag) : value<T>(double(applied)*(1./double(diag)));
    if(!std::isfinite(stored)||!std::isfinite(residual))return false;
    y.stored=total;y.residual=residual;
    if constexpr(Trace){
        y.version=D6J_ABI_V2;y.size=sizeof y;y.arithmetic_bytes=sizeof(T);y.clamp=low?1:(high?2:0);
        y.cfm_term=softness;y.begin=begin;y.dot[0]=projected[0];y.dot[1]=projected[1];
        y.mul[0]=a;y.sub_a=afterA;y.mul[1]=b;y.raw=raw;y.candidate=candidate;
        y.stored_delta=stored;y.applied=applied;
    }
    for(unsigned k=0;k<2;++k){
        const bool movable=(x.movable & (1u<<k))!=0;
        const T scale=value<T>(x.scale[k]);
        if(!(scale>=0) || (x.mode!=D6R_SCALED && x.scale[k]!=1))return false;
        for(unsigned i=0;i<3;++i){
            const T m=value<T>(x.inv_mass[k][i]);
            const T ac=value<T>(x.angular_component[k][i]);
            const T lf=value<T>(x.linear_factor[k][i]),af=value<T>(x.angular_factor[k][i]);
            if(!(m>=0) || !std::isfinite(ac) || !std::isfinite(lf) || !std::isfinite(af))return false;
            const T linearComponent=(value<T>(x.linear[k][i])*m)*scale;
            const T dl=movable?(linearComponent*applied)*lf:T(0);
            const T da=movable?ac*(applied*af):T(0);
            const T oldL=value<T>(x.delta_linear[k][i]),oldA=value<T>(x.delta_angular[k][i]);
            const T l=movable?oldL+dl:oldL,ang=movable?oldA+da:oldA;
            if(!std::isfinite(l)||!std::isfinite(ang))return false;
            y.new_linear[k][i]=l;y.new_angular[k][i]=ang;
            if constexpr(Trace){y.linear_add[k][i]=dl;y.angular_add[k][i]=da;}
        }
    }
    return true;
}
template<bool Trace> inline bool evaluate(const D6JInputV2& x,D6JResultV2& y){
    return x.policy==D6J_SOURCE32?run<float,Trace>(x,y):run<double,Trace>(x,y);
}
}
