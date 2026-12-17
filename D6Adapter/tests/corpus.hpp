#pragma once
#include "edges.hpp"
#include <utility>

// Deterministic float inputs. No dependence on a platform's random distribution.
namespace corpus {
struct Generator {
    uint32_t state=0x64d60004u;
    uint32_t word() {
        state^=state<<13;
        state^=state>>17;
        state^=state<<5;
        return state;
    }
    float pos() { return float(word()>>9)*(1.f/8388608.f); }
    float symmetric() { return 2*pos()-1; }
    D6Vec3 vec() { return {symmetric(),symmetric(),symmetric()}; }
    D6Quat rotation() {
        const float a=symmetric(),b=symmetric(),c=symmetric(),d=symmetric();
        const float r=1/std::sqrt(a*a+b*b+c*c+d*d);
        return {a*r,b*r,c*r,d*r};
    }
    D6Pose pose() { return {vec(),rotation()}; }
    D6Drive drive() { return {pos()*50,pos()*6,pos()*20,word()&1u,word()&1u}; }
    D6Limit limit() {
        const bool soft=word()&1u;
        return {soft?pos()*10:0.f,soft?pos()*2:0.f,pos(),pos()*3};
    }
    D6InputV1 sample(D6InputV1 v,unsigned code,unsigned mode) {
        auto& d=v.desc;
        for (int i=0;i<2;++i) { v.body[i]=pose(); d.frame[i]=pose(); }
        for (auto& a:d.axis) {
            a.motion=code%3; code/=3;
            a.target_position=symmetric(); a.target_velocity=symmetric();
            a.drive=drive(); a.limit=limit();
            a.lower=-pos(); a.upper=pos();
        }
        for (unsigned i=0;i<3;++i,code/=3) {
            if (code%3==D6_LIMITED) d.angular_limited|=1u<<i;
            if (code%3==D6_LOCKED) d.angular_locked|=1u<<i;
        }
        d.angular_config=mode;
        d.twist=drive(); d.swing=drive(); d.swing1=drive(); d.swing2=drive(); d.slerp=drive();
        if (mode==D6_LEGACY && (word()&1u)) d.slerp={};
        d.angular_target=rotation(); d.angular_velocity=vec();
        d.limits_are_forces=word()&1u; d.extended_limits=word()&1u;
        d.mass_scale={pos(),2*pos(),3*pos(),4*pos()};
        d.twist_limit=limit(); d.twist_lower=-.1f-6*pos(); d.twist_upper=.1f+6*pos();
        d.swing_limit=limit(); d.swing_y=.01f+3*pos(); d.swing_z=.01f+3*pos();
        d.pyramid_y_lower=-.1f-2*pos(); d.pyramid_y_upper=.1f+2*pos();
        d.pyramid_z_lower=-.1f-2*pos(); d.pyramid_z_upper=.1f+2*pos();
        d.pyramid_limit=limit();
        d.pyramid_enabled=((d.angular_limited|d.angular_locked)&6u)==6u && (word()&1u);
        d.cone_enabled=word()&1u;
        d.distance_limit=limit(); d.tolerance_length=.1f+10*pos(); d.distance=.001f+pos();
        d.distance_enabled=word()&1u;
        d.linear_intervals_enabled=word()&1u;
        return v;
    }
};

template<class Emit>
void matrix(const D6InputV1& defaults,Emit emit) {
    Generator generator;
    for (unsigned mode=0;mode<3;++mode) for (unsigned code=0;code<729;++code) {
        D6InputV1 x=generator.sample(defaults,code,mode);
        const auto name="axes_"+std::to_string(code)+"_mode_"+std::to_string(mode);
        emit(name+"_ab",x,true);
        std::swap(x.body[0],x.body[1]);
        std::swap(x.desc.frame[0],x.desc.frame[1]);
        auto& m=x.desc.mass_scale;
        std::swap(m.linear0,m.linear1); std::swap(m.angular0,m.angular1);
        emit(name+"_ba",x,true);
    }
}
}
