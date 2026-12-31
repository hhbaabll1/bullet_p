#pragma once
#include <d6adapter/prep.h>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace domain14 {
struct Case {
    std::string name;
    D6DescV1 desc;
    bool accept;
};

// Admission at setParameters, before response testing or solver selection.
// Begin with D6B_D6_DRIVE defaults. Only the explicitly named fields vary.
// The first 25 inputs mirror PGSParameterNormalizationTest.cpp::pnInvalid.
inline std::vector<Case> cases(D6DescV1 base) {
    std::vector<Case> out;
    const float nan=std::numeric_limits<float>::quiet_NaN();
    const float inf=std::numeric_limits<float>::infinity();
    const float hi=std::numeric_limits<float>::max();
    const float tiny=std::numeric_limits<float>::min();
    const float pi=3.14159265358979323846f;
    const float beyondOne=std::nextafter(1.f,2.f);
    auto add=[&](std::string name,const D6DescV1& d,bool accept) {
        out.push_back({name,d,accept});
    };
    auto pn=base;
    pn.angular_config=D6_SWING_TWIST;
    pn.twist={30.f,4.f,1000.f,0,1};
    const D6Quat invalidQ[]={
        {0,0,0,0},{nan,0,0,1},{0,inf,0,1},{0,0,0,.98f},{0,0,0,1.02f}
    };
    for(int slot=0;slot<3;++slot) {
        for(int i=0;i<5;++i) {
            auto p=pn;
            (slot==0?p.angular_target:p.frame[slot-1].q)=invalidQ[i];
            add("pn_q"+std::to_string(slot)+"_"+std::to_string(i),p,false);
        }
    }
    auto bad=[&](const char* name,auto mutate) {
        auto p=pn;
        mutate(p);
        add(name,p,false);
    };
    bad("pn_frame0_x_nan",[&](auto& p){p.frame[0].p.x=nan;});
    bad("pn_frame1_y_nan",[&](auto& p){p.frame[1].p.y=nan;});
    bad("pn_velocity_nan",[&](auto& p){p.angular_velocity.x=nan;});
    bad("pn_twist_k_negative",[](auto& p){p.twist.stiffness=-1;});
    bad("pn_twist_d_negative",[](auto& p){p.twist.damping=-1;});
    bad("pn_twist_force_negative",[](auto& p){p.twist.force_limit=-1;});
    bad("pn_twist_force_inf",[&](auto& p){p.twist.force_limit=inf;});
    bad("pn_mass_negative",[](auto& p){p.mass_scale.angular1=-1;});
    bad("pn_distance_zero",[](auto& p){p.distance=0;});
    bad("pn_preprocessing_invalid",[](auto& p){p.preprocessing=77;});
    add("default",base,true);
    add("pn_base",pn,true);

    for(int k=0;k<3;++k) {
        const auto key="linear"+std::to_string(k)+"_";
        auto ax=[&](const char* name,bool accept,auto mutate) {
            auto p=base;
            mutate(p.axis[k]);
            add(key+name,p,accept);
        };
        ax("locked",true,[](auto& a){a.motion=D6_LOCKED;});
        ax("limited",true,[](auto& a){a.motion=D6_LIMITED;});
        ax("bad_motion",false,[](auto& a){a.motion=3;});
        ax("target_nan",false,[&](auto& a){a.target_position=nan;});
        ax("velocity_neg_inf",false,[&](auto& a){a.target_velocity=-inf;});
        ax("inactive_lo_nan",false,[&](auto& a){a.lower=nan;});
        ax("inactive_hi_inf",false,[&](auto& a){a.upper=inf;});
        ax("reversed",false,[](auto& a){a.lower=2;a.upper=1;});
        ax("overflow_width",false,[&](auto& a){a.lower=-hi;a.upper=hi;});
        ax("finite_width",true,[&](auto& a){a.lower=0;a.upper=hi;});
        ax("inactive_hard_equal_bounce",false,[](auto& a){a.lower=a.upper=.25f;a.limit.restitution=.1f;});
        ax("hard_equal",true,[](auto& a){a.motion=D6_LIMITED;a.lower=a.upper=.25f;});
        ax("hard_equal_drive",true,[](auto& a){a.motion=D6_LIMITED;a.lower=a.upper=.25f;a.drive.damping=2;});
        ax("hard_equal_bounce",false,[](auto& a){a.motion=D6_LIMITED;a.lower=a.upper=.25f;a.limit.restitution=.1f;});
        ax("soft_equal_bounce",true,[](auto& a){a.motion=D6_LIMITED;a.lower=a.upper=.25f;a.limit={5,0,1,0};});
        ax("damped_equal_bounce",true,[](auto& a){a.motion=D6_LIMITED;a.lower=a.upper=0;a.limit={0,3,1,0};});
        ax("ordered_one_ulp",true,[&](auto& a){a.motion=D6_LIMITED;a.lower=1;a.upper=beyondOne;a.limit.restitution=1;});
    }

    // Even inactive limit fields are validated before the selected rows are built.
    auto limits=[&](const std::string& key,auto field) {
        auto put=[&](const char* name,D6Limit x,bool accept) {
            auto p=base;
            field(p)=x;
            add(key+"_"+name,p,accept);
        };
        put("zero",{0,0,0,0},true);
        put("soft_max_restitution",{10,1,1,0},true);
        put("k_negative",{-tiny,0,0,0},false);
        put("k_inf",{inf,0,0,0},false);
        put("d_negative",{0,-1,0,0},false);
        put("d_nan",{0,nan,0,0},false);
        put("r_negative",{0,0,-tiny,0},false);
        put("r_above_one",{1,0,beyondOne,0},false);
        put("r_nan",{0,0,nan,0},false);
        put("threshold_negative",{0,0,0,-1},false);
        put("threshold_inf",{0,0,0,inf},false);
    };
    for(int i=0;i<3;++i)
        limits("interval"+std::to_string(i),[i](auto& p)->D6Limit&{return p.axis[i].limit;});
    limits("twist_limit",[](auto& p)->D6Limit&{return p.twist_limit;});
    limits("cone_limit",[](auto& p)->D6Limit&{return p.swing_limit;});
    limits("pyramid_limit",[](auto& p)->D6Limit&{return p.pyramid_limit;});
    limits("distance_limit",[](auto& p)->D6Limit&{return p.distance_limit;});

    auto drives=[&](const std::string& key,auto field,uint32_t mode) {
        auto put=[&](const char* name,D6Drive x,bool accept) {
            auto p=base;
            p.angular_config=mode;
            field(p)=x;
            add(key+"_"+name,p,accept);
        };
        put("disabled",{0,0,0,0,0},true);
        put("damping_only",{0,1,2,0,1},true);
        put("spring_zero_cap",{5,0,0,1,0},true);
        put("active",{5,1,10,1,1},true);
        put("k_negative",{-tiny,0,1,0,0},false);
        put("k_nan",{nan,0,1,0,0},false);
        put("d_negative",{0,-1,1,0,0},false);
        put("d_inf",{0,inf,1,0,0},false);
        put("cap_negative",{0,0,-1,0,0},false);
        put("cap_nan",{1,0,nan,0,0},false);
        put("cap_inf",{1,0,inf,0,0},false);
        put("accel_nonbool",{0,0,1,2,0},false);
        put("output_nonbool",{0,0,1,0,2},false);
    };
    for(int i=0;i<3;++i)
        drives("drive"+std::to_string(i),[i](auto& p)->D6Drive&{return p.axis[i].drive;},D6_LEGACY);
    drives("twist",[](auto& p)->D6Drive&{return p.twist;},D6_SWING_TWIST);
    drives("swing",[](auto& p)->D6Drive&{return p.swing;},D6_LEGACY);
    drives("swing1",[](auto& p)->D6Drive&{return p.swing1;},D6_SWING_TWIST);
    drives("swing2",[](auto& p)->D6Drive&{return p.swing2;},D6_SWING_TWIST);
    drives("slerp",[](auto& p)->D6Drive&{return p.slerp;},D6_SLERP);

    auto test=[&](const std::string& name,bool accept,auto mutate) {
        auto p=base;
        mutate(p);
        add(name,p,accept);
    };
    test("inactive_angular_drive",false,[](auto& p){p.angular_config=D6_SLERP;p.swing2.force_limit=-1;});
    test("locked_slerp",true,[](auto& p){p.angular_locked=7;p.angular_config=D6_SLERP;p.slerp.stiffness=10;});
    test("angular_velocity_inf",false,[&](auto& p){p.angular_velocity.y=inf;});
    test("angular_velocity_neg_inf",false,[&](auto& p){p.angular_velocity.z=-inf;});
    test("angular_bad_config",false,[](auto& p){p.angular_config=3;});
    test("angular_bad_locked",false,[](auto& p){p.angular_locked=8;});
    test("angular_bad_limited",false,[](auto& p){p.angular_limited=8;});
    test("angular_all_locked",true,[](auto& p){p.angular_locked=7;});
    for(unsigned i=0;i<3;++i) {
        test("angular_overlap"+std::to_string(i),false,[&](auto& p){p.angular_locked=p.angular_limited=1u<<i;});
    }
    test("twist_equal",false,[](auto& p){p.twist_lower=p.twist_upper=.25f;});
    test("twist_reversed",false,[](auto& p){p.twist_lower=.75f;p.twist_upper=.25f;});
    test("twist_lo_boundary",false,[&](auto& p){p.twist_lower=-2*pi;});
    test("twist_hi_boundary",false,[&](auto& p){p.twist_upper=2*pi;});
    test("twist_nan",false,[&](auto& p){p.twist_upper=nan;});
    test("twist_just_inside",true,[&](auto& p){
        p.angular_limited=1;
        p.twist_upper=std::nextafter(2*pi,0.f);p.twist_lower=-p.twist_upper;
    });
    for(unsigned i=0;i<2;++i) {
        const std::string key=i?"z_":"y_";
        auto angle=[&](const char* name,float value,bool accept) {
            test(key+name,accept,[&](auto& p){(i?p.swing_z:p.swing_y)=value;});
        };
        angle("cone_zero",0,false);
        angle("cone_negative",-tiny,false);
        angle("cone_pi",pi,false);
        angle("cone_nan",nan,false);
        angle("cone_min_normal",tiny,true);
        angle("cone_pi_inside",std::nextafter(pi,0.f),true);
        auto pyramid=[&](const char* name,float lo,float up,bool accept) {
            test(key+name,accept,[&](auto& p){
                (i?p.pyramid_z_lower:p.pyramid_y_lower)=lo;
                (i?p.pyramid_z_upper:p.pyramid_y_upper)=up;
            });
        };
        pyramid("pyramid_negative_pi",-pi,.25f,false);
        pyramid("pyramid_positive_pi",-.25f,pi,false);
        pyramid("pyramid_inside",std::nextafter(-pi,0.f),std::nextafter(pi,0.f),true);
        pyramid("pyramid_equal",0,0,false);
        pyramid("pyramid_reversed",.5f,-.5f,false);
        pyramid("pyramid_nan",nan,.5f,false);
        test(key+"pyramid_free_other",false,[&](auto& p){p.angular_limited=2u<<i;p.pyramid_enabled=1;});
        test(key+"pyramid_locked_other",true,[&](auto& p){
            p.angular_limited=2u<<i;p.angular_locked=6u^p.angular_limited;p.pyramid_enabled=1;p.cone_enabled=0;
        });
        test(key+"single_swing_above_halfpi",true,[&](auto& p){
            p.angular_limited=2u<<i;(i?p.swing_z:p.swing_y)=2.2f;
        });
    }
    for(unsigned k=0;k<4;++k) {
        test("both_swing_modes"+std::to_string(k),true,[&](auto& p){
            p.angular_limited=6;p.cone_enabled=k&1u;p.pyramid_enabled=k>>1;
        });
    }
    test("distance_zero_enabled",false,[](auto& p){p.distance_enabled=1;p.distance=0;});
    test("distance_negative",false,[](auto& p){p.distance=-1;});
    test("distance_nan",false,[&](auto& p){p.distance=nan;});
    test("distance_inf",false,[&](auto& p){p.distance=inf;});
    test("distance_min_normal",true,[&](auto& p){p.distance=tiny;});
    test("scale_zero",false,[](auto& p){p.tolerance_length=0;});
    test("scale_negative",false,[](auto& p){p.tolerance_length=-1;});
    test("scale_floor_underflow",false,[](auto& p){p.tolerance_length=std::numeric_limits<float>::denorm_min();});
    test("scale_unusual_finite",true,[](auto& p){p.tolerance_length=1e-20f;});
    test("scale_inf",false,[&](auto& p){p.tolerance_length=inf;});
    test("scale_nan",false,[&](auto& p){p.tolerance_length=nan;});
    for(unsigned k=0;k<4;++k) {
        test("linear_modes"+std::to_string(k),true,[&](auto& p){
            p.axis[0].motion=D6_LIMITED;p.distance_enabled=k&1u;p.linear_intervals_enabled=k>>1;
        });
    }
    const auto mass=[&](const std::string& key,float D6MassScale::*member){
        const auto put=[&](const char* name,float v,bool ok) {
            test(key+name,ok,[&](auto& p){p.mass_scale.*member=v;});
        };
        put("_negative",-tiny,false);
        put("_nan",nan,false);
        put("_inf",inf,false);
        put("_zero",0,true);
        put("_two",2,true);
    };
    mass("mass0",&D6MassScale::linear0);
    mass("inertia0",&D6MassScale::angular0);
    mass("mass1",&D6MassScale::linear1);
    mass("inertia1",&D6MassScale::angular1);
    test("all_mass_zero",true,[](auto& p){p.mass_scale={0,0,0,0};});
    for(uint32_t i=0;i<5;++i) {
        test("preprocessing"+std::to_string(i),i<4,[&](auto& p){p.preprocessing=i;});
    }
    auto flag=[&](const std::string& key,uint32_t D6DescV1::*member) {
        for(uint32_t v=0;v<3;++v)
            test(key+"_"+std::to_string(v),v<2,[&](auto& p){p.*member=v;});
    };
    flag("extended",&D6DescV1::extended_limits);
    flag("forces",&D6DescV1::limits_are_forces);
    flag("cone",&D6DescV1::cone_enabled);
    flag("pyramid",&D6DescV1::pyramid_enabled);
    flag("distance",&D6DescV1::distance_enabled);
    flag("intervals",&D6DescV1::linear_intervals_enabled);
    flag("pair_reduction",&D6DescV1::allow_pair_reduction);
    flag("omit",&D6DescV1::omit_zero_equalities);
    flag("small_spring",&D6DescV1::allow_small_spring);
    flag("small_response",&D6DescV1::allow_small_scaled_response);
    return out;
}
}
