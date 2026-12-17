#pragma once
#include <d6adapter/prep.h>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <string>

// The oracle and the plugin receive the same signed float inputs. Do not pass
// these through a matrix, normalize the boundary cases, or sort the output.
template<class Emit>
void edgeCases(const D6InputV1& defaults, Emit emit) {
    const float pi=3.14159265358979323846f;
    const float eps=std::numeric_limits<float>::epsilon();
    const D6Limit bounce={0,0,.625f,.375f}, soft={11,2,0,.5f};
    const char* side[]={"below","equal","above"};
    const auto neighbor=[](float x,int i) {
        return i==1 ? x : std::nextafter(x,i==0 ? 0.f : x+1.f);
    };
    const auto twist=[](float radians) -> D6Quat {
        return {std::sin(.5f*radians),0,0,std::cos(.5f*radians)};
    };
    const auto swing=[](float radians) -> D6Quat {
        return {0,std::sin(.5f*radians),0,std::cos(.5f*radians)};
    };
    emit("free_zero_rows",defaults,true);

    for (unsigned extended=0;extended<2;++extended) {
        const std::string prefix=extended?"extended_":"short_";
        for (int i=0;i<3;++i) {
            D6InputV1 v=defaults;
            v.desc.extended_limits=extended;
            v.desc.angular_locked=7;
            // cos(pi/2) is not exactly zero in single precision.
            v.body[1].q={1,0,0,(1-i)*eps};
            emit(prefix+"halfturn_"+side[i],v,true);
            D6InputV1 motor=v;
            motor.desc.angular_locked=0;
            motor.desc.angular_config=D6_SLERP;
            motor.desc.slerp={20,3,.125f,1,1};
            motor.desc.angular_velocity={.125f,-.375f,.25f};
            emit(prefix+"slerp_halfturn_"+side[i],motor,true);
            motor.desc.slerp.stiffness=0;
            emit(prefix+"slerp_damping_"+side[i],motor,true);
            // Exact cancellation of the two nonzero terms in the lock test.
            v.body[0].q={.5f,.5f,.5f,.5f};
            v.body[1].q={.5f,-.5f,-.5f,neighbor(.5f,i)};
            emit(prefix+"oblique_dot_"+side[i],v,true);
        }
        for (int angle:{-359,-310,-190,-170,170,190,310,359}) {
            D6InputV1 v=defaults;
            v.desc.extended_limits=extended;
            v.desc.angular_limited=1;
            v.desc.twist_lower=-6.f;
            v.desc.twist_upper=5.875f;
            v.desc.twist_limit=bounce;
            v.body[1].q=twist(angle*(pi/180.f));
            emit(prefix+"twist_"+std::to_string(angle),v,true);
            v.desc.twist_limit=soft;
            emit(prefix+"twist_soft_"+std::to_string(angle),v,true);
        }
    }
    // In the middle case the B X-axis is exactly parallel to the reference
    // axis (Z or Y). Dyadic quaternions avoid residuals from sin(pi/4).
    for (unsigned mask:{2u,4u}) {
        const std::string prefix=mask==2 ? "single_y_" : "single_z_";
        for (int i=0;i<3;++i) {
            D6InputV1 v=defaults;
            v.desc.angular_locked=mask;
            v.body[1].q={mask==2?-.5f:.5f,.5f,.5f,neighbor(.5f,i)};
            emit(prefix+"parallel_"+side[i],v,true);
            // Exercise the special lock between drive rows and other locks.
            v.desc.axis[0].drive={15,2,.375f,1,1};
            v.desc.axis[1].motion=D6_LOCKED;
            v.desc.axis[2].motion=D6_LIMITED;
            v.desc.swing={17,3,4,0,1};
            v.body[1].q=mask==2?swing(.5f*pi+(i-1)*1.e-5f)
                : D6Quat{0,0,std::sin(.25f*pi+(i-1)*5.e-6f),std::cos(.25f*pi+(i-1)*5.e-6f)};
            emit(prefix+"ordered_"+side[i],v,true);
        }
    }

    // Separate radial direction admission from soft contact activation.
    for (float length:{.125f,1.f,32.f}) {
        D6InputV1 v=defaults;
        auto& d=v.desc;
        d.axis[0].motion=D6_LIMITED;
        d.distance_enabled=1;
        d.linear_intervals_enabled=0;
        d.tolerance_length=length;
        d.distance=.25f*length;
        d.distance_limit=bounce;
        const std::string scale=length<1 ? "small_" : length==1 ? "unit_" : "large_";
        // The Y and Z components must not influence the projected radius.
        v.body[1].p={0,2,-3};
        emit("radial_zero_"+scale+"x",v,true);
        for (int i=0;i<3;++i) {
            v.body[1].p.x=neighbor(1.e-6f*length,i);
            emit("radial_direction_"+scale+side[i],v,true);
        }
        d.distance_limit=soft;
        for (int i=0;i<3;++i) {
            v.body[1].p.x=-neighbor(d.distance,i);
            emit("radial_soft_"+scale+side[i],v,true);
        }
    }
    for (unsigned mask=1;mask<=7;++mask) {
        D6InputV1 v=defaults;
        for (int i=0;i<3;++i) if (mask&(1u<<i)) v.desc.axis[i].motion=D6_LIMITED;
        v.body[1].p={.125f,-.875f,.5f};
        v.desc.distance_enabled=1;
        v.desc.distance=.25f;
        emit("radial_and_bounds_"+std::to_string(mask),v,true);
    }
    for (unsigned mode=0;mode<4;++mode) {
        D6InputV1 v=defaults;
        auto& a=v.desc.axis[0];
        a.motion=D6_LIMITED;
        a.lower=-.5f; a.upper=.75f;
        a.limit=mode==0?bounce:D6Limit{mode&1u?9.f:0.f,mode&2u?4.f:0.f,0,.5f};
        a.drive={30,2,.25f,mode&1u,mode>>1};
        a.target_position=-.25f; a.target_velocity=1.5f;
        unsigned n=0;
        for (float x:{-.625f,-.5f,0.f,.75f,.875f}) {
            v.body[1].p.x=x;
            emit("interval_"+std::to_string(mode)+"_"+std::to_string(n++),v,true);
        }
        a.lower=a.upper=0;
        a.limit.restitution=0;
        emit("interval_zero_width_"+std::to_string(mode),v,true);
    }

    for (unsigned mask:{2u,4u,6u}) {
        D6InputV1 v=defaults;
        auto& d=v.desc;
        d.angular_limited=mask; d.swing_y=.25f; d.swing_z=.625f;
        d.swing_limit=soft;
        const std::string prefix="swing_"+std::to_string(mask)+"_";
        emit(prefix+"origin",v,true);
        for (int i=0;i<3;++i) {
            const float y=.25f+(i-1)*1.e-5f, z=.625f+(i-1)*1.e-5f;
            v.body[1].q=mask==4 ? D6Quat{0,0,std::sin(z*.5f),std::cos(z*.5f)} : swing(y);
            emit(prefix+"soft_"+side[i],v,true);
        }
        d.angular_locked=6u^mask;
        d.pyramid_enabled=1; d.pyramid_limit=bounce;
        d.pyramid_y_lower=-.15f; d.pyramid_y_upper=.35f;
        d.pyramid_z_lower=-.4f; d.pyramid_z_upper=.2f;
        v.body[1].q={0,.4f,-.4f,std::sqrt(.68f)};
        d.cone_enabled=0;
        emit(prefix+"pyramid",v,true);
        d.cone_enabled=1;
        emit(prefix+"both",v,true);
    }

    // Give every slot distinct values. The source selects which slots are
    // effective for each mode and which angular locks suppress the drive.
    for (unsigned mode=0;mode<3;++mode) for (unsigned locks=0;locks<8;++locks) {
        D6InputV1 v=defaults;
        auto& d=v.desc;
        d.angular_locked=locks; d.angular_config=mode;
        d.twist={0,1,2,0,1}; d.swing={7,0,3,1,0};
        d.swing1={11,4,5,0,0}; d.swing2={13,5,7,1,1};
        d.slerp={17,6,9,1,1};
        d.angular_target={.5f,-.5f,.5f,-.5f};
        d.angular_velocity={.75f,-.25f,1.25f};
        v.body[0].q=swing(.3f); v.body[1].q=twist(-.91f);
        const std::string prefix="drive_"+std::to_string(mode)+"_locks_"+std::to_string(locks);
        emit(prefix+"_target",v,true);
        d.angular_target={-.5f,.5f,-.5f,.5f};
        emit(prefix+"_antipode",v,true);
        d.slerp.stiffness=d.slerp.damping=0;
        emit(prefix+"_no_slerp",v,true);
    }
    for (unsigned mode=0;mode<4;++mode) {
        D6InputV1 v=defaults;
        auto& d=v.desc;
        d.preprocessing=mode;
        d.allow_pair_reduction=1; d.omit_zero_equalities=1;
        d.allow_small_spring=1; d.allow_small_scaled_response=1;
        d.axis[0].motion=D6_LOCKED;
        d.axis[1].drive={1.e-12f,0,1.e-6f,1,0};
        d.axis[2].drive={0,1.e-12f,0,0,1};
        d.angular_config=D6_SLERP;
        d.slerp={1.e-12f,1.e-12f,1,1,1};
        d.mass_scale={0,1.e-12f,1.e-12f,0};
        emit("policies_tiny_"+std::to_string(mode),v,true);
        d.mass_scale={0,0,0,0};
        emit("policies_zero_response_"+std::to_string(mode),v,true);
    }
    {
        D6InputV1 v=defaults;
        auto& d=v.desc;
        d.angular_limited=7;
        d.angular_config=D6_SLERP;
        d.slerp={14,3,2,0,1};
        for (auto& a:d.axis) { a.motion=D6_LIMITED; a.drive=d.slerp; }
        d.distance_enabled=1; d.distance=.25f; d.distance_limit=bounce;
        d.swing_y=.15f; d.swing_z=.5f; d.swing_limit=bounce;
        d.pyramid_enabled=1; d.pyramid_y_upper=.2f; d.pyramid_limit=bounce;
        d.frame[0].p.x=.3f; d.frame[1].p.y=.2f;
        v.body[0].p={.02f,.1f,.03f}; v.body[1].p={.42f,.13f,-.7f};
        v.body[1].q=swing(.4f);
        emit("capacity_20_force",v,true);
        d.limits_are_forces=0;
        emit("capacity_20_impulse",v,true);
    }
    // Reject cases are expressible on both sides of the ABI. Avoid integer
    // flags that would silently become true when assigned to a source bool.
    D6InputV1 bad;
    bad=defaults; bad.desc.angular_locked=bad.desc.angular_limited=4;
    emit("invalid_lock_overlap",bad,false);
    bad=defaults; bad.desc.pyramid_enabled=1; bad.desc.angular_limited=2;
    emit("invalid_pyramid_free_other",bad,false);
    bad=defaults; bad.desc.pyramid_z_upper=bad.desc.pyramid_z_lower;
    emit("invalid_pyramid_width",bad,false);
    bad=defaults; bad.desc.twist_lower=bad.desc.twist_upper;
    emit("invalid_twist_width",bad,false);
    bad=defaults; bad.desc.twist_upper=2*pi;
    emit("invalid_twist_two_pi",bad,false);
    bad=defaults; bad.desc.swing_y=pi;
    emit("invalid_cone_pi",bad,false);
    bad=defaults; bad.desc.axis[2].upper=-2;
    emit("invalid_interval_inverted",bad,false);
    bad=defaults; bad.desc.axis[0].upper=-1; bad.desc.axis[0].limit=bounce;
    emit("invalid_interval_zero_width_bounce",bad,false);
    bad=defaults; bad.desc.distance=0;
    emit("invalid_radius",bad,false);
    bad=defaults; bad.desc.tolerance_length=0;
    emit("invalid_length",bad,false);
    bad=defaults; bad.desc.mass_scale.angular1=-1;
    emit("invalid_mass",bad,false);
    bad=defaults; bad.desc.swing2.force_limit=-1;
    emit("invalid_inactive_slot",bad,false);
    bad=defaults; bad.desc.angular_velocity.x=std::numeric_limits<float>::quiet_NaN();
    emit("invalid_velocity_nan",bad,false);
    bad=defaults; bad.desc.axis[1].target_position=std::numeric_limits<float>::infinity();
    emit("invalid_target_infinite",bad,false);
    bad=defaults; bad.desc.angular_target.w=.5f;
    emit("invalid_target_rotation",bad,false);
    bad=defaults; bad.desc.frame[0].q.w=0;
    emit("invalid_local_rotation",bad,false);
    bad=defaults; bad.body[1].q.w=0;
    emit("invalid_com_rotation",bad,false);
}
