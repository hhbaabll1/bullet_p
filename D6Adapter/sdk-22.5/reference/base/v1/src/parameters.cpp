#include "detail.hpp"

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
namespace {
constexpr float pi=3.14159265358979323846f;
template<class T>
auto driveSlot(T& p,Drive slot) -> decltype(&p.twist) {
    switch (slot) {
        case Drive::X: case Drive::Y: case Drive::Z: return &p.axis[unsigned(slot)].drive;
        case Drive::Twist:return &p.twist;
        case Drive::Swing:return &p.swing;
        case Drive::Swing1:return &p.swing1;
        case Drive::Swing2:return &p.swing2;
        case Drive::Slerp:return &p.slerp;
    }
    return nullptr;
}
}
D6Pose identityPose() noexcept { return {{0,0,0},{0,0,0,1}}; }
D6Status Parameters::defaults(const Session& session,Parameters& out) noexcept {
    D6InputV1 input;
    const auto rc=session.defaults(input);
    if (rc!=D6_OK) return rc;
    Parameters value;
    value.version=input.version;
    value.desc=input.desc;
    out=value;
    return D6_OK;
}
D6Status Parameters::setMotion(Axis a,Motion motion) noexcept {
    if (a>Axis::Swing2 || motion>Motion::Locked) return D6_INVALID;
    if (a<=Axis::Z) desc.axis[unsigned(a)].motion=unsigned(motion);
    else {
        const unsigned bit=1u<<(unsigned(a)-3);
        desc.angular_locked=(desc.angular_locked&~bit)|(motion==Motion::Locked?bit:0u);
        desc.angular_limited=(desc.angular_limited&~bit)|(motion==Motion::Limited?bit:0u);
    }
    return D6_OK;
}
D6Status Parameters::getMotion(Axis a,Motion& out) const noexcept {
    if (a>Axis::Swing2) return D6_INVALID;
    if (a<=Axis::Z) {
        const unsigned m=desc.axis[unsigned(a)].motion;
        if (m>D6_LOCKED) return D6_INVALID;
        out=Motion(m);
    } else {
        const unsigned bit=1u<<(unsigned(a)-3);
        if ((desc.angular_locked&desc.angular_limited) ||
            ((desc.angular_locked|desc.angular_limited)&~7u)) return D6_INVALID;
        out=desc.angular_locked&bit?Motion::Locked:desc.angular_limited&bit?Motion::Limited:Motion::Free;
    }
    return D6_OK;
}
D6Status Parameters::setFrame(unsigned end,FrameSpace basis,const D6Pose& value) noexcept {
    if (end>1 || basis>FrameSpace::World || !detail::valid(value)) return D6_INVALID;
    desc.frame[end]=value;
    space[end]=basis;
    return D6_OK;
}
D6Status Parameters::setLinearLimit(Axis a,float lo,float hi,const D6Limit& limit) noexcept {
    if (a>Axis::Z || !detail::valid(limit) || !(lo<=hi) || !std::isfinite(hi-lo) ||
        (lo==hi && limit.stiffness==0 && limit.damping==0 && limit.restitution>0)) return D6_INVALID;
    auto& x=desc.axis[unsigned(a)];
    x.lower=lo; x.upper=hi; x.limit=limit;
    return D6_OK;
}
D6Status Parameters::setTwistLimit(float lo,float hi,const D6Limit& limit) noexcept {
    if (!(lo>-2*pi && hi<2*pi && lo<hi) || !detail::valid(limit)) return D6_INVALID;
    desc.twist_lower=lo; desc.twist_upper=hi; desc.twist_limit=limit;
    return D6_OK;
}
D6Status Parameters::setDistance(float radius,float length,const D6Limit& limit) noexcept {
    if (!(radius>0 && std::isfinite(radius) && length*1e-6f>0 && std::isfinite(length))
        || !detail::valid(limit)) return D6_INVALID;
    desc.distance=radius; desc.tolerance_length=length; desc.distance_limit=limit; desc.distance_enabled=1;
    return D6_OK;
}
D6Status Parameters::setCone(float y,float z,const D6Limit& limit) noexcept {
    if (!(y>0 && y<pi && z>0 && z<pi) || !detail::valid(limit)) return D6_INVALID;
    desc.swing_y=y; desc.swing_z=z; desc.swing_limit=limit; desc.cone_enabled=1;
    return D6_OK;
}
D6Status Parameters::setPyramid(float yl,float yu,float zl,float zu,const D6Limit& limit) noexcept {
    if (!(yl>-pi && yl<yu && yu<pi && zl>-pi && zl<zu && zu<pi) || !detail::valid(limit)) return D6_INVALID;
    desc.pyramid_y_lower=yl; desc.pyramid_y_upper=yu;
    desc.pyramid_z_lower=zl; desc.pyramid_z_upper=zu;
    desc.pyramid_limit=limit; desc.pyramid_enabled=1;
    return D6_OK;
}
D6Status Parameters::setAngularMode(uint32_t value) noexcept {
    if (value>D6_SLERP) return D6_INVALID;
    desc.angular_config=value;
    return D6_OK;
}
D6Status Parameters::setDrive(Drive slot,const D6Drive& drive) noexcept {
    auto* value=driveSlot(desc,slot);
    if (!value || !detail::valid(drive)) return D6_INVALID;
    *value=drive;
    return D6_OK;
}
D6Status Parameters::getDrive(Drive slot,D6Drive& drive) const noexcept {
    const auto* value=driveSlot(desc,slot);
    if (!value) return D6_INVALID;
    drive=*value;
    return D6_OK;
}
D6Status Parameters::setTarget(const D6Pose& pose,D6Vec3 linear,D6Vec3 angular) noexcept {
    if (!detail::valid(pose) || !detail::finite(linear) || !detail::finite(angular)) return D6_INVALID;
    desc.axis[0].target_position=pose.p.x; desc.axis[1].target_position=pose.p.y;
    desc.axis[2].target_position=pose.p.z;
    desc.axis[0].target_velocity=linear.x; desc.axis[1].target_velocity=linear.y;
    desc.axis[2].target_velocity=linear.z;
    desc.angular_target=pose.q; desc.angular_velocity=angular;
    return D6_OK;
}
D6Status Parameters::setMassScale(const D6MassScale& m) noexcept {
    if (!detail::nonnegative(m.linear0) || !detail::nonnegative(m.linear1) ||
        !detail::nonnegative(m.angular0) || !detail::nonnegative(m.angular1)) return D6_INVALID;
    desc.mass_scale=m;
    return D6_OK;
}
D6Status Parameters::validate(const Session& s) const noexcept {
    const auto rc=detail::header(*this);
    if (rc!=D6_OK) return rc;
    D6InputV1 x;
    const auto init=s.defaults(x);
    if (init!=D6_OK) return init;
    x.desc=desc;
    if (s.policy()) {
        if (desc.allow_pair_reduction) return D6_UNSUPPORTED;
        D6BatchV1 raw;
        return s.prepare(x,raw);
    }
    btPhysX1DConstraint rows[D6PREP_MAX_ROWS];
    btPhysXConstraintInvMassScale mass;
    btVector3 offset,a,b;
    D6BatchV1 batch;
    return BulletAdapter(s).prepare(x,rows,D6PREP_MAX_ROWS,mass,offset,a,b,batch);
}
}
}
