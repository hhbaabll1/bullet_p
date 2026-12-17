// The shader needs the solver anchors, not the geometric raw frame pair.
// Run the installed projection code, then compare unmodified V1 rows.
#include <d6adapter/adapter.hpp>
#include "final_rows.hpp"
#include "final_cases.hpp"
using namespace finalcase;
int main(int argc,char** argv) {
    if (argc!=2) return 2;
    d6::Module mod;d6::Session session;
    if (mod.open(argv[1]) || mod.acquire(session)) return 3;
    d6::BulletAdapter adapter(session);
    for (int i=0;i<=int(SplitSwing);++i) {
        D6InputV1 in{};
        if (adapter.defaults(in)) return 5;
        auto& d=in.desc; auto& x=d.axis[0];
        d.mass_scale={.5f,.25f,2.f,4.f};
        if (i==LockX) x.motion=D6_LOCKED;
        if (i==LockTwist) d.angular_locked=1;
        if (i==LimitX) {x.motion=D6_LIMITED;x.lower=-.0625f;x.upper=.0625f;x.limit.bounce_threshold=2;}
        if (i==DriveX) {x.drive={0,128,16,0,0};x.target_velocity=8;}
        if (i==DriveTwist) {d.twist={0,128,16,0,0};d.angular_velocity.x=8;}
        if (i==LockAll) {d.angular_locked=7;for (auto& a:d.axis) a.motion=D6_LOCKED;}
        if (i==Distance) {
            for (auto& a:d.axis) a.motion=D6_LIMITED;
            d.linear_intervals_enabled=0;d.distance_enabled=1;d.distance=.0625f;
        }
        if (i==TwistRange) {d.angular_limited=1;d.twist_lower=-.25f;d.twist_upper=.25f;}
        if (i==Cone || i==Pyramid) {
            d.angular_limited=6;d.cone_enabled=(i==Cone);d.pyramid_enabled=(i==Pyramid);
            d.swing_y=.3125f;d.swing_z=.375f;
            d.pyramid_y_lower=-.25f;d.pyramid_y_upper=.25f;d.pyramid_z_lower=-.375f;d.pyramid_z_upper=.375f;
        }
        if (i==SplitSwing) {
            d.angular_velocity={0,2,-1};d.angular_config=D6_SWING_TWIST;
            d.swing1={8,4,16,1,0};d.swing2={5,3,8,0,0};
        }
        if (i==SwingDrive || i==SlerpDrive) {
            d.angular_velocity={0,2,-1};
            d.angular_config=i==SwingDrive?D6_LEGACY:D6_SLERP;
            (i==SwingDrive?d.swing:d.slerp)={8,4,16,1,0};
        }
        for (int p=-8;p<=8;++p) {
            in.body[1]={{p/64.f,.03125f,0},{swingPose(i)?0:std::sin(p/32.f),swingPose(i)?std::sin(p/32.f):0,0,std::cos(p/32.f)}};
            D6BatchV1 b{};
            btPhysX1DConstraint hostRows[D6PREP_MAX_ROWS];
            btPhysXConstraintInvMassScale s;
            btVector3 off,ca,cb;
            if (adapter.prepare(in,hostRows,D6PREP_MAX_ROWS,s,off,ca,cb,b)) {
                std::fprintf(stderr,"rejected %d pose %d\n",i,p);return 6;
            }
            auto v=[](btVector3 a)->D6Vec3 {return {float(a.x()),float(a.y()),float(a.z())};};
            header(i,p,b.count,s.linear0,s.angular0,s.linear1,s.angular1,v(ca),v(cb),v(off));
            for (unsigned k=0;k<b.count;++k) {
                const auto& r=b.rows[k];
                row(i,p,k,r.linear0,r.angular0,r.linear1,r.angular1,r.geometric_error,r.velocity_target,
                    r.min_impulse,r.max_impulse,r.flags,r.solve_hint,(r.flags&1)?r.mod0:0,(r.flags&1)?r.mod1:0);
            }
        }
    }
    return 0;
}
