// External source oracle only. No host includes or libraries.
#include <d6adapter/prep.h>
#include "PhysXD6DrivePrep.h"
#include <dlfcn.h>
#include <cstdio>
#include <cstring>
#include <cmath>
#define CHECK(e) do { if(!(e)) {std::fprintf(stderr,"%d: %s\n",__LINE__,#e);return 1;} } while(0)

using namespace physx;
namespace px=physxbridge;
static bool same(D6Vec3 a,PxVec3 b) { return a.x==b.x && a.y==b.y && a.z==b.z; }
int main(int argc,char** argv) {
    CHECK(argc==2);
    void* h=dlopen(argv[1],RTLD_LOCAL|RTLD_NOW);
    CHECK(h);
    auto query=reinterpret_cast<D6QueryFn>(dlsym(h,D6PREP_ENTRY));
    D6PrepApiV1 api={};
    CHECK(query && query(D6PREP_ABI_V1,sizeof(api),&api)==D6_OK);
    unsigned total=0,seen=0;
    for (int mode=0;mode<10;++mode) {
        D6InputV1 input;
        CHECK(api.defaults(&input,sizeof(input))==D6_OK);
        auto& d=input.desc;
        px::D6Drive v;
        PxTransform a(PxIdentity),b(PxIdentity);
        if (mode!=0) {
            b.p=PxVec3(.42f,.13f,-.7f); input.body[1].p={.42f,.13f,-.7f};
            a.p=PxVec3(.02f,.1f,.03f); input.body[0].p={.02f,.1f,.03f};
            b.q=PxQuat(.4f,PxVec3(0,1,0));
            input.body[1].q={b.q.x,b.q.y,b.q.z,b.q.w};
            v.frame0.p.x=d.frame[0].p.x=.3f;
            v.frame1.p.y=d.frame[1].p.y=.2f;
        }
        switch(mode) {
            case 0:break;
            case 1:
                v.angularLocked=d.angular_locked=7;
                for(int i=0;i<3;++i) {v.axes[i].motion=px::LinearMotion::Locked;d.axis[i].motion=D6_LOCKED;}
                break;
            case 2:
                v.axes[2].driveStiffness=d.axis[2].drive.stiffness=12;
                v.axes[2].driveDamping=d.axis[2].drive.damping=3;
                v.axes[2].targetPosition=d.axis[2].target_position=.32f;
                v.axes[2].forceLimit=d.axis[2].drive.force_limit=.6f;
                v.axes[1].motion=px::LinearMotion::Limited; d.axis[1].motion=D6_LIMITED;
                v.axes[1].restitution=d.axis[1].limit.restitution=.5f;
                v.distanceEnabled=true; d.distance_enabled=1;
                break;
            case 3:
                v.angularConfig=px::AngularDriveConfig::Slerp; d.angular_config=D6_SLERP;
                v.slerpDrive.stiffness=d.slerp.stiffness=35;
                v.angularVelocity.y=d.angular_velocity.y=.25f;
                v.slerpDrive.acceleration=true;d.slerp.acceleration=1;
                break;
            case 4:
                v.angularConfig=px::AngularDriveConfig::SwingTwist; d.angular_config=D6_SWING_TWIST;
                v.swing1Drive.stiffness=d.swing1.stiffness=22;
                v.swing2Drive.damping=d.swing2.damping=3;
                v.twistDrive.stiffness=d.twist.stiffness=12;
                break;
            case 5:
                v.angularLimited=d.angular_limited=7;
                v.twistLimit.restitution=d.twist_limit.restitution=.6f;
                v.swingY=d.swing_y=.15f;
                break;
            case 6:
                v.angularLimited=d.angular_limited=6;
                v.coneEnabled=false;d.cone_enabled=0;
                v.pyramidEnabled=true;d.pyramid_enabled=1;
                v.pyramidYUpper=d.pyramid_y_upper=.2f;
                break;
            case 7:
                v.angularLocked=d.angular_locked=2;
                v.swingDrive.stiffness=d.swing.stiffness=11;
                break;
            case 8:
                v.useExtendedLimits=true;d.extended_limits=1;
                v.angularLimited=d.angular_limited=1;
                b.q=-PxQuat(1.2f,PxVec3(1,0,0));
                input.body[1].q={b.q.x,b.q.y,b.q.z,b.q.w};
                break;
            case 9:
                v.axes[0].motion=px::LinearMotion::Limited;d.axis[0].motion=D6_LIMITED;
                v.distanceEnabled=true;d.distance_enabled=1;
                v.linearIntervalsEnabled=false;d.linear_intervals_enabled=0;
                v.distance=d.distance=.02f;
                v.distanceLimit.stiffness=d.distance_limit.stiffness=10;
                break;
        }
        px::D6DriveRows ref={};
        CHECK(px::prepareD6Drive(v,a,b,ref));
        D6BatchV1 raw;
        CHECK(api.prepare(&input,sizeof(input),&raw,sizeof(raw),20)==D6_OK);
        CHECK(raw.count==unsigned(ref.count) && raw.locked==ref.locked &&
              raw.limited==ref.limited && raw.driving==ref.driving);
        for(unsigned i=0;i<raw.count;++i) {
            const auto& x=ref.rows[i];const auto& y=raw.rows[i];
            CHECK(y.axis==ref.ids[i].axis && y.kind==unsigned(ref.ids[i].kind));
            CHECK(same(y.linear0,x.linear0)&&same(y.linear1,x.linear1));
            CHECK(same(y.angular0,x.angular0)&&same(y.angular1,x.angular1));
            CHECK(y.geometric_error==x.geometricError && y.velocity_target==x.velocityTarget);
            CHECK(y.min_impulse==x.minImpulse && y.max_impulse==x.maxImpulse);
            CHECK(y.flags==x.flags && y.solve_hint==x.solveHint);
            float f[2];std::memcpy(f,&x.mods,sizeof(f));
            CHECK(f[0]==y.mod0 && f[1]==y.mod1);
            seen|=1u<<y.kind;
            ++total;
        }
    }
    std::printf("direct input sets=10 exact_rows=%u row_kind_mask=0x%x\n",total,seen);
    CHECK(seen==0x1fffu);
    CHECK(dlclose(h)==0);
}
