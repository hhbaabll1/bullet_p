// Black-box cover for native PGS contact permissions and moving bodies.
// No Bullet or PhysX headers, libraries, callbacks or solver objects here.
#include <d6x/original.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace {
D6XApiV2 api{};
D6XOriginalV2 ext{};
D6XHandle session=0,world=0;
const char* label="initialization";
constexpr float dt=1.f/128;
// btContactSolverInfo.h in the pinned original Bullet.
constexpr int twoDirections=16, cachedDirections=32, fixedDirections=64;
unsigned approved=0,denied=0;
#define CHECK(x) do { if(!(x)) throw std::runtime_error(#x); } while(0)
#define OK(x) do { const D6Status rc_=(x); if(rc_!=D6_OK) { std::fprintf(stderr,"status=%d ",int(rc_)); throw std::runtime_error(#x); } } while(0)
bool near(float x,float y) { return std::isfinite(x)&&std::fabs(x-y)<2e-5f; }
void closeWorld() {
    OK(ext.destroy(world));
    world=0;
}
D6OState state(uint64_t id) {
    D6OState s{};
    OK(ext.state(world,id,&s,sizeof s));
    CHECK(s.id==id && s.version==D6X_ABI_V2);
    return s;
}
void target(uint64_t id,D6Pose pose) {
    D6OChange c{};
    c.version=D6X_ABI_V2;c.size=sizeof c;c.id=id;c.action=D6O_KINEMATIC_TARGET;
    c.pose=pose;c.pose.p.x+=.25f*dt;
    OK(ext.change(world,&c,sizeof c));
}
enum Kind { Impact, Platform, Belt, BackwardBelt, Sliding, AnisoSlide, Spin, AnisoRoll,
            MovingAnchor, NoGyro, BodyGyro, WorldGyro, ExplicitGyro };
// Negative cases differ from their accepted counterparts only in one
// permission or solver mode. No client-side failure or disconnect counts.
D6OState trial(const char* name,Kind kind,uint32_t omit=0,bool noCaching=false) {
    label=name;
    const bool rejected=omit!=0 || noCaching;
    const bool anchor=kind==MovingAnchor,gyro=kind>=NoGyro;
    const bool contact=!anchor && !gyro;
    const bool belt=kind==Belt || kind==BackwardBelt;
    D6OWorld cfg{};
    D6OBody base{};
    D6OJoint joint{};
    OK(ext.defaults(&cfg,sizeof cfg,&base,sizeof base,&joint,sizeof joint));
    cfg.flags=D6O_ISLANDS;
    cfg.position_iterations=cfg.velocity_iterations=32;
    cfg.gravity={0,0,0};
    if(contact) {
        cfg.flags|=D6O_CONTACTS|D6O_RESTART;
        cfg.solver_mode|=twoDirections|fixedDirections;
    }
    if(kind==Platform) cfg.flags|=D6O_KINEMATIC_CONTACTS;
    if(anchor) cfg.flags|=D6O_KINEMATIC_ANCHORS;
    if(belt) {
        cfg.flags|=D6O_CONTACT_MOTION;
        if(!noCaching) cfg.solver_mode|=cachedDirections;
        else cfg.solver_mode&=~cachedDirections;
    }
    if(kind==AnisoSlide) cfg.flags|=D6O_ANISOTROPIC;
    if(kind==Spin || kind==AnisoRoll) cfg.flags|=D6O_TORSION;
    if(kind==AnisoRoll) cfg.flags|=D6O_ANISOTROPIC_ROLLING;
    CHECK((cfg.flags&omit)==omit);
    cfg.flags&=~omit;
    OK(ext.create(session,&cfg,sizeof cfg,&world));

    D6OBody support=base,ball=base,floor=base;
    support.id=1;support.mass=0;support.inertia={0,0,0};support.group=support.mask=0;
    if(anchor) support.flags|=D6O_KINEMATIC;
    OK(ext.add_body(world,&support,sizeof support));
    ball.id=2;ball.mass=1;ball.gyro=0;
    ball.inertia={.1f,.1f,.1f};
    if(contact) {
        // Same 0.01 initial overlap and mass/inertia as PGSContactMotionTest.
        floor.id=3;floor.mass=0;floor.inertia={0,0,0};
        floor.shape=D6O_BOX;floor.dimensions={10,.5f,10};floor.pose.p.y=-.5f;
        floor.friction=1;floor.restitution=0;floor.group=floor.mask=1;
        if(kind==Platform) floor.flags|=D6O_KINEMATIC;
        OK(ext.add_body(world,&floor,sizeof floor));
        ball.group=ball.mask=1;
        ball.shape=D6O_SPHERE;ball.dimensions={.5f,0,0};
        ball.pose.p.y=.49f;ball.linear.y=-1;ball.friction=.5f;ball.restitution=0;
        if(kind==Sliding||kind==AnisoSlide) ball.linear.x=4;
        if(kind==AnisoSlide) {
            ball.flags|=D6O_SLIDING_ANISO;
            ball.anisotropy={.5f,1,1};
        }
        if(kind==Spin || kind==AnisoRoll) {
            // Positive combined rolling friction opens native spinning rows.
            // Sliding is zero to isolate the angular impulse.
            ball.friction=0;ball.rolling=.05f;ball.spinning=.04f;
            ball.angular={2,3,2};
            if(kind==AnisoRoll) {
                ball.flags|=D6O_ROLLING_ANISO;
                ball.anisotropy={0,1,0};
            }
        }
    }
    if(gyro) {
        ball.inertia={2,3,7};ball.angular={1,4,-2};
        ball.gyro=kind==BodyGyro?8:kind==WorldGyro?4:kind==ExplicitGyro?2:0;
    }
    OK(ext.add_body(world,&ball,sizeof ball));
    joint.kind=D6O_D6;joint.id=9;joint.bodies[0]=support.id;joint.bodies[1]=ball.id;
    joint.options=D6O_SNAPSHOT;
    joint.desc.axis[anchor?0:2].motion=D6_LOCKED;
    OK(ext.add_joint(world,&joint,sizeof joint));
    if(anchor) target(support.id,support.pose);
    if(kind==Platform) target(floor.id,floor.pose);
    if(belt) {
        D6OConveyor c{};
        c.version=D6X_ABI_V2;c.size=sizeof c;
        c.bodies[0]=ball.id;c.bodies[1]=floor.id;
        c.tangent[0]={1,0,0};c.tangent[1]={0,0,1};
        c.motion[0]=(kind==Belt?.25f:-.25f);
        OK(ext.conveyor(world,&c,sizeof c));
    }
    const D6OStep step{D6X_ABI_V2,sizeof(D6OStep),dt,dt,1,0};
    D6OStats stats{};
    const auto rc=ext.step(world,&step,sizeof step,&stats,sizeof stats);
    if(rejected) {
        CHECK(rc==D6_SOURCE_REJECTED || rc==D6_INVALID);
        char message[512]={};
        OK(ext.last_error(world,message,sizeof message));
        CHECK(message[0]);
        std::printf("REJECT %s code=%d %s\n",label,int(rc),message);
        ++denied;
        closeWorld();
        return {};
    }
    OK(rc);
    CHECK(stats.requested==1 && stats.completed==1 && stats.position_phases==1 && stats.velocity_phases==1);
    D6OResult r{};
    OK(ext.result(world,joint.id,&r,sizeof r));
    CHECK(r.rows_valid && r.count==1 && r.snapshot_valid && r.snapshot_substep==1);
    const auto s=state(ball.id);
    if(contact) {
        CHECK(stats.manifolds>=1 && stats.contacts>=1);
        CHECK(s.pose.p.y>ball.pose.p.y && near(s.linear.y,0));
    } else CHECK(!stats.contacts);
    if(anchor || kind==Platform) {
        const auto moving=state(anchor?support.id:floor.id);
        CHECK(moving.inverse_mass==0 && near(moving.linear.x,.25f) && near(moving.pose.p.x,dt*.25f));
        CHECK(s.linear.x>0);
        if(anchor) CHECK(near(s.linear.x,.25f) && std::fabs(r.diag[0].velocity_impulse)>0);
    }
    if(belt) {
        // Contact point velocity for a sphere on a horizontal floor.
        const float vx=s.linear.x+.5f*s.angular.z;
        CHECK(near(vx,kind==Belt?.25f:-.25f));
    }
    if(kind==Sliding || kind==AnisoSlide) CHECK(s.linear.x>0 && s.linear.x<4);
    if(kind==Spin || kind==AnisoRoll) CHECK(s.angular.y>0 && s.angular.y<3);
    if(kind==Spin) CHECK(s.angular.z>0 && s.angular.z<2);
    if(gyro) {
        const bool changed=!near(s.angular.x,1) || !near(s.angular.y,4) || !near(s.angular.z,-2);
        CHECK(changed==(kind!=NoGyro));
    }
    std::printf("ACCEPT %s contacts=%u v=(%.8g,%.8g,%.8g) omega=(%.8g,%.8g,%.8g)\n",
                label,stats.contacts,s.linear.x,s.linear.y,s.linear.z,s.angular.x,s.angular.y,s.angular.z);
    ++approved;
    closeWorld();
    return s;
}
void exercise() {
    trial("cold contact",Impact);
    trial("cold contact without permission",Impact,D6O_CONTACTS);
    trial("contact without restart",Impact,D6O_RESTART);
    trial("kinematic anchor",MovingAnchor);
    trial("kinematic anchor without permission",MovingAnchor,D6O_KINEMATIC_ANCHORS);
    trial("kinematic platform",Platform);
    trial("platform without permission",Platform,D6O_KINEMATIC_CONTACTS);
    const auto forward=trial("belt +X",Belt);
    const auto backward=trial("belt -X",BackwardBelt);
    CHECK(forward.linear.x>0 && near(forward.linear.x,-backward.linear.x));
    trial("belt without motion permission",Belt,D6O_CONTACT_MOTION);
    trial("belt without cached directions",Belt,0,true);
    const auto iso=trial("isotropic slide",Sliding);
    const auto slide=trial("anisotropic slide",AnisoSlide);
    CHECK(slide.linear.x>iso.linear.x+.01f);
    trial("sliding anisotropy without permission",AnisoSlide,D6O_ANISOTROPIC);
    const auto spin=trial("rolling and spinning",Spin);
    trial("torque friction without permission",Spin,D6O_TORSION);
    const auto roll=trial("anisotropic rolling",AnisoRoll);
    CHECK(roll.angular.z>spin.angular.z+.01f && near(roll.angular.z,2));
    trial("rolling anisotropy without permission",AnisoRoll,D6O_ANISOTROPIC_ROLLING);
    trial("gyro disabled",NoGyro);
    trial("gyro implicit-body",BodyGyro);
    trial("gyro implicit-world",WorldGyro);
    trial("gyro explicit",ExplicitGyro);
    CHECK(approved==13 && denied==9);
}
}

int main(int argc,char** argv) {
    if(argc!=2) return 2;
    D6XHandle module=0;
    try {
        OK(d6x_query(D6X_ABI_V2,sizeof api,&api));
        OK(api.open(argv[1],uint32_t(std::strlen(argv[1])),&module));
        OK(api.acquire(module,D6X_ADVANCED,&session));
        OK(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof ext,&ext));
        exercise();
        OK(api.release(session));
        session=0;
        OK(api.close(module));
        std::printf("PASS independent motion scenarios accepted=%u rejected=%u\n",approved,denied);
        return 0;
    } catch(const std::exception& e) {
        char reason[512]={};
        if(world && ext.last_error) ext.last_error(world,reason,sizeof reason);
        std::fprintf(stderr,"FAIL %s %s %s\n",label,e.what(),reason);
        if(world) ext.destroy(world);
        if(session) api.release(session);
        if(module) api.close(module);
        return 1;
    }
}
