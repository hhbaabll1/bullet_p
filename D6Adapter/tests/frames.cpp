#include "capture.hpp"
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>

#define CHECK(e) do { if (!(e)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#e); } } while(0)
namespace {
using namespace d6;
const btScalar dt=btScalar(1)/128;
struct Scene {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatch{&cfg};
    btDbvtBroadphase broad;
    btSphereShape sphere{btScalar(.1)};
    btRigidBody a{0,nullptr,&sphere}, b{1,nullptr,&sphere,btVector3(1,1,1)};
    btPhysXTgsDynamicsWorld w{&dispatch,&broad,&cfg};
    Scene() {
        w.setGravity(btVector3(0,0,0));
        b.setActivationState(DISABLE_DEACTIVATION);
        w.addRigidBody(&a,1,0); w.addRigidBody(&b,1,0);
    }
    void step() {
        int result=w.stepSimulation(dt,0);
        if (!w.getTgsStatus().isOk()) std::fprintf(stderr,"host %s\n",w.getTgsStatus().m_message);
        CHECK(result==1 && w.getTgsStatus().isOk());
    }
};
bool near(float a,float b) { return std::fabs(a-b)<2e-5f; }
bool near(D6Vec3 a,float x,float y,float z) { return near(a.x,x)&&near(a.y,y)&&near(a.z,z); }
D6Pose place(float x,float y,float z,float yaw=0) {
    return {{x,y,z},{0,0,std::sin(yaw*.5f),std::cos(yaw*.5f)}};
}
D6Pose frame(const Joint& j,unsigned i,FrameSpace f) {
    D6Pose v;
    CHECK(j.frame(i,f,v)==D6_OK);
    return v;
}
void frames(const Session& s,Backend b,std::FILE* out) {
    Scene c;
    const float h=1.57079632679f;
    c.a.setCenterOfMassPose(btVector3(3,-2,1),btQuaternion(btVector3(0,0,1),h));
    c.b.setCenterOfMassPose(btVector3(2,-1,0),btQuaternion::getIdentity());
    Parameters p;
    CHECK(Parameters::defaults(s,p)==D6_OK);
    CHECK(p.setFrame(0,FrameSpace::Actor,place(1,0,0))==D6_OK);
    CHECK(p.setFrame(1,FrameSpace::World,place(2,-1,1,2*h))==D6_OK);
    CHECK(p.setMotion(Axis::X,Motion::Locked)==D6_OK);
    Joint j;
    CHECK(j.create(s,c.w,101,{&c.a,place(1,0,0,h)},{&c.b,place(.25f,0,0,h)},p,b)==D6_OK);
    CHECK(j.parameters(p)==D6_OK && p.space[1]==FrameSpace::Actor);
    const auto a=frame(j,0,FrameSpace::World);
    CHECK(near(a.p,2,-1,1) && near(a.q.z,1));
    CHECK(near(frame(j,0,FrameSpace::Com).p,1,1,0));
    CHECK(near(frame(j,1,FrameSpace::Actor).p,0,.25f,1));
    CHECK(near(frame(j,1,FrameSpace::Com).p,0,0,1));
    c.b.setCenterOfMassPose(btVector3(2,-.75,0),btQuaternion::getIdentity());
    CHECK(near(frame(j,1,FrameSpace::World).p,2,-.75f,1));
    CHECK(j.update(p)==D6_OK);
    D6InputV1 x; D6BatchV1 y;
    CHECK(j.lastPrepared(x,y)==D6_NO_SAMPLE);
    CHECK(c.w.stepSimulation(0,0)==0 && j.lastPrepared(x,y)==D6_NO_SAMPLE);
    c.step();
    CHECK(j.lastPrepared(x,y)==D6_OK && y.count==1);
    CHECK(writePair(out,b,"frame",0,x,y));
    CHECK(near(x.body[0].p,3,-2,1) && near(x.desc.frame[0].p,1,1,0));
    CHECK(near(y.anchor[0],2,-1,1) && near(y.anchor[1],2,-.75f,1));
    CHECK(near(y.body0_world_offset,-1,1.25f,0));
    CHECK(near(y.rows[0].geometric_error,0));
    btPhysX1DConstraint rows[D6PREP_MAX_ROWS];
    btPhysXConstraintInvMassScale m;
    btVector3 o,sa,sb;
    x.body[1].p.x+=.125f;
    CHECK(BulletAdapter(s).prepare(x,rows,D6PREP_MAX_ROWS,m,o,sa,sb,y)==D6_OK);
    CHECK(near(sa.x(),2) && near(sa.y(),-.75f) && near(sb.x(),2.125f) && near(y.anchor[0].y,-1));
    CHECK(c.w.getConstraintLifecycle().notifyComShift(c.b,btTransform(btQuaternion::getIdentity(),
                                                        btVector3(.5,0,0))).isOk());
    CHECK(near(frame(j,1,FrameSpace::Com).p,.5f,.25f,1));
    CHECK(near(frame(j,1,FrameSpace::World).p,2.5f,-.5f,1));
    CHECK(j.parameters(p)==D6_OK && p.setFrame(1,FrameSpace::Com,place(0,0,1))==D6_OK);
    CHECK(j.update(p)==D6_OK);
    CHECK(c.w.getConstraintLifecycle().notifyComShift(c.b,btTransform::getIdentity()).isOk());
    CHECK(near(frame(j,1,FrameSpace::Com).p,0,0,1));
    CHECK(c.w.stepSimulation(3*dt,3,dt)==3 && c.w.getTgsStatus().isOk());
    JointInfo info;
    CHECK(j.info(info)==D6_OK && info.prepareCalls==4);
    CHECK(j.lastPrepared(x,y)==D6_OK && writePair(out,b,"frame",1,x,y));
    CHECK(j.destroy()==D6_OK);
    for (unsigned i=0;i<2;++i) {
        CHECK(Parameters::defaults(s,p)==D6_OK);
        CHECK(p.setFrame(i,FrameSpace::World,place(5,7,9))==D6_OK);
        CHECK(p.setMotion(Axis::Z,Motion::Locked)==D6_OK);
        c.b.setCenterOfMassPose(btVector3(5,7,9),btQuaternion::getIdentity());
        CHECK(j.create(s,c.w,102,i?&c.b:nullptr,i?nullptr:&c.b,p,b)==D6_OK);
        c.b.setCenterOfMassPose(btVector3(4,5,6),btQuaternion::getIdentity());
        CHECK(c.w.getConstraintLifecycle().notifyOriginShift(btVector3(1,2,3)).isOk());
        CHECK(near(frame(j,i,FrameSpace::World).p,4,5,6));
        CHECK(near(frame(j,1-i,FrameSpace::World).p,4,5,6));
        c.step();
        CHECK(j.lastPrepared(x,y)==D6_OK && near(x.body[i].p,0,0,0));
        CHECK(writePair(out,b,"frame",2+i,x,y));
        CHECK(near(y.anchor[0],4,5,6) && near(y.anchor[1],4,5,6));
        CHECK(j.destroy()==D6_OK);
    }
}

void continuity(const Session& s,Backend b,int direction,std::FILE* out) {
    Scene c;
    Parameters p;
    CHECK(Parameters::defaults(s,p)==D6_OK);
    p.desc.extended_limits=1;
    CHECK(p.setMotion(Axis::Twist,Motion::Limited)==D6_OK);
    CHECK(p.setTwistLimit(-6,6,D6Limit{})==D6_OK);
    const btVector3 axis(1,0,0),zero(0,0,0);
    const float rad=direction*3.14159265359f/180.f;
    auto angle=[&](float deg){return btQuaternion(axis,deg*rad);};
    c.b.setCenterOfMassPose(zero,angle(170));
    Joint j;
    CHECK(j.create(s,c.w,105,nullptr,&c.b,p,b)==D6_OK);
    D6InputV1 x; D6BatchV1 y;
    auto verify=[&](float deg) {
        CHECK(y.count==2 && y.rows[0].kind==D6_ROW_ANGULAR_LOWER && y.rows[1].kind==D6_ROW_ANGULAR_UPPER);
        CHECK(near(y.rows[0].geometric_error,6+deg*rad) && near(y.rows[1].geometric_error,6-deg*rad));
    };
    unsigned ordinal=0;
    const auto step=[&](float deg) {
        c.step();
        CHECK(j.lastPrepared(x,y)==D6_OK); verify(deg);
        JointInfo sample;
        CHECK(j.info(sample)==D6_OK && sample.prepareCalls==ordinal+1);
        const char* group=direction>0?(b==Backend::PGS?"posFromP":"posFromT"):(b==Backend::PGS?"negFromP":"negFromT");
        CHECK(writePair(out,sample.backend,group,ordinal++,x,y));
    };
    step(170);
    c.b.setCenterOfMassPose(zero,angle(5));
    CHECK(j.preview(x,y)==D6_OK); verify(5);
    c.b.setCenterOfMassPose(zero,-angle(190));
    const auto next=b==Backend::TGS?Backend::PGS:Backend::TGS;
    JointInfo old,now;
    CHECK(j.info(old)==D6_OK && old.prepareCalls==1);
    Parameters bad=p;
    bad.desc.angular_locked=1;
    CHECK(j.update(bad,next)!=D6_OK);
    bad=p; bad.desc.preprocessing=D6_PRE_SORT;
    CHECK(j.update(bad,next)==D6_UNSUPPORTED);
    CHECK(j.update(p,Backend(99))==D6_INVALID);
    CHECK(j.info(now)==D6_OK && old.revision==now.revision && now.backend==b);
    CHECK(j.lastPrepared(x,y)==D6_OK); verify(170);
    CHECK(j.setBackend(next)==D6_OK && j.lastPrepared(x,y)==D6_NO_SAMPLE);
    step(190);
    CHECK(x.body[1].q.w<0 && direction*x.body[1].q.x>0);
    c.b.setCenterOfMassTransform(btTransform(angle(270),zero));
    step(270);
    c.b.setCenterOfMassTransform(btTransform(angle(310),zero));
    step(310);
    D6Quat invalid={0,0,0,0};
    CHECK(j.resetContinuity(&invalid)==D6_INVALID);
    CHECK(j.preview(x,y)==D6_OK); verify(310);
    const D6Quat seed={0,0,0,1};
    CHECK(j.resetContinuity(&seed)==D6_OK);
    CHECK(j.preview(x,y)==D6_OK); verify(-50);
    c.b.setCenterOfMassPose(zero,angle(310));
    CHECK(j.resetContinuity()==D6_OK);
    step(310);
    p.desc.extended_limits=p.desc.limits_are_forces=0;
    CHECK(j.update(p,b)==D6_OK);
    CHECK(j.resetContinuity(&seed)==D6_INVALID);
    c.b.setCenterOfMassPose(zero,angle(310));
    step(-50);
    CHECK(j.info(now)==D6_OK && now.prepareCalls==6 && now.backend==b &&
        !(now.hostFlags&(BT_PX_ENABLE_EXTENDED_LIMITS|BT_PX_DRIVE_LIMITS_ARE_FORCES)));
}

struct Drop {
    std::unique_ptr<Joint> owner{new Joint};
    D6Status busy=D6_INTERNAL;
    static void tick(btDynamicsWorld* base,btScalar) {
        auto* drop=static_cast<Drop*>(base->getWorldUserInfo());
        drop->owner.reset();
        drop->busy=Joint::collectRetired(*static_cast<btPhysXTgsDynamicsWorld*>(base));
    }
};
void retire(const Session& s,Backend b) {
    Scene c;
    Drop d;
    Parameters p;
    CHECK(Parameters::defaults(s,p)==D6_OK);
    CHECK(d.owner->create(s,c.w,107,nullptr,&c.b,p,b)==D6_OK);
    c.w.setInternalTickCallback(Drop::tick,&d,true);
    c.step();
    c.w.setInternalTickCallback(nullptr,nullptr,true);
    CHECK(!d.owner && d.busy==D6_BUSY);
    CHECK(Joint::collectRetired(c.w)==D6_OK && !c.w.getNumConstraints());
    c.step();
}
}
int main(int argc,char** argv) try {
    Module m; Session s; Capabilities caps;
    CHECK((argc==2 || argc==3) && m.open(argv[1])==D6_OK && m.acquire(s)==D6_OK);
    struct Close { void operator()(std::FILE* f) const { std::fclose(f); } };
    std::unique_ptr<std::FILE,Close> out(argc==3 ? std::fopen(argv[2],"wbx") : nullptr);
    if (argc==3) CHECK(out && std::fwrite("D6PAIR01",1,8,out.get())==8);
    CHECK(capabilities(Session{},caps)==D6_NOT_LOADED && capabilities(s,caps)==D6_OK);
    CHECK(caps.axisCount==6 && caps.driveCount==8 && caps.sourceBytes==4 && caps.hostBytes==sizeof(btScalar));
    CHECK(caps.maxRows==20 && caps.pgs && caps.tgs && caps.world && caps.links);
    for (auto b:{Backend::PGS,Backend::TGS}) {
        frames(s,b,out.get());
        continuity(s,b,1,out.get()); continuity(s,b,-1,out.get());
        retire(s,b);
    }
    if (out) CHECK(std::fclose(out.release())==0);
    s.reset();
    CHECK(m.close()==D6_OK);
    std::puts("frames PGS/TGS static, world A/B, actor, COM shift, origin, projections, substeps, signed +/-310, retired handles pass");
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
