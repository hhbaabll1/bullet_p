#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <dlfcn.h>
#include <cstdio>
#include <cfenv>

namespace {
using namespace d6;
#define CHECK(e) do { if (!(e)) { std::fprintf(stderr,"%s:%d: %s\n",__func__,__LINE__,#e); return false; } } while (0)
void (*arm)(const D6PrepApiV1*,unsigned,unsigned);
unsigned (*calls)();
const btScalar dt=btScalar(1)/128;

template<class W> struct Scene {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    btSphereShape shape{.1f};
    btRigidBody body{1,nullptr,&shape,btVector3(1,1,1)};
    W w{&dispatcher,&broad,&cfg};
    Scene() {
        w.setGravity(btVector3(0,0,0));
        body.setActivationState(DISABLE_DEACTIVATION);
        w.addRigidBody(&body,1,0);
    }
};

bool rejected(Joint& j,D6Status rc) {
    JointInfo info;
    D6InputV1 x={}; D6BatchV1 raw={};
    btPhysXTgsJointRows rows;
    raw.count=99;
    rows.m_rows.resize(2);
    CHECK(j.info(info)==D6_OK && info.lastStatus==rc && !info.feedbackValid);
    CHECK(!info.hasLastBatch && info.force.isZero() && info.torque.isZero());
    CHECK(j.lastPrepared(x,raw)==rc && raw.count==99);
    CHECK(j.lastRows(rows)==rc && rows.m_rows.size()==2);
    return true;
}

template<class W> bool exercise(const Session& s,Backend b,bool typed) {
    Scene<W> scene;
    auto& w=scene.w;
    auto* managed=dynamic_cast<World*>(static_cast<btPhysXTgsDynamicsWorld*>(&w));
    Joint j,other;
    Parameters free;
    CHECK(Parameters::defaults(s,free)==D6_OK);
    auto p=free;
    p.useExtendedLimits(true);
    CHECK(p.setDrive(Drive::X,{64,8,2,0,1})==D6_OK);
    p.desc.axis[0].target_position=.25f;
    arm(nullptr,0,0);
    CHECK((typed?j.createReferenced(s,*managed,12,nullptr,&scene.body,p,b):
                 j.create(s,w,12,nullptr,&scene.body,p,b))==D6_OK);
    CHECK(calls()==1 && w.getNumConstraints()==1);
    CHECK(other.create(s,w,12,nullptr,&scene.body,p,b)==D6_DUPLICATE_ID);
    arm(nullptr,0,0);
    CHECK(w.stepSimulation(0,0)==0 && calls()==0);
    CHECK(w.stepSimulation(3*dt,3,dt)==3 && calls()==3);
    JointInfo info;
    D6InputV1 x; D6BatchV1 raw;
    btPhysXTgsJointRows rows;
    for (int i=0;i<4;++i) {
        CHECK(j.lastPrepared(x,raw)==D6_OK && raw.count==1);
        CHECK(j.lastRows(rows)==D6_OK && rows.m_rows.size()==1);
        CHECK(j.info(info)==D6_OK && info.feedbackValid && !info.force.isZero());
    }
    CHECK(calls()==3 && info.prepareCalls==3);
    const auto rev=info.revision;
    for (int i=0;i<5;++i) {
        auto bad=p;
        switch(i) {
            case 0: bad.desc.preprocessing=D6_PRE_ORTHOGONAL; break;
            case 1: bad.desc.allow_pair_reduction=1; break;
            case 2: bad.desc.omit_zero_equalities=1; break;
            case 3: bad.desc.allow_small_spring=1; break;
            case 4: bad.desc.allow_small_scaled_response=1; break;
        }
        CHECK(j.update(bad)==D6_UNSUPPORTED && calls()==3);
    }
    const D6Status errors[]={D6_OK,D6_SOURCE_REJECTED,D6_UNSUPPORTED,D6_INVALID,D6_CAPACITY,D6_ABI_MISMATCH};
    for (unsigned i=1;i<6;++i) {
        arm(nullptr,1,i);
        CHECK(j.update(p)==errors[i] && calls()==1);
        CHECK(j.info(info)==D6_OK && info.revision==rev && info.feedbackValid);
        const auto t=scene.body.getCenterOfMassTransform();
        const auto v=scene.body.getLinearVelocity();
        arm(nullptr,1,i);
        CHECK(w.stepSimulation(dt,0)==-1 && calls()==1);
        CHECK(managed?managed->lastStatus()==errors[i]:!w.getTgsStatus().isOk());
        CHECK(rejected(j,errors[i]));
        CHECK(scene.body.getCenterOfMassTransform()==t && scene.body.getLinearVelocity()==v);
        arm(nullptr,0,0);
        CHECK(w.stepSimulation(dt,0)==1 && calls()==1);
        CHECK(j.info(info)==D6_OK && info.feedbackValid && info.lastStatus==D6_OK);
    }

    if (managed) {
        arm(nullptr,2,1);
        CHECK(w.stepSimulation(3*dt,3,dt)==-1 && calls()==2);
        CHECK(managed->lastStatus()==D6_SOURCE_REJECTED && rejected(j,D6_SOURCE_REJECTED));
        arm(nullptr,0,0);
        CHECK(w.stepSimulation(dt,0)==1 && calls()==1);
        CHECK(w.stepSimulation(-dt,0)==-1 && calls()==1);
        CHECK(managed->lastStatus()==D6_HOST_REJECTED && rejected(j,D6_HOST_REJECTED));
    }
    CHECK(j.update(free)==D6_OK);
    arm(nullptr,0,0);
    CHECK(w.stepSimulation(dt,0)==1 && calls()==1);
    CHECK(j.info(info)==D6_OK && info.feedbackValid && info.force.isZero() && info.torque.isZero());
    CHECK(j.lastPrepared(x,raw)==D6_OK && raw.count==0);
    CHECK(j.lastRows(rows)==D6_OK && !rows.m_rows.size() && calls()==1);
    if (typed) {
        CHECK(other.create(s,w,13,nullptr,&scene.body,p,b)==D6_OK);
        arm(nullptr,2,1);
        CHECK(w.stepSimulation(dt,0)==-1 && calls()==2 && managed->lastStatus()==D6_SOURCE_REJECTED);
        CHECK(rejected(j,D6_HOST_REJECTED) && rejected(other,D6_SOURCE_REJECTED));
        arm(nullptr,0,0);
        CHECK(w.stepSimulation(dt,0)==1 && calls()==2);
        CHECK(j.info(info)==D6_OK && info.feedbackValid);
        CHECK(other.destroy()==D6_OK);
    }
    w.removeRigidBody(&scene.body);
    CHECK(!j.alive() && !j.coordinate() && w.getNumConstraints()==0);
    std::printf("abi_calls backend=%s registration=%s managed=%d zeroStep=0 threeSteps=3 reads=0 zeroRows=1 faults=5 recovered=5\n",
                b==Backend::TGS?"TGS":"PGS",typed?"D6":"connector",managed!=nullptr);
    return true;
}

bool repeat(const Session& s,Backend b,bool typed) {
    Scene<World> scene;
    auto& w=scene.w;
    Joint j;
    Parameters p;
    CHECK(Parameters::defaults(s,p)==D6_OK);
    p.useExtendedLimits(true);
    CHECK(p.setMotion(Axis::X,Motion::Locked)==D6_OK);
    arm(nullptr,0,100);
    CHECK((typed?j.createReferenced(s,w,45,nullptr,&scene.body,p,b):
                 j.create(s,w,45,nullptr,&scene.body,p,b))==D6_OK);
    CHECK(calls()==1);
    CHECK(w.stepSimulation(3*dt,3,dt)==3);
    JointInfo info;
    CHECK(j.info(info)==D6_OK && info.prepareCalls==3 && calls()==1);
    D6InputV1 x; D6BatchV1 batch;
    CHECK(j.preview(x,batch)==D6_OK && batch.count==1 && calls()==1);
    btPhysXTgsJointRows rows;
    CHECK(j.lastRows(rows)==D6_OK && rows.m_rows.size()==1);
    auto* backing=&rows.m_rows[0];
    rows.m_rows[0].m_velocityTarget=10;
    rows.m_nativeFloatArithmetic=true;
    CHECK(j.lastRows(rows)==D6_OK && &rows.m_rows[0]==backing && !rows.m_nativeFloatArithmetic &&
          rows.m_rows[0].m_velocityTarget==0);
    const auto mode=std::fegetround();
    CHECK(std::fesetround(FE_DOWNWARD)==0);
    const auto rc=j.preview(x,batch);
    CHECK(std::fesetround(mode)==0);
    CHECK(rc==D6_OK && calls()==2);
    CHECK(j.preview(x,batch)==D6_OK && calls()==2);
    auto invalid=p;
    invalid.desc.allow_pair_reduction=1;
    CHECK(j.update(invalid)==D6_UNSUPPORTED && calls()==2);
    CHECK(j.preview(x,batch)==D6_OK && calls()==2);
    CHECK(p.setMassScale({1,1,2,1})==D6_OK);
    CHECK(j.update(p)==D6_OK && calls()==3 && j.lastPrepared(x,batch)==D6_NO_SAMPLE);
    CHECK(w.stepSimulation(dt,0)==1 && calls()==3);
    CHECK(j.lastPrepared(x,batch)==D6_OK && batch.mass_scale.linear1==2);
    auto moved=btTransform::getIdentity();
    moved.getOrigin().setX(btScalar(.125));
    scene.body.setCenterOfMassTransform(moved);
    CHECK(j.preview(x,batch)==D6_OK && calls()==4 && x.body[1].p.x==.125f);
    CHECK(j.lastPrepared(x,batch)==D6_OK && x.body[1].p.x==0);
    CHECK(w.stepSimulation(dt,0)==1 && calls()==5);
    CHECK(j.lastPrepared(x,batch)==D6_OK && x.body[1].p.x==.125f);
    CHECK(j.destroy()==D6_OK);
    return true;
}

bool test(const char* plugin,const char* proxy) {
    auto* lib=dlopen(plugin,RTLD_NOW|RTLD_LOCAL);
    auto* shim=dlopen(proxy,RTLD_NOW|RTLD_LOCAL);
    CHECK(lib && shim);
    auto query=reinterpret_cast<D6QueryFn>(dlsym(lib,D6PREP_ENTRY));
    arm=reinterpret_cast<decltype(arm)>(dlsym(shim,"d6test_arm"));
    calls=reinterpret_cast<decltype(calls)>(dlsym(shim,"d6test_calls"));
    D6PrepApiV1 api={};
    CHECK(arm && calls && query && query(D6PREP_ABI_V1,sizeof(api),&api)==D6_OK);
    arm(&api,0,0);
    Module module;
    Session s;
    CHECK(module.open(proxy)==D6_OK && module.acquire(s)==D6_OK && !s.repeatableRows());
    for (auto b:{Backend::PGS,Backend::TGS}) {
        CHECK(exercise<btPhysXTgsDynamicsWorld>(s,b,false));
        CHECK(exercise<World>(s,b,false));
        CHECK(exercise<World>(s,b,true));
    }
    s.reset();
    CHECK(module.close()==D6_OK);
    arm(&api,0,100);
    CHECK(module.open(proxy)==D6_OK && module.acquire(s)==D6_OK && s.repeatableRows());
    for (bool typed:{false,true}) for (auto b:{Backend::PGS,Backend::TGS})
        CHECK(repeat(s,b,typed));
    std::puts("PURE PASS routes=4 stale=0 capacity=stable");
    s.reset();
    CHECK(module.close()==D6_OK && dlclose(shim)==0 && dlclose(lib)==0);
    return true;
}
}
int main(int argc,char** argv) { return argc==3 && test(argv[1],argv[2])?0:1; }
