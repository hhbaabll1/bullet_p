#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>

namespace {
using H=D6XHandle;
#define CHECK(x) do{if(!(x)) throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define RC(x,code) do{const D6Status rc0=(x);if(rc0!=(code)) throw std::runtime_error(std::string(#x)+" returned "+std::to_string(rc0)+" line "+std::to_string(__LINE__));}while(0)
D6XApiV2 api{};
D6XHostV2 host{};
H session=0,module=0;
const btVector3 zero(0,0,0),unit(1,1,1);
const double dt=1./128;
const D6XStepV2 step={D6X_ABI_V2,sizeof(D6XStepV2),1,0,dt};
void near(double a,double b){CHECK(std::abs(a-b)<3e-6);}
D6XJointV2 drive(H body,uint32_t b) {
    D6InputV1 base{};
    RC(api.defaults(session,&base,sizeof(base)),D6_OK);
    D6XJointV2 d{};
    d.version=D6X_ABI_V2;d.size=sizeof(d);d.id=(UINT64_C(1)<<40)+31;d.backend=b;
    d.bodies[1]=body;
    d.actor_in_com[0]=d.actor_in_com[1]=d6::identityPose();
    d.frame_space[0]=D6X_FRAME_WORLD;d.frame_space[1]=D6X_FRAME_COM;
    d.desc=base.desc;
    d.desc.limits_are_forces=1;
    d.desc.axis[0].drive={0,128,8,0,1};
    d.desc.axis[0].target_velocity=8;
    return d;
}
struct Scene {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    btSphereShape shape{.1f};
    btRigidBody a{1,nullptr,&shape,unit},b{1,nullptr,&shape,unit},c{1,nullptr,&shape,unit};
    btPoint2PointConstraint point{a,b,zero,zero};
    btPhysXFixedConstraint fixed{a,c,btTransform::getIdentity(),btTransform::getIdentity()};
    btJointFeedback feedback{};
    d6x::World w{&dispatcher,&broad,&cfg};
    H world=0,body=0;
    bool hasB=false,hasC=false;
    Scene(){
        RC(w.bind(world),D6_OK);
        RC(w.enablePgsCache(),D6_OK);
        w.setGravity(zero);
        w.setTgsIterations(2,1);
        auto& si=w.getSolverInfo();
        si.m_numIterations=3;
        si.m_solverMode|=SOLVER_USE_WARMSTARTING;
        si.m_solverMode&=~SOLVER_RANDMIZE_ORDER;
        si.m_warmstartingFactor=1;
        for(auto* p:{&a,&b,&c}) p->setActivationState(DISABLE_DEACTIVATION);
        w.addRigidBody(&a,1,0);
        RC(w.track(a,body),D6_OK);
    }
    void connect(bool p,bool f) {
        if(p) {
            w.addRigidBody(&b,1,0);
            point.enableFeedback(true);
            point.setJointFeedback(&feedback);
            RC(d6::addBulletPGS(w,point,true),D6_OK);
            hasB=true;
        }
        if(f) {
            w.addRigidBody(&c,1,0);
            RC(d6::addPhysXTGS(w,fixed,true),D6_OK);
            hasC=true;
        }
    }
    ~Scene(){
        if(hasB) w.removeConstraint(&point);
        if(hasC) w.removeConstraint(&fixed);
        for(auto* p:{&a,&b,&c}) if(p->isInWorld()) w.removeRigidBody(p);
    }
};
struct Callback {
    H world=0,joint=0;
    int count=0;
    bool ok=true;
    static void tick(btDynamicsWorld* w,btScalar){
        auto& s=*static_cast<Callback*>(w->getWorldUserInfo());
        ++s.count;
        s.ok &= host.destroy(s.world,s.joint)==D6_BUSY &&
                host.step(s.world,&step,sizeof(step))==D6_BUSY && api.release(session)==D6_BUSY;
    }
};
void testRoute(uint32_t route) {
    const bool tgs=route==D6X_ROUTE_2||route==D6X_ROUTE_3B;
    const bool point=route!=D6X_ROUTE_2,fixed=route!=D6X_ROUTE_1;
    D6XRequestV2 req{D6X_ABI_V2,sizeof(req),route,sizeof(btScalar),D6X_HOST|D6X_FEEDBACK,{0,0}};
    D6XCapabilitiesV2 caps{};
    RC(api.capabilities(session,&req,sizeof(req),&caps,sizeof(caps)),D6_OK);
    CHECK(caps.backend==uint32_t(tgs?D6X_TGS:D6X_PGS) && caps.host_scalar_bytes==sizeof(btScalar));
    CHECK(bool(caps.available&D6X_SNAPSHOT)==!tgs);
    CHECK(bool(caps.available&D6X_SI_WARM)==!fixed);
    const auto saved=caps;
    req.host_scalar_bytes=sizeof(btScalar)==4?8:4;
    CHECK(api.capabilities(session,&req,sizeof(req),&caps,sizeof(caps))!=D6_OK);
    CHECK(!std::memcmp(&saved,&caps,sizeof(caps)));
    req.host_scalar_bytes=sizeof(btScalar);
    req.required=D6X_TGS_WARM;
    RC(api.capabilities(session,&req,sizeof(req),&caps,sizeof(caps)),D6_UNSUPPORTED);
    Scene s;
    H w=s.world,j=0,x=0;
    auto d=drive(s.body,tgs?D6X_TGS:D6X_PGS);
    RC(host.create(session,w,&d,sizeof(d),&j),D6_OK);
    RC(host.create(session,w,&d,sizeof(d),&x),d6::D6_DUPLICATE_ID);
    CHECK(x==0 && j!=0 && s.w.getNumConstraints()==1);
    RC(s.w.unbind(),D6_BUSY);
    RC(s.w.untrack(s.body),D6_BUSY);
    RC(api.release(session),D6_BUSY);
    RC(api.close(module),D6_BUSY);
    auto* owner=s.w.getConstraint(0);
    CHECK(&owner->getRigidBodyB()==&s.a && owner->getConstraintType()==PHYSX_D6_CONSTRAINT_TYPE);
    CHECK(s.w.getConstraintBackend(owner)==(tgs?BT_CONSTRAINT_BACKEND_PHYSX_TGS:BT_CONSTRAINT_BACKEND_BULLET));
    s.connect(point,fixed);
    D6BatchV1 raw{};
    raw.count=91;
    RC(host.rows(w,j,D6X_LAST_BATCH,&raw,sizeof(raw),20),d6::D6_NO_SAMPLE);
    RC(host.rows(w,j,D6X_PREVIEW,&raw,sizeof(raw),0),D6_CAPACITY);
    RC(host.rows(w,j,D6X_PREVIEW,&raw,sizeof(raw),21),D6_CAPACITY);
    RC(host.rows(w,j,D6X_PREVIEW,&raw,sizeof(raw)-1,20),D6_BUFFER_SIZE);
    CHECK(raw.count==91);
    RC(host.rows(w,j,D6X_PREVIEW,&raw,sizeof(raw),1),D6_OK);
    CHECK(raw.count==1 && raw.rows[0].kind==D6_ROW_DRIVE && raw.rows[0].axis==0);
    Callback callback{w,j};
    s.w.setInternalTickCallback(Callback::tick,&callback,true);
    D6XJointInfoV2 info{};
    for(unsigned frame=1;frame<=2;++frame) {
        const double a=s.a.getLinearVelocity().x(),b=s.b.getLinearVelocity().x(),c=s.c.getLinearVelocity().x();
        s.a.applyCentralForce(btVector3(1,0,0));
        if(point)s.b.applyCentralForce(btVector3(-2,0,0));
        if(fixed)s.c.applyCentralForce(btVector3(-5,0,0));
        RC(host.step(w,&step,sizeof(step)),D6_OK);
        CHECK(s.w.getTgsPreparedRowCount()==int(6*fixed+tgs));
        CHECK(s.w.getBulletPreparedJointRowCount()==(fixed?3*int(point)+int(!tgs):0));
        CHECK(s.w.getInterleavedIterationCount()==(point&&fixed?3:0));
        RC(host.rows(w,j,D6X_LAST_BATCH,&raw,sizeof(raw),1),D6_OK);
        CHECK(raw.count==1 && raw.rows[0].kind==D6_ROW_DRIVE && raw.rows[0].axis==0);
        RC(host.info(w,j,&info,sizeof(info)),D6_OK);
        CHECK(info.version==D6X_ABI_V2 && info.size==sizeof(info) && info.id==d.id && info.backend==d.backend);
        CHECK(info.prepare_calls==frame && info.feedback_valid && info.batch_valid && info.cache_info_valid);
        CHECK(info.captured==unsigned(!fixed) && info.seeded==unsigned(!fixed && frame==2));
        const double motor=info.force[1][0]*dt;
        const double jb=point?s.feedback.m_appliedForceBodyB.x()*dt:0;
        const double jc=fixed?s.fixed.getPhysXTgsFeedback().m_forceB.x()*dt:0;
        near(motor,8*dt); near(info.force[0][0]*dt,-motor);
        CHECK((!point||std::abs(jb)>1e-6) && (!fixed||std::abs(jc)>1e-6));
        near(s.a.getLinearVelocity().x()-a,motor-jb-jc+dt);
        near(s.b.getLinearVelocity().x()-b,jb-(point?2*dt:0));
        near(s.c.getLinearVelocity().x()-c,jc-(fixed?5*dt:0));
        D6PolicyPlanV1 plan{};
        RC(host.plan(w,j,&plan,sizeof(plan)),D6_OK);
        CHECK(plan.active.count==1 && plan.source.count==1 && !plan.origin[0]);
        D6CacheV1 cache{};
        const D6Status no=d6::D6_NO_SAMPLE;
        RC(host.impulses(w,j,D6X_READ_SNAPSHOT,&cache,sizeof(cache)),tgs?no:D6Status(D6_OK));
        if(!tgs) near(cache.velocity[0],-motor);
        RC(host.impulses(w,j,D6X_READ_REUSABLE,&cache,sizeof(cache)),fixed?no:D6Status(D6_OK));
        std::printf("route %u frame %u motor %.10g p2p %.10g fixed %.10g seeded %u snapshot %d reusable %d\n",
                    route,frame,motor,jb,jc,info.seeded,!tgs,!fixed);
    }
    CHECK(callback.ok && callback.count==2);
    s.w.setInternalTickCallback(nullptr,nullptr,true);
    RC(host.destroy(w,j),D6_OK);
    RC(host.destroy(w,j),D6X_STALE);
    RC(host.info(w,j,&info,sizeof(info)),D6X_STALE);
    RC(s.w.untrack(s.body),D6_OK);
    RC(s.w.unbind(),D6_OK);
    RC(host.step(w,&step,sizeof(step)),D6X_STALE);
}
void testLifetime(){
    H oldWorld=0,j=0;
    Scene other;
    {
        Scene s; H w=s.world,spare=0;
        oldWorld=w;
        auto p=drive(s.body,D6X_PGS);
        RC(s.w.bind(spare),D6_BUSY);RC(s.w.track(s.a,spare),D6_BUSY);
        RC(s.w.track(s.b,spare),D6_INVALID); CHECK(spare==0);
        RC(host.create(module,w,&p,sizeof(p),&j),D6X_STALE);
        RC(host.create(session,other.world,&p,sizeof(p),&j),D6X_STALE);
        RC(host.create(session,w,&p,sizeof(p)-1,&j),D6_BUFFER_SIZE);
        p.version=0;RC(host.create(session,w,&p,sizeof(p),&j),D6_ABI_MISMATCH);p.version=D6X_ABI_V2;
        p.reserved=1;RC(host.create(session,w,&p,sizeof(p),&j),D6_INVALID);p.reserved=0;
        p.frame_space[0]=3;RC(host.create(session,w,&p,sizeof(p),&j),D6_INVALID);p.frame_space[0]=D6X_FRAME_WORLD;
        CHECK(!j && !s.w.getNumConstraints());
        RC(host.create(session,w,&p,sizeof(p),&j),D6_OK);
        RC(host.destroy(other.world,j),D6X_STALE);
        D6Status wrong=D6_OK;
        std::thread foreign([&](){ wrong=host.destroy(w,j); }); foreign.join();
        CHECK(wrong==D6X_STALE);
        const auto original=p;
        D6XJointInfoV2 info{};
        RC(host.info(w,j,&info,sizeof(info)),D6_OK);
        const auto originalRevision=info.revision;
        p.backend=99;
        RC(host.update(w,j,&p,sizeof(p)),D6_INVALID);
        p=original;p.desc.axis[0].motion=99;
        CHECK(host.update(w,j,&p,sizeof(p))!=D6_OK);
        RC(host.info(w,j,&info,sizeof(info)),D6_OK);
        CHECK(info.revision==originalRevision && info.backend==D6X_PGS);
        p=original;p.desc.axis[0].target_velocity=-8;
        RC(host.update(w,j,&p,sizeof(p)),D6_OK);
        RC(host.reroute(w,j,D6X_TGS),D6_OK);
        RC(host.reroute(w,j,0),D6_INVALID);
        RC(host.get(w,j,&p,sizeof(p)),D6_OK);
        CHECK(p.backend==D6X_TGS && p.desc.axis[0].target_velocity==-8);
        D6Pose frame{};
        RC(host.frame(w,j,1,D6X_FRAME_COM,&frame,sizeof(frame)),D6_OK);
        near(frame.q.w,1);
        RC(host.frame(w,j,2,D6X_FRAME_COM,&frame,sizeof(frame)),D6_INVALID);
        RC(host.control(w,j,D6X_DISABLE),D6_OK);
        RC(host.control(w,j,D6X_ENABLE),D6_OK);
        RC(host.thresholds(w,j,100,100),D6_OK);
        RC(host.thresholds(w,j,-1,1),D6X_RANGE);
        RC(host.control(w,j,99),D6_INVALID);
        auto bad=step;
        bad.substeps=0;
        RC(host.step(w,&bad,sizeof(bad)),D6X_RANGE);
        bad.substeps=D6X_MAX_SUBSTEPS+1;
        RC(host.step(w,&bad,sizeof(bad)),D6X_RANGE);
        for(double t:{0.,-1.,std::numeric_limits<double>::quiet_NaN(),
                      std::numeric_limits<double>::min(),std::numeric_limits<double>::max()}) {
            bad=step;bad.dt=t;
            RC(host.step(w,&bad,sizeof(bad)),D6X_RANGE);
        }
        bad=step;bad.substeps=2;RC(host.step(w,&bad,sizeof(bad)),D6_OK);
        RC(host.info(w,j,&info,sizeof(info)),D6_OK);
        CHECK(info.prepare_calls==2 && info.feedback_valid);
        near(info.force[1][0],-8);
        H second=0;
        s.w.addRigidBody(&s.b,1,0);
        RC(s.w.track(s.b,second),D6_OK);
        RC(host.get(w,j,&p,sizeof(p)),D6_OK);
        p.bodies[1]=second;
        RC(host.update(w,j,&p,sizeof(p)),D6_INVALID);
        RC(host.rebind(w,j,&p,sizeof(p)),D6_OK);
        RC(s.w.untrack(s.body),D6_OK);
        s.w.removeRigidBody(&s.b);
        RC(host.info(w,j,&info,sizeof(info)),D6X_STALE);
        RC(host.create(session,w,&p,sizeof(p),&j),D6X_STALE);
        RC(s.w.unbind(),D6_OK);
        RC(s.w.bind(s.world),D6_OK);
        CHECK(w!=s.world);
        RC(host.step(w,&step,sizeof(step)),D6X_STALE);
        RC(s.w.track(s.a,s.body),D6_OK);
        p=drive(s.body,D6X_TGS);
        RC(host.create(session,s.world,&p,sizeof(p),&j),D6_OK);
        s.w.removeConstraint(s.w.getConstraint(0));
        RC(host.destroy(s.world,j),D6X_STALE);
        RC(host.create(session,s.world,&p,sizeof(p),&j),D6_OK);
        oldWorld=s.world;
    }
    RC(host.destroy(oldWorld,j),D6X_STALE);
    // Deliberately leave the joint alive. World destruction unregisters its
    // handles before the application-owned body and dispatcher are destroyed.
    {
        btDefaultCollisionConfiguration cfg;
        btCollisionDispatcher dispatcher(&cfg);
        btDbvtBroadphase broad;
        btSphereShape shape(.1f);
        btRigidBody a(1,nullptr,&shape,unit);
        d6x::World w(&dispatcher,&broad,&cfg);
        RC(w.bind(oldWorld),D6_OK);
        w.addRigidBody(&a,1,0);
        H token=0;
        RC(w.track(a,token),D6_OK);
        auto p=drive(token,D6X_PGS);
        RC(host.create(session,oldWorld,&p,sizeof(p),&j),D6_OK);
    }
    RC(host.destroy(oldWorld,j),D6X_STALE);
}
}
int main(int argc,char** argv) {
    try {
        CHECK(argc==2);
        RC(d6x_host_query(D6X_ABI_V2,sizeof(api),&api),D6_OK);
        CHECK(api.host_scalar_bytes==sizeof(btScalar));
        { Scene scope; RC(api.can_unload(),D6_BUSY); }
        RC(api.can_unload(),D6_OK);
        RC(api.open(argv[1],uint32_t(std::strlen(argv[1])),&module),D6_OK);
        RC(api.acquire(module,D6X_ADVANCED,&session),D6_OK);
        RC(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof(host)-1,&host),D6_BUFFER_SIZE);
        CHECK(!host.create);
        RC(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof(host),&host),D6_OK);
        CHECK(host.version==D6X_ABI_V2 && host.size==sizeof(host) && host.scalar_bytes==sizeof(btScalar));
        CHECK(host.joint_bytes==sizeof(D6XJointV2) && host.info_bytes==sizeof(D6XJointInfoV2));
        for(auto r:{D6X_ROUTE_1,D6X_ROUTE_2,D6X_ROUTE_3A,D6X_ROUTE_3B}) testRoute(r);
        testLifetime();
        RC(api.release(session),D6_OK);
        RC(api.close(module),D6_OK);
        RC(api.can_unload(),D6_OK);
        std::printf("PASS four host routes, lifetimes, admission, retry and stale handles (%u bytes)\n",
                    unsigned(sizeof(btScalar)));
        return 0;
    } catch(const std::exception& e) {
        std::fprintf(stderr,"%s\n",e.what());return 1;
    }
}
