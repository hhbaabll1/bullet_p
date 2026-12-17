#include "three_balance.hpp"
#include <algorithm>
#include <cstring>

namespace three {
Observer observer{};
int context=-1,step=0;
Trial trial=Loaded;
bool trace=false;

static void target(d6::Parameters& p,bool twist,int sign,bool servo) {
    auto goal=d6::identityPose();
    if (twist) goal.q={.6f*sign,0,0,.8f};
    VERIFY(p.setTarget(goal,{servo?1.f:8.f*sign,0,0},{0,0,0})==D6_OK);
}
static Vel loads(bool twist,int sign) {
    Vel q={{1,-2,-5},{.5,-.5,-1}};
    if (trial==Unloaded || trial==Servo) q=Vel{};
    if (trial==NoB) q.v[1]=q.w[1]=0;
    if (trial==NoC) q.v[2]=q.w[2]=0;
    if (trial==Swap) { std::swap(q.v[1],q.v[2]); std::swap(q.w[1],q.w[2]); }
    for (int k=0;k<3;++k) {q.v[k]*=sign; q.w[k]*=twist?sign:0;}
    return q;
}
static std::vector<Sample> run(const d6::Session& session,const Config& cfg,Trial test) {
    trial=test; step=0;
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    Motion graphics[3];
    btRigidBody a(1,&graphics[0],&shape,unit),b(1,&graphics[1],&shape,unit),c(1,&graphics[2],&shape,unit);
    btRigidBody* bodies[]={&a,&b,&c};
    btJointFeedback feedback{};
    std::unique_ptr<btTypedConstraint> native(pgs::makeJoint(cfg.twist?pgs::Fixed:pgs::Point,a,b));
    native->enableFeedback(true);
    native->setJointFeedback(&feedback);
    const auto id=btTransform::getIdentity();
    btPhysXFixedConstraint fixed(a,c,id,id);
    Hooks hooks;
    d6::World w(&dispatcher,&broad,&config);
    w.setGravity(zero);
    w.setTgsIterations(8,2);
    w.setTgsNativeFloatArithmetic(cfg.nativeMath);
    w.setLatencyMotionStateInterpolation(false);
    w.getSolverInfo().m_numIterations=siBudget();
    for (auto* body:bodies) {
        body->setActivationState(DISABLE_DEACTIVATION);
        w.addRigidBody(body,1,0);
    }
    d6::Joint motor;
    d6::Parameters p;
    const bool continuous=test==Batch || test==Single;
    const bool servo=test==Servo || test==ServoLoad;
    VERIFY(d6::Parameters::defaults(session,p)==D6_OK);
    p.useForceLimits(true);
    VERIFY(p.setDrive(d6::Drive::X,{0,128,servo?512.f:16.f,0,1})==D6_OK);
    if (cfg.twist) {
        VERIFY(p.setAngularMode(D6_SWING_TWIST)==D6_OK);
        VERIFY(p.setDrive(d6::Drive::Twist,{1024,16,4,0,1})==D6_OK);
    }
    int sign=test==Negative?-1:1;
    target(p,cfg.twist,sign,servo);
    bool tgs=cfg.startTgs;
    const auto route=[&](){ return tgs?Backend::TGS:Backend::PGS; };
    for (int i=0;i<3;++i) {
        switch (cfg.reverse?2-i:i) {
            case 0: VERIFY((cfg.typed?motor.createReferenced(session,w,601,nullptr,&a,p,route()):
                                     motor.create(session,w,601,nullptr,&a,p,route()))==D6_OK); break;
            case 1: VERIFY(d6::addBulletPGS(w,*native,true)==D6_OK); break;
            case 2: VERIFY(d6::addPhysXTGS(w,fixed,true)==D6_OK); break;
        }
    }
    const auto owner=[&]() -> btTypedConstraint* {
        return cfg.typed?static_cast<btTypedConstraint*>(motor.coordinate()):w.getConstraintLifecycle().find(601);
    };
    auto* ext=owner();
    VERIFY(ext && &ext->getRigidBodyB()==&a && &native->getRigidBodyA()==&a && &fixed.getRigidBodyA()==&a);
    observer={{&a,&b,&c},ext,native.get(),{},true};
    hooks.handle=&motor; hooks.fixed=&fixed; hooks.feedback=&feedback;
    w.setInternalTickCallback(Hooks::pre,&hooks,true);
    w.setInternalTickCallback(Hooks::post,&hooks,false);
    JointInfo info;
    VERIFY(motor.info(info)==D6_OK && !info.prepareCalls);
    uint64_t revision=info.revision;
    const int stride=test==Batch?4:1;
    const int length=continuous?64:1;
    for (int i=0;i<length;i+=stride) {
        const auto before=readState(observer);
        if (i && !(i%16)) {
            tgs=!tgs;
            VERIFY(motor.setBackend(route())==D6_OK);
            ++revision;
            if (i==32) {
                sign=-1;
                target(p,cfg.twist,sign,false);
                VERIFY(motor.update(p)==D6_OK);
                ++revision;
            }
        }
        if (!(i%16)) {
            VERIFY(w.stepSimulation(0,1,dt)==0);
            VERIFY(motor.info(info)==D6_OK && info.prepareCalls==uint64_t(i) && !info.hasLastBatch && !info.feedbackValid);
            VERIFY(info.backend==route() && info.revision==revision && info.id==601);
            VERIFY(w.getNumConstraints()==3 && owner()==ext && hooks.samples.size()==size_t(i));
            sameState(before,readState(observer));
        }
        const auto load=loads(cfg.twist,sign);
        for (int k=0;k<3;++k) {
            bodies[k]->applyCentralForce(X*btScalar(load.v[k]));
            bodies[k]->applyTorque(X*btScalar(load.w[k]));
        }
        const size_t writes=graphics[0].x.size();
        hooks.tgs=tgs;
        VERIFY(w.stepSimulation(dt*stride,stride,dt)==stride && w.lastStatus()==D6_OK && w.getTgsStatus().isOk());
        VERIFY(hooks.ok && hooks.begins==unsigned(i+stride) && hooks.ends==hooks.begins);
        VERIFY(hooks.samples.size()==hooks.ends && observer.valid && !dispatcher.getNumManifolds());
        VERIFY(motor.info(info)==D6_OK && info.feedbackValid && !info.broken && info.lastStatus==D6_OK);
        VERIFY(info.id==601 && info.backend==route() && info.revision==revision && info.prepareCalls==hooks.ends);
        D6InputV1 in; D6BatchV1 batch;
        VERIFY(motor.lastPrepared(in,batch)==D6_OK && batch.count==unsigned(1+cfg.twist));
        int lin=0,ang=0;
        for (unsigned j=0;j<batch.count;++j) {
            lin+=batch.rows[j].kind==D6_ROW_DRIVE && batch.rows[j].axis==0;
            ang+=batch.rows[j].kind==D6_ROW_ANGULAR_DRIVE && batch.rows[j].axis==3;
        }
        VERIFY(lin==1 && ang==int(cfg.twist));
        for (int k=i;k<i+stride;++k) {
            step=k+1;
            const auto& s=hooks.samples[k];
            sameState(k?hooks.samples[k-1].end:before,s.start);
            inspect(cfg,s,load);
        }
        for (int k=0;k<3;++k) {
            VERIFY(graphics[k].x.size()==writes+stride);
            for (int j=0;j<stride;++j) {
                const auto& out=hooks.samples[i+j].end;
                NEAR(graphics[k].x[writes+j],out.x[k],2e-6);
                NEAR(graphics[k].angle[writes+j],out.angle[k],2e-6);
            }
        }
        const auto& last=hooks.samples.back();
        sameState(last.end,readState(observer));
        NEAR(info.forceB.x(),last.force.v[0],1e-6);
        NEAR(info.torqueB.x(),last.force.w[0],1e-6);
        for (auto* body:bodies) VERIFY(body->getTotalForce().length2()==0 && body->getTotalTorque().length2()==0);
    }
    w.removeConstraint(&fixed); w.removeConstraint(native.get());
    VERIFY(motor.destroy()==D6_OK && w.getNumConstraints()==0);
    for (auto* body:bodies) w.removeRigidBody(body);
    observer=Observer{};
    return std::move(hooks.samples);
}

static void exercise(const d6::Session& session,const Config& cfg) {
    context=cfg.code();
    const auto one=[&](Trial test) { return run(session,cfg,test).front(); };
    const auto pos=one(Loaded),noB=one(NoB),noC=one(NoC),free=one(Unloaded),swap=one(Swap),neg=one(Negative);
    const auto servo=one(Servo),resisted=one(ServoLoad);
    for (int k=0;k<3;++k) {
        NEAR(neg.force.v[k],-pos.force.v[k],.005);
        NEAR(neg.force.w[k],-pos.force.w[k],.005);
        VERIFY(free.end.speed.v[k]>pos.end.speed.v[k]);
        if (cfg.twist) VERIFY(free.end.speed.w[k]>pos.end.speed.w[k]);
    }
    VERIFY(noB.force.v[1]<pos.force.v[1] && noB.force.v[2]>pos.force.v[2]);
    VERIFY(noC.force.v[2]<pos.force.v[2] && noC.force.v[1]>pos.force.v[1]);
    VERIFY(swap.force.v[1]>pos.force.v[1] && swap.force.v[2]<pos.force.v[2]);
    VERIFY(resisted.force.v[0]>servo.force.v[0] && resisted.end.speed.v[0]<servo.end.speed.v[0]);
    one(LongSI); one(LongTGS);
    const auto batch=run(session,cfg,Batch),single=run(session,cfg,Single);
    VERIFY(batch.size()==64 && single.size()==batch.size());
    for (size_t i=0;i<batch.size();++i) {
        const auto &p=batch[i],&q=single[i];
        VERIFY(p.tgs==q.tgs && p.si==q.si && p.tg==q.tg);
        sameState(p.end,q.end);
        for (int k=0;k<3;k++) {
            NEAR(p.force.v[k],q.force.v[k],1e-5);
            NEAR(p.force.w[k],q.force.w[k],1e-5);
        }
    }
    std::printf("three_pass %d steps=138 switches=6 drive=%.9g native=%.9g migrated=%.9g "
                "driveTorque=%.9g nativeTorque=%.9g migratedTorque=%.9g servo=%.9g resisted=%.9g\n",context,
                pos.force.v[0],pos.force.v[1],pos.force.v[2],pos.force.w[0],pos.force.w[1],pos.force.w[2],
                servo.force.v[0],resisted.force.v[0]);
}
}
int main(int argc,char** argv) try {
    if (argc<3 || argc>4) return 2;
    if (argc==4) { if (std::strcmp(argv[3],"--trace")) return 2; three::trace=true; }
    d6::Module module;
    d6::Session s;
    VERIFY(module.open(argv[1])==D6_OK && module.acquire(s)==D6_OK);
    int count=0;
    for (bool tgs:{false,true}) if (!std::strcmp(argv[2],"all") || !std::strcmp(argv[2],tgs?"B":"A"))
        for (bool twist:{false,true}) for (bool typed:{false,true})
            for (bool math:{false,true}) for (bool rev:{false,true}) {
                three::exercise(s,{twist,typed,math,rev,tgs});
                ++count;
            }
    s.reset();
    VERIFY(count && module.close()==D6_OK);
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"three config=%d trial=%s step=%d %s\n",three::context,three::labels[three::trial],three::step,e.what());
    return 1;
}
