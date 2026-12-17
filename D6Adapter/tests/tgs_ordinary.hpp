#pragma once
#include "tgs_common.hpp"
#include "../examples/tgs_joints.hpp"

namespace tgs {
namespace ordinary {
using namespace migrated;
enum Trial { Positive,Negative,Load,Detached,FreeAxes,Soft,SoftLoad,Sustained };
const int sizes[]={1,6,5,5,3,1};
const btTypedConstraintType types[]={DISTANCE_CONSTRAINT_TYPE,PHYSX_FIXED_CONSTRAINT_TYPE,
    PHYSX_REVOLUTE_CONSTRAINT_TYPE,PHYSX_PRISMATIC_CONSTRAINT_TYPE,
    PHYSX_SPHERICAL_CONSTRAINT_TYPE,PHYSX_D6_CONSTRAINT_TYPE};
struct Sample { btScalar drive,reaction,a,b; };
inline void near(btScalar value,btScalar expected) {
    if (!(btFabs(value-expected)<btScalar(4e-5))) {
        std::fprintf(stderr,"ordinary actual=%.12g expected=%.12g\n",double(value),double(expected));
        CHECK(false);
    }
}

inline Sample trial(const d6::Session& session,Kind kind,bool typed,bool nativeFloat,Trial which) {
    const bool connected=which!=Detached;
    const bool servo=which==Soft || which==SoftLoad;
    const int steps=which==Sustained?128:1;
    btSphereShape sphere(.1f);
    const btVector3 inertia(1,1,1);
    btRigidBody a(1,nullptr,&sphere,inertia),b(1,nullptr,&sphere,inertia);
    const btScalar separation=kind==Distance?1:0;
    b.setCenterOfMassPose(Y*separation,btQuaternion::getIdentity());
    if (which==FreeAxes) {
        b.setLinearVelocity(X);
        if (kind!=Distance) b.setAngularVelocity(X);
    }
    auto joint=make(kind,a,b);
    CHECK(joint->getConstraintType()==types[kind]);
    if (kind==BuiltinD6) CHECK(typeid(*joint)==typeid(btPhysXD6Constraint));
    Scene scene(typed,nativeFloat);
    auto& w=scene.w;
    a.setActivationState(DISABLE_DEACTIVATION);
    b.setActivationState(DISABLE_DEACTIVATION);
    w.addRigidBody(&a,1,0);
    CHECK(d6::addPhysXTGS(w,*joint,true)==D6_INVALID);
    w.addRigidBody(&b,1,0);

    float target=servo?2.f:which==Negative?-8.f:8.f;
    d6::Parameters p;
    CHECK(d6::Parameters::defaults(session,p)==D6_OK);
    CHECK(p.setDrive(d6::Drive::Y,{0,128,servo?512.f:16.f,0,1})==D6_OK);
    p.useForceLimits(true);
    CHECK(p.setTarget(d6::identityPose(),{0,target,0},{0,0,0})==D6_OK);
    d6::Joint motor;
    scene.attach(motor,session,601,nullptr,&a,p);
    auto* ext=typed?static_cast<btTypedConstraint*>(motor.coordinate()):w.getConstraintLifecycle().find(601);
    CHECK(ext && ext!=joint.get());
    if (kind==BuiltinD6) {
        CHECK(typed?typeid(*ext)!=typeid(btPhysXD6Constraint):
              ext->getConstraintType()==PHYSX_CUSTOM_CONSTRAINT_TYPE);
    }
    if (connected) {
        CHECK(d6::addBulletPGS(w,*joint,true)==D6_UNSUPPORTED);
        CHECK(d6::addPhysXTGS(w,*joint,true)==D6_OK);
        CHECK(d6::addPhysXTGS(w,*joint,true)==D6_BUSY);
    }
    CHECK(w.getNumConstraints()==1+int(connected));
    CHECK(w.getConstraintBackend(nullptr)==BT_CONSTRAINT_BACKEND_BULLET);

    Sample result{};
    bool forward=false,reverse=false;
    for (int i=0;i<steps;++i) {
        if (i==32 || i==96) {
            target=-target;
            CHECK(p.setTarget(d6::identityPose(),{0,target,0},{0,0,0})==D6_OK);
            CHECK(motor.update(p)==D6_OK);
        }
        const btScalar load=which==Load || which==SoftLoad?-4:
                            which==Sustained?(target>0?-4:4):0;
        b.applyCentralForce(load*Y);
        const auto va=a.getLinearVelocity(),vb=b.getLinearVelocity();
        scene.step(1+(connected?sizes[kind]:0));
        CHECK(!scene.dispatcher.getNumManifolds());
        d6::JointInfo info;
        CHECK(motor.info(info)==D6_OK && info.feedbackValid && !info.broken);
        CHECK(info.backend==d6::Backend::TGS && info.lastStatus==D6_OK && info.prepareCalls==uint64_t(i+1));
        D6InputV1 input;
        D6BatchV1 batch;
        CHECK(motor.lastPrepared(input,batch)==D6_OK && batch.count==1);
        CHECK(batch.rows[0].kind==D6_ROW_DRIVE && batch.rows[0].axis==1);
        const auto drive=info.forceB*dt;
        btVector3 ja=zero,jb=zero;
        if (connected) {
            CHECK(!joint->isPhysXBroken());
            const auto& response=joint->getPhysXTgsFeedback();
            ja=response.m_forceA*dt;
            jb=response.m_forceB*dt;
            CHECK((ja+jb).length()<btScalar(4e-5));
            CHECK(btFabs(ja.y())>btScalar(1e-4));
        }
        const auto v=a.getLinearVelocity(),u=b.getLinearVelocity();
        CHECK((v-va-drive-ja).length()<btScalar(4e-5));
        CHECK((u-vb-load*dt*Y-jb).length()<btScalar(4e-5));
        // Saturated Y drive, two unit masses. Momentum gives a common rate.
        // Velocity servos are checked separately against a changed load.
        if (!servo) {
            const auto authored=target>0?16*dt:-16*dt;
            near(drive.y(),authored);
            if (connected) {
                const btScalar speed=(va.y()+vb.y()+authored+load*dt)/2;
                near(v.y(),speed);
                near(u.y(),speed);
                near(jb.y(),speed-vb.y()-load*dt);
            } else {
                near(v.y(),authored); near(u.y(),0);
            }
        }
        if (which==FreeAxes) {
            const bool freeX=kind==Distance || kind==Prismatic || kind==BuiltinD6;
            near(v.x(),freeX?0:btScalar(.5)); near(u.x(),freeX?1:btScalar(.5));
            if (kind!=Distance) {
                const bool spin=kind==Revolute || kind==Spherical || kind==BuiltinD6;
                near(a.getAngularVelocity().x(),spin?0:btScalar(.5));
                near(b.getAngularVelocity().x(),spin?1:btScalar(.5));
            }
        }
        if (which==Sustained) {
            const auto gap=b.getCenterOfMassPosition()-a.getCenterOfMassPosition();
            CHECK(btFabs(gap.y()-separation)<btScalar(.001));
            forward|=u.y()>btScalar(.1);
            reverse|=u.y()<btScalar(-.1);
        }
        result={drive.y(),jb.y(),v.y(),u.y()};
    }
    if (which==Sustained) CHECK(forward && reverse);
    if (connected) w.removeConstraint(joint.get());
    CHECK(motor.destroy()==D6_OK && w.getNumConstraints()==0);
    w.removeRigidBody(&b); w.removeRigidBody(&a);
    return result;
}

inline void exercise(const d6::Session& s,int i,bool typed,bool nativeFloat) {
    const auto run=[&](Trial t){ return trial(s,Kind(i),typed,nativeFloat,t); };
    const auto pos=run(Positive),neg=run(Negative),loaded=run(Load),free=run(Detached);
    const auto soft=run(Soft),resisted=run(SoftLoad);
    run(FreeAxes); run(Sustained);
    near(pos.drive,-neg.drive);
    near(pos.reaction,-neg.reaction);
    CHECK(loaded.reaction>pos.reaction && free.a>pos.a);
    CHECK(resisted.drive>soft.drive && resisted.b<soft.b);
    std::printf("joint_proof %s %s %s rows=%d drive=%.10g reaction=%.10g loadedReaction=%.10g "
                "velocity=%.10g detached=%.10g servo=%.10g resisted=%.10g\n",
                current.name,typed?"referenced":"connector",nativeFloat?"native":"host",1+sizes[i],
                double(pos.drive),double(pos.reaction),double(loaded.reaction),double(pos.b),
                double(free.a),double(soft.drive),double(resisted.drive));
}
}
}
