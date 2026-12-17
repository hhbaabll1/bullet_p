#pragma once
#include "tgs_common.hpp"
#include "coupling_config.hpp"
#include <BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h>
#include <cmath>
#include <cstdio>

namespace tgs {
namespace coupled {

inline btScalar angle(const btRigidBody& body) {
    const auto q=body.getCenterOfMassRotation();
    return btScalar(2)*std::atan2(q.x(),q.w());
}

inline void equal(btScalar actual,btScalar expected) {
    if (!(btFabs(actual-expected)<btScalar(2e-5))) {
        std::fprintf(stderr,"coupling actual=%.10g expected=%.10g\n",double(actual),double(expected));
        CHECK(false);
    }
}

enum Trial { Positive,Negative,Load,Detached,Sustained };

inline void run(const d6::Session& session,bool typed,bool nativeFloat,bool rack,Trial trial) {
    const bool connected=trial!=Detached;
    const int steps=trial==Sustained?128:1;
    const auto id=btTransform::getIdentity();
    btSphereShape shape(btScalar(.1));
    btRigidBody a(1,nullptr,&shape,btVector3(1,1,1)),b(1,nullptr,&shape,btVector3(1,1,1));
    btPhysXRevoluteConstraint hingeA(id,a,id),hingeB(id,b,id);
    btPhysXPrismaticConstraint slider(id,b,id);
    btPhysXGearConstraint gear(a,b,id,id);
    btPhysXRackAndPinionConstraint pinion(a,b,id,id);
    btPhysXCouplingConstraint& link=rack?static_cast<btPhysXCouplingConstraint&>(pinion):gear;
    Scene scene(typed,nativeFloat);
    auto& w=scene.w;
    for (auto* body:{&a,&b}) {
        body->setActivationState(DISABLE_DEACTIVATION);
        w.addRigidBody(body,1,0);
    }

    // A connector supplies only the Twist motor. Host coordinate joints own
    // all ten passive rows. A true external subtype can own both roles.
    d6::Joint motor,follower;
    auto p=coupling_config::configure(session,d6::Axis::Twist,true);
    if (!typed)
        for (unsigned i=0;i<6;++i) CHECK(p.setMotion(d6::Axis(i),d6::Motion::Free)==D6_OK);
    if (trial==Negative) p.desc.angular_target.x*=-1;
    scene.attach(motor,session,701,nullptr,&a,p);
    btTypedConstraint *left=&hingeA,*right=rack?static_cast<btTypedConstraint*>(&slider):&hingeB;
    if (typed) {
        const auto q=coupling_config::configure(session,rack?d6::Axis::X:d6::Axis::Twist,false);
        scene.attach(follower,session,702,nullptr,&b,q);
        left=motor.coordinate();
        right=follower.coordinate();
        CHECK(left && right);
    } else {
        CHECK(!motor.coordinate());
        CHECK(d6::addPhysXTGS(w,*left,true)==D6_OK);
        CHECK(d6::addPhysXTGS(w,*right,true)==D6_OK);
    }
    if (connected) {
        CHECK(link.setRatio(2).isOk());
        const uint64_t first=typed?701:711,second=typed?702:712;
        CHECK((rack?pinion.setJoints(left,right,first,second):gear.setHinges(left,right,first,second)).isOk());
        CHECK(d6::addPhysXTGS(w,link,true)==D6_OK);
    }

    // With both coordinate joints grounded on A and local X axes coincident,
    // the coupling Jacobians are (2,1) for Gear and (1,-2) for Rack.
    const btScalar ja=rack?1:2,jb=rack?-2:1;
    const auto speedB=[&]() { return rack?b.getLinearVelocity().x():b.getAngularVelocity().x(); };
    const auto phase=[&]() { return ja*angle(a)+jb*(rack?b.getCenterOfMassPosition().x():angle(b)); };
    const btScalar load=trial==Load?(rack?-1:1):0;
    const int rows=connected?12:11;
    btScalar maxPhase=0,maxResidual=0,afterKick=0,motorJ=0,driverJ=0,followerJ=0;
    bool forward=false,reverse=false;
    for (int i=0;i<steps;++i) {
        if (i==32 || i==96) {
            p.desc.angular_target.x*=-1;
            CHECK(motor.update(p)==D6_OK);
        }
        // A small pose disturbance with unchanged velocities distinguishes
        // phase correction from a velocity-only ratio.
        if (i==24) {
            const btScalar shift=btScalar(.03125)/jb;
            if (rack) b.setCenterOfMassPose(b.getCenterOfMassPosition()+X*shift,b.getCenterOfMassRotation());
            else b.setCenterOfMassPose(zero,btQuaternion(X,angle(b)+shift));
            CHECK(btFabs(phase())>btScalar(.03));
        }
        // The two host accessors use float normalize/acos even for a double
        // world. Separate their observable quantization near identity from
        // the TGS correction. Measure it BEFORE stepping, never from the result.
        const auto nativeA=typed?motor.coordinate()->getCouplingAngle():hingeA.getCouplingAngle();
        const auto nativeB=rack?b.getCenterOfMassPosition().x():
            (typed?follower.coordinate()->getCouplingAngle():hingeB.getCouplingAngle());
        const auto quantization=phase()-(ja*nativeA+jb*nativeB);
        if (rack) b.applyCentralForce(X*load);
        else b.applyTorque(X*load);
        const btScalar va=a.getAngularVelocity().x(),vb=speedB();
        scene.step(rows);
        CHECK(w.getNumConstraints()==(typed?2:3)+int(connected));
        d6::JointInfo info;
        CHECK(motor.info(info)==D6_OK && info.feedbackValid && info.backend==d6::Backend::TGS);
        CHECK(info.prepareCalls==uint64_t(i+1) && !info.broken && info.lastStatus==D6_OK);
        D6InputV1 input;
        D6BatchV1 raw;
        CHECK(motor.lastPrepared(input,raw)==D6_OK && raw.count==(typed?6u:1u));
        CHECK(raw.rows[0].kind==D6_ROW_ANGULAR_DRIVE && raw.rows[0].axis==3);
        if (typed) {
            d6::JointInfo other;
            CHECK(follower.info(other)==D6_OK && other.feedbackValid && other.backend==d6::Backend::TGS);
            CHECK(other.prepareCalls==info.prepareCalls && !other.broken);
            CHECK(follower.lastPrepared(input,raw)==D6_OK && raw.count==5);
            CHECK(motor.coordinate()==left && follower.coordinate()==right);
        }
        motorJ=info.torqueB.x()*dt;
        equal(motorJ,(p.desc.angular_target.x>0?4:-4)*dt);
        if (connected) {
            CHECK(link.getStatus().isOk() && !link.isPhysXBroken());
            CHECK(link.getReference(0)==left && link.getReference(1)==right);
            const auto& f=link.getPhysXTgsFeedback();
            driverJ=f.m_angularImpulse.x();
            followerJ=(rack?f.m_forceB.x():f.m_torqueB.x())*dt;
            equal(driverJ,f.m_torqueA.x()*dt);
            equal(driverJ*jb,followerJ*ja);
            CHECK(btFabs(driverJ)>btScalar(1e-4) && btFabs(followerJ)>btScalar(1e-4));
            equal(ja*a.getAngularVelocity().x()+jb*speedB(),0);
            const btScalar gap=btFabs(phase());
            if (i==24) afterKick=gap;
            else maxPhase=btMax(maxPhase,gap);
            const auto residual=btFabs(phase()-quantization);
            CHECK(gap<btScalar(.003));
            if (i!=24) {
                maxResidual=btMax(maxResidual,residual);
                CHECK(residual<btScalar(.0002));
            }
        }
        // Independent projection of unit-inertia, unconstrained velocities.
        const btScalar freeA=va+motorJ,freeB=vb+load*dt;
        const btScalar lambda=connected?-(ja*freeA+jb*freeB)/(ja*ja+jb*jb):0;
        equal(driverJ,ja*lambda);
        equal(followerJ,jb*lambda);
        equal(a.getAngularVelocity().x(),freeA+driverJ);
        equal(speedB(),freeB+followerJ);
        const btScalar travelRate=rack?speedB():-speedB();
        forward|=travelRate>btScalar(.03);
        reverse|=travelRate<btScalar(-.03);
    }
    if (trial==Sustained) CHECK(forward && reverse);
    const char* const labels[]={"positive","negative","load","detached","sustained"};
    std::printf("coupling_proof %s %s %s trial=%s steps=%d rows=%d motorJ=%.10g driverJ=%.10g "
                "followerJ=%.10g omega=%.10g follower=%.10g phase=%.10g afterKick=%.10g residual=%.10g\n",
                rack?"RackAndPinion":"Gear",typed?"referenced":"connector",nativeFloat?"native":"host",
                labels[trial],steps,rows,double(motorJ),double(driverJ),double(followerJ),
                double(a.getAngularVelocity().x()),double(speedB()),double(maxPhase),double(afterKick),double(maxResidual));

    if (connected) {
        w.removeConstraint(&link);
        CHECK((rack?pinion.setJoints(nullptr,nullptr):gear.setHinges(nullptr,nullptr)).isOk());
    }
    if (typed) CHECK(follower.destroy()==D6_OK);
    else { w.removeConstraint(right); w.removeConstraint(left); }
    CHECK(motor.destroy()==D6_OK && w.getNumConstraints()==0);
    w.removeRigidBody(&b);
    w.removeRigidBody(&a);
}
} // namespace coupled

inline void coupling(const d6::Session& session,bool typed,bool nativeFloat,bool rack) {
    for (auto trial:{coupled::Positive,coupled::Negative,coupled::Load,coupled::Detached,coupled::Sustained})
        coupled::run(session,typed,nativeFloat,rack,trial);
}
} // namespace tgs
