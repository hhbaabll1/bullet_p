#pragma once
#include "tgs_common.hpp"
#include "../examples/tgs_settings.hpp"
#include <cmath>
#include <cstdio>

namespace tgs {
namespace patch {

struct Sample {
    btVector3 drive{0,0,0},normal{0,0,0},tangent{0,0,0},velocity{0,0,0};
};

inline void read(Scene& scene,const btRigidBody& ball,const btRigidBody& floor,
                 btScalar mu,Sample& sample) {
    const auto& routes=scene.w.getContactRouting();
    const auto stats=routes.getSceneNarrowPhaseStatistics();
    CHECK(stats.m_pcmPairs==1 && stats.m_legacyPairs==0 && !routes.getSceneFallbackPairCount());
    CHECK(routes.getPairBackend(ball,floor)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
    CHECK(routes.getPreparedManifoldCount()==1 && routes.getPreparedNormalRowCount()==1);
    CHECK(routes.getPreparedTorsionalRowCount()==0 && scene.dispatcher.getNumManifolds()==1);
    const auto& m=*scene.dispatcher.getManifoldByIndexInternal(0);
    CHECK((m.getBody0()==&ball && m.getBody1()==&floor) ||
          (m.getBody1()==&ball && m.getBody0()==&floor));
    const auto* frame=routes.getSceneContactFrame(m);
    const auto* normal=routes.getNormalImpulses(m);
    const auto* patch=routes.getFrictionImpulses(m);
    CHECK(frame && frame->m_input.m_points.size()==1 && frame->m_sourceIndices.size()==1);
    CHECK(normal && normal->size()==1 && m.getNumContacts()==1);
    CHECK(patch && patch->size()>=1 && routes.getPreparedFrictionRowCount()==2*patch->size());
    const auto& p=frame->m_input.m_points[0];
    const auto& n=(*normal)[0];
    CHECK(p.m_material.m_staticFriction==mu && p.m_material.m_dynamicFriction==mu);
    CHECK(n.m_sourceIndex==frame->m_sourceIndices[0] && n.m_impulse>0);
    const auto& marker=m.getContactPoint(0);
    CHECK(marker.m_appliedImpulse==n.m_impulse && marker.m_appliedImpulseLateral1==0 &&
          marker.m_appliedImpulseLateral2==0);
    const btScalar sign=m.getBody0()==&ball?1:-1;
    sample.normal=p.m_normal*(sign*n.m_impulse);
    for (int i=0;i<patch->size();++i) {
        const auto& f=(*patch)[i];
        CHECK(f.m_patchIndex==n.m_patchIndex);
        sample.tangent+=f.getWorldImpulse()*sign;
    }
    CHECK(sample.tangent.length()<=mu*n.m_impulse+btScalar(2e-5));
}

inline Sample trial(const d6::Session& session,bool typed,bool nativeFloat,
                    float vx,btScalar mu,bool ground,int steps) {
    // Unit mass and zero inverse inertia isolate sliding from rolling.
    btSphereShape sphere(.5f);
    btBoxShape box(btVector3(8,.5f,8));
    btRigidBody ball(1,nullptr,&sphere,zero),floor(0,nullptr,&box,zero);
    ball.setCenterOfMassPose(Y*btScalar(.5),btQuaternion::getIdentity());
    floor.setCenterOfMassPose(-Y*btScalar(.5),btQuaternion::getIdentity());
    ball.setActivationState(DISABLE_DEACTIVATION);
    Scene scene(typed,nativeFloat);
    auto& w=scene.w;
    w.addRigidBody(&ball);
    if (ground) {
        w.addRigidBody(&floor);
        migrated::patch(w,ball,floor,mu);
    }
    d6::Parameters p;
    CHECK(d6::Parameters::defaults(session,p)==D6_OK);
    auto anchor=d6::identityPose();
    anchor.p.y=.5f;
    CHECK(p.setFrame(0,d6::FrameSpace::World,anchor)==D6_OK);
    p.useForceLimits(true);
    CHECK(p.setDrive(d6::Drive::X,{0,128,512,0,1})==D6_OK);
    CHECK(p.setDrive(d6::Drive::Y,{0,128,16,0,1})==D6_OK);
    CHECK(p.setTarget(d6::identityPose(),{vx,-2,0},{0,0,0})==D6_OK);
    d6::Joint joint;
    scene.attach(joint,session,601,nullptr,&ball,p);
    Sample first;
    const btScalar eps=btScalar(3e-5);
    for (int i=0;i<steps;++i) {
        if (i && i==steps/2) {
            vx=-vx;
            CHECK(p.setTarget(d6::identityPose(),{vx,-2,0},{0,0,0})==D6_OK);
            CHECK(joint.update(p)==D6_OK);
        }
        const auto before=ball.getLinearVelocity();
        scene.step(2,ground);
        d6::JointInfo info;
        CHECK(joint.info(info)==D6_OK && info.backend==d6::Backend::TGS && info.feedbackValid);
        CHECK(!info.broken && info.lastStatus==D6_OK && info.prepareCalls==uint64_t(i+1));
        Sample s;
        s.drive=info.forceB*dt;
        s.velocity=ball.getLinearVelocity();
        if (ground) {
            read(scene,ball,floor,mu,s);
            CHECK((s.normal-16*dt*Y).length()<eps && btFabs(s.velocity.y())<eps);
        } else CHECK(scene.dispatcher.getNumManifolds()==0);
        CHECK(btFabs(s.drive.y()+16*dt)<eps);
        CHECK((s.velocity-before-s.drive-s.normal-s.tangent).length()<eps);
        if (!i) {
            first=s;
            // Eight position sweeps with h=dt/8, d=128. Each changes vx
            // by (target-vx)/9. Saturated friction first changes vx by
            // -sign*mu*Jn and the next seven drive sweeps feel that load.
            const btScalar sign=vx>0?1:-1;
            const btScalar jt=ground?-sign*mu*16*dt:0;
            const btScalar expected=vx+(jt-vx*btScalar(8)/9)*btScalar(std::pow(8.0/9,7));
            CHECK((s.tangent-X*jt).length()<eps && btFabs(s.velocity.x()-expected)<eps);
        }
        if (steps>1 && (i+1==steps/2 || i+1==steps)) {
            CHECK(s.velocity.x()*vx>0 && s.tangent.x()*vx<0);
            CHECK(btFabs(s.drive.x()+s.tangent.x())<eps);
        }
    }
    CHECK(joint.destroy()==D6_OK);
    if (ground) {
        w.getContactRouting().clearPairBackend(ball,floor);
        CHECK(w.getContactRouting().setSceneContactGeneration(false).isOk());
        w.removeRigidBody(&floor);
    }
    w.removeRigidBody(&ball);
    return first;
}
} // namespace patch

inline void contact(const d6::Session& session,bool typed,bool nativeFloat) {
    const auto fwd=patch::trial(session,typed,nativeFloat,2,.5f,true,128);
    const auto rev=patch::trial(session,typed,nativeFloat,-2,.5f,true,1);
    const auto smooth=patch::trial(session,typed,nativeFloat,2,0,true,1);
    const auto free=patch::trial(session,typed,nativeFloat,2,0,false,1);
    CHECK(btFabs(fwd.drive.x()+rev.drive.x())<btScalar(3e-5));
    CHECK(fwd.drive.x()>smooth.drive.x() && fwd.velocity.x()<smooth.velocity.x());
    CHECK(btFabs(free.velocity.x()-smooth.velocity.x())<btScalar(3e-5) && free.velocity.y()<0);
    std::printf("contact_proof typed=%d nativeFloat=%d steps=131 pcm=130 Jn=%.9g Jt=%.9g "
                "driveX=%.9g smoothDriveX=%.9g vx=%.9g reverseVx=%.9g\n",
                int(typed),int(nativeFloat),double(fwd.normal.y()),double(fwd.tangent.x()),
                double(fwd.drive.x()),double(smooth.drive.x()),double(fwd.velocity.x()),double(rev.velocity.x()));
}
} // namespace tgs
