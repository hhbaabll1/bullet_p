// One offset X motor, two mobile bodies. No collisions, gravity or other rows.
// Derive the impulses from the authored data, independently of the prepared row.
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h>
#include <cstdio>

namespace {
using namespace d6;
#define CHECK(e) do { if (!(e)) { std::fprintf(stderr,"%s:%d: %s\n",__func__,__LINE__,#e); return false; } } while (0)

const D6MassScale scales={.5f,1.25f,1.5f,.75f};
const btScalar massA=2,massB=4,inertiaA=4,inertiaB=2;
const btScalar armA=.375f,armB=-.625f;
const btVector3 zero(0,0,0),ex(1,0,0),ey(0,1,0),ez(0,0,1);

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape ball{.1f};
    btRigidBody a{massA,nullptr,&ball,btVector3(3,5,inertiaA)};
    btRigidBody b{massB,nullptr,&ball,btVector3(1,2,inertiaB)};
    d6::World world{&dispatcher,&broad,&config};
    explicit Scene(int iterations) {
        world.setGravity(zero);
        world.setTgsIterations(iterations,iterations==1?1:2);
        world.getSolverInfo().m_numIterations=iterations;
        reset();
        for (auto* r:{&a,&b}) {
            r->setActivationState(DISABLE_DEACTIVATION);
            world.addRigidBody(r,1,0);
        }
    }
    void reset() {
        // Keep the same joint across steps, but give each step the same initial
        // geometry and velocities so its impulse is independently predictable.
        a.setCenterOfMassPose(-armA*ey,btQuaternion::getIdentity());
        b.setCenterOfMassPose(-armB*ey,btQuaternion::getIdentity());
        for (auto* r:{&a,&b}) {
            r->setLinearVelocity(zero);
            r->setAngularVelocity(zero);
            r->clearForces();
        }
    }
};

bool matches(const btVector3& actual,const btVector3& expected) {
    for (int i=0;i<3;++i) {
        if (!(btFabs(actual[i]-expected[i])<=btScalar(1e-7)+btScalar(2e-5)*btFabs(expected[i]))) {
            std::fprintf(stderr,"component %d actual=%.12g expected=%.12g\n",
                         i,double(actual[i]),double(expected[i]));
            return false;
        }
    }
    return true;
}

bool run(const Session& session,Backend backend,bool forces,int iterations,
         bool saturated,bool acceleration,bool typed) {
    Scene scene(iterations);
    CHECK(scene.world.getTgsStatus().isOk());
    Parameters p;
    CHECK(Parameters::defaults(session,p)==D6_OK);
    p.useForceLimits(forces);
    CHECK(p.setMassScale(scales)==D6_OK);
    // The Y separation is free. The X drive uses the B anchor for both arms,
    // so the A arm is .375 even though its own authored frame is at .125.
    D6Pose fa=identityPose(),fb=identityPose();
    fa.p.y=.125f;
    fb.p.y=float(armB);
    CHECK(p.setFrame(0,FrameSpace::Com,fa)==D6_OK);
    CHECK(p.setFrame(1,FrameSpace::Com,fb)==D6_OK);
    const float stiffness=saturated?1024.f:16.f;
    const float damping=saturated?16.f:8.f;
    const float cap=saturated?.125f:512.f;
    const btScalar unit=scales.linear0/massA+scales.linear1/massB+
        armA*armA*scales.angular0/inertiaA+armB*armB*scales.angular1/inertiaB;
    Joint joint;
    for (unsigned step=0;step<5;++step) {
        scene.reset();
        const btScalar dt=btScalar(1)/(step%2 ? 256 : 64);
        const bool output=step!=3;
        D6Pose target=identityPose();
        target.p.x=(step==2 || step==3)?-.75f:.75f;
        if (step!=1) {
            CHECK(p.setDrive(Drive::X,{stiffness,damping,cap,unsigned(acceleration),unsigned(output)})==D6_OK);
            CHECK(p.setTarget(target,{0,0,0},{0,0,0})==D6_OK);
            if (step==0) CHECK((typed ? joint.createReferenced(session,scene.world,751,&scene.a,&scene.b,p,backend)
                                      : joint.create(session,scene.world,751,&scene.a,&scene.b,p,backend))==D6_OK);
            else CHECK(joint.update(p)==D6_OK);
        }
        CHECK(scene.world.stepSimulation(dt,0)==1 && scene.world.getTgsStatus().isOk());
        JointInfo info;
        CHECK(joint.info(info)==D6_OK && info.id==751 && info.backend==backend && !info.broken);
        CHECK(info.prepareCalls==step+1 && info.hasLastBatch && info.feedbackValid && info.lastStatus==D6_OK);
        D6InputV1 input;
        D6BatchV1 batch;
        CHECK(joint.lastPrepared(input,batch)==D6_OK && batch.count==1);
        const auto& row=batch.rows[0];
        CHECK(row.kind==D6_ROW_DRIVE && row.axis==0 && row.min_impulse==-cap && row.max_impulse==cap);
        CHECK(bool(row.flags&D6_OUTPUT_FORCE)==output && bool(row.flags&D6_ACCELERATION)==acceleration);
        CHECK(bool(info.hostFlags&BT_PX_DRIVE_LIMITS_ARE_FORCES)==forces);
        CHECK(row.linear0.x==1 && row.linear1.x==1 && row.angular0.z==-armA && row.angular1.z==-armB);
        CHECK(batch.body0_world_offset.y==armA);

        // At rest the first implicit spring impulse is k*h*target*scale /
        // (1 + h*(k*h+d)*unit*scale). For high stiffness this hits the cap
        // immediately and remains clamped. For the soft test h equals dt.
        const btScalar h=backend==Backend::TGS?dt/iterations:dt;
        const btScalar scale=acceleration ? btScalar(1)/unit : btScalar(1);
        const btScalar freeImpulse=stiffness*h*target.p.x*scale/(1+h*(h*stiffness+damping)*unit*scale);
        const btScalar bound=forces?cap*dt:btScalar(cap);
        CHECK((btFabs(freeImpulse)>bound)==saturated);
        const btScalar j=btClamped(freeImpulse,-bound,bound);
        CHECK(matches(scene.a.getLinearVelocity(),ex*(-j*scales.linear0/massA)));
        CHECK(matches(scene.b.getLinearVelocity(),ex*( j*scales.linear1/massB)));
        CHECK(matches(scene.a.getAngularVelocity(),ez*( armA*j*scales.angular0/inertiaA)));
        CHECK(matches(scene.b.getAngularVelocity(),ez*(-armB*j*scales.angular1/inertiaB)));

        // Physical feedback is unscaled. A pure point force creates a moment
        // about each COM, but has zero couple at the actual application point.
        const btScalar f=output?j/dt:btScalar(0);
        CHECK(matches(info.force,-f*ex) && matches(info.torque,zero));
        CHECK(matches(info.forceA,-f*ex) && matches(info.forceB,f*ex));
        CHECK(matches(info.torqueA,(armA*f)*ez) && matches(info.torqueB,(-armB*f)*ez));
    }
    CHECK(joint.destroy()==D6_OK);
    return true;
}
}

int main(int argc,char** argv) {
    if (argc!=2) return 2;
    d6::Module module;
    d6::Session session;
    if (module.open(argv[1])!=D6_OK || module.acquire(session)!=D6_OK) return 1;
    unsigned runs=0;
    for (bool typed:{false,true}) for (auto backend:{d6::Backend::PGS,d6::Backend::TGS})
        for (bool forces:{false,true}) for (int n:{1,8})
            for (bool saturated:{false,true}) for (bool acceleration:{false,true}) {
                if (!saturated && n>1 && backend==d6::Backend::TGS) continue;
                if (!run(session,backend,forces,n,saturated,acceleration,typed)) {
                    std::fprintf(stderr,"typed=%d backend=%s forces=%d iterations=%d saturated=%d acceleration=%d\n",
                                 typed,backend==d6::Backend::TGS?"TGS":"PGS",forces,n,saturated,acceleration);
                    return 1;
                }
                ++runs;
            }
    session.reset();
    if (module.close()!=D6_OK) return 1;
    std::printf("offset response scenarios=%u steps=%u iterations=1,8 dt=1/64,1/256\n",runs,5*runs);
    return 0;
}
