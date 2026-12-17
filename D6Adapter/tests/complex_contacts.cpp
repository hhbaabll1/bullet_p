#include "tgs_contact.hpp"

namespace tgs {
Run current;
Inputs si;
}

namespace {
using tgs::Scene;
using tgs::dt;
using tgs::zero;
using tgs::X;
using tgs::Y;
using d6::Backend;
using d6::Drive;
enum Surface { Slide, Platform, Conveyor, Stationary };
const btScalar mass=2,mu=btScalar(.5),radius=btScalar(.25),load=16*dt;
unsigned steps=0,mixed=0,normalRows=0,patchRows=0,twistRows=0;
int context=0,kind=0,mode=0,direction=0,frameIndex=0;

void nearValue(btScalar actual,btScalar expected,int line) {
    if (!(btFabs(actual-expected)<btScalar(5e-5))) {
        std::fprintf(stderr,"line=%d actual=%.10g expected=%.10g ",line,double(actual),double(expected));
        throw std::runtime_error("contact balance");
    }
}
#define NEAR(a,b) nearValue((a),(b),__LINE__)

struct Result {
    btScalar normal=0,tangent=0,twist=0,vx=0,spin=0,driveX=0;
};

// The stock scene adapter combines both per-shape materials and maps the
// pair velocity into the manifold's slot order.
void surface(Scene& scene,btRigidBody& ball,btRigidBody& floor,btConstraintSpringMode spring,
             btScalar friction,btScalar minimum,btScalar beltSpeed) {
    migrated::patch(scene.w,ball,floor,friction);
    auto& routes=scene.w.getContactRouting();
    btPhysXContactSceneShapeSettings shape;
    shape.m_endpoint.m_minTorsionalPatchRadius=minimum;
    auto& material=shape.m_material.m_values;
    material.m_staticFriction=material.m_dynamicFriction=friction;
    if (spring!=BT_CONSTRAINT_NO_SPRING) {
        material.m_restitution=-2048;
        material.m_damping=32;
        if (spring==BT_CONSTRAINT_ACCELERATION_SPRING)
            material.m_flags=BT_PHYSX_CONTACT_ACCELERATION_SPRING;
    }
    CHECK(routes.setSceneShapeSettings(floor,shape).isOk());
    if (beltSpeed!=0) {
        btPhysXContactPairSettings pair;
        pair.m_enablePatchFriction=true;
        pair.m_hasTargetVelocity=true;
        // Submit the negative case in the other endpoint order.
        if (beltSpeed>0) {
            pair.m_targetVelocity=X*beltSpeed;
            CHECK(routes.setPairBackend(ball,floor,BT_CONSTRAINT_BACKEND_PHYSX_TGS,pair).isOk());
        } else {
            pair.m_targetVelocity=-X*beltSpeed;
            CHECK(routes.setPairBackend(floor,ball,BT_CONSTRAINT_BACKEND_PHYSX_TGS,pair).isOk());
        }
    }
}

void advance(Scene& scene,Backend backend,int rows,int iterations) {
    auto& w=scene.w;
    const auto& routes=w.getContactRouting();
    if (backend==Backend::TGS) scene.step(rows,true);
    else {
        CHECK(w.getNumConstraints()==1 && w.getConstraintBackend(w.getConstraint(0))==BT_CONSTRAINT_BACKEND_BULLET);
        CHECK(w.stepSimulation(dt,0)==1 && w.getTgsStatus().isOk() && routes.getStatus().isOk());
        if (scene.referenced) CHECK(static_cast<d6::World&>(w).lastStatus()==D6_OK);
        CHECK(w.getBulletPreparedJointRowCount()==rows && !w.getTgsPreparedRowCount());
        CHECK(w.getInterleavedIterationCount()==iterations && !w.getBulletPreparedContactRowCount());
        ++mixed;
    }
    const auto stats=routes.getSceneNarrowPhaseStatistics();
    CHECK(stats.m_pcmPairs==1 && !stats.m_legacyPairs && !routes.getSceneFallbackPairCount());
    CHECK(routes.getPreparedManifoldCount()==1 && routes.getPreparedNormalRowCount()==1);
    CHECK(scene.dispatcher.getNumManifolds()==1 && routes.isSceneContactGenerationEnabled());
    ++normalRows;
    patchRows+=routes.getPreparedFrictionRowCount()-routes.getPreparedTorsionalRowCount();
    twistRows+=routes.getPreparedTorsionalRowCount();
    ++steps;
}

Result trial(const d6::Session& session,bool typed,bool native,Backend backend,Surface surfaceKind,
             int sign,btConstraintSpringMode spring,btScalar friction,btScalar minimum) {
    context=4*int(typed)+2*int(native)+int(backend==Backend::TGS);
    kind=int(surfaceKind); mode=int(spring); direction=sign;
    const bool slide=surfaceKind==Slide,platform=surfaceKind==Platform;
    const btScalar belt=surfaceKind==Conveyor?sign*2:0;
    const int count=slide?1:16;
    // Only spin about the surface normal is free. The sphere cannot turn
    // sliding into rolling, and unit Y inertia makes angular impulses observable.
    btSphereShape sphere(.5f);
    btBoxShape box(btVector3(8,.5f,8));
    btRigidBody ball(mass,nullptr,&sphere,Y),floor(0,nullptr,&box,zero);
    ball.setFlags(0);
    ball.setCenterOfMassPose(Y*btScalar(.5),btQuaternion::getIdentity());
    floor.setCenterOfMassPose(-Y*btScalar(.5),btQuaternion::getIdentity());
    if (platform) {
        floor.setCollisionFlags((floor.getCollisionFlags()&~btCollisionObject::CF_STATIC_OBJECT) |
                                btCollisionObject::CF_KINEMATIC_OBJECT);
        floor.setActivationState(DISABLE_DEACTIVATION);
    }
    ball.setActivationState(DISABLE_DEACTIVATION);
    Scene scene(typed,native);
    auto& w=scene.w;
    w.setTgsIterations(slide?1:8,slide?1:2);
    w.getSolverInfo().m_numIterations=slide?2:10;
    w.addRigidBody(&ball); w.addRigidBody(&floor);
    surface(scene,ball,floor,spring,friction,minimum,belt);
    d6::Parameters p;
    CHECK(d6::Parameters::defaults(session,p)==D6_OK);
    auto anchor=d6::identityPose();
    anchor.p.y=.5f;
    CHECK(p.setFrame(0,d6::FrameSpace::World,anchor)==D6_OK);
    p.useForceLimits(true);
    CHECK(p.setDrive(Drive::Y,{0,128,16,0,1})==D6_OK);
    CHECK(p.setDrive(Drive::X,{0,128,slide?24.f:4.f,0,1})==D6_OK);
    if (slide) {
        CHECK(p.setAngularMode(D6_SWING_TWIST)==D6_OK);
        CHECK(p.setDrive(Drive::Swing1,{0,128,8,0,1})==D6_OK);
    }
    const float speed=slide?16.f*sign:0.f;
    CHECK(p.setTarget(d6::identityPose(),{speed,-16,0},{0,-speed,0})==D6_OK);
    d6::Joint joint;
    scene.attach(joint,session,811,nullptr,&ball,p);
    if (backend==Backend::PGS) CHECK(joint.setBackend(backend)==D6_OK);
    auto& routes=w.getContactRouting();
    CHECK(routes.getPairBackend(ball,floor)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
    Result last;
    for (int i=1;i<=count;++i) {
        frameIndex=i;
        const btScalar floorX=platform?sign*2*dt*i:0;
        if (platform) CHECK(floor.setPhysXKinematicTarget(btTransform(btQuaternion::getIdentity(),
                                                                     X*floorX-Y*btScalar(.5))));
        const auto before=ball.getLinearVelocity();
        const auto spin=ball.getAngularVelocity().y();
        advance(scene,backend,slide?3:2,slide?2:10);
        d6::JointInfo info;
        CHECK(joint.info(info)==D6_OK && info.feedbackValid && info.backend==backend && !info.broken);
        CHECK(info.lastStatus==D6_OK && info.prepareCalls==uint64_t(i));
        const auto& marker=*scene.dispatcher.getManifoldByIndexInternal(0);
        const int slot=marker.getBody0()==&ball?0:1;
        const btScalar orientation=slot?-1:1;
        const auto* frame=routes.getSceneContactFrame(marker);
        CHECK(frame && frame->m_input.m_points.size()==1 && marker.getNumContacts()==1);
        const auto& input=frame->m_input;
        const auto& pt=input.m_points[0];
        CHECK(input.m_endpoints[1-slot].m_type==(platform?BT_PHYSX_CONTACT_KINEMATIC:BT_PHYSX_CONTACT_STATIC));
        CHECK(pt.m_material.getSpringMode()==spring && pt.m_material.m_dynamicFriction==friction);
        CHECK(input.m_hasTargetVelocity==(belt!=0) && input.m_disableStrongFriction==(belt!=0));
        NEAR(pt.m_targetVelocity.x()*orientation,belt);
        NEAR(floor.getCenterOfMassPosition().x(),floorX);
        NEAR(floor.getLinearVelocity().x(),platform?sign*2:0);
        Result s;
        if (!minimum) {
            tgs::patch::Sample sample;
            tgs::patch::read(scene,ball,floor,friction,sample);
            s.normal=sample.normal.y();
            s.tangent=sample.tangent.x();
        } else {
            const auto* n=routes.getNormalImpulses(marker);
            const auto* t=routes.getFrictionImpulses(marker);
            const auto* a=routes.getTorsionalImpulses(marker);
            CHECK(n && n->size()==1 && t && t->size()==1 && a && a->size()==1);
            CHECK(routes.getPreparedFrictionRowCount()==3 && routes.getPreparedTorsionalRowCount()==1);
            CHECK((*a)[0].m_patchIndex==(*n)[0].m_patchIndex && (*t)[0].m_patchIndex==(*n)[0].m_patchIndex);
            NEAR((*a)[0].m_effectiveRadius,minimum);
            s.normal=(*n)[0].m_impulse;
            s.tangent=(*t)[0].getWorldImpulse().x()*orientation;
            s.twist=(*a)[0].getWorldAngularImpulse().y()*orientation;
        }
        CHECK(s.normal>0);
        NEAR(marker.getContactPoint(0).m_appliedImpulse,s.normal);
        const auto v=ball.getLinearVelocity();
        s.vx=v.x(); s.spin=ball.getAngularVelocity().y(); s.driveX=info.forceB.x()*dt;
        NEAR(info.forceB.y()*dt,-load);
        NEAR(mass*(v.y()-before.y()),s.normal-load);
        NEAR(mass*(s.vx-before.x()),s.tangent+s.driveX);
        NEAR(s.spin-spin,s.twist+info.torqueB.y()*dt);
        NEAR(v.z(),0);
        if (slide) {
            // At zero initial separation the two normal sweeps each remove
            // fraction g of the remaining closing speed. Force springs use
            // inverse mass in g. Acceleration springs cancel it.
            const btScalar c=dt*(32+2048*dt);
            const btScalar g=spring==BT_CONSTRAINT_NO_SPRING?1:
                c/(c+(spring==BT_CONSTRAINT_FORCE_SPRING?mass:1));
            NEAR(s.normal,load*g*(2-g));
            NEAR(s.driveX,sign*24*dt);
            NEAR(info.torqueB.y()*dt,sign*8*dt);
            NEAR(s.tangent,-sign*friction*s.normal);
            NEAR(s.twist,-sign*friction*s.normal*minimum);
        } else {
            NEAR(s.normal,load);
            NEAR(s.tangent,surfaceKind==Stationary?0:sign*friction*load);
        }
        last=s;
    }
    CHECK(joint.destroy()==D6_OK);
    routes.clearPairBackend(ball,floor);
    CHECK(routes.setSceneContactGeneration(false).isOk());
    w.removeRigidBody(&floor); w.removeRigidBody(&ball);
    return last;
}

void run(const d6::Session& session,bool typed,bool native,Backend backend) {
    const auto hard=BT_CONSTRAINT_NO_SPRING;
    const auto test=[&](Surface surfaceKind,int sign,btConstraintSpringMode spring,
                        btScalar friction,btScalar minimum) {
        return trial(session,typed,native,backend,surfaceKind,sign,spring,friction,minimum);
    };
    for (int sign:{-1,1}) {
        const auto rigid=test(Slide,sign,hard,mu,radius);
        const auto force=test(Slide,sign,BT_CONSTRAINT_FORCE_SPRING,mu,radius);
        const auto accel=test(Slide,sign,BT_CONSTRAINT_ACCELERATION_SPRING,mu,radius);
        CHECK(force.normal<accel.normal && accel.normal<rigid.normal);
        const auto platform=test(Platform,sign,hard,mu,0);
        const auto conveyor=test(Conveyor,sign,hard,mu,0);
        CHECK(sign*platform.vx>0 && sign*platform.driveX<0);
        NEAR(platform.vx,conveyor.vx);
        NEAR(platform.driveX,conveyor.driveX);
    }
    const auto noTwist=test(Slide,1,hard,mu,0);
    const auto smooth=test(Slide,1,hard,0,0);
    CHECK(noTwist.vx<smooth.vx);
    NEAR(noTwist.spin,8*dt);
    NEAR(test(Stationary,0,hard,mu,0).vx,0);
    NEAR(test(Conveyor,1,hard,0,0).vx,0);
}
}

int main(int argc,char** argv) try {
    if (argc!=2) return 2;
    d6::Module module;
    d6::Session session;
    CHECK(module.open(argv[1])==D6_OK && module.acquire(session)==D6_OK);
    for (bool typed:{false,true}) for (bool native:{false,true})
        for (auto backend:{Backend::PGS,Backend::TGS}) run(session,typed,native,backend);
    session.reset();
    CHECK(module.close()==D6_OK && steps==832 && mixed==steps/2 && twistRows==48);
    std::printf("CONTACTS PASS configurations=8 steps=%u interleaved_steps=%u normal=%u patch=%u torsion=%u fallback=0\n",
                steps,mixed,normalRows,patchRows,twistRows);
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"CONTACTS context=%d surface=%d mode=%d sign=%d step=%d %s\n",
                 context,kind,mode,direction,frameIndex,e.what());
    return 1;
}
