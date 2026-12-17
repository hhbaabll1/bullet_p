// One external motor, two contact owners. Exercise both motor backends.
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Dynamics/btPhysXContactRouting.h>
#include <cstdio>
#include <stdexcept>

namespace {
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#x); } } while (0)
using d6::Backend;
const btVector3 zero(0,0,0),X(1,0,0),Y(0,1,0);
const btScalar dt=btScalar(1)/64;

void nearValue(btScalar value,btScalar reference,btScalar tolerance=btScalar(2e-4)) {
    if (!(btFabs(value-reference)<=tolerance)) {
        std::fprintf(stderr,"actual %.10g expected %.10g ",double(value),double(reference));
        throw std::runtime_error("surface comparison failed");
    }
}

struct Scene {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    d6::World w{&dispatcher,&broad,&cfg};
    d6::Joint motor;
    Scene() {
        w.setGravity(zero);
        w.setTgsIterations(8,2);
        auto& si=w.getSolverInfo();
        si.m_numIterations=16;
        si.m_minimumSolverBatchSize=1;
        si.m_solverMode|=SOLVER_USE_2_FRICTION_DIRECTIONS|SOLVER_USE_WARMSTARTING;
        si.m_solverMode&=~(SOLVER_RANDMIZE_ORDER|SOLVER_INTERLEAVE_CONTACT_AND_FRICTION_CONSTRAINTS);
    }
    btScalar run(const d6::Session& session,Backend backend,btRigidBody& ball,float cap,float target) {
        d6::Parameters p;
        CHECK(d6::Parameters::defaults(session,p)==D6_OK);
        p.useForceLimits(true);
        CHECK(p.setDrive(d6::Drive::X,{0,128,cap,0,1})==D6_OK);
        CHECK(p.setTarget(d6::identityPose(),{target,0,0},{0,0,0})==D6_OK);
        CHECK(motor.create(session,w,601,nullptr,&ball,p,backend)==D6_OK);
        const bool tgs=backend==Backend::TGS;
        CHECK(w.getNumConstraints()==1);
        CHECK(w.getConstraintBackend(w.getConstraint(0))==
              (tgs?BT_CONSTRAINT_BACKEND_PHYSX_TGS:BT_CONSTRAINT_BACKEND_BULLET));
        CHECK(w.stepSimulation(dt,0)==1 && w.lastStatus()==D6_OK && w.getTgsStatus().isOk());
        CHECK(w.getTgsPreparedRowCount()==int(tgs));
        const auto& r=w.getContactRouting();
        CHECK(r.getStatus().isOk() && r.getSceneFallbackPairCount()==0);
        // Neither trial should produce a discrete PhysX contact row.
        CHECK(!r.getPreparedNormalRowCount() && !r.getPreparedFrictionRowCount());
        d6::JointInfo info;
        CHECK(motor.info(info)==D6_OK && info.backend==backend && info.prepareCalls==1);
        CHECK(info.feedbackValid && !info.broken);
        const btScalar j=info.forceB.x()*dt;
        nearValue(j,cap*dt);
        return j;
    }
    void clear(btRigidBody& ball,btRigidBody& other) {
        CHECK(motor.destroy()==D6_OK);
        w.removeRigidBody(&other);
        w.removeRigidBody(&ball);
    }
};

struct Flight { btScalar x,v,toi,impulse; };
Flight sweep(const d6::Session& session,Backend backend,bool enabled) {
    btSphereShape sphere(btScalar(.2));
    btBoxShape box(btVector3(btScalar(.05),4,4));
    btRigidBody ball(1,nullptr,&sphere,zero),wall(0,nullptr,&box,zero);
    ball.setCenterOfMassPose(-X,btQuaternion::getIdentity());
    Scene s;
    auto& r=s.w.getContactRouting();
    btPhysXContactSceneParameters scene;
    scene.m_enableCcd=enabled;
    scene.m_ccdPairFlags=BT_PHYSX_SCENE_DETECT_CCD;
    CHECK(r.setSceneContactGeneration(true,scene).isOk());
    CHECK(r.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk());
    s.w.addRigidBody(&ball);
    s.w.addRigidBody(&wall);
    btPhysXContactSceneShapeSettings cfg;
    cfg.m_material.m_values.m_restitution=0;
    cfg.m_material.m_values.m_staticFriction=cfg.m_material.m_values.m_dynamicFriction=0;
    CHECK(r.setSceneShapeSettings(ball,cfg).isOk() && r.setSceneShapeSettings(wall,cfg).isOk());
    btPhysXCcdBodySettings ccd;
    ccd.m_enableCcd=true;
    CHECK(r.setSceneCcdBodySettings(ball,ccd).isOk());
    CHECK(r.getPairBackend(ball,wall)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
    // Start at rest. The motor alone generates the entire incoming momentum.
    const btScalar drive=s.run(session,backend,ball,16384,2048);
    Flight result={ball.getWorldTransform().getOrigin().x(),ball.getLinearVelocity().x(),0,0};
    const auto& hits=r.getSceneCcdContacts();
    CHECK(hits.size()==int(enabled) && !s.w.getBulletPreparedContactRowCount());
    if (enabled) {
        CHECK(r.getSceneNarrowPhaseStatistics().m_ccdSweeps>0);
        const auto& hit=hits[0];
        const int i=hit.m_shapes[0].m_object==&ball?0:1;
        CHECK(hit.m_shapes[i].m_object==&ball && hit.m_shapes[1-i].m_object==&wall);
        CHECK(hit.m_pairId && hit.m_pass==0 && hit.m_responded && hit.m_clipped);
        result.toi=hit.m_fraction;
        result.impulse=hit.m_normalImpulse;
        CHECK(result.toi>0 && result.toi<1 && result.impulse>200);
        nearValue(hit.m_preLinear[i].x(),drive);
        nearValue(hit.m_postLinear[i].x(),result.v);
        nearValue(hit.m_impactPose[i].getOrigin().x(),btScalar(-.25),btScalar(.002));
        nearValue(result.x,btScalar(-.25),btScalar(.002));
        nearValue(result.v,0,btScalar(.002));
    } else {
        CHECK(result.x>btScalar(.25));
    }
    nearValue(result.v,drive-result.impulse,btScalar(.002));
    s.clear(ball,wall);
    return result;
}

// A sphere keeps the contact geometry unchanged when the material frame turns.
// With no angular response and unit mass, the manifold impulses close the
// velocity balance directly. This tests stock SI, including its non-unit axes.
btScalar sliding(const d6::Session& session,Backend backend,bool rotated,bool anisotropic) {
    btSphereShape sphere(btScalar(.5));
    btStaticPlaneShape plane(Y,0);
    btRigidBody ball(1,nullptr,&sphere,zero),floor(0,nullptr,&plane,zero);
    ball.setCenterOfMassPose(Y*btScalar(.5),btQuaternion(Y,rotated?SIMD_HALF_PI:0));
    const btVector3 initial=4*X-Y;
    ball.setLinearVelocity(initial);
    ball.setFriction(btScalar(.5));
    floor.setFriction(1);
    if (anisotropic)
        ball.setAnisotropicFriction(btVector3(btScalar(.25),1,btScalar(.75)),btCollisionObject::CF_ANISOTROPIC_FRICTION);
    Scene s;
    s.w.addRigidBody(&ball);
    s.w.addRigidBody(&floor);
    auto& r=s.w.getContactRouting();
    CHECK(r.setPairBackend(ball,floor,BT_CONSTRAINT_BACKEND_BULLET).isOk());
    const btScalar drive=s.run(session,backend,ball,16,64);
    CHECK(r.getPairBackend(ball,floor)==BT_CONSTRAINT_BACKEND_BULLET);
    if (backend==Backend::TGS)
        CHECK(s.w.getBulletPreparedContactRowCount()>0 && s.w.getInterleavedIterationCount()>0);
    CHECK(s.dispatcher.getNumManifolds()==1);
    const auto& m=*s.dispatcher.getManifoldByIndexInternal(0);
    CHECK(m.getNumContacts()==1);
    CHECK((m.getBody0()==&ball && m.getBody1()==&floor) || (m.getBody1()==&ball && m.getBody0()==&floor));
    const auto& cp=m.getContactPoint(0);
    const btScalar sign=m.getBody0()==&ball?1:-1;
    const auto normal=cp.m_normalWorldOnB*(sign*cp.m_appliedImpulse);
    const auto tangent=(cp.m_lateralFrictionDir1*cp.m_appliedImpulseLateral1+
                        cp.m_lateralFrictionDir2*cp.m_appliedImpulseLateral2)*sign;
    nearValue((normal-Y).length(),0);
    nearValue(cp.m_combinedFriction,btScalar(.5));
    const btScalar scale=anisotropic?(rotated?btScalar(.75):btScalar(.25)):1;
    nearValue((tangent+X*(scale*cp.m_combinedFriction)).length(),0);
    nearValue((ball.getLinearVelocity()-initial-X*drive-normal-tangent).length(),0);
    const btScalar loss=initial.x()+drive-ball.getLinearVelocity().x();
    s.clear(ball,floor);
    return loss;
}
}

int main(int argc,char** argv) try {
    if (argc!=2) return 2;
    d6::Module module;
    d6::Session session;
    CHECK(module.open(argv[1])==D6_OK && module.acquire(session)==D6_OK);
    const Backend routes[]={Backend::PGS,Backend::TGS};
    Flight off[2],on[2];
    btScalar loss[2][3];
    for (int i=0;i<2;++i) {
        off[i]=sweep(session,routes[i],false);
        on[i]=sweep(session,routes[i],true);
        // First touch after 0.75 m, measured against each backend's free flight.
        nearValue(on[i].toi,btScalar(.75)/(off[i].x+1),btScalar(.001));
        nearValue(on[i].impulse,off[i].v,btScalar(.002));
        loss[i][0]=sliding(session,routes[i],false,true);
        loss[i][1]=sliding(session,routes[i],true,true);
        loss[i][2]=sliding(session,routes[i],false,false);
        CHECK(0<loss[i][0] && loss[i][0]<loss[i][1] && loss[i][1]<loss[i][2]);
    }
    session.reset();
    CHECK(module.close()==D6_OK);
    std::printf("SURFACE PASS D6=PGS,TGS ccd_off_x=%.7g,%.7g ccd_on_x=%.7g,%.7g toi=%.7g,%.7g "
                "normal_J=%.7g,%.7g SI_tangent_J_X_Z_iso=%.7g,%.7g,%.7g/%.7g,%.7g,%.7g\n",
                double(off[0].x),double(off[1].x),double(on[0].x),double(on[1].x),
                double(on[0].toi),double(on[1].toi),double(on[0].impulse),double(on[1].impulse),
                double(loss[0][0]),double(loss[0][1]),double(loss[0][2]),
                double(loss[1][0]),double(loss[1][1]),double(loss[1][2]));
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"SURFACE FAIL %s\n",e.what());
    return 1;
}
