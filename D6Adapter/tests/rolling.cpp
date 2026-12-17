#include "tgs_common.hpp"

namespace tgs {
Run current;
Inputs si;
}

namespace {
using d6::Backend;
using tgs::X;
using tgs::Y;
using tgs::dt;
using tgs::zero;
enum Material { Disabled, ZeroX, LocalX, LocalZ, Isotropic };

void closeVector(const btVector3& actual,const btVector3& expected) {
    if (!((actual-expected).length()<btScalar(5e-5))) {
        std::fprintf(stderr,"actual=(%.9g,%.9g,%.9g) expected=(%.9g,%.9g,%.9g) ",
                     double(actual.x()),double(actual.y()),double(actual.z()),
                     double(expected.x()),double(expected.y()),double(expected.z()));
        throw std::runtime_error("rolling impulse balance");
    }
}

// SI does not write rolling impulse back to the manifold. On the direct PGS
// path read its actual angular Jacobians and multipliers before finish().
struct RollingProbe final : btSequentialImpulseConstraintSolver {
    const btRigidBody* ball;
    const btTypedConstraint* motor=nullptr;
    int rows=-1,sweeps=0;
    btVector3 rolling{0,0,0};
    explicit RollingProbe(const btRigidBody& b):ball(&b) {}
    btScalar solveSingleIteration(int i,btCollisionObject** b,int nb,btPersistentManifold** m,int nm,
                                  btTypedConstraint** c,int nc,const btContactSolverInfo& info,
                                  btIDebugDraw* debug) override {
        const auto residual=btSequentialImpulseConstraintSolver::solveSingleIteration(i,b,nb,m,nm,c,nc,info,debug);
        if (!nc && !nm) return residual;
        CHECK(nc==1 && c[0]==motor && nm==1);
        CHECK(m_tmpSolverNonContactConstraintPool.size()==1 && m_tmpSolverContactConstraintPool.size()==1);
        const auto& drive=m_tmpSolverNonContactConstraintPool[0];
        const auto& n=m_tmpSolverContactConstraintPool[0];
        const int id=m_tmpSolverBodyPool[n.m_solverBodyIdA].m_originalBody==ball?n.m_solverBodyIdA:n.m_solverBodyIdB;
        CHECK(m_tmpSolverBodyPool[id].m_originalBody==ball);
        CHECK(drive.m_originalContactPoint==motor && (drive.m_solverBodyIdA==id || drive.m_solverBodyIdB==id));
        ++sweeps;
        rows=m_tmpSolverContactRollingFrictionConstraintPool.size();
        rolling.setZero();
        for (int k=0;k<rows;++k) {
            const auto& r=m_tmpSolverContactRollingFrictionConstraintPool[k];
            CHECK(r.m_frictionIndex==0 && r.m_solverBodyIdA==n.m_solverBodyIdA && r.m_solverBodyIdB==n.m_solverBodyIdB);
            const auto& axis=id==r.m_solverBodyIdA?r.m_relpos1CrossNormal:r.m_relpos2CrossNormal;
            rolling+=axis*btScalar(r.m_appliedImpulse);
        }
        return residual;
    }
};

btScalar run(const d6::Session& session,bool referenced,Backend backend,Material material,int sign,btScalar load) {
    const bool tgsMotor=backend==Backend::TGS;
    btSphereShape sphere(.5f);
    btStaticPlaneShape plane(Y,0);
    btRigidBody ball(1,nullptr,&sphere,btVector3(1,1,1)),floor(0,nullptr,&plane,zero);
    ball.setFlags(0);
    // Rotate only the material frame. The sphere geometry and inertia are isotropic.
    ball.setCenterOfMassPose(Y*btScalar(.5),btQuaternion(Y,material==LocalZ?SIMD_HALF_PI:0));
    const btVector3 initial=X*(4*sign);
    ball.setAngularVelocity(initial);
    ball.setLinearVelocity(-Y*load);
    floor.setFriction(1);
    ball.setFriction(0);
    ball.setRollingFriction(material==Disabled?0:btScalar(.5));
    if (material!=Isotropic)
        ball.setAnisotropicFriction(btVector3(material==ZeroX?0:btScalar(.25),1,btScalar(.75)),
                                    btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION);

    RollingProbe probe(ball);
    tgs::Scene scene(referenced,false);
    auto& w=scene.w;
    w.setConstraintSolver(&probe);
    auto& si=w.getSolverInfo();
    si.m_numIterations=10;
    si.m_solverMode|=SOLVER_USE_WARMSTARTING|SOLVER_USE_2_FRICTION_DIRECTIONS;
    si.m_solverMode&=~(SOLVER_RANDMIZE_ORDER|SOLVER_INTERLEAVE_CONTACT_AND_FRICTION_CONSTRAINTS);
    w.addRigidBody(&ball);
    w.addRigidBody(&floor);
    auto& r=w.getContactRouting();
    CHECK(r.setPairBackend(ball,floor,BT_CONSTRAINT_BACKEND_BULLET).isOk());
    d6::Parameters p;
    CHECK(d6::Parameters::defaults(session,p)==D6_OK);
    p.useForceLimits(true);
    CHECK(p.setDrive(d6::Drive::Twist,{0,128,16,0,1})==D6_OK);
    // The angular drive uses relative velocity A minus B. B is the ball.
    CHECK(p.setTarget(d6::identityPose(),{0,0,0},{-64.f*sign,0,0})==D6_OK);
    d6::Joint motor;
    scene.attach(motor,session,601,nullptr,&ball,p);
    if (!tgsMotor) CHECK(motor.setBackend(backend)==D6_OK);
    CHECK(w.getNumConstraints()==1);
    probe.motor=w.getConstraint(0);
    CHECK(w.getConstraintBackend(w.getConstraint(0))==
          (tgsMotor?BT_CONSTRAINT_BACKEND_PHYSX_TGS:BT_CONSTRAINT_BACKEND_BULLET));
    CHECK(w.stepSimulation(dt,0)==1 && w.getTgsStatus().isOk() && r.getStatus().isOk());
    if (referenced) CHECK(static_cast<d6::World&>(w).lastStatus()==D6_OK);
    CHECK(r.getPairBackend(ball,floor)==BT_CONSTRAINT_BACKEND_BULLET && !r.getSceneFallbackPairCount());
    CHECK(!r.getPreparedNormalRowCount() && !r.getPreparedFrictionRowCount() && !r.getPreparedTorsionalRowCount());
    CHECK(w.getTgsPreparedRowCount()==int(tgsMotor));
    if (tgsMotor) {
        // The host's private SI bridge owns the contact in the interleaved solve.
        CHECK(!probe.sweeps && !w.getBulletPreparedJointRowCount());
        CHECK(w.getBulletPreparedContactRowCount()==1 && w.getInterleavedIterationCount()==10);
    } else {
        CHECK(probe.sweeps>0 && !w.getInterleavedIterationCount());
        // One spin row plus each nonzero tangent when rolling is enabled.
        CHECK(probe.rows==(material==Disabled?0:(material==ZeroX?2:3)));
    }
    CHECK(scene.dispatcher.getNumManifolds()==1);
    const auto& m=*scene.dispatcher.getManifoldByIndexInternal(0);
    CHECK(m.getNumContacts()==1);
    CHECK((m.getBody0()==&ball && m.getBody1()==&floor) || (m.getBody0()==&floor && m.getBody1()==&ball));
    const auto& cp=m.getContactPoint(0);
    CHECK(btFabs(cp.m_appliedImpulse-load)<btScalar(5e-5));
    CHECK(cp.m_combinedRollingFriction==ball.getRollingFriction() && cp.m_combinedSpinningFriction==0);
    CHECK(!cp.m_combinedFriction && !cp.m_appliedImpulseLateral1 && !cp.m_appliedImpulseLateral2);
    closeVector(ball.getLinearVelocity(),zero);
    d6::JointInfo info;
    CHECK(motor.info(info)==D6_OK && info.backend==backend && info.feedbackValid && !info.broken);
    CHECK(info.lastStatus==D6_OK && info.prepareCalls==1);
    const auto drive=info.torqueB*dt;
    closeVector(drive,X*(sign*16*dt));
    closeVector(info.forceB,zero);
    // Unit inertia. Each saturated SI row contributes its unnormalised axis
    // multiplied by min(normal impulse,1) * combined rolling friction.
    const btScalar scale=material==ZeroX?0:(material==LocalX?btScalar(.25):(material==LocalZ?btScalar(.75):1));
    const auto expected=-X*(sign*scale*cp.m_combinedRollingFriction*btMin(load,btScalar(1)));
    const auto measured=ball.getAngularVelocity()-initial-drive;
    closeVector(measured,expected);
    if (!tgsMotor) closeVector(probe.rolling,measured);
    CHECK(motor.destroy()==D6_OK);
    w.removeRigidBody(&floor);
    w.removeRigidBody(&ball);
    return -sign*measured.x();
}
}

int main(int argc,char** argv) try {
    if (argc!=2) return 2;
    d6::Module module;
    d6::Session session;
    CHECK(module.open(argv[1])==D6_OK && module.acquire(session)==D6_OK);
    int cases=0;
    btScalar x=0,z=0,iso=0;
    for (auto backend:{Backend::PGS,Backend::TGS}) for (bool referenced:{false,true})
        for (int sign:{-1,1}) for (btScalar load:{btScalar(.5),btScalar(1.5)}) {
            const auto trial=[&](Material m) {
                ++cases;
                return run(session,referenced,backend,m,sign,load);
            };
            const btScalar off=trial(Disabled),omitted=trial(ZeroX);
            x=trial(LocalX);
            z=trial(LocalZ);
            iso=trial(Isotropic);
            CHECK(off<x && omitted<x && x<z && z<iso);
        }
    session.reset();
    CHECK(module.close()==D6_OK);
    std::printf("ROLLING PASS cases=%d D6=PGS,TGS contact=BulletSI capped_J_X_Z_iso=%.7g,%.7g,%.7g\n",
                cases,double(x),double(z),double(iso));
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"ROLLING FAIL %s\n",e.what());
    return 1;
}
