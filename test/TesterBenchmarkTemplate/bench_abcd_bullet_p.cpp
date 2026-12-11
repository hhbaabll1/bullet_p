/* Reference 4-constraint (A, B, C, D) + multi-body contact friction benchmark for bullet_p testers.
 * Scene mechanism:
 *   - Constraint A (Revolute)  : static base <-> crank (velocity motor drive around +Z)
 *   - Constraint B (Distance)  : crank tip <-> slider (rigid connecting rod driving slider)
 *   - Constraint C (D6)        : static base <-> slider (X limited [-0.8,0.8], Y FREE so slider
 *                                presses onto ground under gravity, Z & rotations LOCKED)
 *   - Constraint D (Spherical) : slider <-> 3D pendulum (ball joint with 0.5 rad cone limit)
 *   - Contact & Friction pairs : slider-ground, cargo-ground, and slider pushing cargo!
 *
 * Modes:
 *   --mode bullet_pgs   : Group 1 (Native Bullet DiscreteDynamicsWorld + SI PGS)
 *   --mode full_tgs     : Group 6 (bullet_p full migrated PhysX CPU TGS + CPU PCM + PATCH)
 *   --mode hybrid       : Group 7 (bullet_p same-world hybrid: per-joint & per-contact split)
 *   --backends A,B,C,D  : Custom hybrid joint routing, e.g. T,B,T,B (T=PHYSX_TGS, B=BULLET)
 */
#include "urdf_mjcf_conversion_helpers.h"

#include "BulletCollision/BroadphaseCollision/btDbvtBroadphase.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletDynamics/ConstraintSolver/btConeTwistConstraint.h"
#include "BulletDynamics/ConstraintSolver/btGeneric6DofSpring2Constraint.h"
#include "BulletDynamics/ConstraintSolver/btHingeConstraint.h"
#include "BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h"
#include "BulletDynamics/Dynamics/btDiscreteDynamicsWorld.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"

#include "BulletDynamics/ConstraintSolver/btDistanceConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXSphericalConstraint.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#define REQUIRE(cond) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "[BENCH FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        std::exit(1); \
    } \
} while (0)

enum BenchMode
{
    MODE_BULLET_PGS = 0,
    MODE_FULL_TGS = 1,
    MODE_HYBRID = 2
};

static btRigidBody* createAlignedBoxBody(btDiscreteDynamicsWorld& world,
                                         btScalar mass,
                                         btBoxShape* shape,
                                         const btVector3& comPos,
                                         const btQuaternion& comRot,
                                         btScalar friction)
{
    btVector3 inertia(0, 0, 0);
    if (mass > btScalar(0))
    {
        const btVector3 full = btScalar(2) * shape->getHalfExtentsWithMargin();
        const btScalar k = mass / btScalar(12);
        inertia.setValue(
            k * (full.y() * full.y() + full.z() * full.z()),
            k * (full.x() * full.x() + full.z() * full.z()),
            k * (full.x() * full.x() + full.y() * full.y()));
    }
    btRigidBody::btRigidBodyConstructionInfo info(mass, nullptr, shape, inertia);
    btRigidBody* body = new btRigidBody(info);
    body->setCenterOfMassPose(comPos, comRot);
    body->setFriction(friction);
    body->setRestitution(btScalar(0));
    body->setDamping(btScalar(0), btScalar(0));
    if (mass > btScalar(0))
        body->setActivationState(DISABLE_DEACTIVATION);
    world.addRigidBody(body);
    return body;
}

static bool parseBackends(const char* spec, btConstraintSolverBackend out[4])
{
    int idx = 0;
    for (const char* p = spec; *p && idx < 4; ++p)
    {
        if (*p == ',') continue;
        if (*p == 'T' || *p == 't') out[idx++] = BT_CONSTRAINT_BACKEND_PHYSX_TGS;
        else if (*p == 'B' || *p == 'b') out[idx++] = BT_CONSTRAINT_BACKEND_BULLET;
        else return false;
    }
    return idx == 4;
}

int main(int argc, char** argv)
{
    BenchMode mode = MODE_FULL_TGS;
    btScalar totalTime = btScalar(5.0);
    int totalFrames = 1000;
    int posIters = 8;
    int velIters = 2;
    bool nativeFloat = false;
    btConstraintSolverBackend hybridBackends[4] = {
        BT_CONSTRAINT_BACKEND_PHYSX_TGS, // A: Revolute
        BT_CONSTRAINT_BACKEND_BULLET,    // B: Distance
        BT_CONSTRAINT_BACKEND_PHYSX_TGS, // C: D6 guide
        BT_CONSTRAINT_BACKEND_BULLET     // D: Spherical pendulum
    };

    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--mode") == 0 && i + 1 < argc)
        {
            const char* m = argv[++i];
            if (std::strcmp(m, "bullet_pgs") == 0) mode = MODE_BULLET_PGS;
            else if (std::strcmp(m, "full_tgs") == 0) mode = MODE_FULL_TGS;
            else if (std::strcmp(m, "hybrid") == 0) mode = MODE_HYBRID;
            else { std::fprintf(stderr, "Unknown --mode %s\n", m); return 1; }
        }
        else if (std::strcmp(argv[i], "--backends") == 0 && i + 1 < argc)
            REQUIRE(parseBackends(argv[++i], hybridBackends));
        else if (std::strcmp(argv[i], "--total-time") == 0 && i + 1 < argc)
            totalTime = btScalar(std::atof(argv[++i]));
        else if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc)
            totalFrames = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "--pos-iters") == 0 && i + 1 < argc)
            posIters = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "--vel-iters") == 0 && i + 1 < argc)
            velIters = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "--native-float") == 0)
            nativeFloat = true;
    }

    REQUIRE(totalFrames > 0 && totalTime > btScalar(0));
    const btScalar dt = totalTime / btScalar(totalFrames);
    const int pgsIters = posIters + velIters;

    // ==================== 1. World Construction ====================
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broadphase;
    btSequentialImpulseConstraintSolver nativeSolver;

    btDiscreteDynamicsWorld* world = nullptr;
    btPhysXTgsDynamicsWorld* tgsWorld = nullptr;
    if (mode == MODE_BULLET_PGS)
    {
        world = new btDiscreteDynamicsWorld(&dispatcher, &broadphase, &nativeSolver, &config);
    }
    else
    {
        tgsWorld = new btPhysXTgsDynamicsWorld(&dispatcher, &broadphase, &config);
        tgsWorld->setTgsIterations(posIters, velIters);
        tgsWorld->setTgsNativeFloatArithmetic(nativeFloat);
        world = tgsWorld;
    }

    world->setGravity(btVector3(0, btScalar(-9.81), 0));
    world->getSolverInfo().m_numIterations = pgsIters;
    world->getSolverInfo().m_solverMode &= ~SOLVER_RANDMIZE_ORDER;

    // ==================== 2. Rigid Bodies ====================
    btBoxShape groundShape(btVector3(5.0, 0.10, 2.0));
    btBoxShape baseShape(btVector3(0.05, 0.05, 0.05));
    btBoxShape crankShape(btVector3(0.09, 0.025, 0.025)); // Half-length 0.09 -> crank radius 0.18 m
    btBoxShape sliderShape(btVector3(0.12, 0.08, 0.08));
    btBoxShape pendShape(btVector3(0.03, 0.06, 0.03));
    btBoxShape cargoShape(btVector3(0.10, 0.08, 0.08));

    // Align effective friction mu_eff = 0.4 across Bullet (muA*muB) and PhysX ((muA+muB)/2)
    const btScalar targetEffectiveMu = btScalar(0.4);
    const btScalar bulletBodyFriction = std::sqrt(targetEffectiveMu);

    btRigidBody* ground   = createAlignedBoxBody(*world, 0,             &groundShape, btVector3(0.0, -0.10, 0.0),  btQuaternion::getIdentity(), bulletBodyFriction);
    btRigidBody* base     = createAlignedBoxBody(*world, 0,             &baseShape,   btVector3(0.0,  0.45, 0.0),  btQuaternion::getIdentity(), bulletBodyFriction);
    btRigidBody* crank    = createAlignedBoxBody(*world, btScalar(1.5), &crankShape,  btVector3(0.09, 0.45, 0.0),  btQuaternion::getIdentity(), bulletBodyFriction);
    btRigidBody* slider   = createAlignedBoxBody(*world, btScalar(2.0), &sliderShape, btVector3(0.60, 0.08, 0.0),  btQuaternion::getIdentity(), bulletBodyFriction);
    btRigidBody* pendulum = createAlignedBoxBody(*world, btScalar(0.4), &pendShape,   btVector3(0.60, 0.22, 0.22), btQuaternion::getIdentity(), bulletBodyFriction);
    btRigidBody* cargo    = createAlignedBoxBody(*world, btScalar(0.8), &cargoShape,  btVector3(0.28, 0.08, 0.0),  btQuaternion::getIdentity(), bulletBodyFriction);

    // ==================== 3. Four Constraints (A, B, C, D) ====================
    const btQuaternion qPhysXHingeZ  = btPhysXBenchConvert::rotationAligningLocalXToAxis(btVector3(0, 0, 1));
    const btQuaternion qBulletHingeZ = btPhysXBenchConvert::rotationAligningLocalZToAxis(btVector3(0, 0, 1));
    const btQuaternion qConeDownY    = btPhysXBenchConvert::rotationAligningLocalXToAxis(btVector3(0, -1, 0));

    // Crank tip (0.18, 0.45, 0) to slider pin (0.60, 0.08, 0): L = sqrt(0.42^2 + 0.37^2) = 0.559732 m > (0.37+0.18)=0.55 m
    const btScalar rodLength = (btVector3(0.60, 0.08, 0.0) - btVector3(0.18, 0.45, 0.0)).length();

    btTypedConstraint *cA = nullptr, *cB = nullptr, *cC = nullptr, *cD = nullptr;

    if (mode == MODE_BULLET_PGS)
    {
        // A: Driven Hinge around world +Z
        btHingeConstraint* hA = new btHingeConstraint(*base, *crank,
            btTransform(qBulletHingeZ, btVector3(0, 0, 0)),
            btTransform(qBulletHingeZ, btVector3(-0.09, 0, 0)));
        hA->enableAngularMotor(true, btScalar(3.0), btScalar(35.0) * dt);
        cA = hA;

        // B: Distance connecting rod
        btDistanceConstraint* dB = new btDistanceConstraint(*crank, *slider,
            btVector3(0.09, 0, 0), btVector3(0, 0, 0));
        btDistanceConstraintParameters pB;
        pB.m_minDistance = rodLength;
        pB.m_maxDistance = rodLength;
        pB.m_flags = BT_DISTANCE_MIN_ENABLED | BT_DISTANCE_MAX_ENABLED;
        REQUIRE(dB->setParameters(pB).isOk());
        cB = dB;

        // C: 6-DOF side guide (X limited [-0.8, 0.8], Y FREE so gravity presses slider onto floor, Z & angles LOCKED)
        btGeneric6DofSpring2Constraint* gC = new btGeneric6DofSpring2Constraint(*base, *slider,
            btTransform(btQuaternion::getIdentity(), btVector3(0.60, -0.37, 0.0)),
            btTransform(btQuaternion::getIdentity(), btVector3(0, 0, 0)));
        gC->setLinearLowerLimit(btVector3(-0.8,  1.0, 0.0)); // lower > upper on Y => Y FREE
        gC->setLinearUpperLimit(btVector3( 0.8, -1.0, 0.0));
        gC->setAngularLowerLimit(btVector3(0, 0, 0));
        gC->setAngularUpperLimit(btVector3(0, 0, 0));
        cC = gC;

        // D: Cone-limited ball joint at (0.60, 0.30, 0.22) holding 3D pendulum
        btConeTwistConstraint* ctD = new btConeTwistConstraint(*slider, *pendulum,
            btTransform(qConeDownY, btVector3(0.0, 0.22, 0.22)),
            btTransform(qConeDownY, btVector3(0.0, 0.08, 0.0)));
        ctD->setLimit(btScalar(0.5), btScalar(0.5), SIMD_PI);
        cD = ctD;

        world->addConstraint(cA, true);
        world->addConstraint(cB, true);
        world->addConstraint(cC, true);
        world->addConstraint(cD, true);
    }
    else
    {
        // A: PhysX Revolute around world +Z
        btPhysXRevoluteConstraint* revA = new btPhysXRevoluteConstraint(*base, *crank,
            btTransform(qPhysXHingeZ, btVector3(0, 0, 0)),
            btTransform(qPhysXHingeZ, btVector3(-0.09, 0, 0)));
        btPhysXRevoluteParameters pA;
        pA.m_driveEnabled = true;
        pA.m_driveVelocity = btScalar(3.0);
        pA.m_driveForceLimit = btScalar(35.0);
        pA.m_driveLimitsAreForces = true;
        REQUIRE(revA->setParameters(pA).isOk());
        cA = revA;

        // B: PhysX Distance rod
        btDistanceConstraint* dstB = new btDistanceConstraint(*crank, *slider,
            btVector3(0.09, 0, 0), btVector3(0, 0, 0));
        btDistanceConstraintParameters pB;
        pB.m_minDistance = rodLength;
        pB.m_maxDistance = rodLength;
        pB.m_flags = BT_DISTANCE_MIN_ENABLED | BT_DISTANCE_MAX_ENABLED;
        REQUIRE(dstB->setParameters(pB).isOk());
        cB = dstB;

        // C: PhysX D6 guide (X LIMITED [-0.8, 0.8], Y FREE, Z & Angles LOCKED)
        btPhysXD6Constraint* d6C = new btPhysXD6Constraint(*base, *slider,
            btTransform(btQuaternion::getIdentity(), btVector3(0.60, -0.37, 0.0)),
            btTransform(btQuaternion::getIdentity(), btVector3(0, 0, 0)));
        btPhysXD6Parameters pC;
        pC.m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_LIMITED;
        pC.m_motion[BT_CONSTRAINT_Y] = BT_CONSTRAINT_FREE;
        pC.m_useLinear = true;
        pC.m_linear[0].m_lower = btScalar(-0.8);
        pC.m_linear[0].m_upper = btScalar(0.8);
        REQUIRE(d6C->setParameters(pC).isOk());
        cC = d6C;

        // D: PhysX Spherical with 0.5 rad cone limit
        btPhysXSphericalConstraint* sphD = new btPhysXSphericalConstraint(*slider, *pendulum,
            btTransform(qConeDownY, btVector3(0.0, 0.22, 0.22)),
            btTransform(qConeDownY, btVector3(0.0, 0.08, 0.0)));
        btPhysXSphericalParameters pD;
        pD.m_limitEnabled = true;
        pD.m_yAngle = btScalar(0.5);
        pD.m_zAngle = btScalar(0.5);
        REQUIRE(sphD->setParameters(pD).isOk());
        cD = sphD;

        world->addConstraint(cA, true);
        world->addConstraint(cB, true);
        world->addConstraint(cC, true);
        world->addConstraint(cD, true);

        // Contact routing + Native PhysX CPU PCM scene narrowphase
        btPhysXContactRouting& contacts = tgsWorld->getContactRouting();
        REQUIRE(contacts.setSceneContactGeneration(true).isOk());

        btPhysXContactSceneShapeSettings shapeCfg;
        shapeCfg.m_endpoint.m_contactOffset = btScalar(0.02);
        shapeCfg.m_endpoint.m_restOffset = btScalar(0.0);
        shapeCfg.m_material.m_values.m_staticFriction = targetEffectiveMu;
        shapeCfg.m_material.m_values.m_dynamicFriction = targetEffectiveMu;
        shapeCfg.m_material.m_values.m_restitution = btScalar(0.0);
        shapeCfg.m_material.m_frictionCombine = BT_PHYSX_CONTACT_AVERAGE;
        REQUIRE(contacts.setSceneShapeSettings(*ground,   shapeCfg).isOk());
        REQUIRE(contacts.setSceneShapeSettings(*crank,    shapeCfg).isOk());
        REQUIRE(contacts.setSceneShapeSettings(*slider,   shapeCfg).isOk());
        REQUIRE(contacts.setSceneShapeSettings(*pendulum, shapeCfg).isOk());
        REQUIRE(contacts.setSceneShapeSettings(*cargo,    shapeCfg).isOk());

        if (mode == MODE_FULL_TGS)
        {
            REQUIRE(tgsWorld->setConstraintBackend(cA, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
            REQUIRE(tgsWorld->setConstraintBackend(cB, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
            REQUIRE(tgsWorld->setConstraintBackend(cC, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
            REQUIRE(tgsWorld->setConstraintBackend(cD, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
            REQUIRE(contacts.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, /*patchFriction=*/true).isOk());
        }
        else // MODE_HYBRID
        {
            REQUIRE(tgsWorld->setConstraintBackend(cA, hybridBackends[0]).isOk());
            REQUIRE(tgsWorld->setConstraintBackend(cB, hybridBackends[1]).isOk());
            REQUIRE(tgsWorld->setConstraintBackend(cC, hybridBackends[2]).isOk());
            REQUIRE(tgsWorld->setConstraintBackend(cD, hybridBackends[3]).isOk());

            // Hybrid contact split: slider-ground & slider-cargo use PhysX TGS+PATCH; cargo-ground uses Bullet!
            REQUIRE(contacts.setDefaultBackend(BT_CONSTRAINT_BACKEND_BULLET).isOk());
            btPhysXContactPairSettings pairTgs;
            pairTgs.m_enablePatchFriction = true;
            REQUIRE(contacts.setPairBackend(*slider, *ground, BT_CONSTRAINT_BACKEND_PHYSX_TGS, pairTgs).isOk());
            REQUIRE(contacts.setPairBackend(*slider, *cargo,  BT_CONSTRAINT_BACKEND_PHYSX_TGS, pairTgs).isOk());
        }
    }

    // ==================== 4. Fixed-Dt Simulation Loop & CSV Output ====================
    std::printf("frame,time_s,crank_x,crank_y,slider_x,slider_vx,pend_x,cargo_x,step_us,tgs_joint_rows,bullet_joint_rows,tgs_contact_rows,bullet_contact_rows,fallback_pairs\n");

    std::printf("0,0.000000,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,0.00,0,0,0,0,0\n",
                double(crank->getCenterOfMassPosition().x()),
                double(crank->getCenterOfMassPosition().y()),
                double(slider->getCenterOfMassPosition().x()),
                double(slider->getLinearVelocity().x()),
                double(pendulum->getCenterOfMassPosition().x()),
                double(cargo->getCenterOfMassPosition().x()));

    double sumUs = 0.0;
    for (int frame = 1; frame <= totalFrames; ++frame)
    {
        const auto t0 = std::chrono::steady_clock::now();
        const int stepped = world->stepSimulation(dt, 1, dt);
        const auto t1 = std::chrono::steady_clock::now();
        const double stepUs = std::chrono::duration<double, std::micro>(t1 - t0).count();
        sumUs += stepUs;

        REQUIRE(stepped == 1);

        int tgsJ = 0, bulJ = 0, tgsC = 0, bulC = 0, fbPairs = 0;
        if (tgsWorld)
        {
            const btPhysXContactRouting& contacts = tgsWorld->getContactRouting();
            REQUIRE(tgsWorld->getTgsStatus().isOk());
            REQUIRE(contacts.getStatus().isOk());
            tgsJ = tgsWorld->getTgsPreparedRowCount();
            bulJ = tgsWorld->getBulletPreparedJointRowCount();
            tgsC = contacts.getPreparedNormalRowCount() + contacts.getPreparedFrictionRowCount();
            bulC = tgsWorld->getBulletPreparedContactRowCount();
            fbPairs = contacts.getSceneFallbackPairCount();

            if (mode == MODE_FULL_TGS)
            {
                REQUIRE(bulJ == 0 && bulC == 0 && fbPairs == 0);
            }
        }

        std::printf("%d,%.6f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.2f,%d,%d,%d,%d,%d\n",
                    frame, frame * double(dt),
                    double(crank->getCenterOfMassPosition().x()),
                    double(crank->getCenterOfMassPosition().y()),
                    double(slider->getCenterOfMassPosition().x()),
                    double(slider->getLinearVelocity().x()),
                    double(pendulum->getCenterOfMassPosition().x()),
                    double(cargo->getCenterOfMassPosition().x()),
                    stepUs, tgsJ, bulJ, tgsC, bulC, fbPairs);
    }

    const char* modeName = (mode == MODE_BULLET_PGS) ? "bullet_pgs" : (mode == MODE_FULL_TGS ? "full_tgs" : "hybrid");
    std::fprintf(stderr, "[bullet_p %s] frames=%d, T=%.3fs, dt=%.6fs, total_ms=%.3f, avg_us=%.2f, slider_x=%.6f, cargo_x=%.6f\n",
                 modeName, totalFrames, double(totalTime), double(dt),
                 sumUs / 1000.0, sumUs / totalFrames,
                 double(slider->getCenterOfMassPosition().x()),
                 double(cargo->getCenterOfMassPosition().x()));

    // ==================== 5. Safe Destruction Order ====================
    world->removeConstraint(cD); delete cD;
    world->removeConstraint(cC); delete cC;
    world->removeConstraint(cB); delete cB;
    world->removeConstraint(cA); delete cA;
    world->removeRigidBody(cargo);    delete cargo;
    world->removeRigidBody(pendulum); delete pendulum;
    world->removeRigidBody(slider);   delete slider;
    world->removeRigidBody(crank);    delete crank;
    world->removeRigidBody(base);     delete base;
    world->removeRigidBody(ground);   delete ground;
    delete world;
    return 0;
}
