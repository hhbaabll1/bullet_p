/* Identical 4-constraint (A, B, C, D) + ground friction benchmark on native PhysX 5.6.1 SDK.
 *   --solver pgs : Group 2 (Native PhysX 5.6.1 CPU PGS: PxSolverType::ePGS)
 *   --solver tgs : Group 3 (Native PhysX 5.6.1 CPU TGS: PxSolverType::eTGS)
 */
#include "PxPhysicsAPI.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace physx;

#define PX_REQUIRE(cond) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "[PHYSX BENCH FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        std::exit(1); \
    } \
} while (0)

static PxRigidDynamic* createAlignedPxBox(PxPhysics& physics, PxScene& scene, PxMaterial& mat,
                                          PxReal mass, const PxVec3& halfExtents,
                                          const PxVec3& pos, PxU32 posIters, PxU32 velIters)
{
    PxRigidDynamic* body = physics.createRigidDynamic(PxTransform(pos));
    PX_REQUIRE(body != nullptr);
    PxShape* shape = PxRigidActorExt::createExclusiveShape(*body, PxBoxGeometry(halfExtents), mat);
    PX_REQUIRE(shape != nullptr);
    shape->setContactOffset(0.02f);
    shape->setRestOffset(0.0f);

    const PxVec3 full = 2.0f * halfExtents;
    const PxReal k = mass / 12.0f;
    body->setMass(mass);
    body->setCMassLocalPose(PxTransform(PxIdentity));
    body->setMassSpaceInertiaTensor(PxVec3(
        k * (full.y * full.y + full.z * full.z),
        k * (full.x * full.x + full.z * full.z),
        k * (full.x * full.x + full.y * full.y)));
    body->setLinearDamping(0.0f);
    body->setAngularDamping(0.0f);
    body->setSleepThreshold(0.0f);
    body->setSolverIterationCounts(posIters, velIters);
    scene.addActor(*body);
    return body;
}

int main(int argc, char** argv)
{
    bool useTgs = true;
    double totalTime = 5.0;
    int totalFrames = 1000;
    int posIters = 8;
    int velIters = 2;

    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--solver") == 0 && i + 1 < argc)
        {
            const char* s = argv[++i];
            if (std::strcmp(s, "pgs") == 0) useTgs = false;
            else if (std::strcmp(s, "tgs") == 0) useTgs = true;
            else { std::fprintf(stderr, "Unknown --solver %s\n", s); return 1; }
        }
        else if (std::strcmp(argv[i], "--total-time") == 0 && i + 1 < argc)
            totalTime = std::atof(argv[++i]);
        else if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc)
            totalFrames = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "--pos-iters") == 0 && i + 1 < argc)
            posIters = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "--vel-iters") == 0 && i + 1 < argc)
            velIters = std::atoi(argv[++i]);
    }

    const PxReal dt = PxReal(totalTime / double(totalFrames));

    PxDefaultAllocator allocator;
    PxDefaultErrorCallback errorCallback;
    PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, allocator, errorCallback);
    PX_REQUIRE(foundation != nullptr);
    PxPhysics* physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    PX_REQUIRE(physics != nullptr);

    PxDefaultCpuDispatcher* dispatcher = PxDefaultCpuDispatcherCreate(0);
    PxSceneDesc sceneDesc(physics->getTolerancesScale());
    sceneDesc.gravity = PxVec3(0.0f, -9.81f, 0.0f);
    sceneDesc.cpuDispatcher = dispatcher;
    sceneDesc.filterShader = PxDefaultSimulationFilterShader;
    sceneDesc.solverType = useTgs ? PxSolverType::eTGS : PxSolverType::ePGS;
    sceneDesc.flags |= PxSceneFlag::eENABLE_PCM;

    PxScene* scene = physics->createScene(sceneDesc);
    PX_REQUIRE(scene != nullptr);

    PxMaterial* mat = physics->createMaterial(0.4f, 0.4f, 0.0f);
    mat->setFrictionCombineMode(PxCombineMode::eAVERAGE);

    PxRigidStatic* ground = physics->createRigidStatic(PxTransform(PxVec3(0.0f, -0.10f, 0.0f)));
    PxShape* groundShape = PxRigidActorExt::createExclusiveShape(*ground, PxBoxGeometry(5.0f, 0.10f, 2.0f), *mat);
    groundShape->setContactOffset(0.02f);
    groundShape->setRestOffset(0.0f);
    scene->addActor(*ground);

    PxRigidStatic* base = physics->createRigidStatic(PxTransform(PxVec3(0.0f, 0.45f, 0.0f)));
    PxShape* baseShape = PxRigidActorExt::createExclusiveShape(*base, PxBoxGeometry(0.05f, 0.05f, 0.05f), *mat);
    baseShape->setContactOffset(0.02f);
    baseShape->setRestOffset(0.0f);
    scene->addActor(*base);

    const PxU32 pIt = useTgs ? PxU32(posIters) : PxU32(posIters + velIters);
    const PxU32 vIt = useTgs ? PxU32(velIters) : 1u;

    PxRigidDynamic* crank    = createAlignedPxBox(*physics, *scene, *mat, 1.5f, PxVec3(0.09f, 0.025f, 0.025f), PxVec3(0.09f, 0.45f, 0.0f),  pIt, vIt);
    PxRigidDynamic* slider   = createAlignedPxBox(*physics, *scene, *mat, 2.0f, PxVec3(0.12f, 0.08f,  0.08f),  PxVec3(0.60f, 0.08f, 0.0f),  pIt, vIt);
    PxRigidDynamic* pendulum = createAlignedPxBox(*physics, *scene, *mat, 0.4f, PxVec3(0.03f, 0.06f,  0.03f),  PxVec3(0.60f, 0.22f, 0.22f), pIt, vIt);
    PxRigidDynamic* cargo    = createAlignedPxBox(*physics, *scene, *mat, 0.8f, PxVec3(0.10f, 0.08f,  0.08f),  PxVec3(0.28f, 0.08f, 0.0f),  pIt, vIt);

    // Local +X -> World +Z (-90 deg around +Y); Local +X -> World -Y (-90 deg around +Z)
    const PxQuat qLocalXToWorldZ(-PxHalfPi, PxVec3(0.0f, 1.0f, 0.0f));
    const PxQuat qLocalXToDownY(-PxHalfPi, PxVec3(0.0f, 0.0f, 1.0f));

    // A: PxRevoluteJoint
    PxRevoluteJoint* jA = PxRevoluteJointCreate(*physics,
        base,  PxTransform(PxVec3(0.0f, 0.0f, 0.0f), qLocalXToWorldZ),
        crank, PxTransform(PxVec3(-0.09f, 0.0f, 0.0f), qLocalXToWorldZ));
    jA->setDriveVelocity(3.0f);
    jA->setDriveForceLimit(35.0f);
    jA->setRevoluteJointFlag(PxRevoluteJointFlag::eDRIVE_ENABLED, true);
    jA->setConstraintFlag(PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES, true);
    jA->setConstraintFlag(PxConstraintFlag::eCOLLISION_ENABLED, false);

    // B: PxDistanceJoint
    const PxReal rodLength = (PxVec3(0.60f, 0.08f, 0.0f) - PxVec3(0.18f, 0.45f, 0.0f)).magnitude();
    PxDistanceJoint* jB = PxDistanceJointCreate(*physics,
        crank,  PxTransform(PxVec3(0.09f, 0.0f, 0.0f)),
        slider, PxTransform(PxVec3(0.0f, 0.0f, 0.0f)));
    jB->setMinDistance(rodLength);
    jB->setMaxDistance(rodLength);
    jB->setDistanceJointFlag(PxDistanceJointFlag::eMIN_DISTANCE_ENABLED, true);
    jB->setDistanceJointFlag(PxDistanceJointFlag::eMAX_DISTANCE_ENABLED, true);
    jB->setConstraintFlag(PxConstraintFlag::eCOLLISION_ENABLED, false);

    // C: PxD6Joint side guide (X LIMITED [-0.8, 0.8], Y FREE, Z & Angles LOCKED)
    PxD6Joint* jC = PxD6JointCreate(*physics,
        base,   PxTransform(PxVec3(0.60f, -0.37f, 0.0f)),
        slider, PxTransform(PxVec3(0.0f, 0.0f, 0.0f)));
    jC->setMotion(PxD6Axis::eX, PxD6Motion::eLIMITED);
    jC->setMotion(PxD6Axis::eY, PxD6Motion::eFREE);
    jC->setLinearLimit(PxD6Axis::eX, PxJointLinearLimitPair(physics->getTolerancesScale(), -0.8f, 0.8f));
    jC->setConstraintFlag(PxConstraintFlag::eCOLLISION_ENABLED, false);

    // D: PxSphericalJoint with 0.5 rad cone limit
    PxSphericalJoint* jD = PxSphericalJointCreate(*physics,
        slider,   PxTransform(PxVec3(0.0f, 0.22f, 0.22f), qLocalXToDownY),
        pendulum, PxTransform(PxVec3(0.0f, 0.08f, 0.0f),  qLocalXToDownY));
    jD->setLimitCone(PxJointLimitCone(0.5f, 0.5f));
    jD->setSphericalJointFlag(PxSphericalJointFlag::eLIMIT_ENABLED, true);
    jD->setConstraintFlag(PxConstraintFlag::eCOLLISION_ENABLED, false);

    std::printf("frame,time_s,crank_x,crank_y,slider_x,slider_vx,pend_x,cargo_x,step_us\n");
    std::printf("0,0.000000,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,0.00\n",
                double(crank->getGlobalPose().p.x),
                double(crank->getGlobalPose().p.y),
                double(slider->getGlobalPose().p.x),
                double(slider->getLinearVelocity().x),
                double(pendulum->getGlobalPose().p.x),
                double(cargo->getGlobalPose().p.x));

    double sumUs = 0.0;
    for (int frame = 1; frame <= totalFrames; ++frame)
    {
        const auto t0 = std::chrono::steady_clock::now();
        scene->simulate(dt);
        scene->fetchResults(true);
        const auto t1 = std::chrono::steady_clock::now();
        const double stepUs = std::chrono::duration<double, std::micro>(t1 - t0).count();
        sumUs += stepUs;

        std::printf("%d,%.6f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.2f\n",
                    frame, frame * double(dt),
                    double(crank->getGlobalPose().p.x),
                    double(crank->getGlobalPose().p.y),
                    double(slider->getGlobalPose().p.x),
                    double(slider->getLinearVelocity().x),
                    double(pendulum->getGlobalPose().p.x),
                    double(cargo->getGlobalPose().p.x),
                    stepUs);
    }

    std::fprintf(stderr, "[physx_native %s] frames=%d, T=%.3fs, dt=%.6fs, total_ms=%.3f, avg_us=%.2f, slider_x=%.6f, cargo_x=%.6f\n",
                 useTgs ? "tgs" : "pgs", totalFrames, totalTime, double(dt),
                 sumUs / 1000.0, sumUs / totalFrames,
                 double(slider->getGlobalPose().p.x),
                 double(cargo->getGlobalPose().p.x));

    jD->release();
    jC->release();
    jB->release();
    jA->release();
    scene->release();
    dispatcher->release();
    mat->release();
    physics->release();
    foundation->release();
    return 0;
}
