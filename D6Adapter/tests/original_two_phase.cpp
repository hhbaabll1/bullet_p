// Separate executable: link only the original D6 bridge and its FP32 Bullet.
// No D6Adapter or bullet_p symbols may participate in this reference run.
#include "btPhysXD6DriveConstraint.h"
#include "btPhysXTwoPhase.h"
#include "btBulletDynamicsCommon.h"

#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace {
using namespace physxbridge;
using Joint = btPhysXD6DriveConstraint;
using Report = Joint::ImpulseCacheReport;
using Status = D6ReuseStatus;
static_assert(sizeof(btScalar) == sizeof(float), "original D6 uses FP32 Bullet");

void require(bool ok, const char* what)
{
    if (!ok) throw std::runtime_error(what);
}

// Observe the first iteration of each real phase, including G * lambda.
// Replay the selected kernel on local copies only. A tiny update rounds out
// of the FP32 total 1, so the two policies have different body responses.
class Probe : public TwoPhasePGS {
    TwoPhaseContext& ctx;

    void checkIncrement(const btSolverConstraint& original)
    {
        btSolverBody a = m_tmpSolverBodyPool[original.m_solverBodyIdA];
        btSolverBody b = m_tmpSolverBodyPool[original.m_solverBodyIdB];
        a.internalGetDeltaLinearVelocity().setZero();
        a.internalGetDeltaAngularVelocity().setZero();
        b.internalGetDeltaLinearVelocity().setZero();
        b.internalGetDeltaAngularVelocity().setZero();
        btSolverConstraint row = original;
        const float tiny = std::ldexp(1.f, -25);
        row.m_rhs = tiny;
        row.m_appliedImpulse = 1;
        getActiveConstraintRowSolverGeneric()(a, b, row);
        require(btScalar(row.m_appliedImpulse) == 1, "FP32 total must round to one");
        require(b.getDeltaLinearVelocity().x() == (ctx.useStoredPgsImpulseDelta ? 0 : -tiny),
                "selected generic kernel used the wrong impulse increment");
    }

    btScalar solveSingleIteration(int iteration, btCollisionObject** objects, int no,
        btPersistentManifold** manifolds, int nm, btTypedConstraint** joints, int nj,
        const btContactSolverInfo& info, btIDebugDraw* draw) override
    {
        if (iteration == 0 && m_tmpSolverNonContactConstraintPool.size()) {
            require(nm == 0 && nj == 1 && m_tmpSolverNonContactConstraintPool.size() == 1,
                    "expected one isolated D6 row");
            const auto& row = m_tmpSolverNonContactConstraintPool[0];
            require(row.m_originalContactPoint == joints[0] && ctx.find(joints[0]),
                    "row owner is not registered");
            const int phase = ctx.positionPhases == ctx.velocityPhases ? 0 : 1;
            require(phase == entries % 2, "position/velocity order");
            seed[phase] = btScalar(row.m_appliedImpulse);
            const auto& body = m_tmpSolverBodyPool[row.m_solverBodyIdB];
            require(body.getDeltaLinearVelocity().x() == -seed[phase], "phase seed response");
            checkIncrement(row);
            ++entries;
        }
        return TwoPhasePGS::solveSingleIteration(iteration, objects, no, manifolds, nm,
                                                joints, nj, info, draw);
    }

public:
    int entries = 0;
    float seed[2] = {};
    explicit Probe(TwoPhaseContext& context) : TwoPhasePGS(context), ctx(context) {}
};

D6Drive xLock()
{
    D6Drive p;
    p.axes[0].motion = LinearMotion::Locked;
    return p;
}

struct InjectedFailure {};

struct Scene {
    TwoPhaseContext ctx;
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher;
    btDbvtBroadphase broadphase;
    Probe solver;
    TwoPhaseWorld world;
    btSphereShape shape;
    btRigidBody anchor, body;
    Joint joint;
    int ticks = 0;

    Scene(bool warm, bool restart, bool stored)
        : dispatcher(&config), solver(ctx), world(ctx, &dispatcher, &broadphase, &solver, &config),
          shape(.125f), anchor(0, nullptr, &shape), body(1, nullptr, &shape, btVector3(1, 1, 1)),
          joint(ctx, anchor, body, xLock())
    {
        ctx.warmStartPgs = warm;
        ctx.restartPgsVelocityFromZero = restart;
        ctx.useStoredPgsImpulseDelta = stored;
        ctx.rollbackFailedPgsStep = true;
        ctx.positionIterations = 3;
        ctx.velocityIterations = 2;
        world.setGravity(btVector3(0, 0, 0));
        anchor.setFlags(0);
        body.setFlags(0);
        body.setActivationState(DISABLE_DEACTIVATION);
        btTransform start = btTransform::getIdentity();
        start.setOrigin(btVector3(.125f, 0, 0));
        body.setCenterOfMassTransform(start);
        world.addRigidBody(&anchor, 0, 0);
        world.addRigidBody(&body, 0, 0);
        joint.setImpulseSnapshotEnabled(true);
        joint.setImpulseCacheEnabled(true);
        joint.setForceFeedbackEnabled(true);
        world.addConstraint(&joint, true);
    }

    ~Scene()
    {
        world.removeConstraint(&joint);
        world.removeRigidBody(&body);
        world.removeRigidBody(&anchor);
    }

    // With unit mass and J_B = -X, lambda_p = vx + x/dt, lambda_v = vx.
    // All inputs are dyadic. The first frame distinguishes the two sources.
    D6ImpulseSnapshot step(float dt, float vx, Status admission,
                           const D6ImpulseSnapshot* previous = nullptr)
    {
        const auto serial = ctx.completedFeedbackSubsteps + 1;
        const int entries = solver.entries;
        const float position = vx + body.getCenterOfMassPosition().x() / dt;
        body.setLinearVelocity(btVector3(vx, 0, 0));
        require(world.stepSimulation(dt, 1, dt) == 1, "fixed step count");
        require(ctx.completedFeedbackSubsteps == serial && ctx.positionPhases == serial &&
                ctx.velocityPhases == serial && solver.entries == entries + 2, "phase completion");
        require(body.getCenterOfMassPosition().x() == 0 && body.getLinearVelocity().x() == 0,
                "phase capture/integration");

        D6ImpulseSnapshot snapshot;
        Report report;
        Joint::ForceFeedbackSnapshot feedback;
        require(joint.tryGetImpulseSnapshot(snapshot) && joint.tryGetImpulseCacheReport(report) &&
                joint.tryGetForceFeedback(feedback), "missing committed outputs");
        require(snapshot.substep == serial && snapshot.dt == dt &&
                snapshot.parameterRevision == joint.getParameterRevision() &&
                snapshot.sourceCount == 1 && snapshot.preparedCount == 1, "snapshot identity");
        const auto& entry = snapshot.entries[0];
        require(entry.id.kind == D6DriveRowKind::LinearLock && entry.id.axis == 0 &&
                entry.positionImpulse == position && entry.velocityImpulse == vx &&
                feedback.substep == serial && feedback.value.force.x == vx / dt,
                "source impulse or velocity feedback");
        require(report.substep == serial && report.capture == Status::Ready &&
                report.admission == admission && report.hadHistory == (admission != Status::NoHistory),
                "cache capture/admission");
        if (admission == Status::Ready) {
            const auto& c = report.candidate;
            require(previous && previous->substep + 1 == serial && c.substep == serial &&
                    c.count == 1 && c.position[0] == previous->entries[0].positionImpulse &&
                    c.velocity[0] == previous->entries[0].velocityImpulse, "reuse of source totals");
        }
        const bool warm = ctx.warmStartPgs && admission == Status::Ready;
        const bool restart = ctx.restartPgsVelocityFromZero;
        require(report.positionSeedRows == unsigned(warm) &&
                report.velocitySeedRows == unsigned(warm && restart), "applied seed masks");
        require(solver.seed[0] == (warm ? report.candidate.position[0] : 0) &&
                solver.seed[1] == (!restart ? position : warm ? report.candidate.velocity[0] : 0),
                "actual cold/warm/continuation/restart phase entry");
        return snapshot;
    }

    static void postTick(btDynamicsWorld* world, btScalar)
    {
        Scene& scene = *static_cast<Scene*>(world->getWorldUserInfo());
        if (++scene.ticks == 2) {
            require(scene.body.getCenterOfMassPosition().y() > 0, "fault must follow integration");
            throw InjectedFailure();
        }
    }

    void rollback(float dt)
    {
        body.setLinearVelocity(btVector3(4, 2, 0));
        const auto pose = body.getCenterOfMassTransform();
        const auto velocity = body.getLinearVelocity();
        const auto serial = ctx.completedFeedbackSubsteps;
        const int entries = solver.entries;
        world.setInternalTickCallback(postTick, this, false);
        bool caught = false;
        try { world.stepSimulation(2 * dt, 2, dt); }
        catch (const InjectedFailure&) { caught = true; }
        world.setInternalTickCallback(nullptr, nullptr, false);
        require(caught && ticks == 2 && solver.entries == entries + 4, "second post-tick failure");
        require(body.getCenterOfMassTransform() == pose && body.getLinearVelocity() == velocity &&
                !ctx.inStep && !ctx.preparing && ctx.positionPhases == serial &&
                ctx.velocityPhases == serial && ctx.completedFeedbackSubsteps == serial,
                "whole public step rollback");
        D6ImpulseSnapshot snapshot;
        Joint::ForceFeedbackSnapshot feedback;
        Report report;
        require(!joint.tryGetImpulseSnapshot(snapshot) && !joint.tryGetImpulseCacheReport(report) &&
                !joint.tryGetForceFeedback(feedback), "failed step leaked outputs");
        step(dt, 4, Status::NoHistory);
    }
};
} // namespace

int main()
{
    int mode = 0;
    try {
        for (; mode < 8; ++mode) {
            const bool warm = mode & 1, restart = mode & 2, stored = mode & 4;
            Scene scene(warm, restart, stored);
            const float dt = 1.f / 32;
            const auto first = scene.step(dt, 1, Status::NoHistory);
            scene.step(dt, 2, Status::Ready, &first);
            const float p = scene.solver.seed[0], v = scene.solver.seed[1];
            scene.step(dt / 2, 3, Status::TimeStepChanged);
            scene.rollback(dt / 2);
            std::printf("original_two_phase warm=%d restart=%d stored=%d seeds=(%g,%g) "
                        "kernel_checks=%d rollback=PASS\n", warm, restart, stored, p, v,
                        scene.solver.entries);
        }
        std::puts("PASS original_two_phase modes=8 snapshot reuse warm_start "
                  "velocity_restart stored_impulse_delta rollback cold_retry");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "FAIL original_two_phase mode=%d %s\n", mode, error.what());
    } catch (...) {
        std::fprintf(stderr, "FAIL original_two_phase mode=%d unexpected exception\n", mode);
    }
    return 1;
}
