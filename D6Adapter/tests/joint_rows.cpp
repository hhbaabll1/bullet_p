// Exercise the live host callback. No preview or manual host re-preparation:
// lastPrepared must retain the input and rows from the actual simulation step.
#include "capture.hpp"
#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
using namespace d6;
const btScalar dt = btScalar(1) / 128;
const float cap = .125f;
const D6MassScale scales = {.5f, 1.25f, .75f, 1.5f};
enum Case {
    Free, Locked, Linear, Slerp, SwingTwist, Cone, Pyramid, LegacySwing,
    Extended, Distance, LinearCap, AngularCap, FullCapacity, Cases
};
const char* const names[] = {
    "free", "locked", "linear+distance", "slerp", "swing+twist", "cone+twist",
    "pyramid", "legacy-swing", "extended-twist", "soft-distance", "linear-cap", "angular-cap", "full-capacity"
};
static_assert(sizeof(names) / sizeof(names[0]) == Cases, "missing case name");
#define CHECK(e) do { if (!(e)) { std::fprintf(stderr, "%s:%d: %s\n", \
    __func__, __LINE__, #e); return false; } } while (0)

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broadphase;
    btSphereShape shape{btScalar(.1)};
    // Both endpoints respond, so a swapped or ignored mass scale is observable.
    btRigidBody a{1, nullptr, &shape, btVector3(1, 1, 1)};
    btRigidBody b{1, nullptr, &shape, btVector3(1, 1, 1)};
    btPhysXTgsDynamicsWorld world{&dispatcher, &broadphase, &config};
    explicit Scene(Case test) {
        if (test != Free && test != LinearCap && test != AngularCap) {
            const btQuaternion rotation = test == Extended
                ? btQuaternion(btVector3(1, 0, 0), btScalar(1.2))
                : btQuaternion(btVector3(0, 1, 0), btScalar(.4));
            a.setCenterOfMassTransform(btTransform(btQuaternion::getIdentity(),
                                                   btVector3(.02f, .1f, .03f)));
            b.setCenterOfMassTransform(btTransform(rotation, btVector3(.42f, .13f, -.7f)));
        }
        world.setGravity(btVector3(0, 0, 0));
        world.setTgsIterations(8, 2);
        world.getSolverInfo().m_numIterations = 10;
        a.setActivationState(DISABLE_DEACTIVATION);
        b.setActivationState(DISABLE_DEACTIVATION);
        world.addRigidBody(&a, 1, 0);
        world.addRigidBody(&b, 1, 0);
    }
};

bool configure(const Session& session, Case test, unsigned forces, Parameters& p) {
    CHECK(Parameters::defaults(session, p) == D6_OK);
    p.desc.limits_are_forces = forces;
    CHECK(p.setMassScale(scales) == D6_OK);
    if (test != Free && test != LinearCap && test != AngularCap) {
        D6Pose a = identityPose(), b = identityPose();
        a.p.x = .3f;
        b.p.y = .2f;
        CHECK(p.setFrame(0, FrameSpace::Com, a) == D6_OK);
        CHECK(p.setFrame(1, FrameSpace::Com, b) == D6_OK);
    }
    const D6Pose target = {{.125f, -.25f, .32f}, {.5f, -.5f, .5f, .5f}};
    const D6Vec3 linear = {.1f, -.15f, .2f}, angular = {.125f, .25f, -.125f};
    const D6Limit bounce = {0, 0, .5f, .625f}, soft = {10, 2, 0, .5f};
    switch (test) {
    case Free:
        break;
    case Locked:
        for (unsigned i = 0; i < 6; ++i)
            CHECK(p.setMotion(Axis(i), Motion::Locked) == D6_OK);
        break;
    case Linear:
        CHECK(p.setDrive(Drive::Z, {12, 3, .6f, 0, 1}) == D6_OK);
        CHECK(p.setTarget(target, linear, angular) == D6_OK);
        CHECK(p.setMotion(Axis::Y, Motion::Limited) == D6_OK);
        CHECK(p.setLinearLimit(Axis::Y, -.1f, .15f, bounce) == D6_OK);
        CHECK(p.setDistance(.2f, 1, p.desc.distance_limit) == D6_OK);
        break;
    case Slerp:
        CHECK(p.setAngularMode(D6_SLERP) == D6_OK);
        CHECK(p.setDrive(Drive::Slerp, {35, 4, 12, 1, 1}) == D6_OK);
        CHECK(p.setTarget(target, linear, angular) == D6_OK);
        break;
    case SwingTwist:
        CHECK(p.setAngularMode(D6_SWING_TWIST) == D6_OK);
        CHECK(p.setDrive(Drive::Swing1, {22, 0, 10, 0, 1}) == D6_OK);
        CHECK(p.setDrive(Drive::Swing2, {0, 3, 11, 1, 0}) == D6_OK);
        CHECK(p.setDrive(Drive::Twist, {12, 1, 12, 0, 1}) == D6_OK);
        CHECK(p.setTarget(target, linear, angular) == D6_OK);
        break;
    case Cone:
        CHECK(p.setMotion(Axis::Twist, Motion::Limited) == D6_OK);
        CHECK(p.setTwistLimit(-.4f, .3f, bounce) == D6_OK);
        CHECK(p.setMotion(Axis::Swing1, Motion::Limited) == D6_OK);
        CHECK(p.setMotion(Axis::Swing2, Motion::Limited) == D6_OK);
        CHECK(p.setCone(.15f, .5f, p.desc.swing_limit) == D6_OK);
        break;
    case Pyramid:
        CHECK(p.setMotion(Axis::Swing1, Motion::Limited) == D6_OK);
        CHECK(p.setMotion(Axis::Swing2, Motion::Limited) == D6_OK);
        p.desc.cone_enabled = 0;
        CHECK(p.setPyramid(-.5f, .2f, -.5f, .5f, p.desc.pyramid_limit) == D6_OK);
        break;
    case LegacySwing:
        CHECK(p.setMotion(Axis::Swing1, Motion::Locked) == D6_OK);
        CHECK(p.setDrive(Drive::Swing, {11, 2, 10, 0, 1}) == D6_OK);
        break;
    case Extended:
        p.desc.extended_limits = 1;
        CHECK(p.setMotion(Axis::Twist, Motion::Limited) == D6_OK);
        break;
    case Distance:
        CHECK(p.setMotion(Axis::X, Motion::Limited) == D6_OK);
        p.desc.linear_intervals_enabled = 0;
        CHECK(p.setDistance(.02f, 1, soft) == D6_OK);
        break;
    case FullCapacity:
        for (unsigned i=0;i<6;++i) CHECK(p.setMotion(Axis(i),Motion::Limited)==D6_OK);
        for (auto slot:{Drive::X,Drive::Y,Drive::Z,Drive::Slerp})
            CHECK(p.setDrive(slot,{14,3,2,0,1})==D6_OK);
        CHECK(p.setAngularMode(D6_SLERP)==D6_OK && p.setTarget(target,linear,angular)==D6_OK);
        CHECK(p.setDistance(.25f,1,bounce)==D6_OK);
        CHECK(p.setCone(.15f,.5f,bounce)==D6_OK);
        CHECK(p.setPyramid(-.5f,.2f,-.5f,.5f,bounce)==D6_OK);
        break;
    case LinearCap:
    case AngularCap: {
        // A single saturated row at the COM. Impulse units apply the cap
        // directly, force units multiply it by the entire step (not a substep).
        D6Pose goal = identityPose();
        if (test == LinearCap) goal.p.x = .5f;
        else {
            goal.q = {.6f, 0, 0, .8f};
            CHECK(p.setAngularMode(D6_SWING_TWIST) == D6_OK);
        }
        CHECK(p.setDrive(test == LinearCap ? Drive::X : Drive::Twist,
                         {1024, 16, cap, 0, 1}) == D6_OK);
        CHECK(p.setTarget(goal, {0, 0, 0}, {0, 0, 0}) == D6_OK);
        break;
    }
    default: return false;
    }
    return true;
}

bool same(D6Vec3 a, D6Vec3 b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}
bool same(D6MassScale a, D6MassScale b) {
    return a.linear0 == b.linear0 && a.angular0 == b.angular0 &&
           a.linear1 == b.linear1 && a.angular1 == b.angular1;
}
bool same(const D6RowV1& a, const D6RowV1& b) {
    return a.kind == b.kind && a.axis == b.axis && a.flags == b.flags && a.solve_hint == b.solve_hint &&
           same(a.linear0, b.linear0) && same(a.linear1, b.linear1) &&
           same(a.angular0, b.angular0) && same(a.angular1, b.angular1) &&
           a.geometric_error == b.geometric_error && a.velocity_target == b.velocity_target &&
           a.min_impulse == b.min_impulse && a.max_impulse == b.max_impulse &&
           (!(a.flags & (D6_SPRING | D6_RESTITUTION)) || (a.mod0 == b.mod0 && a.mod1 == b.mod1));
}
float dot(D6Quat a, D6Quat b) {
    return a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w;
}
bool closeTo(btScalar actual, btScalar expected) {
    return btFabs(actual - expected) <= btScalar(2e-5) * btFabs(expected) + btScalar(1e-7);
}
bool saturated(const Scene& scene, const JointInfo& info, const D6BatchV1& batch,
               bool angular, unsigned forces) {
    CHECK(batch.count == 1);
    const D6RowV1& r = batch.rows[0];
    CHECK(r.kind == unsigned(angular ? D6_ROW_ANGULAR_DRIVE : D6_ROW_DRIVE));
    CHECK((r.flags & D6_DRIVE_LIMIT) && (r.flags & D6_OUTPUT_FORCE));
    CHECK(r.min_impulse == -cap && r.max_impulse == cap);
    const btScalar impulse = cap * (forces ? dt : btScalar(1));
    const btVector3& a = angular ? scene.a.getAngularVelocity() : scene.a.getLinearVelocity();
    const btVector3& b = angular ? scene.b.getAngularVelocity() : scene.b.getLinearVelocity();
    CHECK(a.x() < 0 && b.x() > 0);
    CHECK(closeTo(-a.x(), impulse * (angular ? scales.angular0 : scales.linear0)));
    CHECK(closeTo(b.x(), impulse * (angular ? scales.angular1 : scales.linear1)));
    CHECK(closeTo(btFabs((angular ? info.torque : info.force).x()), impulse / dt));
    return true;
}

struct Coverage {
    unsigned kinds = 0, flags = 0, rows = 0;
};

// Capture the unmodified callback pair before replaying it through the provider.
// The independent D6 reader consumes the V1 objects without any host headers.
bool run(const Session& session, Backend route, unsigned forces, Case test, Coverage& coverage,
         std::FILE* pairs) {
    Scene scene(test);
    Parameters p;
    CHECK(configure(session, test, forces, p));
    const D6Pose a = pose(scene.a.getCenterOfMassTransform());
    const D6Pose b = pose(scene.b.getCenterOfMassTransform());
    Joint joint;
    CHECK(joint.create(session, scene.world, 101, &scene.a, &scene.b, p, route) == D6_OK);
    if (test == Extended) {
        const D6Quat negative = {-b.q.x, -b.q.y, -b.q.z, -b.q.w};
        CHECK(joint.resetContinuity(&negative) == D6_OK);
    }
    auto* host = scene.world.getConstraintLifecycle().find(101);
    CHECK(host && scene.world.getConstraintBackend(host) ==
          (route == Backend::TGS ? BT_CONSTRAINT_BACKEND_PHYSX_TGS : BT_CONSTRAINT_BACKEND_BULLET));
    CHECK(scene.world.stepSimulation(dt, 0) == 1);
    CHECK(scene.world.getTgsStatus().isOk() && host->getStatus().isOk());
    JointInfo info;
    CHECK(joint.info(info) == D6_OK && info.backend == route && !info.broken);
    CHECK(info.hasLastBatch && info.prepareCalls == 1 && info.lastStatus == D6_OK);
    CHECK(bool(info.hostFlags & BT_PX_DRIVE_LIMITS_ARE_FORCES) == bool(forces));
    CHECK(bool(info.hostFlags & BT_PX_ENABLE_EXTENDED_LIMITS) == (test == Extended));
    CHECK(std::isfinite(info.force.length2()) && std::isfinite(info.torque.length2()));
    CHECK(std::isfinite(scene.a.getLinearVelocity().length2() + scene.b.getLinearVelocity().length2()));
    CHECK(std::isfinite(scene.a.getAngularVelocity().length2() + scene.b.getAngularVelocity().length2()));

    D6InputV1 input = {};
    D6BatchV1 actual = {}, expected = {};
    CHECK(joint.lastPrepared(input, actual) == D6_OK);
    CHECK(input.version == D6PREP_ABI_V1 && input.size == sizeof(input));
    CHECK(std::memcmp(&input.desc, &p.desc, sizeof(p.desc)) == 0);
    CHECK(same(input.body[0].p, a.p) && same(input.body[1].p, b.p));
    const float signedAlignment = dot(input.body[0].q, a.q) * dot(input.body[1].q, b.q);
    CHECK(test == Extended ? signedAlignment < -.99999f : signedAlignment > .99999f);
    CHECK(writePair(pairs,route,"case",unsigned(test),input,actual));
    CHECK(session.prepare(input, expected) == D6_OK);
    CHECK(actual.version == expected.version && actual.size == expected.size);
    CHECK(actual.count == expected.count && actual.count <= D6PREP_MAX_ROWS);
    CHECK(actual.locked == expected.locked && actual.limited == expected.limited &&
          actual.driving == expected.driving);
    CHECK(same(actual.mass_scale, scales) && same(actual.mass_scale, expected.mass_scale));
    CHECK(same(actual.anchor[0], expected.anchor[0]) && same(actual.anchor[1], expected.anchor[1]));
    CHECK(same(actual.body0_world_offset, expected.body0_world_offset));
    CHECK((test == Free) == (actual.count == 0));
    CHECK(scene.world.getTgsPreparedRowCount() == (route == Backend::TGS ? int(actual.count) : 0));
    if (test == FullCapacity) {
        CHECK(actual.count==D6PREP_MAX_ROWS);
        D6BatchV1 unchanged={};
        unchanged.count=123;
        CHECK(session.prepare(input,unchanged,D6PREP_MAX_ROWS-1)==D6_CAPACITY && unchanged.count==123);
    }
    if (test == Locked) CHECK(actual.count == 6 && actual.locked == 63);
    if (test == Distance) CHECK(actual.count == 1 && actual.rows[0].kind == D6_ROW_DISTANCE);
    if (test == LinearCap || test == AngularCap)
        CHECK(saturated(scene, info, actual, test == AngularCap, forces));
    for (unsigned i = 0; i < actual.count; ++i) {
        const D6RowV1& row = actual.rows[i];
        CHECK(row.kind <= D6_ROW_DISTANCE && same(row, expected.rows[i]));
        coverage.kinds |= 1u << row.kind;
        coverage.flags |= row.flags;
        ++coverage.rows;
    }
    CHECK(joint.destroy() == D6_OK && scene.world.getNumConstraints() == 0);
    return true;
}
// Reconfigure one live registration without recreating bodies or the host object.
bool allMotions(const Session& session,Backend route,std::FILE* pairs) {
    Scene scene(Free);
    Joint joint;
    Parameters p;
    CHECK(Parameters::defaults(session,p)==D6_OK);
    CHECK(joint.create(session,scene.world,201,&scene.a,&scene.b,p,route)==D6_OK);
    const auto* host=scene.world.getConstraintLifecycle().find(201);
    unsigned total=0;
    for (unsigned code=0;code<729;++code) {
        unsigned locked=0, limited=0, k=code;
        for (unsigned i=0;i<6;++i,k/=3) {
            CHECK(p.setMotion(Axis(i),Motion(k%3))==D6_OK);
            if (k%3==D6_LOCKED) locked|=1u<<i;
            if (k%3==D6_LIMITED) limited|=1u<<i;
        }
        CHECK(joint.update(p)==D6_OK);
        CHECK(scene.world.stepSimulation(dt,0)==1 && scene.world.getTgsStatus().isOk());
        CHECK(host && host->getStatus().isOk() && host==scene.world.getConstraintLifecycle().find(201));
        D6InputV1 input;
        D6BatchV1 actual,oracle;
        JointInfo info;
        CHECK(joint.lastPrepared(input,actual)==D6_OK && joint.info(info)==D6_OK);
        CHECK(info.revision==code+2 && info.prepareCalls==code+1 && info.backend==route);
        CHECK(actual.locked==locked && actual.limited==limited && actual.driving==0);
        CHECK(std::memcmp(&input.desc,&p.desc,sizeof(p.desc))==0);
        CHECK(writePair(pairs,route,"motion",code,input,actual));
        CHECK(session.prepare(input,oracle)==D6_OK && oracle.count==actual.count);
        for (unsigned i=0;i<actual.count;++i) CHECK(same(actual.rows[i],oracle.rows[i]));
        total+=actual.count;
    }
    std::printf("live_motion backend=%s updates=729 rows=%u registrations=1\n",
                route==Backend::TGS?"TGS":"PGS",total);
    CHECK(total==4131 && joint.destroy()==D6_OK);
    return true;
}
bool suite(const Session& session, Backend route, unsigned forces, std::FILE* pairs) {
    const char* name = route == Backend::TGS ? "TGS" : "PGS";
    Coverage coverage;
    for (unsigned i = 0; i < Cases; ++i) {
        if (!run(session, route, forces, Case(i), coverage, pairs)) {
            std::fprintf(stderr, "%s limits_are_forces=%u case=%s\n", name, forces, names[i]);
            return false;
        }
    }
    std::printf("joint_rows backend=%s limits_are_forces=%u steps=%u exact_rows=%u "
                "row_kind_mask=0x%x flags=0x%x\n",
                name, forces, unsigned(Cases), coverage.rows, coverage.kinds, coverage.flags);
    CHECK(coverage.kinds == (1u << (D6_ROW_DISTANCE + 1)) - 1);
    const unsigned required = D6_SPRING | D6_ACCELERATION | D6_RESTITUTION |
                              D6_KEEP_BIAS | D6_OUTPUT_FORCE | D6_DRIVE_LIMIT | D6_ANGULAR;
    CHECK((coverage.flags & required) == required);
    return true;
}

bool exercise(const Session& session,std::FILE* pairs) {
    if (pairs) CHECK(std::fwrite("D6PAIR01",1,8,pairs)==8);
    bool ok=allMotions(session,Backend::PGS,pairs) && allMotions(session,Backend::TGS,pairs);
    for (unsigned forces = 0; forces <= 1; ++forces) {
        if (!suite(session, Backend::PGS, forces, pairs)) ok = false;
        if (!suite(session, Backend::TGS, forces, pairs)) ok = false;
    }
    return ok;
}
}

int main(int argc, char** argv) {
    if (argc != 2 && argc != 3) {
        std::fprintf(stderr, "Usage: %s /absolute/path/libD6Prep.so [new-pairs-file]\n", argv[0]);
        return 2;
    }
    d6::Module module;
    d6::Session session;
    if (module.open(argv[1]) != D6_OK || module.acquire(session) != D6_OK) return 1;
    std::FILE* pairs = argc == 3 ? std::fopen(argv[2],"wbx") : nullptr;
    if (argc == 3 && !pairs) {
        std::perror(argv[2]);
        return 1;
    }
    bool ok=exercise(session,pairs);
    if (pairs && std::fclose(pairs)!=0) {
        std::perror(argv[2]);
        ok=false;
    }
    session.reset();
    return module.close() == D6_OK && ok ? 0 : 1;
}
