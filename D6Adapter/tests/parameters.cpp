// D6 parameter contract. No world, Bullet constraints or independent solver.
#include <d6adapter/joint.hpp>
#include <cstdio>
#include <cstring>
#include <limits>

namespace {
using namespace d6;
unsigned checks = 0, negatives = 0, accepted = 0, rejected = 0, rows = 0;
int combination = -1;
#define CHECK(x) do { ++checks; if (!(x)) { \
    std::fprintf(stderr, "parameters:%d combination=%d failed: %s\n", \
                 __LINE__, combination, #x); return 1; } } while (0)

bool same(const D6Drive& a, const D6Drive& b) {
    return a.stiffness == b.stiffness && a.damping == b.damping &&
           a.force_limit == b.force_limit && a.acceleration == b.acceleration &&
           a.output_force == b.output_force;
}
bool same(const D6Limit& a, const D6Limit& b) {
    return a.stiffness == b.stiffness && a.damping == b.damping &&
           a.restitution == b.restitution && a.bounce_threshold == b.bounce_threshold;
}
bool same(const D6DescV1& a, const D6DescV1& b) {
    // V1 is a fixed, packed sequence of float and uint32_t values.
    return std::memcmp(&a, &b, sizeof(a)) == 0;
}

int motions(const Session& session, const Parameters& defaults, D6InputV1 input) {
    const Axis order[] = {Axis::X, Axis::Y, Axis::Z, Axis::Twist, Axis::Swing1, Axis::Swing2};
    const Motion state[] = {Motion::Free, Motion::Limited, Motion::Locked};
    for (combination = 0; combination < 729; ++combination) {
        Parameters p = defaults;
        D6DescV1 expected = input.desc;
        unsigned code = unsigned(combination), locked = 0, limited = 0;
        for (unsigned i = 0; i < 6; ++i) {
            const unsigned m = code % 3;
            code /= 3;
            // Exercise clearing an existing bit as well as setting a new one.
            CHECK(p.setMotion(order[i], state[(m+1)%3]) == D6_OK);
            CHECK(p.setMotion(order[i], state[m]) == D6_OK);
            if (m == D6_LOCKED) locked |= 1u << i;
            if (m == D6_LIMITED) limited |= 1u << i;
            if (i < 3) expected.axis[i].motion = m;
        }
        expected.angular_locked = locked >> 3;
        expected.angular_limited = limited >> 3;
        CHECK(same(p.desc, expected));
        for (unsigned i = 0; i < 6; ++i) {
            Motion m = Motion::Locked;
            CHECK(p.getMotion(order[i], m) == D6_OK);
            CHECK(m == ((locked & (1u << i)) ? Motion::Locked :
                        (limited & (1u << i)) ? Motion::Limited : Motion::Free));
        }
        D6InputV1 candidate = input;
        candidate.desc = expected;
        D6BatchV1 batch = {};
        const D6Status oracle = session.prepare(candidate, batch);
        const D6Status status = p.validate(session);
        CHECK(oracle == D6_OK || oracle == D6_SOURCE_REJECTED);
        CHECK((status == D6_OK) == (oracle == D6_OK));
        if (oracle == D6_OK) {
            CHECK(batch.locked == locked && batch.limited == limited && !batch.driving);
            CHECK(batch.count <= D6PREP_MAX_ROWS);
            if (combination == 0) CHECK(batch.count == 0);
            if (combination == 728) CHECK(batch.count == 6);
            ++accepted;
            rows += batch.count;
        } else {
            CHECK(status == D6_SOURCE_REJECTED || status == D6_INVALID);
            ++rejected;
        }
    }
    combination = -1;
    CHECK(accepted + rejected == 729 && accepted > 0 && rows > 0);
    return 0;
}

int limits(const Session& session, const Parameters& defaults, D6InputV1 input) {
    Parameters p = defaults;
    const D6Limit soft = {24.f, 3.f, 0.f, .25f};
    const D6Limit bounce = {0.f, 0.f, .625f, 1.25f};
    CHECK(p.setLinearLimit(Axis::Y, -.375f, .75f, bounce) == D6_OK);
    CHECK(p.desc.axis[1].lower == -.375f && p.desc.axis[1].upper == .75f);
    CHECK(same(p.desc.axis[1].limit, bounce));
    CHECK(p.setMotion(Axis::Y, Motion::Limited) == D6_OK);
    CHECK(p.setTwistLimit(-.25f, .625f, soft) == D6_OK);
    CHECK(p.desc.twist_lower == -.25f && p.desc.twist_upper == .625f);
    CHECK(same(p.desc.twist_limit, soft));
    CHECK(p.setMotion(Axis::Twist, Motion::Limited) == D6_OK);
    CHECK(p.setDistance(.125f, 2.f, soft) == D6_OK);
    CHECK(p.desc.distance_enabled && p.desc.linear_intervals_enabled);
    CHECK(p.desc.distance == .125f && p.desc.tolerance_length == 2.f);
    CHECK(same(p.desc.distance_limit, soft));
    p.desc.cone_enabled = 0;
    CHECK(p.setCone(.25f, .375f, bounce) == D6_OK);
    CHECK(p.desc.cone_enabled && p.desc.swing_y == .25f && p.desc.swing_z == .375f);
    CHECK(same(p.desc.swing_limit, bounce));
    CHECK(p.setPyramid(-.75f, .5f, -.375f, .625f, soft) == D6_OK);
    CHECK(p.desc.pyramid_enabled && p.desc.cone_enabled && p.desc.angular_limited == 1);
    CHECK(p.desc.pyramid_y_lower == -.75f && p.desc.pyramid_y_upper == .5f);
    CHECK(p.desc.pyramid_z_lower == -.375f && p.desc.pyramid_z_upper == .625f);
    CHECK(same(p.desc.pyramid_limit, soft));
    CHECK(p.setMotion(Axis::Swing1, Motion::Limited) == D6_OK);
    CHECK(p.setMotion(Axis::Swing2, Motion::Limited) == D6_OK);
    // Test the source's own cone/pyramid combination rules, including both on.
    for (unsigned mask = 1; mask <= 3; ++mask) {
        p.enableSwingLimits((mask&1u)!=0,(mask&2u)!=0);
        input.desc = p.desc;
        D6BatchV1 b = {};
        const D6Status rc = session.prepare(input, b);
        CHECK(rc == D6_OK || rc == D6_SOURCE_REJECTED);
        CHECK((p.validate(session) == D6_OK) == (rc == D6_OK));
    }
    p = defaults;
    CHECK(p.setDistance(.0625f, 1.5f, soft) == D6_OK);
    CHECK(p.desc.axis[0].motion == D6_FREE);
    CHECK(p.setMotion(Axis::X, Motion::Limited) == D6_OK);
    input.body[1].p.x = .5f;
    for (unsigned intervals = 0; intervals < 2; ++intervals) {
        p.enableLinearLimits(intervals!=0,true);
        input.desc = p.desc;
        D6BatchV1 b = {};
        CHECK(p.validate(session) == D6_OK);
        CHECK(session.prepare(input, b) == D6_OK);
        unsigned radial = 0, bounds = 0;
        for (unsigned i = 0; i < b.count; ++i) {
            radial += b.rows[i].kind == D6_ROW_DISTANCE;
            bounds += b.rows[i].kind == D6_ROW_LOWER || b.rows[i].kind == D6_ROW_UPPER;
        }
        CHECK(radial == 1 && bounds == 2 * intervals);
    }
    return 0;
}

int drives(const Session& session, const Parameters& defaults, D6InputV1 input) {
    Parameters p = defaults;
    const Drive channels[] = {Drive::X, Drive::Y, Drive::Z, Drive::Twist,
                              Drive::Swing, Drive::Swing1, Drive::Swing2, Drive::Slerp};
    const D6Drive* slots[] = {&p.desc.axis[0].drive, &p.desc.axis[1].drive, &p.desc.axis[2].drive,
        &p.desc.twist, &p.desc.swing, &p.desc.swing1, &p.desc.swing2, &p.desc.slerp};
    D6Drive values[8];
    for (unsigned i = 0; i < 8; ++i) {
        values[i] = D6Drive{10.f+i, .5f+i, 200.f+i, i%2, (i/2)%2};
        CHECK(p.setDrive(channels[i], values[i]) == D6_OK);
        CHECK(p.desc.angular_config == D6_LEGACY);
    }
    // Storage and mode selection are independent. Do not activate all slots in the solver.
    for (unsigned i = 0; i < 8; ++i) {
        D6Drive d = {};
        CHECK(p.getDrive(channels[i], d) == D6_OK);
        CHECK(same(d, values[i]) && same(*slots[i], values[i]));
    }
    p = defaults;
    const D6Pose target = {{.125f, -.25f, .5f}, {.5f, -.5f, .5f, -.5f}};
    CHECK(p.setTarget(target, D6Vec3{1.f, -2.f, 3.f}, D6Vec3{-4.f, 5.f, -6.f}) == D6_OK);
    CHECK(p.desc.axis[0].target_position == .125f && p.desc.axis[1].target_position == -.25f &&
          p.desc.axis[2].target_position == .5f);
    CHECK(p.desc.axis[0].target_velocity == 1 && p.desc.axis[1].target_velocity == -2 &&
          p.desc.axis[2].target_velocity == 3);
    CHECK(std::memcmp(&p.desc.angular_target, &target.q, sizeof(target.q)) == 0);
    CHECK(p.desc.angular_velocity.x == -4 && p.desc.angular_velocity.y == 5 && p.desc.angular_velocity.z == -6);
    CHECK(p.setMassScale(D6MassScale{.25f, .75f, 2.f, 1.5f}) == D6_OK);
    CHECK(p.setFrame(0, FrameSpace::Actor, target) == D6_OK);
    CHECK(p.setFrame(1, FrameSpace::World, identityPose()) == D6_OK);
    CHECK(p.space[0] == FrameSpace::Actor && p.space[1] == FrameSpace::World);
    CHECK(std::memcmp(&p.desc.frame[0], &target, sizeof(target)) == 0);
    CHECK(p.setFrame(0, FrameSpace::Com, identityPose()) == D6_OK);
    CHECK(p.setFrame(1, FrameSpace::Com, identityPose()) == D6_OK);
    for (unsigned mode = D6_LEGACY; mode <= D6_SLERP; ++mode) {
        Parameters q = p;
        CHECK(q.setAngularMode(mode) == D6_OK && q.desc.angular_config == mode);
        for (unsigned i = 0; i < 3; ++i) CHECK(q.setDrive(channels[i], values[i]) == D6_OK);
        if (mode != D6_SLERP) CHECK(q.setDrive(Drive::Twist, values[3]) == D6_OK);
        if (mode == D6_LEGACY) CHECK(q.setDrive(Drive::Swing, values[4]) == D6_OK);
        if (mode == D6_SWING_TWIST) {
            CHECK(q.setDrive(Drive::Swing1, values[5]) == D6_OK);
            CHECK(q.setDrive(Drive::Swing2, values[6]) == D6_OK);
        }
        if (mode == D6_SLERP) CHECK(q.setDrive(Drive::Slerp, values[7]) == D6_OK);
        q.useExtendedLimits(true);
        q.useForceLimits(false);
        CHECK(q.validate(session) == D6_OK);
        input.desc = q.desc;
        D6BatchV1 batch = {};
        CHECK(session.prepare(input, batch) == D6_OK);
        CHECK(batch.mass_scale.linear0 == .25f && batch.mass_scale.angular0 == .75f &&
              batch.mass_scale.linear1 == 2 && batch.mass_scale.angular1 == 1.5f);
        CHECK(batch.count == 6 && (batch.driving & 7u) == 7u);
        const auto bit=[](Drive d){return 1u<<unsigned(d);};
        const unsigned rotation=mode==D6_SLERP?bit(Drive::Slerp):bit(Drive::Twist) |
            (mode==D6_SWING_TWIST ? (bit(Drive::Swing1)|bit(Drive::Swing2)) : bit(Drive::Swing));
        CHECK(batch.driving==(7u|rotation));
        unsigned angular = 0;
        for (unsigned i = 0; i < batch.count; ++i) {
            const auto& r = batch.rows[i];
            if (r.kind == D6_ROW_DRIVE) {
                CHECK(r.axis >= 0 && r.axis < 3);
                const auto& d = values[r.axis];
                CHECK(r.min_impulse == -d.force_limit && r.max_impulse == d.force_limit);
                CHECK(!!(r.flags & D6_OUTPUT_FORCE) == bool(d.output_force));
                CHECK(!!(r.flags & D6_ACCELERATION) == bool(d.acceleration));
            } else {
                CHECK(r.kind == (mode == D6_SLERP ? D6_ROW_SLERP : D6_ROW_ANGULAR_DRIVE));
                ++angular;
            }
        }
        CHECK(angular == 3);
    }
    return 0;
}

int invalid(const Session& session, const Parameters& defaults) {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    Parameters p = defaults;
    Motion m = Motion::Free;
    D6Drive drive = {};
    CHECK(p.getMotion(Axis(6), m) != D6_OK);
    CHECK(p.setMotion(Axis(6), Motion::Limited) != D6_OK);
    CHECK(p.setMotion(Axis::Y, Motion(3)) != D6_OK);
    CHECK(p.getDrive(Drive(8), drive) != D6_OK);
    CHECK(p.setDrive(Drive(8), drive) != D6_OK);
    CHECK(p.setAngularMode(3) != D6_OK);
    CHECK(p.setFrame(2, FrameSpace::Com, identityPose()) != D6_OK);
    CHECK(p.setFrame(0, FrameSpace(3), identityPose()) != D6_OK);
    CHECK(p.setLinearLimit(Axis::Swing2, -1, 1, D6Limit{}) != D6_OK);
    const D6Limit bounce = {0.f, 0.f, .25f, 1.f};
    CHECK(p.setLinearLimit(Axis::Y, 0, 0, bounce) == D6_INVALID);
    CHECK(p.setTwistLimit(.5f, -.25f, bounce) == D6_INVALID);
    CHECK(p.setDistance(0, 1, bounce) == D6_INVALID);
    CHECK(p.setDistance(1, 0, bounce) == D6_INVALID);
    CHECK(p.setCone(-.25f, .25f, bounce) == D6_INVALID);
    CHECK(p.setPyramid(-.25f, .25f, .75f, -.75f, bounce) == D6_INVALID);
    CHECK(p.setMassScale(D6MassScale{1.f, 1.f, -1.f, 1.f}) == D6_INVALID);
    CHECK(p.setTarget(identityPose(), D6Vec3{}, D6Vec3{0.f, nan, 0.f}) == D6_INVALID);
    CHECK(p.setFrame(1, FrameSpace::Actor, D6Pose{}) == D6_INVALID);
    CHECK(p.setDrive(Drive::Swing, D6Drive{-1.f, 0.f, 1.f, 0, 0}) == D6_INVALID);
    CHECK(same(p.desc, defaults.desc));
    CHECK(p.space[0] == defaults.space[0] && p.space[1] == defaults.space[1]);
    negatives += 19;
    // Invalid raw descriptors cannot bypass the public setter checks.
#define REJECT(field, value) do { Parameters bad = defaults; bad.field = (value); \
    CHECK(bad.validate(session) != D6_OK); ++negatives; } while (0)
    REJECT(version, 0);
    REJECT(space[1], FrameSpace(3));
    REJECT(desc.axis[2].motion, 3);
    REJECT(desc.angular_locked, 8);
    REJECT(desc.angular_limited, 8);
    REJECT(desc.axis[0].lower, 2.f);
    REJECT(desc.axis[0].target_velocity, nan);
    REJECT(desc.axis[1].drive.force_limit, -1.f);
    REJECT(desc.axis[2].limit.restitution, 1.5f);
    REJECT(desc.twist_lower, 1.f);
    REJECT(desc.swing.stiffness, -1.f);
    REJECT(desc.frame[0].q.w, 0.f);
    REJECT(desc.frame[1].p.y, inf);
    REJECT(desc.angular_target.w, 0.f);
    REJECT(desc.angular_velocity.z, nan);
    REJECT(desc.angular_config, 3);
    REJECT(desc.mass_scale.linear1, -1.f);
    REJECT(desc.mass_scale.angular0, inf);
    REJECT(desc.extended_limits, 2);
    REJECT(desc.limits_are_forces, 2);
    REJECT(desc.cone_enabled, 2);
    REJECT(desc.pyramid_enabled, 2);
    REJECT(desc.distance_enabled, 2);
    REJECT(desc.linear_intervals_enabled, 2);
    REJECT(desc.twist.output_force, 2);
    REJECT(desc.slerp.acceleration, 2);
    REJECT(desc.preprocessing, 999);
    REJECT(desc.preprocessing, D6_PRE_SORT);
    REJECT(desc.allow_pair_reduction, 1);
    REJECT(desc.omit_zero_equalities, 1);
    REJECT(desc.allow_small_spring, 1);
    REJECT(desc.allow_small_scaled_response, 1);
#undef REJECT
    p = defaults;
    p.desc.angular_locked = p.desc.angular_limited = 4;
    CHECK(p.validate(session) != D6_OK);
    ++negatives;
    CHECK(defaults.validate(Session{}) != D6_OK);
    ++negatives;
    return 0;
}
}

int main(int argc, char** argv) {
    using namespace d6;
    CHECK(argc == 2);
    Module module;
    Session session;
    CHECK(module.open(argv[1]) == D6_OK);
    CHECK(module.acquire(session) == D6_OK);
    D6InputV1 input = {};
    Parameters p;
    CHECK(session.defaults(input) == D6_OK);
    CHECK(Parameters::defaults(session, p) == D6_OK);
    CHECK(same(p.desc, input.desc));
    CHECK(p.space[0] == FrameSpace::Com && p.space[1] == FrameSpace::Com);
    CHECK(p.validate(session) == D6_OK);
    CHECK(motions(session, p, input) == 0);
    CHECK(limits(session, p, input) == 0);
    CHECK(drives(session, p, input) == 0);
    CHECK(invalid(session, p) == 0);
    session.reset();
    CHECK(module.close() == D6_OK);
    std::printf("parameters host_bytes=%d combinations=%u accepted=%u rejected=%u rows=%u "
                "angular_modes=3 drive_slots=8 negative_cases=%u checks=%u\n",
                int(sizeof(btScalar)), accepted+rejected, accepted, rejected, rows, negatives, checks);
    return 0;
}
