// RAMSETE: the gain scaled by track width, no speed bias from the lookahead,
// and on the simulated robot: correcting an offset start, settling at the end
// of the path, and chaining; leaving the start whatever the top speed,
// slowing down for the end and for bends, aiming at the end only at rest,
// and the last inch and degrees against the drive's static friction.

#include <algorithm>
#include <cmath>
#include <vector>

#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;

namespace {

constexpr float TRACK = 10.4f;
constexpr float MAX_SPEED = 76.6f;  // in/s

std::vector<Pose> straightPath(float length) {
    std::vector<Pose> path;
    for (float x = 0.0f; x <= length + 1e-3f; x += 0.5f) path.push_back({x, 0.0f, 0.0f});
    return path;
}

/// Smooth S: 72" along +X, 24" sideways
std::vector<Pose> sCurve() {
    std::vector<Pose> path;
    for (int i = 0; i <= 144; i++) {
        const float x = 0.5f * static_cast<float>(i);
        const float slope = 12.0f * PI / 72.0f * std::sin(PI * x / 72.0f);
        path.push_back({x, 12.0f * (1.0f - std::cos(PI * x / 72.0f)), std::atan2(slope, 1.0f)});
    }
    return path;
}

float crossTrack(const std::vector<Pose>& path, const Pose& p) {
    float best = 1e9f;
    for (std::size_t i = 0; i + 1 < path.size(); i++) {
        const float sx = path[i + 1].x - path[i].x;
        const float sy = path[i + 1].y - path[i].y;
        const float t = std::clamp(((p.x - path[i].x) * sx + (p.y - path[i].y) * sy) / (sx * sx + sy * sy), 0.0f, 1.0f);
        best = std::min(best, std::hypot(path[i].x + t * sx - p.x, path[i].y + t * sy - p.y));
    }
    return best;
}

/// The competition template's gains (include/robot/config.hpp): softer than
/// the ones these tests tune for their simulated drive, as a robot's often
/// are. An inch or two degrees out, their P output is under 1 V.
ChassisConfig templateGains() {
    ChassisConfig config;
    config.lateralGains = {10.0f, 0.0f, 0.2f};
    config.angularGains = {171.9f, 0.0f, 11.17f};
    return config;
}

/// Two straights joined by a quarter turn of `radius`: 24" along +X, the
/// turn to +Y, 24" more
std::vector<Pose> corner(float radius) {
    std::vector<Pose> path;
    for (float x = 0.0f; x < 24.0f - 1e-3f; x += 0.5f) path.push_back({x, 0.0f, 0.0f});
    const int steps = std::max(2, static_cast<int>(HALF_PI * radius / 0.5f));
    for (int i = 0; i <= steps; i++) {
        const float a = HALF_PI * static_cast<float>(i) / static_cast<float>(steps);
        path.push_back({24.0f + radius * std::sin(a), radius * (1.0f - std::cos(a)), a});
    }
    for (float y = 0.5f; y <= 24.0f + 1e-3f; y += 0.5f) path.push_back({24.0f + radius, radius + y, HALF_PI});
    return path;
}

/// How one run of a path went, measured on the robot's true pose
struct Run {
    MotionResult result;
    float movedAfter{-1.0f};   // seconds until it had moved 0.1" (-1: it didn't)
    float speedNearEnd{-1.0f}; // in/s when it first came within 2" of the end (-1: it didn't)
    float pastEnd{-1e9f};      // the furthest it got beyond the end, along the path's last heading
    float worstOffPath{0.0f};  // inches
    float endDistance{0.0f};   // from the end, half a second after the motion ended
    float endHeadingDeg{0.0f}; // off the path's last heading, then
};

Run follow(const std::vector<Pose>& path, const RAMSETEParams& params, RobotOptions o, float timeout = 8000.0f) {
    o.start = path.front();
    TestRobot r(o);
    const Pose end = path.back();
    Run run;
    r.chassis.moveRAMSETE(path, timeout, params, true);
    float t = 0.0f;
    while (!r.chassis.isSettled()) {
        const Pose p = r.world.pose();
        run.pastEnd = std::max(run.pastEnd, (p.x - end.x) * std::cos(end.theta) + (p.y - end.y) * std::sin(end.theta));
        run.worstOffPath = std::max(run.worstOffPath, crossTrack(path, p));
        if (run.speedNearEnd < 0.0f && std::hypot(p.x - end.x, p.y - end.y) < 2.0f) {
            run.speedNearEnd = static_cast<float>(r.world.speed());
        }
        if (run.movedAfter < 0.0f && std::hypot(p.x - path.front().x, p.y - path.front().y) > 0.1f) run.movedAfter = t;
        pros::delay(10);
        t += 0.01f;
    }
    run.result = r.chassis.lastResult();
    pros::delay(500);
    run.endDistance = r.trueDistanceTo(end.x, end.y);
    run.endHeadingDeg = std::fabs(radToDeg(angleDiffRad(r.world.pose().theta, end.theta)));
    return run;
}

/// One control tick of a fresh motion from `pose`; returns (v in/s, omega rad/s).
std::pair<float, float> commandFrom(const std::vector<Pose>& path, const RAMSETEParams& params, const Pose& pose) {
    PID lateral(PIDGains{});
    PID angular(PIDGains{});
    MotionContext ctx{lateral, angular, TRACK, MAX_SPEED};
    RamseteMotion motion(path, params);
    motion.start(pose, ctx);
    const MotionOutput out = motion.update(pose, 0.01f, ctx);
    const float toMotor = 127.0f / MAX_SPEED;
    const float v = 0.5f * (out.left + out.right) / toMotor;
    const float omega = 0.5f * (out.right - out.left) / toMotor / (0.5f * TRACK);
    return {v, omega};
}

}  // namespace

// The sideways correction is b·v_d·e_y with b = bBar / trackWidth^2.
TEST(Ramsete_GainScalesWithTrackWidth) {
    const auto path = straightPath(48.0f);
    RAMSETEParams params;  // bBar 2
    params.maxSpeed = 127.0f;
    const Pose start{0.0f, 1.0f, 0.0f};  // 1" left of the path, aligned
    const float vd = 0.1f * MAX_SPEED;   // the profile's speed at the start
    const auto [v, omega] = commandFrom(path, params, start);
    const float b = 2.0f / (TRACK * TRACK);
    CHECK_NEAR(omega, -b * vd * 1.0f, 0.02f);  // steer right, back toward the path
    CHECK_NEAR(v, vd, 0.2f);

    // The deprecated metre-based b keeps its exact old meaning
    params.b = 2.0f;
    const float legacy = commandFrom(path, params, start).second;
    CHECK_NEAR(legacy, -2.0f * 0.0254f * 0.0254f * vd, 0.002f);
    fbtest::note(fbtest::format("omega for 1\" off: bBar 2 %.3f rad/s, old default %.4f rad/s", omega, legacy));
}

// The reference sits lookaheadDist ahead of the robot by design; on the path
// that must not show up as speed on top of the profile.
TEST(Ramsete_LookaheadAddsNoSpeed) {
    const auto path = straightPath(96.0f);
    const Pose onPath{3.0f, 0.0f, 0.0f};  // still accelerating: the profile is well under the output limit
    for (float lookahead : {2.0f, 6.0f}) {
        RAMSETEParams params;
        params.lookaheadDist = lookahead;
        const float profile = trapezoidalVelocityAt(3.0f, 96.0f, MAX_SPEED, params.maxAccel, 0.1f * MAX_SPEED);
        CHECK_LT(profile, 0.5f * MAX_SPEED);
        const float v = commandFrom(path, params, onPath).first;
        fbtest::note(fbtest::format("lookahead %.0f: commanded %.1f in/s, profile %.1f", lookahead, v, profile));
        CHECK_NEAR(v, profile, 0.5f);
    }
}

TEST(Ramsete_CorrectsAnOffsetStart) {
    const auto path = straightPath(48.0f);
    for (bool legacy : {false, true}) {
        RobotOptions o;
        o.start = {0.0f, 3.0f, 0.0f};  // 3" off the path
        TestRobot r(o);
        RAMSETEParams params;
        if (legacy) params.b = 2.0f;
        r.chassis.moveRAMSETE(path, 6000, params, true);
        float at24 = -1.0f;
        while (!r.chassis.isSettled()) {
            if (at24 < 0.0f && r.world.pose().x >= 24.0f) at24 = crossTrack(path, r.world.pose());
            pros::delay(10);
        }
        fbtest::note(fbtest::format("%s: %.2f\" off the path after 24\"", legacy ? "old default gain" : "bBar 2", at24));
        if (legacy) {
            CHECK_GT(at24, 1.5f);  // the old default barely corrects
        } else {
            CHECK_LT(at24, 0.6f);
        }
    }
}

TEST(Ramsete_SettlesAtTheEnd) {
    const auto path = sCurve();
    RobotOptions o;
    o.start = path.front();
    TestRobot r(o);
    float worst = 0.0f;
    r.chassis.moveRAMSETE(path, 6000, {}, true);
    while (!r.chassis.isSettled()) {
        worst = std::max(worst, crossTrack(path, r.world.pose()));
        pros::delay(10);
    }
    const MotionResult result = r.chassis.lastResult();
    fbtest::note(fbtest::format("%s after %.0f ms, %.2f in / %.2f deg from the end, worst %.2f in off the path",
                                toString(result.exit), result.durationMs, result.distanceError, result.headingError,
                                worst));
    CHECK(result.exit == MotionExit::Settled);
    CHECK_LT(result.exitSpeed, 8.0f);
    CHECK_LT(worst, 1.5f);
    pros::delay(500);
    CHECK_LT(r.trueDistanceTo(path.back().x, path.back().y), 1.0f);
}

// Past the end, the settle phase backs up instead of the motion ending
// wherever the robot rolled to.
TEST(Ramsete_BacksUpAfterAnOvershoot) {
    const auto path = straightPath(24.0f);
    RobotOptions o;
    o.start = {0.0f, 0.0f, 0.0f};
    TestRobot r(o);
    RAMSETEParams params;
    params.useVelocityProfile = false;  // arrive at full speed
    const MotionResult result = r.chassis.moveRAMSETE(path, 5000, params);
    fbtest::note(fbtest::format("%s, %.2f in from the end", toString(result.exit), result.distanceError));
    CHECK(result.exit == MotionExit::Settled);
    pros::delay(500);
    CHECK_LT(r.trueDistanceTo(24.0f, 0.0f), 1.0f);
}

TEST(Ramsete_ChainedHandsOverAtSpeed) {
    const auto path = straightPath(36.0f);
    RobotOptions o;
    o.start = {0.0f, 0.0f, 0.0f};
    TestRobot r(o);
    const MotionResult result = r.chassis.moveRAMSETE(path, 5000, {.minSpeed = 50.0f});
    fbtest::note(fbtest::format("%s at %.1f in/s", toString(result.exit), result.exitSpeed));
    CHECK(result.exit == MotionExit::Passed);
    CHECK_GT(result.exitSpeed, 15.0f);
}

// The estimate jumps sideways late in the path, as an MCL or RCL fix would.
// RAMSETE itself steers out an early jump; later than that the settle has to:
// driving along the heading can't remove a sideways error, so it turns to
// face the end point, drives to it, then turns to the final heading.
TEST(Ramsete_SettleRemovesALateSidewaysError) {
    const auto path = straightPath(48.0f);
    for (float before : {24.0f, 12.0f, 6.0f, 3.0f}) {
        for (float off : {1.5f, 3.0f}) {
            RobotOptions o;
            o.start = {0.0f, 0.0f, 0.0f};
            TestRobot r(o);
            r.chassis.moveRAMSETE(path, 8000, {}, true);
            bool moved = false;
            while (!r.chassis.isSettled()) {
                const Pose p = r.chassis.getPose();
                if (!moved && p.x >= 48.0f - before) {
                    r.chassis.setPosition(p.x, p.y + off);  // the estimate jumps sideways
                    moved = true;
                }
                pros::delay(10);
            }
            const MotionResult res = r.chassis.lastResult();
            fbtest::note(fbtest::format("%.1f in sideways %2.0f in before the end: %s after %.0f ms, %.2f in / %.1f deg off",
                                        off, before, toString(res.exit), res.durationMs, res.distanceError,
                                        res.headingError));
            CHECK(res.exit == MotionExit::Settled);
            CHECK_LT(res.distanceError, 1.0f);
            CHECK_LT(res.headingError, 2.01f);  // settled: within the 2 deg tolerance
        }
    }
}

// Past the end and off to the side: it backs onto the point instead of
// turning around.
TEST(Ramsete_SettleBacksOntoAnEndBehindIt) {
    const auto path = straightPath(24.0f);
    RobotOptions o;
    o.start = {0.0f, 0.0f, 0.0f};
    TestRobot r(o);
    r.chassis.moveRAMSETE(path, 6000, {}, true);
    bool moved = false;
    float worstTurnDeg = 0.0f;
    while (!r.chassis.isSettled()) {
        const Pose p = r.chassis.getPose();
        if (!moved && p.x >= 23.5f) {
            r.chassis.setPosition(p.x + 3.0f, p.y + 2.5f);  // now 3" past the end and 2.5" to its left
            moved = true;
        }
        if (moved) worstTurnDeg = std::max(worstTurnDeg, std::fabs(radToDeg(angleDiffRad(r.chassis.getPose().theta, 0.0f))));
        pros::delay(10);
    }
    const MotionResult res = r.chassis.lastResult();
    fbtest::note(fbtest::format("%s, %.2f in / %.1f deg off, turned up to %.0f deg", toString(res.exit),
                                res.distanceError, res.headingError, worstTurnDeg));
    CHECK(res.exit == MotionExit::Settled);
    CHECK_LT(res.distanceError, 1.0f);
    CHECK_LT(worstTurnDeg, 90.0f);
}

// The profile starts at a tenth of the top speed. For a top speed of 80 that
// is 0.76 V, which doesn't move this drive (DriveSpec::staticVolts), and a
// stickier drive doesn't move at the full top speed's tenth either. A profile
// that only rises with the distance covered then asks for no more, and the
// motion ended Stalled where it began.
TEST(Ramsete_LeavesTheStartWhateverItsTopSpeed) {
    const auto path = straightPath(36.0f);
    for (bool soft : {false, true}) {
        for (double staticVolts : {1.0, 2.0}) {
            for (float maxSpeed : {127.0f, 80.0f, 50.0f}) {
                RobotOptions o;
                if (soft) o.config = templateGains();
                o.drive.staticVolts = staticVolts;
                RAMSETEParams params;
                params.maxSpeed = maxSpeed;
                const Run run = follow(path, params, o);
                fbtest::note(fbtest::format("%s gains, %.0f V of static friction, top speed %3.0f: moved after %.2f s, %s "
                                            "after %.0f ms, %.2f in from the end",
                                            soft ? "the template's" : "tuned", staticVolts, maxSpeed, run.movedAfter,
                                            toString(run.result.exit), run.result.durationMs, run.endDistance));
                CHECK_GT(run.movedAfter, 0.0f);
                CHECK_LT(run.movedAfter, 0.4f);
                CHECK(run.result.exit == MotionExit::Settled);
                CHECK_LT(run.endDistance, 1.0f);
            }
        }
    }
}

// The profile's fall is a plan the drive follows a tenth of a second late: it
// was still doing 30 in/s two inches from the end, where the settle takes
// over, and ran 0.7 to 0.9 in past it; with no profile it got there flat out.
// Now the lateral PID's command for the distance left is the most it is told,
// as in every other motion.
TEST(Ramsete_SlowsDownForTheEndAndDoesntRunPastIt) {
    struct Case {
        const char* name;
        std::vector<Pose> path;
        RAMSETEParams params;
    };
    RAMSETEParams noProfile;
    noProfile.useVelocityProfile = false;
    const Case cases[] = {
        {"48 in straight", straightPath(48.0f), {}},
        {"48 in straight, no profile", straightPath(48.0f), noProfile},
        {"12 in straight", straightPath(12.0f), {}},
        {"the S", sCurve(), {}},
    };
    for (bool soft : {false, true}) {
        for (const Case& c : cases) {
            RobotOptions o;
            if (soft) o.config = templateGains();
            const Run run = follow(c.path, c.params, o);
            fbtest::note(fbtest::format("%s gains, %s: %.1f in/s two inches out, %+.2f in past the end, %s after %.0f ms, "
                                        "%.2f in from the end",
                                        soft ? "the template's" : "tuned", c.name, run.speedNearEnd, run.pastEnd,
                                        toString(run.result.exit), run.result.durationMs, run.endDistance));
            // (the limits leave room for the simulated robot's scheduling, which
            // differs a little from one run to the next)
            const bool profiled = c.params.useVelocityProfile;
            CHECK(run.result.exit == MotionExit::Settled);
            CHECK_LT(run.speedNearEnd, profiled ? 27.0f : 45.0f);  // (flat out is 76.6)
            CHECK_LT(run.pastEnd, profiled ? 0.5f : 1.25f);
            CHECK_LT(run.endDistance, 1.25f);
        }
    }
}

// A bend: the profile is no faster than a sideways acceleration of maxAccel
// allows, and slows down before it. The drive follows that fall late too
// (about maxAccel x its 0.1 s behind), so it is still over the limit in the
// turn, but far under the flat-out speed it takes it at with no profile.
TEST(Ramsete_SlowsDownForABend) {
    const float radius = 6.0f;
    const auto path = corner(radius);
    float speeds[2] = {0.0f, 0.0f};
    float offPath[2] = {0.0f, 0.0f};
    for (bool profiled : {true, false}) {
        RobotOptions o;
        o.start = path.front();
        TestRobot r(o);
        RAMSETEParams params;
        params.useVelocityProfile = profiled;
        r.chassis.moveRAMSETE(path, 8000, params, true);
        float inBend = 0.0f;  // the fastest it went in the turn
        float worst = 0.0f;
        while (!r.chassis.isSettled()) {
            const Pose p = r.world.pose();
            worst = std::max(worst, crossTrack(path, p));
            if (p.x > 24.0f && p.y < radius) inBend = std::max(inBend, static_cast<float>(r.world.speed()));
            pros::delay(10);
        }
        const MotionResult result = r.chassis.lastResult();
        fbtest::note(fbtest::format("%s: %.1f in/s in the turn (maxAccel allows %.1f), %.2f in off the path at worst, %s",
                                    profiled ? "profiled" : "no profile", inBend, std::sqrt(params.maxAccel * radius),
                                    worst, toString(result.exit)));
        CHECK(result.exit == MotionExit::Settled);
        speeds[profiled ? 0 : 1] = inBend;
        offPath[profiled ? 0 : 1] = worst;
    }
    CHECK_LT(speeds[0], std::sqrt(100.0f * radius) + 15.0f);  // the limit, and the drive's lag
    CHECK_GT(speeds[1], speeds[0] + 15.0f);
    CHECK_LT(offPath[0], offPath[1]);
}

// Where the settle takes over with the end off to the side, it used to turn
// on the spot to face it at once, still rolling. Now it turns to face it once
// the robot is at rest (MotionContext::atRest).
TEST(Ramsete_AimsAtTheEndOnlyAtRest) {
    const auto path = straightPath(48.0f);
    RobotOptions o;
    o.start = {0.0f, 0.0f, 0.0f};
    TestRobot r(o);
    r.chassis.moveRAMSETE(path, 8000, {}, true);
    bool jumped = false;
    float speedWhenItTurned = -1.0f;  // in/s when it first faced 20 degrees off the path's heading
    while (!r.chassis.isSettled()) {
        const Pose p = r.chassis.getPose();
        if (!jumped && p.x >= 45.5f) {
            r.chassis.setPosition(p.x, p.y + 3.0f);  // the estimate jumps 3" sideways, 2.5" before the end
            jumped = true;
        }
        if (jumped && speedWhenItTurned < 0.0f && std::fabs(radToDeg(r.world.pose().theta)) > 20.0f) {
            speedWhenItTurned = static_cast<float>(r.world.speed());
        }
        pros::delay(10);
    }
    const MotionResult res = r.chassis.lastResult();
    fbtest::note(fbtest::format("%s, %.2f in / %.1f deg off; it was doing %.1f in/s when it turned to the point",
                                toString(res.exit), res.distanceError, res.headingError, speedWhenItTurned));
    CHECK(res.exit == MotionExit::Settled);
    CHECK_LT(res.distanceError, 1.0f);
    CHECK_GT(speedWhenItTurned, -0.5f);  // (it did turn to it)
    CHECK_LT(speedWhenItTurned, 8.0f);   // (the stop speed; it used to turn at once, at 20 in/s)
}

// The last inch and the last degrees. With the template's gains the settle's
// P output there is under this drive's static friction, and the motion ended
// Stopped outside its tolerance. Now the output grows while the robot sits
// there (RAMSETEParams::settlePush), whatever the gains.
TEST(Ramsete_SettlesInsideItsTolerancesAgainstStaticFriction) {
    const auto path = sCurve();
    for (double staticVolts : {1.0, 2.0}) {
        for (float pushRate : {100.0f, 0.0f}) {
            RobotOptions o;
            o.config = templateGains();
            o.drive.staticVolts = staticVolts;
            RAMSETEParams params;
            params.settlePush = pushRate;
            const Run run = follow(path, params, o);
            fbtest::note(fbtest::format("%.0f V of static friction, settlePush %3.0f: %s after %.0f ms, %.2f in / %.1f deg off "
                                        "by its own pose (really %.2f in / %.1f deg)",
                                        staticVolts, pushRate, toString(run.result.exit), run.result.durationMs,
                                        run.result.distanceError, run.result.headingError, run.endDistance,
                                        run.endHeadingDeg));
            if (pushRate > 0.0f) {
                CHECK(run.result.exit == MotionExit::Settled);
                CHECK_LT(run.result.distanceError, 1.0f);
                CHECK_LT(run.result.headingError, 2.0f);
            }
        }
    }
}
