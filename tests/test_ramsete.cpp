// RAMSETE: the gain scaled by track width, no speed bias from the lookahead,
// and on the simulated robot: correcting an offset start, settling at the end
// of the path, and chaining.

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
