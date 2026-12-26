// Pure pursuit (Chassis::movePurePursuit): on the simulated robot it follows a
// curve and settles at its end, closer to the path with a shorter lookahead;
// slows for a bend by the robot's limit and by its own; drives backwards,
// hands over at speed, ends early; gets back to a path it was shoved off;
// copes with paths that are short, go nowhere or cross themselves; previews.
// And the settle, where a localization fix moves the pose on the way.

#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <vector>

#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;

namespace {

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

RobotOptions facingX(float limit = 0.0f) {
    RobotOptions o;
    o.start = {0.0f, 0.0f, 0.0f};
    o.config.maxLateralAccel = limit;
    return o;
}

/// An S: 24" along, 24" across, 24" along
const std::vector<Pose> S_CURVE{{24.0f, 2.0f}, {40.0f, 24.0f}, {64.0f, 26.0f}};

/// The most the robot's true speed x turn rate comes to, in/s² sideways, over
/// 0.15 s (as test_curves.cpp measures it). Once a tick.
class Sideways {
public:
    void add(const TestRobot& r) {
        mPush.push_back(static_cast<float>(r.world.speed() * r.world.turnRate()));
        if (mPush.size() < TICKS) return;
        float sum = 0.0f;
        for (std::size_t i = mPush.size() - TICKS; i < mPush.size(); i++) sum += mPush[i];
        hardest = std::max(hardest, std::fabs(sum) / TICKS);
    }
    float hardest{0.0f};

private:
    static constexpr std::size_t TICKS = 15;
    std::vector<float> mPush;
};

/// How one run went, measured on the robot's true pose
struct Run {
    MotionResult result;
    float worstOffPath{0.0f};  // inches
    float hardest{0.0f};       // in/s² sideways (Sideways)
    float seconds{0.0f};
    float endDistance{0.0f};   // from the path's end, once it has come to rest
    float endHeadingDeg{0.0f}; // off the way the path goes there (backwards: off its opposite)
    float endSpeed{0.0f};      // in/s as the motion ended
};

Run follow(const std::vector<Pose>& points, const PurePursuitParams& params = {}, const RobotOptions& o = facingX(),
           const PathParams& shape = {}) {
    TestRobot r(o);
    PathParams travel = shape;
    Pose from = o.start;
    if (!params.forwards) {
        travel.endHeading += 180.0f;
        from.theta = wrapRad(from.theta + PI);
    }
    const std::vector<Pose> path = pathThrough(from, points, travel);
    r.chassis.movePurePursuit(points, 10000, params, shape, true);
    Run run;
    Sideways sideways;
    while (!r.chassis.isSettled()) {
        run.worstOffPath = std::max(run.worstOffPath, crossTrack(path, r.world.pose()));
        sideways.add(r);
        run.endSpeed = static_cast<float>(r.world.speed());
        pros::delay(10);
        run.seconds += 0.01f;
    }
    run.result = r.chassis.lastResult();
    run.hardest = sideways.hardest;
    pros::delay(500);
    const float facing = wrapRad(path.back().theta + (params.forwards ? 0.0f : PI));
    run.endDistance = r.trueDistanceTo(path.back().x, path.back().y);
    run.endHeadingDeg = std::fabs(radToDeg(angleDiffRad(r.world.pose().theta, facing)));
    return run;
}

std::string told(const Run& run) {
    return fbtest::format("%s after %.2f s, %.2f in off the path at worst, %.2f in and %.1f deg off at the end",
                          toString(run.result.exit), run.seconds, run.worstOffPath, run.endDistance, run.endHeadingDeg);
}

MotionContext context(PID& lateral, PID& angular) {
    return {lateral, angular, 12.0f, 76.6f};
}

}  // namespace

// ============================================================================
// The path
// ============================================================================

TEST(Pursuit_FollowsACurveAndSettlesAtItsEnd) {
    for (float limit : {0.0f, 30.0f}) {
        const Run run = follow(S_CURVE, {}, facingX(limit));
        fbtest::note(fbtest::format("limit %.0f: %s", limit, told(run).c_str()));
        CHECK(run.result.exit == MotionExit::Settled);
        CHECK_LT(run.worstOffPath, 1.0f);
        CHECK_LT(run.endDistance, 1.0f);
        CHECK_LT(run.endHeadingDeg, 2.5f);  // facing the way the path goes, not just there
    }
}

TEST(Pursuit_AShortLookaheadKeepsCloserThanALongOne) {
    float before = 0.0f;
    for (float lookahead : {5.0f, 10.0f, 20.0f}) {
        const Run run = follow(S_CURVE, {.lookahead = lookahead});
        fbtest::note(fbtest::format("lookahead %.0f in: %s", lookahead, told(run).c_str()));
        CHECK(run.result.exit == MotionExit::Settled);
        CHECK_GT(run.worstOffPath, 2.0f * before);
        before = run.worstOffPath;
    }
    CHECK_LT(before, 6.0f);
}

// How far along it is only ever grows, searched a lookahead further. So where
// the path crosses itself it goes straight on, and where it comes back a foot
// beside itself, a pose that a fix moves nearer to the way back still has the
// far end to go to.
TEST(Pursuit_APathThatPassesNearItselfIsDrivenToItsEnd) {
    struct Case {
        const char* name;
        std::vector<Pose> points;
        float fixAt;  // x on the way out where the pose jumps 7 in toward the way back (0: never)
    };
    const Case cases[] = {
        {"a loop", {{30.0f, 0.0f}, {44.0f, 16.0f}, {28.0f, 28.0f}, {18.0f, 14.0f}, {20.0f, -24.0f}}, 0.0f},
        {"there and back", {{36.0f, 0.0f}, {48.0f, 6.0f}, {36.0f, 12.0f}, {4.0f, 12.0f}}, 15.0f},
    };
    for (const Case& c : cases) {
        TestRobot r(facingX());
        r.chassis.movePurePursuit(c.points, 10000, {}, {}, true);
        std::size_t next = 0;
        bool fixed = !(c.fixAt > 0.0f);
        while (!r.chassis.isSettled()) {
            const Pose p = r.chassis.getPose();
            if (!fixed && p.x > c.fixAt) {
                r.chassis.setPosition(p.x, p.y + 7.0f);
                fixed = true;
            }
            if (next < c.points.size() && distanceToPoint(p, c.points[next].x, c.points[next].y) < 2.0f) next++;
            pros::delay(10);
        }
        fbtest::note(fbtest::format("%s: went by %d of its %d points in their order, %s", c.name, static_cast<int>(next),
                                    static_cast<int>(c.points.size()), toString(r.chassis.lastResult().exit)));
        CHECK_EQ(next, c.points.size());
        CHECK(r.chassis.lastResult().exit == MotionExit::Settled);
    }
}

// It starts where the robot is: after the motion it was queued behind
TEST(Pursuit_StartsItsPathWhereTheRobotIs) {
    TestRobot r(facingX());
    r.chassis.moveToPoint(12.0f, -6.0f, 3000, {}, true);
    const std::uint32_t second = r.chassis.movePurePursuit({{30.0f, -4.0f}, {48.0f, 4.0f}}, 6000, {}, {}, true).id;
    while (r.chassis.lastResult().id + 1 != second) pros::delay(10);
    const auto path = pathThrough(r.chassis.getPose(), {{30.0f, -4.0f}, {48.0f, 4.0f}});
    float worst = 0.0f;
    while (r.chassis.lastResult().id != second) {
        worst = std::max(worst, crossTrack(path, r.world.pose()));
        pros::delay(10);
    }
    fbtest::note(fbtest::format("%.2f in off the path from there at worst, %s", worst, toString(r.chassis.lastResult().exit)));
    CHECK_LT(worst, 1.0f);
    CHECK(r.chassis.lastResult().exit == MotionExit::Settled);
    CHECK_LT(r.trueDistanceTo(48.0f, 4.0f), 1.25f);
}

// ============================================================================
// Speed
// ============================================================================

// A bend: no harder than the robot's limit; one of its own takes that one's
// place, and a negative one of its own none.
TEST(Pursuit_SlowsForABendByTheRobotsLimitAndByItsOwn) {
    const std::vector<Pose> bend{{20.0f, 6.0f}, {30.0f, 30.0f}};
    const Run robots = follow(bend, {}, facingX(25.0f));
    const Run own = follow(bend, {.maxLateralAccel = 60.0f}, facingX(25.0f));
    const Run none = follow(bend, {.maxLateralAccel = -1.0f}, facingX(25.0f));
    fbtest::note(fbtest::format("in/s2 sideways: %.0f with the robot's limit of 25 (%.2f s), %.0f with its own of 60 (%.2f s), "
                                "%.0f with none (%.2f s)",
                                robots.hardest, robots.seconds, own.hardest, own.seconds, none.hardest, none.seconds));
    CHECK_LT(robots.hardest, 25.0f * 1.5f);  // (the drive is a tenth of a second late in slowing down)
    CHECK_GT(own.hardest, robots.hardest + 10.0f);
    CHECK_LT(own.hardest, 60.0f * 1.5f);
    CHECK_GT(none.hardest, own.hardest + 20.0f);
    CHECK_LT(own.seconds, robots.seconds);
    for (const Run* run : {&robots, &own, &none}) CHECK(run->result.exit == MotionExit::Settled);
}

// The start and the end against static friction, whatever the top speed and the
// gains: a small command doesn't move this drive, and it must neither sit at
// the start nor stop short of the end (as RAMSETE, whose speed it has).
TEST(Pursuit_NeverSitsStillShortOfItsEnd) {
    for (float kP : {10.0f, 4.0f}) {  // (the template's, and softer still: 4 in out it asks for 1.5 V)
        for (double staticVolts : {1.0, 2.0}) {
            for (float maxSpeed : {127.0f, 50.0f}) {
                RobotOptions o = facingX();
                o.config.lateralGains = {kP, 0.0f, 0.2f};
                o.config.angularGains = {171.9f, 0.0f, 11.17f};
                o.drive.staticVolts = staticVolts;
                const Run run = follow({{20.0f, 4.0f}, {36.0f, 14.0f}}, {.maxSpeed = maxSpeed}, o);
                fbtest::note(fbtest::format("kP %.0f, %.0f V of static friction, top speed %3.0f: %s", kP, staticVolts, maxSpeed,
                                            told(run).c_str()));
                CHECK(run.result.exit == MotionExit::Settled);
                CHECK_LT(run.endDistance, 1.25f);
            }
        }
    }
}

// A robot that is moving as it starts goes on at the speed it has
TEST(Pursuit_TakesOverAtSpeed) {
    TestRobot r(facingX());
    r.chassis.moveDistance(24.0f, 3000, {.minSpeed = 70.0f}, true);
    const std::uint32_t second = r.chassis.movePurePursuit({{48.0f, 0.0f}, {72.0f, 6.0f}}, 6000, {}, {}, true).id;
    while (r.chassis.lastResult().id + 1 != second) pros::delay(10);
    const float handedOver = static_cast<float>(r.world.speed());
    float slowest = 1e9f;
    for (int tick = 0; tick < 25; tick++) {
        slowest = std::min(slowest, static_cast<float>(r.world.speed()));
        pros::delay(10);
    }
    r.chassis.waitUntilSettled();
    fbtest::note(fbtest::format("handed over at %.0f in/s, no slower than %.0f after it", handedOver, slowest));
    CHECK_GT(slowest, 0.8f * handedOver);
    CHECK(r.chassis.lastResult().exit == MotionExit::Settled);
}

// ============================================================================
// Backwards, chained, ended early
// ============================================================================

TEST(Pursuit_DrivesBackwards) {
    RobotOptions o = facingX(30.0f);
    o.start.theta = PI;  // its back to +X, where the path goes
    const Run run = follow(S_CURVE, {.forwards = false}, o);
    fbtest::note(told(run));
    CHECK(run.result.exit == MotionExit::Settled);
    CHECK_LT(run.worstOffPath, 1.0f);
    CHECK_LT(run.endDistance, 1.0f);
    CHECK_LT(run.endHeadingDeg, 2.5f);

    // The end heading is the robot's: here it backs up to a point 40" off and
    // ends facing down the field
    TestRobot r(o);
    const MotionResult result = r.chassis.movePurePursuit({{30.0f, 26.0f}}, 6000, {.forwards = false}, {.endHeading = 180.0f});
    pros::delay(300);
    fbtest::note(fbtest::format("to an end heading of 180: %s, %.2f in and %.1f deg off", toString(result.exit),
                                r.trueDistanceTo(30.0f, 26.0f), r.trueHeadingErrorDeg(180.0f)));
    CHECK(result.exit == MotionExit::Settled);
    CHECK_LT(r.trueDistanceTo(30.0f, 26.0f), 1.25f);
    CHECK_LT(r.trueHeadingErrorDeg(180.0f), 3.0f);
}

// A robot that turns about a point behind its tracking centre (or ahead of it)
// settles on that centre, backwards too: what is ahead of it is behind it then.
// Its pose is moved aside just before the end, so that it has to turn there.
TEST(Pursuit_SettlesWhereverTheRobotTurns) {
    for (bool forwards : {true, false}) {
        for (float behind : {3.0f, -3.0f}) {
            RobotOptions o = fbtest::withTrackingWheels(facingX());
            o.start.theta = forwards ? 0.0f : PI;
            o.turnsBehind = behind;
            TestRobot r(o);
            const Pose from = r.chassis.getPose();
            r.chassis.movePurePursuit({{from.x + 40.0f, 0.0f}}, 8000, {.forwards = forwards}, {}, true);
            bool jumped = false;
            while (!r.chassis.isSettled()) {
                const Pose p = r.chassis.getPose();
                if (!jumped && p.x > from.x + 35.0f) {
                    r.chassis.setPosition(p.x, p.y + 3.0f);
                    jumped = true;
                }
                pros::delay(10);
            }
            const MotionResult result = r.chassis.lastResult();
            pros::delay(300);
            const float off = r.trueDistanceTo(from.x + 40.0f, -3.0f);
            fbtest::note(fbtest::format("%s, turning %+.0f in behind its centre: %s after %.0f ms, truly %.2f in off",
                                        forwards ? "forwards" : "backwards", behind, toString(result.exit), result.durationMs, off));
            CHECK(result.exit == MotionExit::Settled);
            CHECK_LT(off, 1.3f);
        }
    }
}

TEST(Pursuit_ChainedHandsOverAtSpeedOnTheEnd) {
    for (float lookahead : {8.0f, 20.0f}) {  // (the long one shortens on its way to the end)
        for (float minSpeed : {40.0f, 80.0f}) {
            const Run run = follow(S_CURVE, {.lookahead = lookahead, .minSpeed = minSpeed}, facingX(60.0f));
            fbtest::note(fbtest::format("lookahead %.0f, minSpeed %.0f: %s at %.0f in/s, %.2f in and %.1f deg off", lookahead, minSpeed,
                                        toString(run.result.exit), run.endSpeed, run.result.distanceError,
                                        run.result.headingError));
            CHECK(run.result.exit == MotionExit::Passed);
            CHECK_LT(run.result.distanceError, 2.0f);  // (where the last tick before the end found it)
            CHECK_LT(run.result.headingError, 4.0f);
            CHECK_GT(run.endSpeed, 0.75f * minSpeed / 127.0f * 76.6f);
        }
    }
}

// Passing the end an inch beside it, as after a fix in the last inches, it goes
// on the way the path does: steering at the end point itself, it would turn
// hard to it in the last moment and hand that turn over.
TEST(Pursuit_PassesItsEndStraight) {
    TestRobot r(facingX());
    r.chassis.movePurePursuit({{40.0f, 0.0f}}, 5000, {.minSpeed = 50.0f}, {}, true);
    bool moved = false;
    float hardest = 0.0f;  // deg/s, after the fix
    while (!r.chassis.isSettled()) {
        const Pose p = r.chassis.getPose();
        if (!moved && p.x > 35.0f) {
            r.chassis.setPosition(p.x, 1.5f);
            moved = true;
        }
        if (moved) hardest = std::max(hardest, std::fabs(radToDeg(static_cast<float>(r.world.turnRate()))));
        pros::delay(10);
    }
    const MotionResult result = r.chassis.lastResult();
    fbtest::note(fbtest::format("%s %.2f in and %.1f deg off, turning at %.0f deg/s at most", toString(result.exit),
                                result.distanceError, result.headingError, hardest));
    CHECK(result.exit == MotionExit::Passed);
    CHECK_LT(hardest, 350.0f);
}

TEST(Pursuit_EndsEarlyWithinItsRange) {
    TestRobot r(facingX());
    const MotionResult result = r.chassis.movePurePursuit({{40.0f, 0.0f}}, 5000, {.earlyExitRange = 8.0f});
    fbtest::note(fbtest::format("%s %.2f in before the end, at %.0f in/s", toString(result.exit), result.distanceError, result.exitSpeed));
    CHECK(result.exit == MotionExit::EarlyExit);
    CHECK_LT(result.distanceError, 8.01f);
    CHECK_GT(result.distanceError, 7.0f);  // (a tick's travel within it)
    CHECK_GT(result.exitSpeed, 30.0f);
}

// ============================================================================
// Moved off the path
// ============================================================================

// Its pose is moved aside on the way, as by a localization fix: it steers back
// onto the path, no harder than the robot's limit allows, and arrives on its
// end, facing the way it goes
TEST(Pursuit_GetsBackOntoItsPath) {
    for (float aside : {4.0f, -8.0f}) {
        TestRobot r(facingX(40.0f));
        r.chassis.movePurePursuit({{60.0f, 0.0f}}, 8000, {}, {}, true);
        bool moved = false;
        float at45 = 1e9f;
        Sideways sideways;
        while (!r.chassis.isSettled()) {
            const Pose p = r.chassis.getPose();
            sideways.add(r);
            if (!moved && p.x >= 15.0f) {
                r.chassis.setPosition(p.x, p.y + aside);
                moved = true;
            }
            if (p.x >= 45.0f && at45 > 1e8f) at45 = std::fabs(p.y);
            pros::delay(10);
        }
        const MotionResult result = r.chassis.lastResult();
        fbtest::note(fbtest::format("%+.0f in aside at 15 in: %.2f in off the path at 45, %.0f in/s2 sideways, %s after %.0f ms, "
                                    "%.2f in and %.1f deg off",
                                    aside, at45, sideways.hardest, toString(result.exit), result.durationMs, result.distanceError, result.headingError));
        CHECK(result.exit == MotionExit::Settled);
        CHECK_LT(at45, 0.75f);
        CHECK_LT(sideways.hardest, 40.0f * 1.5f);
        CHECK_LT(result.distanceError, 1.0f);
        CHECK_LT(result.headingError, 2.01f);
    }
}

// To a point behind it the path sets off the way the robot faces and doubles
// back, tighter than it can follow: it swings wide, further from the end for a
// second or more, and is on its way all the same
TEST(Pursuit_ReachesAPointBehindIt) {
    for (float limit : {0.0f, 13.0f}) {
        for (float degrees : {120.0f, 150.0f, 170.0f, 180.0f, -160.0f}) {
            for (float inches : {8.0f, 24.0f, 40.0f}) {
                TestRobot r(facingX(limit));
                const float x = inches * std::cos(degToRad(degrees)), y = inches * std::sin(degToRad(degrees));
                const MotionResult result = r.chassis.movePurePursuit({{x, y}});
                CHECK(result.exit == MotionExit::Settled);
                CHECK_LT(r.trueDistanceTo(x, y), 1.3f);
            }
        }
    }
}

// Pushed a long way off for most of a second, it needs more than the second
// that ends a motion Stalled to be nearer its end than it had been. What it is
// told to drive back is new work, so it is given the time; a robot that is
// held where it is still ends Stalled.
TEST(Pursuit_IsntStalledOnItsWayBackFromAShove) {
    for (bool held : {false, true}) {
        TestRobot r(fbtest::withTrackingWheels(facingX(25.0f)));
        r.chassis.movePurePursuit({{60.0f, 0.0f}}, 0, {}, {}, true);
        while (r.world.pose().x < 30.0f) pros::delay(10);
        const Pose at = r.world.pose();
        for (int tick = 0; !r.chassis.isSettled() && tick < (held ? 400 : 80); tick++) {
            const Pose p = r.world.pose();
            // back 12 in and 18 aside in 0.8 s, or nowhere; its pose follows, as MCL's would
            const float pushed = held ? 0.0f : static_cast<float>(tick);
            r.world.shove(at.x - 0.15f * pushed - p.x, at.y + 0.225f * pushed - p.y, at.theta - p.theta);
            const Pose now = r.world.pose();
            r.chassis.setPosition(now.x, now.y);
            pros::delay(10);
        }
        r.chassis.waitUntilSettled();
        const MotionResult result = r.chassis.lastResult();
        fbtest::note(fbtest::format("%s: %s after %.0f ms, %.2f in off", held ? "held" : "shoved", toString(result.exit),
                                    result.durationMs, result.distanceError));
        CHECK(result.exit == (held ? MotionExit::Stalled : MotionExit::Settled));
        if (held) CHECK_LT(result.durationMs, 4000.0f);
    }
}

/// A second move of the pose, as by a localization fix or a shove
struct Fix {
    bool turning;  // while the settle turns to the end, or as it sets off for it
    std::function<Pose(const Pose&)> to;
};

/// Drives 40" straight on with pure pursuit and with RAMSETE. Just before the
/// end the pose is moved 4 in aside, so that the settle turns to face the end
/// and drives there; then comes `fix`. Both must settle all the same.
void settlesAfter(const Fix& fix, float maxSpeed, const char* what) {
    for (bool ramsete : {false, true}) {
        TestRobot r(facingX());
        const std::vector<Pose> points{{40.0f, 0.0f}};
        if (ramsete) {
            r.chassis.moveThrough(points, 0, {.maxSpeed = maxSpeed}, {}, true);
        } else {
            r.chassis.movePurePursuit(points, 0, {.maxSpeed = maxSpeed}, {}, true);
        }
        int fixes = 0;
        while (!r.chassis.isSettled()) {
            const Pose p = r.chassis.getPose();
            const float turning = std::fabs(static_cast<float>(r.world.turnRate()));
            const bool now = fix.turning ? turning > 1.0f : turning < 0.5f && r.world.speed() > 1.0;
            if (fixes == 0 && p.x >= 38.5f) {
                r.chassis.setPosition(p.x, 4.0f);
                fixes = 1;
            } else if (fixes == 1 && now && std::fabs(p.theta) > 0.8f) {
                const Pose to = fix.to(p);
                r.chassis.setPosition(to.x, to.y);
                fixes = 2;
            }
            pros::delay(10);
        }
        const MotionResult result = r.chassis.lastResult();
        fbtest::note(fbtest::format("%s, %s: %d fixes, %s after %.0f ms, %.2f in and %.1f deg off", what,
                                    ramsete ? "RAMSETE" : "pure pursuit", fixes, toString(result.exit), result.durationMs,
                                    result.distanceError, result.headingError));
        CHECK_EQ(fixes, 2);
        CHECK(result.exit == MotionExit::Settled);
    }
}

// The settle drives to an end that was beside it, and a fix moves the pose so
// that it is beside it again: half an inch ahead and 2 aside. It used to stay
// there, facing nowhere in particular, until the motion ended Stalled: too near
// along its heading for the push, too far aside to have arrived.
TEST(Pursuit_SettlesWhenAFixPutsTheEndBesideIt) {
    for (float along : {0.4f, 0.55f, 0.7f}) {
        const Fix fix{false, [along](const Pose& p) {
                          const float c = std::cos(p.theta), s = std::sin(p.theta);
                          return Pose{40.0f - along * c + 2.0f * s, -along * s - 2.0f * c};
                      }};
        settlesAfter(fix, 127.0f, fbtest::format("%.2f in ahead, 2 beside", along).c_str());
    }
}

// Shoved 30 in further off as it turns to the end, it has a second's drive back
// before it is as near as it was, and used to end Stalled at full speed.
TEST(Pursuit_SettlesWhenItIsShovedAsItTurnsToTheEnd) {
    settlesAfter({true, [](const Pose& p) { return Pose{p.x, p.y + 30.0f}; }}, 45.0f, "shoved");
}

// ============================================================================
// Paths that are hardly any, and previews
// ============================================================================

TEST(Pursuit_PathsShorterThanItsLookahead) {
    struct Case {
        const char* name;
        std::vector<Pose> points;
    };
    const Case cases[] = {
        {"6 in ahead", {{6.0f, 0.0f}}},
        {"3 in ahead", {{3.0f, 0.0f}}},
        {"5 in ahead and 3 aside", {{5.0f, 3.0f}}},
        {"beside it", {{0.0f, 4.0f}}},
        {"where it stands", {{0.0f, 0.0f}}},
        {"no points", {}},
        {"where it stands, three times", {{0.0f, 0.0f}, {0.2f, 0.0f}, {0.0f, 0.1f}}},
    };
    for (const Case& c : cases) {
        for (float minSpeed : {0.0f, 40.0f}) {
            TestRobot r(facingX());
            const MotionResult result = r.chassis.movePurePursuit(c.points, 5000, {.minSpeed = minSpeed});
            pros::delay(300);
            const Pose end = c.points.empty() ? Pose{} : c.points.back();
            const Pose p = r.world.pose();
            fbtest::note(fbtest::format("%s%s: %s after %.0f ms, %.2f in off", c.name, minSpeed > 0.0f ? ", chained" : "",
                                        toString(result.exit), result.durationMs, r.trueDistanceTo(end.x, end.y)));
            CHECK(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.theta));
            CHECK(std::isfinite(result.distanceError) && std::isfinite(result.headingError));
            CHECK(result.exit == (minSpeed > 0.0f ? MotionExit::Passed : MotionExit::Settled));
            if (minSpeed <= 0.0f) CHECK_LT(r.trueDistanceTo(end.x, end.y), 1.25f);
        }
    }
    // Nowhere to go but an end heading: it turns to it
    TestRobot r(facingX());
    const MotionResult turned = r.chassis.movePurePursuit({{0.0f, 0.0f}}, 5000, {}, {.endHeading = 0.0f});
    CHECK(turned.exit == MotionExit::Settled);
    pros::delay(300);
    CHECK_LT(r.trueHeadingErrorDeg(0.0f), 3.0f);
    // (chained, it has nothing to drive for, whichever way it faces)
    PID lateral(PIDGains{}), angular(PIDGains{});
    const MotionContext ctx = context(lateral, angular);
    PurePursuitMotion chained({{5.0f, 5.0f}}, {.endHeading = 180.0f}, {.minSpeed = 40.0f});
    chained.start({5.0f, 5.0f, 0.0f}, ctx);
    const MotionOutput out = chained.update({5.0f, 5.0f, 0.0f}, 0.01f, ctx);
    CHECK(out.done);
    CHECK(out.exit == MotionExit::Passed);
}

// A preview's drive does what it is told at once: the hold on its wheels'
// speeds, which are the last command's there, would swing it from side to side
TEST(Pursuit_Previews) {
    for (bool forwards : {true, false}) {
        TestRobot r(facingX());
        const Pose from{0.0f, 0.0f, forwards ? 0.0f : PI};
        PathParams travel;
        const std::vector<Pose> path = pathThrough({0.0f, 0.0f, 0.0f}, S_CURVE, travel);
        r.chassis.setDryRun(true);
        r.chassis.setPose(from);
        const MotionResult result = r.chassis.movePurePursuit(S_CURVE, 8000, {.forwards = forwards});
        float worst = 0.0f, sharpest = 0.0f;
        const std::vector<Pose> drawn = r.chassis.dryRunPath();
        for (std::size_t i = 0; i < drawn.size(); i++) {
            worst = std::max(worst, crossTrack(path, drawn[i]));
            if (i > 0) sharpest = std::max(sharpest, std::fabs(angleDiffRad(drawn[i - 1].theta, drawn[i].theta)));
        }
        const Pose end = r.chassis.getPose();
        r.chassis.setDryRun(false);
        fbtest::note(fbtest::format("%s: %s after %.0f ms, %.2f in off the path at worst, turns %.1f deg a point at most",
                                    forwards ? "forwards" : "backwards", toString(result.exit), result.durationMs, worst,
                                    radToDeg(sharpest)));
        CHECK(result.exit == MotionExit::Settled);
        CHECK_GT(drawn.size(), 10u);
        CHECK_LT(worst, 1.0f);
        CHECK_NEAR(end.x, 64.0f, 1.0);
        CHECK_NEAR(end.y, 26.0f, 1.0);
        CHECK_LT(radToDeg(std::fabs(angleDiffRad(end.theta, path.back().theta + (forwards ? 0.0f : PI)))), 2.5f);
    }
}

// ============================================================================
// What it says it aims for
// ============================================================================

TEST(Pursuit_NamesItsTarget) {
    PID lateral(PIDGains{}), angular(PIDGains{});
    const MotionContext ctx = context(lateral, angular);
    PurePursuitMotion motion({{20.0f, 0.0f}, {30.0f, 10.0f}}, {}, {.targetTolerance = 0.75f, .headingTolerance = 4.0f});
    CHECK(std::string(motion.goal().name) == "movePurePursuit");
    CHECK(std::isnan(motion.goal().x));  // its path is made as it starts
    motion.start({0.0f, 0.0f, 0.0f}, ctx);
    MotionGoal g = motion.goal();
    CHECK_NEAR(g.x, 30.0f, 1e-4f);
    CHECK_NEAR(g.y, 10.0f, 1e-4f);
    CHECK_NEAR(g.theta, QUARTER_PI, 1e-3f);  // the way its last stretch goes
    CHECK(!g.facing);
    CHECK_NEAR(g.tolerance, 0.75f, 1e-6f);
    CHECK_NEAR(g.headingTolerance, 4.0f, 1e-6f);

    PurePursuitMotion backwards({{30.0f, 10.0f}}, {.endHeading = 0.0f}, {.forwards = false, .earlyExitRange = 3.0f});
    backwards.start({0.0f, 0.0f, PI}, ctx);
    g = backwards.goal();
    CHECK_NEAR(g.theta, HALF_PI, 1e-3f);  // the robot's heading, not its back's: VEX 0 is +Y
    CHECK_NEAR(g.tolerance, 3.0f, 1e-6f);
}
