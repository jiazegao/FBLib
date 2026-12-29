// Motions that curve: they keep a bend to the robot's limit or to their own
// (maxLateralAccel), get back to a target they came to rest beside, take over
// at the speed the robot has, drive backwards, and end early at speed. And the
// path through points they share.

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;

namespace {

/// The most the robot's true speed x turn rate comes to (in/s² sideways) until
/// the running motion is over, over 0.15 s: a jolt that is over before that
/// hardly moves a robot aside. And how long the motion takes.
struct Bend {
    float hardest{0.0f};
    float seconds{0.0f};
};

Bend watchBends(TestRobot& r) {
    constexpr std::size_t TICKS = 15;
    Bend b;
    std::vector<float> push;
    while (!r.chassis.isSettled()) {
        push.push_back(static_cast<float>(r.world.speed() * r.world.turnRate()));
        if (push.size() >= TICKS) {
            float sum = 0.0f;
            for (std::size_t i = push.size() - TICKS; i < push.size(); i++) sum += push[i];
            b.hardest = std::max(b.hardest, std::fabs(sum) / TICKS);
        }
        pros::delay(10);
        b.seconds += 0.01f;
    }
    return b;
}

/// Facing +X at the origin
RobotOptions facingX(float limit = 0.0f) {
    RobotOptions o;
    o.start = {0.0f, 0.0f, 0.0f};
    o.config.maxLateralAccel = limit;
    return o;
}

using Start = std::function<void(Chassis&, float limit)>;  // starts a motion with a limit of its own

const std::vector<std::pair<const char*, Start>>& curvedMotions() {
    static const std::vector<std::pair<const char*, Start>> motions = {
        {"moveArc", [](Chassis& c, float l) { c.moveArc(20.0f, 20.0f, 20.0f, 8000, {.maxLateralAccel = l}, true); }},
        {"moveBoomerang", [](Chassis& c, float l) { c.moveBoomerang(30.0f, 30.0f, 0.0f, 8000, {.maxLateralAccel = l}, true); }},
        {"moveToPoint", [](Chassis& c, float l) { c.moveToPoint(20.0f, 30.0f, 8000, {.maxLateralAccel = l}, true); }},
        {"moveThrough", [](Chassis& c, float l) { c.moveThrough({{20.0f, 6.0f}, {30.0f, 30.0f}}, 8000, {.maxLateralAccel = l}, {}, true); }},
    };
    return motions;
}

/// The motions that come to rest on a pose, each with the position of its target
struct Settling {
    const char* name;
    std::function<void(Chassis&, float timeout)> start;
    Pose target;
};

const std::vector<Settling>& settlingMotions() {
    static const std::vector<Settling> motions = {
        {"moveArc", [](Chassis& c, float ms) { c.moveArc(20.0f, 20.0f, 20.0f, ms, {}, true); }, {20.0f, 20.0f}},
        {"moveBoomerang", [](Chassis& c, float ms) { c.moveBoomerang(30.0f, 30.0f, 0.0f, ms, {}, true); }, {30.0f, 30.0f}},
        {"moveThrough", [](Chassis& c, float ms) { c.moveThrough({{20.0f, 6.0f}, {30.0f, 30.0f}}, ms, {}, {}, true); }, {30.0f, 30.0f}},
        {"moveThrough, backwards",
         [](Chassis& c, float ms) { c.moveThrough({{-20.0f, 6.0f}, {-30.0f, 30.0f}}, ms, {.forwards = false}, {}, true); },
         {-30.0f, 30.0f}},
    };
    return motions;
}

/// The robot's estimate jumps `aside` inches 5" from the target: the motion
/// must settle, on the target in truth but for that jump, and facing as it should
void getsBack(const Settling& c, const RobotOptions& options, float aside) {
    TestRobot r(options);
    c.start(r.chassis, 8000.0f);
    bool jumped = false;
    Pose by;  // how far the estimate is off the truth since
    while (!r.chassis.isSettled()) {
        const Pose p = r.chassis.getPose();
        if (!jumped && std::hypot(p.x - c.target.x, p.y - c.target.y) < 5.0f) {
            by = {-aside * std::sin(p.theta), aside * std::cos(p.theta)};
            r.chassis.setPosition(p.x + by.x, p.y + by.y);
            jumped = true;
        }
        pros::delay(10);
    }
    const MotionResult result = r.chassis.lastResult();
    pros::delay(300);
    const float off = r.trueDistanceTo(c.target.x - by.x, c.target.y - by.y);
    fbtest::note(fbtest::format("%s, %+.0f in aside%s: %s after %.0f ms, truly %.2f in and %.1f deg off", c.name, aside,
                                options.turnsBehind > 0.0f   ? ", turning about its back"
                                : options.turnsBehind < 0.0f ? ", turning about its front"
                                                             : "",
                                toString(result.exit), result.durationMs, off, result.headingError));
    CHECK(jumped);
    CHECK(result.exit == MotionExit::Settled);
    CHECK_LT(off, 1.3f);
    CHECK_LT(result.headingError, 6.0f);
}

}  // namespace

// ============================================================================
// Bends
// ============================================================================

// Every motion that curves goes round no harder than the robot's limit; one of
// its own takes that one's place, and a negative one of its own none.
TEST(Curve_KeepsItsBendsToTheLimit) {
    for (const auto& [name, start] : curvedMotions()) {
        auto hardest = [&](float robots, float own) {
            TestRobot r(facingX(robots));
            start(r.chassis, own);
            const Bend b = watchBends(r);
            CHECK(r.chassis.lastResult().exit == MotionExit::Settled);
            return b;
        };
        const Bend robots = hardest(25.0f, 0.0f), own = hardest(25.0f, 60.0f), none = hardest(25.0f, -1.0f);
        const Bend unlimited = hardest(0.0f, 0.0f);
        fbtest::note(fbtest::format("%s: %.0f in/s² at the robot's 25 (%.2f s), %.0f at its own 60 (%.2f s), %.0f with no limit (%.2f s)",
                                    name, robots.hardest, robots.seconds, own.hardest, own.seconds, none.hardest, none.seconds));
        // An arc and a path know their bends ahead. The other two steer at a
        // point with the angular PID, whose turns the drive follows a tenth
        // of a second late: for a moment they go further, to twice as hard
        const bool knows = std::string(name) == "moveArc" || std::string(name) == "moveThrough";
        CHECK_LT(robots.hardest, 25.0f * (knows ? 1.3f : 2.25f));
        CHECK_GT(own.hardest, robots.hardest);
        CHECK_LT(own.hardest, 60.0f * (knows ? 1.3f : 2.0f));
        CHECK_GT(none.hardest, own.hardest);
        CHECK_GT(robots.seconds, none.seconds);  // what it costs
        // No limit anywhere is as before there was one. moveThrough has always
        // had one of its own, half of maxAccel
        if (std::string(name) != "moveThrough") CHECK_NEAR(unlimited.hardest, none.hardest, 8.0f);
        else CHECK_LT(unlimited.hardest, none.hardest);
    }
}

// The limit can be changed as the gains can, from the next motion on
TEST(Curve_TheRobotsLimitCanBeChanged) {
    TestRobot r(facingX());
    CHECK_EQ(r.chassis.maxLateralAccel(), 0.0f);
    r.chassis.setMaxLateralAccel(20.0f);
    CHECK_EQ(r.chassis.maxLateralAccel(), 20.0f);
    r.chassis.moveArc(20.0f, 20.0f, 20.0f, 8000, {}, true);
    CHECK_LT(watchBends(r).hardest, 32.0f);
}

// ============================================================================
// Getting to the target
// ============================================================================

// The estimate jumps aside late in a curve, as when MCL finds out how far the
// robot slid, and it comes to rest beside its target. Driving along its
// heading can't take that out: it turns to the target, drives there and turns
// back.
TEST(Curve_GetsBackToATargetItCameToRestBeside) {
    for (const Settling& c : settlingMotions()) {
        for (float aside : {3.0f, -3.0f}) getsBack(c, facingX(40.0f), aside);
    }
}

// A robot turns about a point that may not be its tracking centre: with grippy
// wheels at one end, nearer that end. Each turn to its target and back swings
// the tracking centre off it again. The settle measures where that point is as
// it turns, and goes by it.
TEST(Curve_GetsBackWhereverTheRobotTurns) {
    for (float behind : {4.75f, -4.75f}) {
        for (const Settling& c : settlingMotions()) {
            RobotOptions o = fbtest::withTrackingWheels(facingX(40.0f));
            o.turnsBehind = behind;
            for (float aside : {3.0f, -3.0f}) getsBack(c, o, aside);
        }
    }
}

// Going back takes a second or two. With less before its timeout it stays
// beside its target; and wherever the timeout falls, it isn't found facing
// some way in between.
TEST(Curve_GoesBackOnlyWithTheTimeForIt) {
    for (const Settling& c : settlingMotions()) {
        auto jumpsAside = [&](float timeout, float aside) {
            TestRobot r(facingX(40.0f));
            c.start(r.chassis, timeout);
            bool jumped = false;
            while (!r.chassis.isSettled()) {
                const Pose p = r.chassis.getPose();
                if (!jumped && std::hypot(p.x - c.target.x, p.y - c.target.y) < 5.0f) {
                    r.chassis.setPosition(p.x - aside * std::sin(p.theta), p.y + aside * std::cos(p.theta));
                    jumped = true;
                }
                pros::delay(10);
            }
            return r.chassis.lastResult();
        };
        const float arrives = jumpsAside(0.0f, 0.0f).durationMs;
        std::string ends;
        for (float more = 400.0f; more <= 2200.0f; more += 200.0f) {
            const MotionResult result = jumpsAside(arrives + more, 3.0f);
            ends += fbtest::format(" +%.0f: %s, %.0f deg off;", more, toString(result.exit), result.headingError);
            CHECK_LT(result.headingError, 12.0f);
            // (the others still steer as it jumps, and may make up for it on the way)
            if (more <= 600.0f && std::string(c.name) == "moveArc") CHECK(!result.reached());
        }
        fbtest::note(fbtest::format("%s, %.0f ms and", c.name, arrives) + ends);
        CHECK(jumpsAside(arrives + 3000.0f, 3.0f).exit == MotionExit::Settled);
    }
}

// It tries that a few times, not for as long as the motion may take: a robot
// that finds itself aside again each time ends with the miss it has.
TEST(Curve_GivesUpOnATargetItIsKeptFrom) {
    TestRobot r(facingX());
    r.chassis.moveBoomerang(24.0f, 0.0f, 90.0f, 0, {}, true);  // no timeout
    int jumps = 0;
    float waited = 0.0f;
    while (!r.chassis.isSettled() && waited < 30.0f) {
        const Pose p = r.chassis.getPose();
        if (std::hypot(p.x - 24.0f, p.y) < 1.0f) {  // there: no, it isn't
            r.chassis.setPosition(p.x, p.y + 3.0f);
            jumps++;
        }
        pros::delay(10);
        waited += 0.01f;
    }
    const MotionResult result = r.chassis.lastResult();
    fbtest::note(fbtest::format("%d jumps: %s after %.1f s, %.1f in off", jumps, toString(result.exit), waited, result.distanceError));
    CHECK_GE(jumps, PoseSettle::TRIES);
    CHECK_LT(waited, 12.0f);
    CHECK(r.chassis.isSettled());
    CHECK(!result.reached());
}

// It turns on the spot with a part of the drive's power, since on omni wheels
// a turn at full power slides the robot off the point it has just reached
TEST(Curve_SettlesWithoutTurningAtFullPower) {
    PID lateral(PIDGains{10.0f, 0.0f, 0.3f}), angular(PIDGains{300.0f, 0.0f, 0.0f});
    MotionContext ctx{lateral, angular, 12.0f, 76.6f};
    PoseSettle settle;
    settle.start({10.0f, 10.0f, 0.0f}, {});
    const MotionOutput turn = settle.update({10.0f, 10.0f, HALF_PI}, 0.01f, ctx);  // there, facing the wrong way
    CHECK_NEAR(turn.left, PoseSettle::TURN_SPEED, 1e-3f);
    CHECK_NEAR(turn.right, -PoseSettle::TURN_SPEED, 1e-3f);
    CHECK_NEAR(turn.headingError, 90.0f, 1e-3f);
    CHECK(turn.proximity == Proximity::Far);
}

// ============================================================================
// Handing over
// ============================================================================

// A pose may want the robot turned well round. So near it that no curve is
// left, the way behind it and the way it has to face pull opposite ways, and
// with a bend limit the robot stood there between them. It settles from there.
TEST(Curve_ABoomerangArrivesHoweverFarItHasToTurn) {
    int runs = 0;
    for (float limit : {0.0f, 13.0f, 71.0f}) {
        for (const Pose& at : {Pose{24.0f, 24.0f}, Pose{36.0f, 0.0f}, Pose{-20.0f, 30.0f}, Pose{0.0f, -24.0f}, Pose{10.0f, 14.0f}}) {
            for (float heading = 0.0f; heading < 360.0f; heading += 45.0f) {
                TestRobot r(facingX(limit));
                const MotionResult result = r.chassis.moveBoomerang(at.x, at.y, heading, 12000);
                runs++;
                CHECK(result.exit == MotionExit::Settled);
                CHECK_LT(r.trueDistanceTo(at.x, at.y), 1.3f);
                CHECK_LT(result.durationMs, 9000.0f);
                // and chained, it goes by without stopping, as near as it comes
                TestRobot c(facingX(limit));
                const MotionResult chained = c.chassis.moveBoomerang(at.x, at.y, heading, 12000, {.minSpeed = 40.0f});
                CHECK(chained.exit == MotionExit::Passed);
                CHECK_LT(chained.distanceError, MOTION_CLOSE_RANGE + 1.0f);
            }
        }
    }
    fbtest::note(fbtest::format("%d poses", runs));
}

// A pose that faces back the way the robot came: it drives to it and turns
// there. Turning on the way, at the lateral PID's speed, it slid off by five
// inches, which its odometry didn't see.
TEST(Curve_ABoomerangFacingBackTurnsOnItsTarget) {
    for (float limit : {13.0f, 30.0f}) {
        for (const Pose& at : {Pose{36.0f, 0.0f}, Pose{24.0f, 0.0f}, Pose{40.0f, 10.0f}}) {
            for (bool forwards : {true, false}) {
                const float side = forwards ? 1.0f : -1.0f;  // (backwards, to one behind it)
                TestRobot r(facingX(limit));
                r.chassis.moveBoomerang(side * at.x, side * at.y, 270.0f, 9000, {.forwards = forwards}, true);
                const Bend b = watchBends(r);
                const MotionResult result = r.chassis.lastResult();
                fbtest::note(fbtest::format("limit %.0f, (%.0f, %.0f)%s: %s after %.0f ms, %.0f in/s² at the hardest, %.2f in off", limit,
                                            side * at.x, side * at.y, forwards ? "" : " backwards", toString(result.exit), result.durationMs,
                                            b.hardest, r.trueDistanceTo(side * at.x, side * at.y)));
                CHECK(result.exit == MotionExit::Settled);
                CHECK_LT(b.hardest, 2.0f * limit);
                CHECK_LT(r.trueDistanceTo(side * at.x, side * at.y), 1.2f);
            }
        }
    }
}

// A chained one that has gone past the carrot turns to its target before it
// drives there. Doing both at full power it could go round it for good, in one
// run of six from here.
TEST(Curve_AChainedBoomerangDoesntGoRoundItsTarget) {
    float longest = 0.0f;
    for (bool forwards : {true, false}) {
        for (int run = 0; run < 30; run++) {
            RobotOptions o;  // facing +Y
            o.config.maxLateralAccel = 13.0f;
            TestRobot r(o);
            const float side = forwards ? -1.0f : 1.0f;
            const MotionResult result =
                r.chassis.moveBoomerang(side * 20.0f, side * -16.0f, 90.0f, 0, {.forwards = forwards, .minSpeed = 40.0f});
            CHECK(result.exit == MotionExit::Passed);
            longest = std::max(longest, result.durationMs);
        }
    }
    fbtest::note(fbtest::format("60 runs, the longest %.0f ms", longest));
    CHECK_LT(longest, 5000.0f);
}

// An arc whose radius isn't the one along the robot's heading begins with a
// turn onto it, a much tighter bend than the arc's own
TEST(Curve_AnArcIsTurnedOntoFirst) {
    for (const Pose& at : {Pose{30.0f, 10.0f}, Pose{-30.0f, 20.0f}, Pose{20.0f, 10.0f}, Pose{-20.0f, 30.0f}}) {
        RobotOptions o;  // facing +Y
        o.config.maxLateralAccel = 13.0f;
        TestRobot r(o);
        const float radius = 0.75f * std::hypot(at.x, at.y) * (at.x < 0.0f ? 1.0f : -1.0f);
        r.chassis.moveArc(at.x, at.y, radius, 8000, {}, true);
        const Bend b = watchBends(r);
        fbtest::note(fbtest::format("(%.0f, %.0f), radius %.0f: %.0f in/s² at the hardest, %.2f s", at.x, at.y, radius, b.hardest, b.seconds));
        CHECK(r.chassis.lastResult().exit == MotionExit::Settled);
        CHECK_LT(b.hardest, 2.7f * 13.0f);
    }
}

// The tolerance says when the robot is there, not how far it follows its path
TEST(Curve_AWideToleranceDoesntCutAPathShort) {
    float sum = 0.0f, worst = 0.0f;
    int n = 0;
    for (float x : {-30.0f, -15.0f, 15.0f, 30.0f}) {
        for (float y : {20.0f, 50.0f}) {
            for (float endHeading : {0.0f, 60.0f, 300.0f}) {
                TestRobot r;
                const MotionResult result = r.chassis.moveThrough({{x, y}}, 0, {.targetTolerance = 6.0f}, {.endHeading = endHeading});
                CHECK(result.exit == MotionExit::Settled);
                const float off = r.trueDistanceTo(x, y);
                sum += off;
                worst = std::max(worst, off);
                n++;
            }
        }
    }
    fbtest::note(fbtest::format("%.2f in off on average, %.2f at most", sum / n, worst));
    CHECK_LT(sum / n, 0.5f);
    CHECK_LT(worst, 1.5f);
}

// Kept from its target by a wall it gives up as it always has. What was left
// at the least isn't forgotten, or creeping along the wall counts as getting
// nearer, for half a minute.
TEST(Curve_APathGivesUpAtAWall) {
    for (float limit : {0.0f, 20.0f}) {
        for (float y : {65.0f, 68.0f}) {
            RobotOptions o;
            o.start = {0.0f, 20.0f, HALF_PI};
            o.drive.walls = true;
            o.config.maxLateralAccel = limit;
            TestRobot r(o);
            r.chassis.moveThrough({{10.8f, 45.0f}, {18.0f, y}}, 0, {}, {}, true);
            float waited = 0.0f;
            while (!r.chassis.isSettled() && waited < 20.0f) {
                pros::delay(10);
                waited += 0.01f;
            }
            const bool over = r.chassis.isSettled();
            r.chassis.cancelMotion();
            fbtest::note(fbtest::format("limit %.0f, y = %.0f: %s after %.1f s", limit, y, over ? toString(r.chassis.lastResult().exit) : "going on", waited));
            CHECK(over);
            CHECK_LT(waited, 8.0f);
        }
    }
}

// A slow one isn't taken for one that is held: turning on the spot to where its
// path goes, it gets no nearer for a second or two.
TEST(Curve_ASlowPathGetsTheTimeToTurn) {
    struct Case {
        float x, y, maxSpeed;
        double scrub;
    };
    for (const Case& c : {Case{6.9f, -4.0f, 15.0f, 0.0}, Case{12.0f, 0.0f, 15.0f, 0.0}, Case{6.9f, -4.0f, 40.0f, 2.4}}) {
        RobotOptions o;  // facing +Y
        o.drive.scrubVolts = c.scrub;
        TestRobot r(o);
        const MotionResult result = r.chassis.moveThrough({{c.x, c.y}}, 0, {.maxSpeed = c.maxSpeed});
        fbtest::note(fbtest::format("(%.1f, %.0f) at %.0f, %.1f V of scrub: %s after %.1f s", c.x, c.y, c.maxSpeed, c.scrub,
                                    toString(result.exit), result.durationMs / 1000.0f));
        CHECK(result.exit == MotionExit::Settled);
        CHECK_LT(r.trueDistanceTo(c.x, c.y), 1.5f);
    }
}

// Turning to a target an inch or two beside it, the robot still rolls at first,
// and the way there swings with that. What is left counts from when that's over.
TEST(Curve_AimingCountsOnceItHasStoppedRolling) {
    PID lateral(PIDGains{10.0f, 0.0f, 0.3f}), angular(PIDGains{300.0f, 0.0f, 0.0f});
    MotionContext ctx{lateral, angular, 12.0f, 76.6f};
    PoseSettle settle;
    settle.start({0.0f, 0.0f, 0.0f}, {});
    float counts = 0.0f;  // seconds until it does
    while (settle.update({0.0f, 2.0f, 0.0f}, 0.01f, ctx).restartProgress && counts < 2.0f) {
        ctx.atRest = false;  // it has begun to turn
        counts += 0.01f;
    }
    CHECK(settle.corrected());  // (it aims)
    CHECK_GT(counts, 0.2f);
    CHECK_LT(counts, 0.5f);
}

// The speed a bend may be taken at can be less than friction leaves of its
// volts. An arc is held to it.
TEST(Curve_AnArcKeepsItsSpeedAgainstFriction) {
    for (double friction : {0.5, 1.5, 2.0}) {
        for (float limit : {8.0f, 20.0f}) {
            RobotOptions o = facingX(limit);
            o.drive.staticVolts = friction;
            TestRobot r(o);
            const MotionResult result = r.chassis.moveArc(12.0f, 12.0f, 12.0f, 12000);
            const float should = HALF_PI * 12.0f / std::sqrt(limit * 12.0f) * 1000.0f;  // ms at that speed
            fbtest::note(fbtest::format("%.1f V of friction, limit %.0f: %s after %.0f ms, the arc alone %.0f", friction, limit,
                                        toString(result.exit), result.durationMs, should));
            CHECK(result.exit == MotionExit::Settled);
            CHECK_LT(result.durationMs, should + 1100.0f);
        }
    }
}

// Wheels scrub sideways in a turn, on some robots with half of what a slow
// bend's volts come to. A path with a bend limit is held to its speeds against
// that, by what the drive motors measure, and stays near its line.
TEST(Curve_PathsAreHeldAgainstTheWheelsScrub) {
    struct Way {
        const char* name;
        std::function<void(Chassis&)> follow;
        float strays;  // inches at most
    };
    const std::vector<Pose> points = {{24.0f, 0.0f}, {36.0f, 28.0f}, {36.0f, 60.0f}};
    const std::vector<Way> ways = {
        {"moveThrough", [&](Chassis& c) { c.moveThrough(points, 12000, {}, {}, true); }, 3.2f},
        {"movePurePursuit", [&](Chassis& c) { c.movePurePursuit(points, 12000, {}, {}, true); }, 1.2f},
    };
    for (const auto& [name, follow, strays] : ways) {
        for (double scrub : {0.0, 2.4}) {
            RobotOptions o = facingX(15.0f);
            o.drive.scrubVolts = scrub;
            TestRobot r(o);
            const std::vector<Pose> path = pathThrough(o.start, points);
            follow(r.chassis);
            float worst = 0.0f;
            while (!r.chassis.isSettled()) {
                const Pose p = r.world.pose();
                float off = 1e9f;
                for (const Pose& at : path) off = std::min(off, std::hypot(p.x - at.x, p.y - at.y));
                worst = std::max(worst, off);
                pros::delay(10);
            }
            const MotionResult result = r.chassis.lastResult();
            fbtest::note(fbtest::format("%s, %.1f V of scrub: %s after %.0f ms, %.2f in off its path at most", name, scrub,
                                        toString(result.exit), result.durationMs, worst));
            CHECK(result.exit == MotionExit::Settled);
            CHECK_LT(worst, strays);
            CHECK_LT(result.durationMs, 5200.0f);
        }
    }
}

// A low maxSpeed holds back the turn with the drive, to less than some robots'
// wheels take to turn at all. The motions that have to turn get there all the
// same, on a robot that turns easily and on one that doesn't.
TEST(Curve_ASlowMotionTurnsToo) {
    struct Way {
        const char* name;
        std::function<MotionResult(Chassis&, float cap)> go;
        Pose target;
    };
    const std::vector<Pose> points = {{24.0f, 0.0f}, {30.0f, 24.0f}};
    const std::vector<Way> ways = {
        {"moveToPoint", [](Chassis& c, float cap) { return c.moveToPoint(0.0f, 36.0f, 9000, {.maxSpeed = cap}); }, {0.0f, 36.0f}},
        {"moveBoomerang", [](Chassis& c, float cap) { return c.moveBoomerang(30.0f, 30.0f, 0.0f, 9000, {.maxSpeed = cap}); }, {30.0f, 30.0f}},
        {"moveArc", [](Chassis& c, float cap) { return c.moveArc(20.0f, 20.0f, 20.0f, 9000, {.maxSpeed = cap}); }, {20.0f, 20.0f}},
        {"moveThrough", [&](Chassis& c, float cap) { return c.moveThrough(points, 9000, {.maxSpeed = cap}); }, points[1]},
        {"movePurePursuit", [&](Chassis& c, float cap) { return c.movePurePursuit(points, 9000, {.maxSpeed = cap}); }, points[1]},
    };
    for (const auto& [name, go, target] : ways) {
        for (double scrub : {0.0, 2.4}) {
            for (float cap : {40.0f, 60.0f}) {
                RobotOptions o = facingX();
                o.drive.scrubVolts = scrub;
                TestRobot r(o);
                const MotionResult result = go(r.chassis, cap);
                fbtest::note(fbtest::format("%s at %.0f, %.1f V of scrub: %s after %.1f s, truly %.2f in off", name, cap, scrub,
                                            toString(result.exit), result.durationMs / 1000.0f, r.trueDistanceTo(target.x, target.y)));
                CHECK(result.exit == MotionExit::Settled);
                CHECK_LT(result.durationMs, (cap < 50.0f ? 7000.0f : 5000.0f));
                CHECK_LT(r.trueDistanceTo(target.x, target.y), 1.5f);
            }
        }
    }
    // A turn, and a swing, which takes as much of one side as a turn of both
    for (bool swings : {false, true}) {
        RobotOptions o = facingX();
        o.drive.scrubVolts = 2.4;
        TestRobot r(o);
        const MotionResult result = swings ? r.chassis.swingToHeading(180.0f, SwingSide::Left, 5000, {.maxSpeed = 25.0f})
                                           : r.chassis.turnToHeading(180.0f, 5000, {.maxSpeed = 25.0f});
        fbtest::note(fbtest::format("%s at 25: %s after %.1f s, %.1f deg off", swings ? "a swing" : "a turn", toString(result.exit),
                                    result.durationMs / 1000.0f, result.headingError));
        CHECK(result.exit == MotionExit::Settled || result.exit == MotionExit::Stopped);
        CHECK_LT(result.headingError, 6.0f);
    }
}

// What a turn gets past maxSpeed is what its wheels lack: up to the command it
// would have at 127 and to the battery, and nothing at 127, in a preview, where
// the wheels' speeds aren't known, or on a robot that turns well enough.
TEST(Curve_ATurnGetsPastMaxSpeedWhatItLacks) {
    PID lateral(PIDGains{10.0f}), angular(PIDGains{170.0f});
    MotionContext ctx{lateral, angular, 12.0f, 64.0f};
    const float unit = 64.0f / 127.0f;  // in/s
    auto turning = [&](float maxSpeed, float most, float goes, int ticks = 1) {  // each side's part in its turn, motor units
        ctx.leftSpeed = -goes * unit;
        ctx.rightSpeed = goes * unit;
        SpeedHold hold;
        MotionOutput out;
        for (int i = 0; i < ticks; i++) out = hold.mix(maxSpeed, maxSpeed, most, maxSpeed, 0.01f, ctx);
        CHECK_LE(std::max(std::fabs(out.left), std::fabs(out.right)), 127.001f);
        CHECK_NEAR(0.5f * (out.left + out.right), 0.5f * maxSpeed, 0.01f);  // (the drive's is as it was)
        return 0.5f * (out.right - out.left);
    };
    CHECK_GT(turning(40.0f, 127.0f, 0.0f), 30.0f);                 // 20 each for the drive and the turn: it doesn't turn
    CHECK_GT(turning(40.0f, 127.0f, 5.0f, 100), turning(40.0f, 127.0f, 5.0f));  // it goes on growing until it does
    CHECK_NEAR(turning(40.0f, 127.0f, 11.0f, 100), 20.0f, 0.01f);  // half as fast as it is told is enough
    CHECK_NEAR(turning(40.0f, 25.0f, 0.0f, 100), 25.0f, 0.01f);    // it asks for no more at 127
    CHECK_NEAR(turning(100.0f, 127.0f, 0.0f, 100), 77.0f, 0.01f);  // the battery's
    CHECK_EQ(turning(127.0f, 127.0f, 0.0f, 100), 63.5f);
    ctx.preview = true;
    CHECK_EQ(turning(40.0f, 127.0f, 0.0f, 100), 20.0f);
    ctx.preview = false;
    CHECK_EQ(turning(40.0f, 127.0f, std::numeric_limits<float>::quiet_NaN(), 100), 20.0f);
}

// moveToPoint does so for a target well off to the side. Where it only has to
// put a few degrees right, and close in, it drives as it always has: routines
// have their timeouts tuned to that.
TEST(Curve_ASlowMoveToPointIsAsItWasOnceItIsAimed) {
    auto turns = [](float x, float y, bool known) {
        PID lateral(PIDGains{10.0f}), angular(PIDGains{170.0f});
        MotionContext ctx{lateral, angular, 12.0f, 64.0f};
        if (known) ctx.leftSpeed = ctx.rightSpeed = 0.0f;  // the wheels stand (unknown, nothing is added)
        MoveToPointMotion motion(x, y, {.maxSpeed = 50.0f});
        motion.start({}, ctx);
        const MotionOutput out = motion.update({}, 0.01f, ctx);
        return out.right - out.left;
    };
    CHECK_GT(turns(0.0f, 36.0f, true), turns(0.0f, 36.0f, false) + 20.0f);
    CHECK_EQ(turns(36.0f, 9.0f, true), turns(36.0f, 9.0f, false));  // 14 degrees off
    CHECK_EQ(turns(0.0f, 6.0f, true), turns(0.0f, 6.0f, false));    // on the spot
}

// A path starts at the speed the robot has: behind a chained motion it doesn't
// slow down to speed up again.
TEST(Curve_APathTakesOverAtSpeed) {
    TestRobot r(facingX());
    r.chassis.moveThrough({{36.0f, 0.0f}}, 5000, {.minSpeed = 60.0f}, {}, true);
    r.chassis.moveThrough({{84.0f, 0.0f}}, 5000, {}, {}, true);
    float slowest = 1e9f;
    while (!r.chassis.isSettled()) {
        const Pose p = r.world.pose();
        if (p.x > 28.0f && p.x < 50.0f) slowest = std::min(slowest, static_cast<float>(r.world.speed()));
        pros::delay(10);
    }
    fbtest::note(fbtest::format("slowest round the hand-over: %.0f in/s", slowest));
    CHECK_GT(slowest, 30.0f);
    CHECK_LT(r.trueDistanceTo(84.0f, 0.0f), 1.2f);
}

// earlyExitRange ends any motion that near its target, without stopping
TEST(Curve_EveryMotionCanEndEarly) {
    struct Case {
        const char* name;
        std::function<MotionResult(Chassis&)> run;
        float range;
        bool heading;  // the range is degrees
    };
    const std::vector<Case> cases = {
        {"turnToHeading", [](Chassis& c) { return c.turnToHeading(0.0f, 3000, {.earlyExitRange = 20.0f}); }, 20.0f, true},
        {"turnToPoint", [](Chassis& c) { return c.turnToPoint(0.0f, 30.0f, 3000, {.earlyExitRange = 20.0f}); }, 20.0f, true},
        {"swingToHeading", [](Chassis& c) { return c.swingToHeading(0.0f, SwingSide::Left, 3000, {.earlyExitRange = 20.0f}); }, 20.0f, true},
        {"swingToPoint", [](Chassis& c) { return c.swingToPoint(0.0f, 30.0f, SwingSide::Left, 3000, {.earlyExitRange = 20.0f}); }, 20.0f, true},
        {"moveBoomerang", [](Chassis& c) { return c.moveBoomerang(30.0f, 30.0f, 0.0f, 5000, {.earlyExitRange = 8.0f}); }, 8.0f, false},
        {"moveArc", [](Chassis& c) { return c.moveArc(20.0f, 20.0f, 20.0f, 5000, {.earlyExitRange = 8.0f}); }, 8.0f, false},
        {"moveThrough", [](Chassis& c) { return c.moveThrough({{20.0f, 6.0f}, {30.0f, 30.0f}}, 5000, {.earlyExitRange = 8.0f}); }, 8.0f, false},
    };
    for (const Case& c : cases) {
        TestRobot r(facingX());
        const MotionResult result = c.run(r.chassis);
        const float error = c.heading ? result.headingError : result.distanceError;
        fbtest::note(fbtest::format("%s: %s, %.1f off, at %.0f in/s and %.0f deg/s", c.name, toString(result.exit), error,
                                    result.exitSpeed, result.exitTurnSpeed));
        CHECK(result.exit == MotionExit::EarlyExit);
        CHECK_LT(error, c.range + 0.5f);
        CHECK_GT(error, c.range * 0.4f);
        CHECK_GT(c.heading ? result.exitTurnSpeed : result.exitSpeed, c.heading ? 40.0f : 10.0f);  // still going
    }
}

// ============================================================================
// Backwards
// ============================================================================

// A path driven backwards is the same path, with the robot facing the other
// way along it. An end heading is the robot's.
TEST(Curve_APathDrivenBackwards) {
    const std::vector<Pose> points{{-20.0f, 6.0f}, {-30.0f, 30.0f}};
    for (float endHeading : {std::nanf(""), 90.0f}) {
        TestRobot r(facingX());
        PathParams shape;
        shape.endHeading = endHeading;
        r.chassis.moveThrough(points, 8000, {.forwards = false}, shape, true);
        float ahead = 0.0f;
        while (!r.chassis.isSettled()) {
            ahead = std::max(ahead, r.world.pose().x);
            pros::delay(10);
        }
        const MotionResult result = r.chassis.lastResult();
        pros::delay(300);
        // without one it ends the way the last stretch goes, its back leading:
        // from (-20, 6) to (-30, 30)
        const float facing = std::isnan(endHeading) ? stdRadToVexDeg(std::atan2(24.0f, -10.0f) + PI) : endHeading;
        fbtest::note(fbtest::format("%s, %.2f in off, facing %.0f of %.0f", toString(result.exit), r.trueDistanceTo(-30.0f, 30.0f),
                                    r.trueHeadingDeg(), facing));
        CHECK(result.exit == MotionExit::Settled);
        CHECK_LT(r.trueDistanceTo(-30.0f, 30.0f), 1.2f);
        CHECK_LT(r.trueHeadingErrorDeg(facing), 3.5f);
        CHECK_LT(ahead, 1.0f);  // it never drove forwards from the start
    }
    // The mirror image of the same path forwards, to the last command
    PID lateral(PIDGains{10.0f, 0.0f, 0.3f}), angular(PIDGains{100.0f, 0.0f, 5.0f});
    MotionContext ctx{lateral, angular, 12.0f, 76.6f};
    ctx.leftSpeed = 12.0f, ctx.rightSpeed = 14.0f;
    RamseteMotion forwards({{20.0f, -6.0f}, {30.0f, -30.0f}}, PathParams{}, RAMSETEParams{});
    forwards.start({0.0f, 0.0f, 0.0f}, ctx);
    const MotionOutput f = forwards.update({1.0f, 0.3f, 0.1f}, 0.01f, ctx);
    MotionContext back = ctx;
    back.leftSpeed = -14.0f, back.rightSpeed = -12.0f;
    RamseteMotion backwards({{-20.0f, 6.0f}, {-30.0f, 30.0f}}, PathParams{}, {.forwards = false});
    backwards.start({0.0f, 0.0f, 0.0f}, back);
    const MotionOutput b = backwards.update({-1.0f, -0.3f, 0.1f}, 0.01f, back);
    CHECK_NEAR(b.left, -f.right, 1e-2f);
    CHECK_NEAR(b.right, -f.left, 1e-2f);
}

// ============================================================================
// The path through points
// ============================================================================

// With the robot at its end already, a path is the turn to its end heading, or
// nothing at all
TEST(Curve_APathWithNowhereToGoTurnsToItsEnd) {
    for (bool forwards : {true, false}) {
        TestRobot r;  // at the origin, facing +Y
        MotionResult result = r.chassis.moveThrough({{0.2f, 0.2f}}, 3000, {.forwards = forwards}, {.endHeading = 90.0f});
        CHECK(result.exit == MotionExit::Settled);
        CHECK_LT(r.trueHeadingErrorDeg(90.0f), 4.0f);
        CHECK_LT(r.trueDistanceTo(0.0f, 0.0f), 1.0f);
        result = r.chassis.moveThrough({{0.2f, 0.2f}}, 3000, {.forwards = forwards});
        CHECK(result.exit == MotionExit::Finished);
        CHECK_LT(result.durationMs, 20.0f);
    }
}

// A preview is drawn for what the robot will do. Its ideal drive has no
// friction to hold against and no momentum: a pose or a path that ends in a
// tight turn went round and round there
TEST(Curve_APreviewDoesWhatTheRobotDoes) {
    using Go = std::function<MotionResult(Chassis&, float x, float y, float heading)>;
    const std::vector<std::pair<const char*, Go>> motions = {
        {"moveBoomerang", [](Chassis& c, float x, float y, float h) { return c.moveBoomerang(x, y, h, 0); }},
        {"moveThrough", [](Chassis& c, float x, float y, float h) { return c.moveThrough({{x, y}}, 0, {}, {.endHeading = h}); }},
        {"movePurePursuit", [](Chassis& c, float x, float y, float h) { return c.movePurePursuit({{x, y}}, 0, {}, {.endHeading = h}); }},
        {"movePlanned", [](Chassis& c, float x, float y, float h) { return c.movePlanned({{x, y}}, 0, {}, {.endHeading = h}); }},
    };
    for (const auto& [name, go] : motions) {
        float most = 0.0f;
        for (const Pose& at : {Pose{0.0f, 24.0f}, Pose{8.0f, 24.0f}, Pose{16.0f, 12.0f}, Pose{24.0f, 36.0f}, Pose{0.0f, 12.0f}}) {
            for (float heading = 0.0f; heading < 360.0f; heading += 60.0f) {
                TestRobot driven, previewed;
                const MotionResult real = go(driven.chassis, at.x, at.y, heading);
                previewed.chassis.setDryRun(true);
                previewed.chassis.setPose({0.0f, 0.0f, HALF_PI});
                const MotionResult dry = go(previewed.chassis, at.x, at.y, heading);
                const std::vector<Pose> path = previewed.chassis.dryRunPath();
                previewed.chassis.setDryRun(false);
                float turned = 0.0f;
                for (std::size_t i = 1; i < path.size(); i++) turned += std::fabs(angleDiffRad(path[i - 1].theta, path[i].theta));
                most = std::max(most, radToDeg(turned));
                CHECK(real.exit == MotionExit::Settled);
                CHECK(dry.exit == MotionExit::Settled);
            }
        }
        fbtest::note(fbtest::format("%s: a preview turns %.0f deg in all at most", name, most));
        CHECK_LT(most, 540.0f);
    }
}

// Points that nearly coincide are one: a curve between two of them would be a
// loop the size of the gap
TEST(PathThrough_PointsThatNearlyCoincideAreOne) {
    const Pose start{0.0f, 0.0f, 0.0f};
    const auto plain = pathThrough(start, {{24.0f, 12.0f}, {48.0f, 0.0f}});
    const auto twice = pathThrough(start, {{24.0f, 12.0f}, {24.1f, 12.2f}, {48.0f, 0.0f}});
    REQUIRE(plain.size() == twice.size());
    for (std::size_t i = 0; i < plain.size(); i++) CHECK(plain[i].equals(twice[i], 1e-3f, 1e-3f));
    // one it stands on already, an inch off
    const auto there = pathThrough(start, {{-0.8f, 0.6f}, {24.0f, 12.0f}, {48.0f, 0.0f}});
    CHECK_EQ(there.size(), plain.size());
    // the last point is always the end, whatever came just before it
    const auto end = pathThrough(start, {{24.0f, 12.0f}, {47.8f, 0.2f}, {48.0f, 0.0f}});
    CHECK_NEAR(end.back().x, 48.0f, 1e-3f);
    CHECK_EQ(end.size(), plain.size());
}

// curveThrough says how the path bends, which its places' headings show; a
// smooth one bends no differently just before a point and just after it.
TEST(PathThrough_ItsBendsAndASmoothOnes) {
    const std::vector<Pose> points{{24.0f, 12.0f}, {30.0f, 30.0f}, {60.0f, 30.0f}};
    auto jumpAt = [&](const std::vector<PathPoint>& curve, const Pose& p) {
        std::size_t k = 1;
        for (std::size_t i = 1; i + 1 < curve.size(); i++) {
            if (std::hypot(curve[i].x - p.x, curve[i].y - p.y) < std::hypot(curve[k].x - p.x, curve[k].y - p.y)) k = i;
        }
        return std::fabs(curve[k + 1].curvature - curve[k - 1].curvature);
    };
    for (bool smooth : {false, true}) {
        const auto curve = curveThrough(0.0, 0.0, 0.0, points, std::nan(""), smooth);
        double worst = 0.0;
        for (std::size_t i = 1; i + 1 < curve.size(); i++) {
            bool joint = false;  // (at a point a Catmull-Rom path's bend jumps)
            for (const Pose& p : points) joint = joint || std::hypot(curve[i].x - p.x, curve[i].y - p.y) < 0.5;
            const double bend = (curve[i + 1].heading - curve[i - 1].heading) / (curve[i + 1].s - curve[i - 1].s);
            if (!joint) worst = std::max(worst, std::fabs(bend - curve[i].curvature));
            CHECK_LE(curve[i].s - curve[i - 1].s, 0.4);
        }
        fbtest::note(fbtest::format("smooth %d: its bend off its headings' by %.4f at most; jumps at the points %.4f and %.4f", smooth, worst,
                                    jumpAt(curve, points[0]), jumpAt(curve, points[1])));
        CHECK_LT(worst, 0.003);
        for (int k : {0, 1}) {
            if (smooth) CHECK_LT(jumpAt(curve, points[k]), 0.01);
            else CHECK_GT(jumpAt(curve, points[k]), 0.02);
        }
        CHECK_NEAR(curve.back().x, 60.0, 1e-9);
        CHECK_NEAR(curve.back().y, 30.0, 1e-9);
    }
}
