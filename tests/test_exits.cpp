// When motions end, and what they report: the settle exits (in tolerance and
// stopped, measured over a window), the near-miss exit, chained exits and
// MotionResult, on the simulated robot.

#include <cmath>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;

namespace {

void describe(const char* what, const MotionResult& r) {
    fbtest::note(fbtest::format("%s: %s after %.0f ms, error %.2f in / %.2f deg, exit speed %.1f in/s %.1f deg/s",
                                what, toString(r.exit), r.durationMs, r.distanceError, r.headingError, r.exitSpeed,
                                r.exitTurnSpeed));
}

/// A Settled result must come from a robot that had really stopped, within
/// its tolerances: checked against the measured speeds it reports and the
/// simulated truth right after the call returns.
void checkHonestSettle(const TestRobot& r, const MotionResult& result, float distTol, float headingTolDeg) {
    if (result.exit != MotionExit::Settled) return;
    const ExitConditions exits;
    CHECK_LT(result.exitSpeed, exits.stopSpeed);
    CHECK_LT(result.exitTurnSpeed, exits.stopTurnSpeed);
    // The true speeds a moment later. The exit measures odometry over a 30 ms
    // window that lags the truth by 10-20 ms, so allow some slack (one run in
    // 400 is still at 21 deg/s): the bug this catches ended turns still
    // spinning at over 100 deg/s.
    CHECK_LT(std::fabs(r.world.speed()), exits.stopSpeed + 2.0);
    CHECK_LT(std::fabs(radToDeg(static_cast<float>(r.world.turnRate()))), exits.stopTurnSpeed + 10.0f);
    if (!std::isnan(result.distanceError)) CHECK_LT(result.distanceError, distTol);
    if (!std::isnan(result.headingError)) CHECK_LT(result.headingError, headingTolDeg);
}

}  // namespace

// Before: the turn ended on the first tick inside 2 degrees and coasted to 96.
TEST(Exit_TurnSettlesAtRestWithinTolerance) {
    TestRobot r;
    const MotionResult result = r.chassis.turnToHeading(90.0f, 3000);
    describe("turn", result);
    CHECK(result.exit == MotionExit::Settled);
    CHECK(result.reached());
    checkHonestSettle(r, result, 0.0f, 2.0f);
    pros::delay(500);
    fbtest::note(fbtest::format("true heading after 0.5 s: %.2f", r.trueHeadingDeg()));
    CHECK_LT(r.trueHeadingErrorDeg(90.0f), 3.0f);  // it can creep a little after settling; it used to coast 6° past
}

TEST(Exit_MoveToPointSettlesAtRest) {
    TestRobot r;
    const MotionResult result = r.chassis.moveToPoint(0.0f, 48.0f, 5000);
    describe("move", result);
    CHECK(result.exit == MotionExit::Settled);
    checkHonestSettle(r, result, 1.0f, 0.0f);
    CHECK(std::isnan(result.headingError));  // a point has no heading target
    pros::delay(500);
    CHECK_LT(r.trueDistanceTo(0.0f, 48.0f), 1.2f);
}

// The packet's acceptance test: across every motion type, no Settled exit
// while the robot is still moving or outside tolerance. Each result is
// checked against the simulated truth the moment its call returns.
TEST(Exit_NoSettledWhileMovingAnyMotion) {
    TestRobot r;
    auto check = [&](const char* name, const MotionResult& result, float distTol, float headingTol) {
        describe(name, result);
        checkHonestSettle(r, result, distTol, headingTol);
        CHECK(result.exit == MotionExit::Settled || result.exit == MotionExit::Stopped);
    };
    check("distance", r.chassis.moveDistance(30.0f, 4000), 1.0f, 0.0f);
    check("turn", r.chassis.turnToHeading(225.0f, 4000), 0.0f, 2.0f);
    check("point", r.chassis.moveToPoint(-10.0f, 0.0f, 4000), 1.0f, 0.0f);
    check("turn to point", r.chassis.turnToPoint(30.0f, 30.0f, 4000), 0.0f, 2.0f);
    check("boomerang", r.chassis.moveBoomerang(30.0f, 40.0f, 0.0f, 5000), 1.0f, 2.0f);
    check("swing", r.chassis.swingToHeading(270.0f, SwingSide::Left, 4000), 0.0f, 2.0f);
    check("arc", r.chassis.moveArc(10.0f, 20.0f, 20.0f, 5000), 1.0f, 5.0f);  // (it ends facing the way the arc goes)
    check("backwards", r.chassis.moveToPoint(0.0f, 0.0f, 5000, {.forwards = false}), 1.0f, 0.0f);
    check("back up", r.chassis.moveDistance(-12.0f, 3000), 1.0f, 0.0f);
    check("boomerang 2", r.chassis.moveBoomerang(-20.0f, 20.0f, 270.0f, 5000), 1.0f, 2.0f);
}

// With the library's default gains the turn can't push the last few
// degrees against friction: it ends Stopped (or Stalled, if it stops
// further out than 3x the tolerance) and says how far off it is, instead of
// claiming to have arrived.
TEST(Exit_WeakGainsReportTheMiss) {
    RobotOptions o;
    o.config = ChassisConfig{};
    TestRobot r(o);
    const MotionResult result = r.chassis.turnToHeading(90.0f, 3000);
    describe("default gains", result);
    pros::delay(300);
    const float trueError = r.trueHeadingErrorDeg(90.0f);
    fbtest::note(fbtest::format("true error %.2f deg", trueError));
    if (result.exit == MotionExit::Settled) {
        CHECK_LT(trueError, 2.0f);
    } else {
        CHECK(!result.reached());
        CHECK_NEAR(result.headingError, trueError, 0.3);
    }
}

TEST(Exit_ChainedMotionPassesWithoutStopping) {
    float settledMs;
    {
        TestRobot r;
        const MotionResult plain = r.chassis.moveToPoint(0.0f, 24.0f, 3000);
        CHECK(plain.exit == MotionExit::Settled);
        settledMs = plain.durationMs;
    }
    TestRobot r;
    const MotionResult first = r.chassis.moveToPoint(0.0f, 24.0f, 3000, {.minSpeed = 60.0f});
    describe("chained", first);
    fbtest::note(fbtest::format("unchained, the same move settled after %.0f ms", settledMs));
    CHECK(first.exit == MotionExit::Passed);
    CHECK(first.reached());
    CHECK_LT(first.distanceError, 1.5f);
    CHECK_LT(first.durationMs, settledMs - 50.0f);  // handed over without settling (about 100 ms sooner)
    const MotionResult second = r.chassis.moveToPoint(0.0f, 48.0f, 3000);
    CHECK(second.exit == MotionExit::Settled);
    CHECK_EQ(second.id, first.id + 1);
}

// A chained motion never slows below minSpeed toward its target. When the
// derivative term braked on the approach, that brake used to go through (at
// least minSpeed the other way): the robot reversed and nearly stopped before
// passing, handing over at 4 in/s instead of about 20 in the test above.
TEST(Exit_ChainedMotionsDontBrakeBelowMinSpeed) {
    PID lateral(PIDGains{20.0f, 0.0f, 2.0f}, PIDOptions{.derivativeFilter = 1.0f});
    PID angular(PIDGains{400.0f, 0.0f, 15.0f}, PIDOptions{.derivativeFilter = 1.0f});
    MotionContext ctx{lateral, angular, 12.0f, 76.6f};

    // Forwards and backwards: 4" then 3" from the target, closing at 100 in/s
    for (float sign : {1.0f, -1.0f}) {
        MoveDistanceMotion move(sign * 24.0f, {.minSpeed = 60.0f});
        move.start({0.0f, 0.0f, 0.0f}, ctx);
        move.update({sign * 20.0f, 0.0f, 0.0f}, 0.01f, ctx);
        const MotionOutput out = move.update({sign * 21.0f, 0.0f, 0.0f}, 0.01f, ctx);
        fbtest::note(fbtest::format("moveDistance %+.0f: %.1f / %.1f", sign * 24.0f, out.left, out.right));
        CHECK_NEAR(out.left, sign * 60.0f, 1.0f);
        CHECK_NEAR(out.right, sign * 60.0f, 1.0f);
    }

    // A turn closing on its target at 400 deg/s
    TurnToHeadingMotion turn(0.0f, {.minSpeed = 60.0f});
    turn.start({0.0f, 0.0f, -0.3f}, ctx);
    turn.update({0.0f, 0.0f, -0.10f}, 0.01f, ctx);
    const MotionOutput out = turn.update({0.0f, 0.0f, -0.03f}, 0.01f, ctx);
    fbtest::note(fbtest::format("turn: %.1f / %.1f", out.left, out.right));
    CHECK_LT(out.left, 0.0f);  // still turning counter-clockwise, toward the target
    CHECK_GT(out.right, 0.0f);
}

TEST(Exit_EarlyExitRange) {
    TestRobot r;
    const MotionResult result = r.chassis.moveToPoint(0.0f, 40.0f, 3000, {.earlyExitRange = 6.0f});
    describe("early", result);
    CHECK(result.exit == MotionExit::EarlyExit);
    CHECK_LT(result.distanceError, 6.0f);
    CHECK_GT(result.distanceError, 4.0f);
}

// A robot that comes to rest near the target but outside tolerance ends
// after nearMs, not the 1 s stall exit, and reports its miss.
TEST(Exit_StoppedNearTargetReportsMiss) {
    RobotOptions o;
    o.drive.staticVolts = 13.0;  // can't move
    TestRobot r(o);
    const std::uint32_t start = pros::millis();
    const MotionResult result = r.chassis.moveToPoint(0.0f, 2.0f, 0);  // 2" away, 1" tolerance
    const std::uint32_t took = pros::millis() - start;
    describe("stuck near", result);
    CHECK(result.exit == MotionExit::Stopped);
    CHECK(!result.reached());
    CHECK_NEAR(result.distanceError, 2.0f, 0.05);
    CHECK_GE(took, 200u);
    CHECK_LT(took, 400u);
}

TEST(Exit_StalledFarFromTarget) {
    RobotOptions o;
    o.drive.staticVolts = 13.0;
    TestRobot r(o);
    const MotionResult result = r.chassis.moveToPoint(0.0f, 30.0f, 0);
    describe("stuck far", result);
    CHECK(result.exit == MotionExit::Stalled);
    CHECK_NEAR(result.distanceError, 30.0f, 0.05);
    CHECK_GE(result.durationMs, 1000.0f);
    CHECK_LT(result.durationMs, 1100.0f);
}

TEST(Exit_TimeoutAndCancelAreReported) {
    TestRobot r;
    const MotionResult timedOut = r.chassis.moveToPoint(0.0f, 100.0f, 250);
    CHECK(timedOut.exit == MotionExit::Timeout);
    CHECK(!timedOut.reached());
    CHECK_GE(timedOut.durationMs, 250.0f);
    CHECK_GT(timedOut.exitSpeed, 20.0f);

    const MotionResult pending = r.chassis.moveToPoint(0.0f, 100.0f, 0, {}, true);
    CHECK(pending.exit == MotionExit::Pending);
    CHECK_EQ(pending.id, timedOut.id + 1);
    pros::delay(200);
    r.chassis.cancelMotion();
    const MotionResult cancelled = r.chassis.lastResult();
    CHECK(cancelled.exit == MotionExit::Cancelled);
    CHECK_EQ(cancelled.id, pending.id);
    CHECK_GE(cancelled.durationMs, 190.0f);
}

// A target beside the robot, with the heading it has already, used to count
// as reached on the first tick (packet, P0-2). It is reached by turning to it,
// driving there and turning back; without the time for that, the miss is
// reported as it is.
TEST(Exit_BoomerangBesideTargetIsReachedOnlyByGoingThere) {
    RobotOptions o;
    o.start = {0.0f, 0.0f, 0.0f};  // facing +X
    {
        TestRobot r(o);
        // 6" to the robot's left, same heading (VEX 90 = +X)
        const MotionResult beside = r.chassis.moveBoomerang(0.0f, 6.0f, 90.0f, 3000);
        describe("beside", beside);
        CHECK(beside.exit == MotionExit::Settled);
        CHECK_GT(beside.durationMs, 500.0f);  // not the first tick
        pros::delay(300);
        CHECK_LT(r.trueDistanceTo(0.0f, 6.0f), 1.3f);
        CHECK_LT(r.trueHeadingErrorDeg(90.0f), 3.5f);
    }
    TestRobot r(o);
    const MotionResult cut = r.chassis.moveBoomerang(0.0f, 6.0f, 90.0f, 300);
    describe("cut off", cut);
    CHECK(!cut.reached());
    CHECK_GT(cut.distanceError, 5.0f);
}

TEST(Exit_BoomerangShortDiagonalReportsTrueError) {
    RobotOptions o;
    o.start = {0.0f, 0.0f, 0.0f};
    TestRobot r(o);
    const MotionResult result = r.chassis.moveBoomerang(5.0f, 5.0f, 90.0f, 3000);
    describe("diagonal", result);
    const float trueMiss = r.trueDistanceTo(5.0f, 5.0f);
    fbtest::note(fbtest::format("true miss %.2f in", trueMiss));
    if (result.reached()) {
        CHECK_LT(trueMiss, 1.5f);
    } else {
        CHECK_NEAR(result.distanceError, trueMiss, 0.5);
    }
}

TEST(Exit_ResultLogs) {
    TestRobot r;
    CHECK(r.chassis.lastResult().exit == MotionExit::Pending);  // nothing finished yet
    const MotionResult a = r.chassis.moveDistance(10.0f, 2000);
    const MotionResult b = r.chassis.turnToHeading(180.0f, 2000);
    const MotionResult c = r.chassis.moveDistance(5.0f, 2000);
    const auto recent = r.chassis.recentResults();
    REQUIRE(recent.size() == 3);
    CHECK_EQ(recent[0].id, a.id);
    CHECK_EQ(recent[1].id, b.id);
    CHECK_EQ(recent[2].id, c.id);
    CHECK_EQ(r.chassis.lastResult().id, c.id);

    // A preview keeps its own results
    r.chassis.setDryRun(true);
    const MotionResult simulated = r.chassis.moveDistance(10.0f, 2000);
    CHECK_EQ(r.chassis.lastResult().id, simulated.id);
    CHECK_EQ(r.chassis.recentResults().size(), 1u);
    r.chassis.setDryRun(false);
    CHECK_EQ(r.chassis.lastResult().id, c.id);

    for (int i = 0; i < 20; i++) r.chassis.turnToHeading(180.0f, 200);
    CHECK_EQ(r.chassis.recentResults().size(), 16u);
}

TEST(Exit_SettleTakesTheWindowAtRest) {
    TestRobot r;  // at rest, facing VEX 0
    const ExitConditions exits;
    const MotionResult result = r.chassis.turnToHeading(0.0f, 2000);
    describe("already there", result);
    CHECK(result.exit == MotionExit::Settled);
    CHECK_GE(result.durationMs, exits.speedWindowMs + exits.settleMs);
    CHECK_LT(result.durationMs, exits.speedWindowMs + exits.settleMs + 30.0f);
}

TEST(Exit_ConditionsCanBeChanged) {
    TestRobot r;
    ExitConditions slow;
    slow.settleMs = 300.0f;
    r.chassis.setExitConditions(slow);
    CHECK_EQ(r.chassis.exitConditions().settleMs, 300.0f);
    const MotionResult result = r.chassis.turnToHeading(0.0f, 2000);
    CHECK(result.exit == MotionExit::Settled);
    CHECK_GE(result.durationMs, 330.0f);
}

// A custom motion keeps working as before (done = finished), and can opt in
// to the settle exits by reporting its proximity.
TEST(Exit_CustomMotions) {
    struct Timed : Motion {
        float elapsed = 0;
        MotionOutput update(const Pose&, float dt, const MotionContext&) override {
            elapsed += dt;
            MotionOutput out;
            out.left = out.right = 40;
            out.done = elapsed >= 0.3f;
            return out;
        }
    };
    struct HoldStill : Motion {
        MotionOutput update(const Pose&, float, const MotionContext&) override {
            MotionOutput out;
            out.proximity = Proximity::InTolerance;
            return out;
        }
    };
    TestRobot r;
    const MotionResult timed = r.chassis.runMotion(std::make_unique<Timed>());
    CHECK(timed.exit == MotionExit::Finished);
    CHECK_NEAR(timed.durationMs, 300.0f, 15.0f);
    pros::delay(600);
    const MotionResult hold = r.chassis.runMotion(std::make_unique<HoldStill>());
    CHECK(hold.exit == MotionExit::Settled);
}

// A motion entering a new phase with more work than it counted before (a
// RAMSETE settle that has to aim, drive and turn back) says so with
// restartProgress: the stall exit measures progress from there instead of
// against the old phase's best.
TEST(Exit_RestartProgressForANewPhase) {
    // Phase 1: 0.3 s, remaining 5 -> 1. Phase 2: 1.5 s of slow, steady
    // progress from 10 to 0 (always above phase 1's best until the end).
    struct TwoPhases : Motion {
        bool restart = true;
        float t = 0.0f;
        MotionOutput update(const Pose&, float dt, const MotionContext&) override {
            t += dt;
            MotionOutput out;
            out.left = out.right = 30;  // keep moving: no settle or "Stopped" exits
            if (t < 0.3f) {
                out.remaining = 5.0f - 4.0f * t / 0.3f;
            } else {
                out.restartProgress = restart && t - dt < 0.3f;
                out.remaining = 10.0f * (1.0f - (t - 0.3f) / 1.5f);
                out.done = t >= 1.8f;
            }
            return out;
        }
    };
    for (bool restart : {true, false}) {
        TestRobot r;
        auto motion = std::make_unique<TwoPhases>();
        motion->restart = restart;
        const MotionResult res = r.chassis.runMotion(std::move(motion));
        fbtest::note(fbtest::format("restartProgress %d: %s after %.0f ms", restart, toString(res.exit),
                                    res.durationMs));
        CHECK(res.exit == (restart ? MotionExit::Finished : MotionExit::Stalled));
    }
}

// moveToPoint holds the heading it locked onto, so a knock near the end
// doesn't send it off sideways (the README always said it did).
/// A robot on a way round: what's left grows from 10 to 20 inches while it is
/// underway, and falls back to 12
class WayRound : public Motion {
public:
    MotionOutput update(const Pose&, float dt, const MotionContext&) override {
        mTime += dt;
        MotionOutput out;
        out.underway = mTime < 2.0f;
        out.remaining = mTime < 0.5f ? 15.0f - 10.0f * mTime : out.underway ? 20.0f : std::max(20.0f - 5.0f * (mTime - 2.0f), 12.0f);
        return out;
    }

private:
    float mTime{0.0f};
};

// A motion that is underway gets the time for it. But what it had left at the
// least counts all the same: coming nearer than it is now isn't progress.
TEST(Exit_UnderwayWaitsAndForgetsNothing) {
    TestRobot r;
    const MotionResult result = r.chassis.runMotion(std::make_unique<WayRound>());
    fbtest::note(fbtest::format("%s after %.0f ms", toString(result.exit), result.durationMs));
    CHECK(result.exit == MotionExit::Stalled);
    CHECK_NEAR(result.durationMs, 3000.0f, 100.0f);  // stallTimeoutMs after it stopped being so
}

TEST(Exit_MoveToPointHoldsLockedHeading) {
    TestRobot r;  // facing +Y
    r.chassis.moveToPoint(0.0f, 7.0f, 3000, {}, true);  // inside 7.5": locked from the start
    pros::delay(60);
    r.world.shove(0.0, 0.0, degToRad(12.0f));  // knocked 12 degrees counter-clockwise
    r.chassis.waitUntilSettled();
    pros::delay(300);
    fbtest::note(fbtest::format("heading %.1f, miss %.2f in", r.trueHeadingDeg(), r.trueDistanceTo(0, 7)));
    CHECK_LT(r.trueHeadingErrorDeg(0.0f), 3.0f);
}
