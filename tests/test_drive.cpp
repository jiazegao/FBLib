// The drivetrain: how motions stop (brake() applies the brake mode; a 0 V
// command ignores it), chained motions handing over without stopping, a
// swing's pivot side, and a drive that mixes 11 W and 5.5 W motors.

#include <algorithm>
#include <cmath>
#include <functional>
#include <mutex>
#include <utility>
#include <vector>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;

namespace {

/// brake() calls each drive motor has had, summed
std::uint32_t brakeCalls(const TestRobot& r) {
    std::lock_guard<std::mutex> g(fakepros::deviceMutex());
    std::uint32_t n = 0;
    for (const auto* ports : {&r.world.spec().leftPorts, &r.world.spec().rightPorts}) {
        for (int port : *ports) n += fakepros::motor(port).brakeCalls;
    }
    return n;
}

/// Every motor of one side is braking
bool sideBraking(const std::vector<int>& ports) {
    std::lock_guard<std::mutex> g(fakepros::deviceMutex());
    for (int port : ports) {
        if (fakepros::motor(port).mode != fakepros::MotorMode::Brake) return false;
    }
    return true;
}

/// Every motor of one side is driven by voltage, and not at 0 V
bool sideDriven(const std::vector<int>& ports) {
    std::lock_guard<std::mutex> g(fakepros::deviceMutex());
    for (int port : ports) {
        const auto& m = fakepros::motor(port);
        if (m.mode != fakepros::MotorMode::Voltage || m.voltageMv == 0.0) return false;
    }
    return true;
}

/// How far the robot rolls after a motion is cut off at speed
float rollAfterTimeout(pros::motor_brake_mode_e mode) {
    TestRobot r;
    r.chassis.setBrakeMode(mode);
    const MotionResult res = r.chassis.moveDistance(60.0f, 500);  // ends at speed
    const float atEnd = r.world.pose().y;
    pros::delay(600);
    const float roll = r.world.pose().y - atEnd;
    fbtest::note(fbtest::format("brake mode %d: %s at %.0f in/s, then rolled %.2f in", static_cast<int>(mode),
                                toString(res.exit), res.exitSpeed, roll));
    CHECK(res.exit == MotionExit::Timeout);
    CHECK_GT(res.exitSpeed, 20.0f);
    CHECK(sideBraking(r.world.spec().leftPorts) && sideBraking(r.world.spec().rightPorts));
    return roll;
}

}  // namespace

// Motions end with brake(), so the brake mode decides how the robot stops.
// (A 0 V command would leave even a HOLD drive rolling.)
TEST(Drive_MotionsEndBrakingInTheirBrakeMode) {
    const float coast = rollAfterTimeout(pros::E_MOTOR_BRAKE_COAST);
    const float hold = rollAfterTimeout(pros::E_MOTOR_BRAKE_HOLD);
    CHECK_GT(coast, 2.0f);
    CHECK_LT(hold, 0.3f);
}

// A chained motion hands straight over to the next queued one: no brake and
// no 0 V tick between them. Only the last, non-chained motion brakes.
TEST(Drive_ChainedMotionsHandOverWithoutStopping) {
    TestRobot r;
    r.chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    MoveToPointParams chained;
    chained.minSpeed = 60.0f;
    r.chassis.moveToPoint(0.0f, 24.0f, 3000, chained, true);
    r.chassis.moveToPoint(0.0f, 48.0f, 3000, {}, true);
    r.chassis.waitUntilSettled();
    const auto results = r.chassis.recentResults();
    CHECK(results.size() >= 2 && results[results.size() - 2].exit == MotionExit::Passed);
    const int motors = static_cast<int>(r.world.spec().leftPorts.size() + r.world.spec().rightPorts.size());
    CHECK_EQ(static_cast<int>(brakeCalls(r)), motors);  // once each, at the very end
    CHECK_LT(r.trueDistanceTo(0.0f, 48.0f), 1.0f);

    // A chained motion with nothing after it coasts instead of locking the
    // wheels at speed
    r.chassis.moveToPoint(0.0f, 60.0f, 3000, chained);
    CHECK(r.chassis.lastResult().exit == MotionExit::Passed);
    CHECK_EQ(static_cast<int>(brakeCalls(r)), motors);
    {
        std::lock_guard<std::mutex> g(fakepros::deviceMutex());
        for (int port : r.world.spec().leftPorts) {
            CHECK(fakepros::motor(port).mode == fakepros::MotorMode::Voltage);
            CHECK_EQ(fakepros::motor(port).voltageMv, 0.0);
        }
    }
}

// An early exit hands over in the same way: neither brakes, and the robot
// keeps its speed
TEST(Drive_EarlyExitsHandOverWithoutStopping) {
    TestRobot r;
    r.chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    r.chassis.moveToPoint(0.0f, 30.0f, 3000, {.earlyExitRange = 14.0f}, true);
    r.chassis.moveToPoint(0.0f, 60.0f, 3000, {}, true);
    float slowest = 1e9f;
    while (!r.chassis.isSettled()) {
        const Pose p = r.world.pose();
        if (p.y > 12.0f && p.y < 30.0f) slowest = std::min(slowest, static_cast<float>(r.world.speed()));
        pros::delay(10);
    }
    const auto results = r.chassis.recentResults();
    CHECK(results.size() >= 2 && results[results.size() - 2].exit == MotionExit::EarlyExit);
    fbtest::note(fbtest::format("slowest round the hand-over: %.0f in/s", slowest));
    CHECK_GT(slowest, 35.0f);
    const int motors = static_cast<int>(r.world.spec().leftPorts.size() + r.world.spec().rightPorts.size());
    CHECK_EQ(static_cast<int>(brakeCalls(r)), motors);  // once each, at the very end
    // with nothing after it, it coasts
    r.chassis.moveToPoint(0.0f, 90.0f, 3000, {.earlyExitRange = 10.0f});
    CHECK(r.chassis.lastResult().exit == MotionExit::EarlyExit);
    CHECK_EQ(static_cast<int>(brakeCalls(r)), motors);
}

// How fast a motion's command may grow (slew) is the robot's, or the motion's
// own; and it may fall as fast as it likes
TEST(Drive_ACommandGrowsNoFasterThanItsSlew) {
    using Start = std::function<void(Chassis&, float own)>;
    const std::vector<std::pair<const char*, Start>> motions = {
        {"moveDistance", [](Chassis& c, float s) { c.moveDistance(-40.0f, 4000, {.slew = s}, true); }},
        {"moveToPoint", [](Chassis& c, float s) { c.moveToPoint(0.0f, 40.0f, 4000, {.slew = s}, true); }},
        {"moveArc", [](Chassis& c, float s) { c.moveArc(6.0f, 40.0f, -200.0f, 4000, {.slew = s}, true); }},
        {"moveBoomerang", [](Chassis& c, float s) { c.moveBoomerang(0.0f, 40.0f, 0.0f, 4000, {.slew = s}, true); }},
    };
    for (const auto& [name, start] : motions) {
        // The most the forward command grows by in 50 ms as it sets off (motor units), and how long the motion takes
        auto growth = [&](float robots, float own) {
            RobotOptions o;
            o.config.slew = robots;
            TestRobot r(o);
            start(r.chassis, own);
            std::vector<float> told;
            float most = 0.0f;
            while (!r.chassis.isSettled()) {
                told.push_back(static_cast<float>(std::fabs(r.world.leftVolts() + r.world.rightVolts()) / 2.0 * 127.0 / 12.0));
                if (told.size() > 5 && told.size() < 30) most = std::max(most, told.back() - told[told.size() - 6]);
                pros::delay(10);
            }
            CHECK(r.chassis.lastResult().exit == MotionExit::Settled);
            return std::make_pair(most, r.chassis.lastResult().durationMs);
        };
        const auto [free, freeMs] = growth(0.0f, 0.0f);
        const auto [robots, robotsMs] = growth(300.0f, 0.0f);  // 15 in 50 ms
        const auto [own, ownMs] = growth(0.0f, 600.0f);        // 30
        const auto [none, noneMs] = growth(300.0f, -1.0f);
        fbtest::note(fbtest::format("%s, the most in 50 ms: %.0f free, %.0f at 300 a second, %.0f at 600 of its own (%.0f, %.0f and %.0f ms)",
                                    name, free, robots, own, freeMs, robotsMs, ownMs));
        CHECK_GT(free, 60.0f);
        CHECK_LT(robots, 20.0f);
        CHECK(own > 22.0f && own < 36.0f);
        CHECK_NEAR(none, free, 5.0f);
        CHECK_GT(robotsMs, ownMs);
        CHECK_LT(robotsMs, freeMs + 400.0f);
    }
}

// A motion that takes over at speed goes on from there, not from nothing
TEST(Drive_ASlewStartsFromTheSpeedTheRobotHas) {
    RobotOptions o;
    o.config.slew = 200.0f;  // over half a second to full power
    TestRobot r(o);
    r.chassis.moveToPoint(0.0f, 40.0f, 4000, {.earlyExitRange = 14.0f, .slew = -1.0f}, true);
    r.chassis.moveToPoint(0.0f, 80.0f, 4000, {}, true);
    float slowest = 1e9f;
    while (!r.chassis.isSettled()) {
        const float y = r.world.pose().y;
        if (y > 20.0f && y < 45.0f) slowest = std::min(slowest, static_cast<float>(r.world.speed()));
        pros::delay(10);
    }
    fbtest::note(fbtest::format("slowest round the hand-over: %.0f in/s", slowest));
    CHECK_GT(slowest, 35.0f);
    CHECK_LT(r.trueDistanceTo(0.0f, 80.0f), 1.0f);
}

// The still side of a swing is held whatever the drive's brake mode, which its
// motors have back afterwards. One that may roll is dragged along, and the
// robot drives off.
TEST(Drive_SwingHoldsItsStillSideWhateverTheBrakeMode) {
    auto modes = [](const std::vector<int>& ports) {
        std::lock_guard<std::mutex> g(fakepros::deviceMutex());
        std::vector<int> out;
        for (int port : ports) out.push_back(fakepros::motor(port).brakeMode);
        return out;
    };
    TestRobot r;
    r.chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    r.left.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE, 1);  // each motor's own comes back
    const std::vector<int> left = modes(r.world.spec().leftPorts), right = modes(r.world.spec().rightPorts);
    r.chassis.swingToHeading(90.0f, SwingSide::Left, 3000, {}, true);
    pros::delay(150);
    CHECK(sideBraking(r.world.spec().leftPorts));
    CHECK(modes(r.world.spec().leftPorts) == std::vector<int>(left.size(), 2));  // hold
    CHECK(modes(r.world.spec().rightPorts) == right);
    r.chassis.waitUntilSettled();
    CHECK(modes(r.world.spec().leftPorts) == left);
    CHECK_LT(r.trueHeadingErrorDeg(90.0f), 3.0f);
    // it turned about that side: its centre went round it by half a track each way
    const float half = 0.5f * static_cast<float>(r.world.spec().trackWidth);
    CHECK_LT(std::hypot(r.world.pose().x + half, r.world.pose().y) - half, 0.6f);
    // a mode set while a swing holds a side is that side's once it's over
    r.chassis.swingToHeading(0.0f, SwingSide::Right, 3000, {}, true);
    pros::delay(100);
    r.chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    CHECK(modes(r.world.spec().rightPorts) == std::vector<int>(right.size(), 2));
    r.chassis.waitUntilSettled();
    CHECK(modes(r.world.spec().leftPorts) == std::vector<int>(left.size(), 1));
    CHECK(modes(r.world.spec().rightPorts) == std::vector<int>(right.size(), 1));
}

// A swing to a point ends facing it from where the swing has taken the robot,
// which isn't where it started; with an offset, its back faces it.
TEST(Drive_SwingToAPointEndsFacingIt) {
    for (SwingSide side : {SwingSide::Left, SwingSide::Right}) {
        for (float offset : {0.0f, 180.0f}) {
            TestRobot r;
            r.chassis.swingToPoint(24.0f, 18.0f, side, 4000, {.offset = offset});
            CHECK(r.chassis.lastResult().exit == MotionExit::Settled);
            pros::delay(300);
            const Pose p = r.world.pose();
            const float facing = stdRadToVexDeg(std::atan2(18.0f - p.y, 24.0f - p.x)) + offset;
            fbtest::note(fbtest::format("%s side still, offset %.0f: at (%.1f, %.1f), %.1f deg off", side == SwingSide::Left ? "left" : "right",
                                        offset, p.x, p.y, r.trueHeadingErrorDeg(facing)));
            CHECK_LT(r.trueHeadingErrorDeg(facing), 3.5f);
            CHECK_GT(std::hypot(p.x, p.y), 2.0f);  // it moved round its still side
        }
    }
}

// Waits count the way driven, not the straight line from where they began: on
// a path that comes back past its start that would never be far enough. A
// correction of the pose isn't driving.
TEST(Drive_WaitsCountTheWayDriven) {
    RobotOptions o = fbtest::withTrackingWheels();
    o.start = {0.0f, 0.0f, 0.0f};
    TestRobot r(o);
    r.chassis.moveThrough({{30.0f, 0.0f}, {42.0f, 15.0f}, {30.0f, 30.0f}, {0.0f, 35.0f}}, 8000, {}, {}, true);
    float driven = 0.0f;
    Pose last = r.world.pose();
    bool waiting = true;
    pros::Task watch([&] {  // the way it really goes
        while (waiting) {
            const Pose p = r.world.pose();
            driven += std::hypot(p.x - last.x, p.y - last.y);
            last = p;
            pros::delay(10);
        }
    });
    r.chassis.waitUntilDist(20.0f);
    const Pose jumped = r.chassis.getPose();
    r.chassis.setPosition(jumped.x + 1.5f, jumped.y);  // as MCL would move it
    r.chassis.waitUntilDist(50.0f);
    const float at = driven;
    const float straight = std::hypot(last.x, last.y);
    CHECK(!r.chassis.isSettled());
    fbtest::note(fbtest::format("waited for 20 and 50 in: it had driven %.1f, and was %.1f from the start", at, straight));
    CHECK_NEAR(at, 70.0f, 2.0f);
    CHECK_LT(straight, 50.0f);
    r.chassis.waitUntilSettled();
    waiting = false;
    pros::delay(30);

    // and how far it has turned, either way
    r.chassis.turnToHeading(270.0f, 6000, {.direction = TurnDirection::CW, .maxSpeed = 30.0f}, true);
    const float from = r.trueHeadingDeg();
    r.chassis.waitUntilTurned(60.0f);
    const float turned = std::fabs(radToDeg(angleDiffRad(degToRad(from), degToRad(r.trueHeadingDeg()))));
    fbtest::note(fbtest::format("waited for 60 deg: it had turned %.1f", turned));
    CHECK_NEAR(turned, 60.0f, 6.0f);
    r.chassis.waitUntilTurned(1000.0f);  // a motion that ends first ends the wait
    CHECK(r.chassis.isSettled());
}

// The pivot side of a swing brakes (its brake mode holds it in place) while
// the other side drives.
TEST(Drive_SwingBrakesItsPivotSide) {
    TestRobot r;
    r.chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    r.chassis.swingToHeading(90.0f, SwingSide::Left, 3000, {}, true);  // facing +Y: a quarter turn clockwise
    pros::delay(150);
    CHECK(sideBraking(r.world.spec().leftPorts));
    CHECK(sideDriven(r.world.spec().rightPorts));
    r.chassis.waitUntilSettled();
    fbtest::note(fbtest::format("%s, heading error %.1f deg", toString(r.chassis.lastResult().exit),
                                r.trueHeadingErrorDeg(90.0f)));
    CHECK_LT(r.trueHeadingErrorDeg(90.0f), 3.0f);
}

// Two 5.5 W motors (fixed 200 rpm) in a 450 rpm drive of 600 rpm motors: each
// motor's encoder is converted to the wheel by its own ratio (2.25 and 0.75),
// so encoder odometry still follows the robot. One ratio from the first
// motor, averaged over all of them, would read 2.33x too far.
TEST(Drive_MixedMotorsCountTravelPerMotor) {
    RobotOptions o;
    o.drive.smallMotorPorts = {1, -4};  // the first motor on each side
    TestRobot r(o);
    CHECK_NEAR(r.drivetrain.motorWatts(), 55.0f, 1e-4f);  // 4 x 11 W + 2 x 5.5 W: R11's limit
    r.chassis.moveDistance(48.0f, 3000);
    pros::delay(300);
    const float believed = r.chassis.getPose().y;
    const float truth = r.world.pose().y;
    fbtest::note(fbtest::format("odometry y %.2f, true y %.2f", believed, truth));
    CHECK_NEAR(truth, 48.0f, 1.0f);
    CHECK_NEAR(believed, truth, 0.3f);
}

// The simulator answers the brake question either way. By default 0 V
// ignores the brake mode, as PROS documents; with zeroVoltsBrakes it applies
// it, for testing code against the other reading.
TEST(Drive_SimZeroVoltsCoastsUnlessToldOtherwise) {
    for (bool zeroVoltsBrakes : {false, true}) {
        RobotOptions o;
        o.drive.zeroVoltsBrakes = zeroVoltsBrakes;
        TestRobot r(o);
        r.drivetrain.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        r.drivetrain.setVoltage(127.0f, 127.0f);
        pros::delay(400);
        r.drivetrain.setVoltage(0.0f, 0.0f);
        const float atStop = r.world.pose().y;
        pros::delay(600);
        const float roll = r.world.pose().y - atStop;
        fbtest::note(fbtest::format("zeroVoltsBrakes %d: rolled %.2f in after 0 V in HOLD", zeroVoltsBrakes, roll));
        if (zeroVoltsBrakes) {
            CHECK_LT(roll, 0.3f);
        } else {
            CHECK_GT(roll, 2.0f);
        }
    }
}

// The autonomous win point needs the robot off the field perimeter at the
// end. backOffFromWall() drives away from the nearest wall, forward or back.
TEST(Drive_BacksOffTheWallItIsAgainst) {
    struct Case {
        Pose start;
        float push;  // drive this far first: into the wall
        const char* what;
    };
    const Case cases[] = {
        {{55.0f, 0.0f, 0.0f}, 20.0f, "facing the east wall"},
        {{-55.0f, 0.0f, 0.0f}, -20.0f, "backed into the west wall"},
        {{0.0f, 55.0f, degToRad(45.0f)}, 20.0f, "45 deg into the north wall"},
    };
    for (const Case& k : cases) {
        RobotOptions o;
        o.drive.walls = true;
        o.start = k.start;
        TestRobot r(o);
        r.chassis.moveDistance(k.push, 1500);
        const Pose against = r.world.pose();
        const MotionResult res = r.chassis.backOffFromWall(2.0f);
        pros::delay(300);
        const Pose after = r.world.pose();
        // Clearance of the robot's centre from the nearest wall, before and after
        auto clearance = [](const Pose& p) {
            return std::min({70.2f - p.x, p.x + 70.2f, 70.2f - p.y, p.y + 70.2f});
        };
        fbtest::note(fbtest::format("%s: centre %.2f in from the wall, %.2f after backing off (%s)", k.what,
                                    clearance(against), clearance(after), toString(res.exit)));
        CHECK_NEAR(clearance(after) - clearance(against), 2.0f, 0.6f);
    }
}

// A route that runs long: at the deadline the running motion stops, the
// robot backs off the wall, and the route's later motions are refused.
TEST(Drive_FinishOffWallStopsALateRoute) {
    RobotOptions o;
    o.drive.walls = true;
    o.start = {45.0f, 0.0f, 0.0f};
    o.config.stallTimeoutMs = 5000.0f;  // keep pushing past the deadline
    TestRobot r(o);
    r.chassis.startAutonClock();
    r.chassis.finishOffWallAt(1500, 2.0f);
    // The route: pushes into the east wall for 2.5 s...
    const MotionResult pushing = r.chassis.moveDistance(40.0f, 2500);
    const std::uint32_t at = r.chassis.autonElapsedMs();
    // ...then wants to do more
    const MotionResult late = r.chassis.moveDistance(10.0f, 1000);
    pros::delay(600);
    const Pose p = r.world.pose();
    fbtest::note(fbtest::format("push ended %s at %u ms; the next motion: %s; robot front %.2f in from the wall",
                                toString(pushing.exit), at, toString(late.exit), 70.2f - (p.x + 7.5f)));
    CHECK(pushing.exit == MotionExit::Cancelled);
    CHECK_NEAR(static_cast<float>(at), 1500.0f, 50.0f);
    CHECK(late.exit == MotionExit::Cancelled);
    CHECK_EQ(late.durationMs, 0.0f);       // refused, never started
    CHECK_GT(70.2f - (p.x + 7.5f), 1.4f);  // off the wall
    // A new autonomous run clears it
    r.chassis.startAutonClock();
    CHECK(r.chassis.moveDistance(-2.0f, 1000).exit != MotionExit::Cancelled);
}

// Away from the walls the deadline does nothing: the route carries on (it
// may be scoring in the middle of the field).
TEST(Drive_FinishOffWallLeavesARobotAwayFromTheWalls) {
    RobotOptions o;
    o.drive.walls = true;
    o.start = {0.0f, 0.0f, 0.0f};
    TestRobot r(o);
    r.chassis.startAutonClock();
    r.chassis.finishOffWallAt(300, 2.0f);
    const MotionResult res = r.chassis.moveDistance(24.0f, 3000);
    fbtest::note(fbtest::format("%s after %.0f ms at x = %.2f", toString(res.exit), res.durationMs, r.world.pose().x));
    CHECK(res.exit == MotionExit::Settled);
    CHECK_NEAR(r.world.pose().x, 24.0f, 1.0f);
    CHECK(r.chassis.moveDistance(-4.0f, 1000).exit != MotionExit::Cancelled);
}
