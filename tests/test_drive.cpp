// The drivetrain: how motions stop (brake() applies the brake mode; a 0 V
// command ignores it), chained motions handing over without stopping, a
// swing's pivot side, and a drive that mixes 11 W and 5.5 W motors.

#include <algorithm>
#include <cmath>
#include <mutex>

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
