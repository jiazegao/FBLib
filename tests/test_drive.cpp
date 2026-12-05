// The drivetrain: how motions stop (brake() applies the brake mode; a 0 V
// command ignores it), chained motions handing over without stopping, a
// swing's pivot side, and a drive that mixes 11 W and 5.5 W motors.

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
