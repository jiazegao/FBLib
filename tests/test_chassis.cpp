// Chassis on the simulated robot: odometry against the true pose, the motion
// queue (blocking, async, cancel, timeout, stall) and dry-run previews.

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <mutex>
#include <string>
#include <vector>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;

namespace {

float headingErrorDeg(float aRad, float bRad) { return std::fabs(radToDeg(angleDiffRad(aRad, bRad))); }

/// Every drive motor of a TestRobot was last told to brake() (stop with its
/// brake mode), not just to drive at 0 V
bool driveBraking(const TestRobot& r) {
    std::lock_guard<std::mutex> g(fakepros::deviceMutex());
    for (const auto* ports : {&r.world.spec().leftPorts, &r.world.spec().rightPorts}) {
        for (int port : *ports) {
            if (fakepros::motor(port).mode != fakepros::MotorMode::Brake) return false;
        }
    }
    return true;
}

/// Drive with fixed voltages (motor units) for `ms`, then stop and let the robot come to rest.
void driveOpenLoop(TestRobot& r, float left, float right, std::uint32_t ms) {
    r.drivetrain.setVoltage(left, right);
    pros::delay(ms);
    r.drivetrain.setVoltage(0, 0);
    pros::delay(600);
}

}  // namespace

// ---------------------------------------------------------------------------
// Odometry against the simulated truth
// ---------------------------------------------------------------------------

TEST(Odom_StraightDriveTracksTruth) {
    TestRobot r;
    driveOpenLoop(r, 80, 80, 800);
    const Pose odom = r.chassis.getPose();
    const Pose truth = r.world.pose();
    fbtest::note(fbtest::format("odom (%.2f, %.2f) truth (%.2f, %.2f)", odom.x, odom.y, truth.x, truth.y));
    CHECK_GT(truth.y, 20.0f);  // it really drove forward (+Y)
    CHECK_NEAR(odom.x, truth.x, 0.3);
    CHECK_NEAR(odom.y, truth.y, 0.3);
    CHECK_LT(headingErrorDeg(odom.theta, truth.theta), 0.5f);
}

TEST(Odom_TurnInPlaceTracksTruth) {
    TestRobot r;
    driveOpenLoop(r, -50, 50, 600);  // counter-clockwise
    const Pose odom = r.chassis.getPose();
    const Pose truth = r.world.pose();
    CHECK_GT(radToDeg(angleDiffRad(HALF_PI, truth.theta)), 30.0f);
    CHECK_LT(headingErrorDeg(odom.theta, truth.theta), 0.5f);
    CHECK_NEAR(odom.x, truth.x, 0.3);
    CHECK_NEAR(odom.y, truth.y, 0.3);
}

TEST(Odom_TrackingWheelsTrackTruth) {
    TestRobot r(fbtest::withTrackingWheels());
    driveOpenLoop(r, 70, 30, 900);  // an arc, so both wheels and their offsets matter
    const Pose odom = r.chassis.getPose();
    const Pose truth = r.world.pose();
    fbtest::note(fbtest::format("odom (%.2f, %.2f, %.1f) truth (%.2f, %.2f, %.1f)", odom.x, odom.y,
                                radToDeg(odom.theta), truth.x, truth.y, radToDeg(truth.theta)));
    CHECK_NEAR(odom.x, truth.x, 0.3);
    CHECK_NEAR(odom.y, truth.y, 0.3);
    CHECK_LT(headingErrorDeg(odom.theta, truth.theta), 0.5f);
}

// The packet's 90-degree bug: a heading given to setPose() must survive the
// odometry updates that follow, with the IMU reading about 0.
TEST(Odom_SetPoseHeadingPersists) {
    RobotOptions o;
    o.start = {-40.0f, -20.0f, 0.0f};  // facing +X while the IMU reads 0
    TestRobot r(o);
    pros::delay(2000);
    const Pose odom = r.chassis.getPose();
    CHECK_NEAR(odom.x, -40.0f, 0.1);
    CHECK_NEAR(odom.y, -20.0f, 0.1);
    CHECK_LT(headingErrorDeg(odom.theta, 0.0f), 0.2f);
    // ...and a move then goes the right way: +X
    r.chassis.moveToPoint(-16.0f, -20.0f, 3000);
    pros::delay(500);
    CHECK_LT(r.trueDistanceTo(-16.0f, -20.0f), 3.0f);
}

// ---------------------------------------------------------------------------
// Motions end to end
// ---------------------------------------------------------------------------

TEST(Motion_MoveToPointArrives) {
    TestRobot r;
    r.chassis.moveToPoint(0.0f, 48.0f, 5000);
    pros::delay(500);
    fbtest::note(fbtest::format("true distance to target %.2f in", r.trueDistanceTo(0, 48)));
    CHECK_LT(r.trueDistanceTo(0.0f, 48.0f), 3.0f);
}

TEST(Queue_AsyncWaitAndCancel) {
    TestRobot r;
    const std::uint32_t start = pros::millis();
    r.chassis.moveToPoint(0.0f, 60.0f, 0, {}, true);
    CHECK(!r.chassis.isSettled());
    CHECK_LT(pros::millis() - start, 20u);  // async returns at once
    r.chassis.waitUntilDist(12.0f);
    CHECK_GE(r.chassis.getPose().y, 11.5f);
    CHECK_LT(r.chassis.getPose().y, 20.0f);
    r.chassis.cancelMotion();
    CHECK(r.chassis.isSettled());
    // The drive is braking once cancelMotion() returns (the physics only
    // sees it at its next step)
    CHECK(driveBraking(r));
    pros::delay(800);
    CHECK_LT(r.world.pose().y, 40.0f);  // stopped well short of 60
}

TEST(Queue_TimeoutEndsMotion) {
    TestRobot r;
    const std::uint32_t start = pros::millis();
    r.chassis.moveToPoint(0.0f, 100.0f, 300);
    const std::uint32_t took = pros::millis() - start;
    CHECK_GE(took, 300u);
    CHECK_LT(took, 330u);
}

TEST(Queue_StallEndsMotionWithoutTimeout) {
    RobotOptions o;
    o.drive.staticVolts = 13.0;  // the wheels never turn
    TestRobot r(o);
    const std::uint32_t start = pros::millis();
    r.chassis.moveToPoint(0.0f, 24.0f, 0);  // no timeout
    const std::uint32_t took = pros::millis() - start;
    fbtest::note(fbtest::format("ended after %u ms", took));
    CHECK_GE(took, 1000u);
    CHECK_LT(took, 1300u);
}

// The ids between two readings of lastMotionId() are the motions issued in
// between, whether or not they have run yet
TEST(Queue_LastMotionIdCountsTheMotionsIssued) {
    TestRobot r;
    CHECK_EQ(r.chassis.lastMotionId(), 0u);
    const MotionResult first = r.chassis.turnToHeading(90.0f, 1000);
    CHECK_EQ(first.id, 1u);
    CHECK_EQ(r.chassis.lastMotionId(), 1u);
    const std::uint32_t before = r.chassis.lastMotionId();
    const MotionResult second = r.chassis.moveToPoint(0.0f, 30.0f, 0, {}, true);  // running
    const MotionResult third = r.chassis.turnToHeading(0.0f, 1000, {}, true);     // queued behind it
    CHECK_EQ(second.id, before + 1);
    CHECK_EQ(third.id, before + 2);
    CHECK_EQ(r.chassis.lastMotionId(), before + 2);
    CHECK(!r.chassis.isSettled());
    r.chassis.waitUntilSettled();
    CHECK_EQ(r.chassis.lastResult().id, before + 2);
}

TEST(DryRun_PreviewLeavesRobotAlone) {
    TestRobot r;
    const Pose before = r.world.pose();
    r.chassis.setDryRun(true);
    r.chassis.setPose({10.0f, 10.0f, 0.0f});
    r.chassis.moveToPoint(34.0f, 10.0f, 3000);
    r.chassis.turnToHeading(0.0f, 2000);
    const Pose simulated = r.chassis.getPose();
    const std::size_t points = r.chassis.dryRunPath().size();
    r.chassis.setDryRun(false);

    CHECK_GT(points, 10u);
    CHECK_NEAR(simulated.x, 34.0f, 1.5);
    CHECK_NEAR(simulated.y, 10.0f, 1.5);
    const Pose after = r.world.pose();
    CHECK_NEAR(after.x, before.x, 1e-6);
    CHECK_NEAR(after.y, before.y, 1e-6);
    CHECK_NEAR(r.chassis.getPose().x, 0.0f, 0.05);  // real odometry untouched
}

TEST(Chassis_DestructorStopsItsTasks) {
    const int before = fakepros::liveTaskCount();
    {
        TestRobot r;
        CHECK_GE(fakepros::liveTaskCount(), before + 2);  // odometry + motion
        r.chassis.moveToPoint(0.0f, 30.0f, 0, {}, true);
        pros::delay(100);
    }
    CHECK_EQ(fakepros::liveTaskCount(), before);
}

// Each task the library starts has a name of its own, for whatever lists the
// program's tasks: vexsim's CPU report, or the kernel's own on the robot.
// Only MCL's has "MCL" in it: vexsim takes that one for the updates' time.
TEST(Chassis_ItsTasksHaveNames) {
    TestRobot r(fbtest::withDistanceSensors());
    const std::string path = (std::filesystem::temp_directory_path() / "fblib_task_names.1239e").string();
    REQUIRE(r.chassis.mcl().startLog(path));
    r.chassis.mcl().startTracking();
    r.chassis.rcl().startTracking();
    r.chassis.finishOffWallAt(14000);
    std::vector<std::string> names = fakepros::liveTaskNames();
    r.chassis.mcl().stopTracking();
    r.chassis.rcl().stopTracking();
    r.chassis.mcl().stopLog();
    std::sort(names.begin(), names.end());
    const std::vector<std::string> expected = {"FBLib MCL",    "FBLib RCL",      "FBLib finish", "FBLib log",
                                               "FBLib motion", "FBLib odometry", "main"};
    CHECK(names == expected);
}
