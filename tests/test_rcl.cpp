// Wall-distance localization (RCL) on the simulated robot with the template's
// distance sensors: one-off resets, which readings count, the estimate (last
// fix + odometry since), the sync rate and accumulation.

#include <cmath>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;
using fbtest::withDistanceSensors;
using namespace fbtest;  // sensor slots

namespace {

/// Odometry believes `believed`; the robot stays where it truly is
void misplace(TestRobot& r, Pose believed) { r.chassis.setPose(believed); }

RobotOptions at(Pose truth, bool autoSync = false) {
    RobotOptions o = withDistanceSensors();
    o.start = truth;
    o.config.rclConfig.autoSync = autoSync;
    return o;
}

}  // namespace

// Facing the east wall from (60, 0), like the template's left start
TEST(Rcl_ResetFromSensorSetsOneAxis) {
    TestRobot r(at({60.0f, 0.0f, 0.0f}));
    misplace(r, {57.5f, 1.0f, 0.0f});

    auto [axis, x] = r.chassis.resetFromSensor(FRONT_L);
    fbtest::note(fbtest::format("front-left sensor: x = %.3f", x));
    CHECK(axis == CoordType::X);
    CHECK_NEAR(x, 60.0f, 0.4f);
    Pose pose = r.chassis.getPose();
    CHECK_NEAR(pose.x, x, 1e-4f);
    CHECK_NEAR(pose.y, 1.0f, 1e-4f);  // the other axis is left alone
    // MCL and RCL follow the new pose
    CHECK_NEAR(r.chassis.mcl().getEstimate().first.x, x, 0.5f);
    CHECK_NEAR(r.chassis.rcl().latestEstimate().x, x, 1e-4f);

    // Averaged over 300 ms
    misplace(r, {57.5f, 1.0f, 0.0f});
    std::tie(axis, x) = r.chassis.resetFromSensor(FRONT_R, 300);
    fbtest::note(fbtest::format("front-right sensor, averaged: x = %.3f", x));
    CHECK(axis == CoordType::X);
    CHECK_NEAR(x, 60.0f, 0.15f);

    // The back sensor sees nothing within range: nothing changes
    misplace(r, {57.5f, 1.0f, 0.0f});
    CHECK(r.chassis.resetFromSensor(BACK).first == CoordType::INVALID);
    CHECK_NEAR(r.chassis.getPose().x, 57.5f, 1e-4f);

    // Nor in a preview, which only simulates the pose
    r.chassis.setDryRun(true);
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::INVALID);
    r.chassis.setDryRun(false);
    CHECK_NEAR(r.chassis.getPose().x, 57.5f, 1e-4f);
}

// A reading only counts if no known obstacle lies between the sensor and the
// wall, wherever along the beam the reading ends: here something unknown
// (another robot) stops the beam short of the known obstacle.
TEST(Rcl_IgnoresReadingsWithAnObstacleInTheWay) {
    TestRobot r(at({40.0f, 0.0f, 0.0f}));
    const float beamY = -5.694f;  // the front-right sensor's beam
    CHECK_NEAR(r.chassis.resetFromSensor(FRONT_R).second, 40.0f, 0.8f);  // one reading: +-0.26" (1 sigma)

    r.world.setObjects({{50.0, beamY, 1.5}});      // 3.8" in front of the sensor
    r.chassis.rcl().addCircleObstacle(60.0f, beamY, 3.0f);  // e.g. a goal base
    misplace(r, {40.0f, 0.0f, 0.0f});
    CHECK(r.chassis.resetFromSensor(FRONT_R).first == CoordType::INVALID);
    CHECK_NEAR(r.chassis.getPose().x, 40.0f, 1e-4f);

    // Obstacles off the beam don't matter
    r.chassis.rcl().clearObstacles();
    r.chassis.rcl().addCircleObstacle(60.0f, 20.0f, 3.0f);
    r.world.setObjects({});
    CHECK(r.chassis.resetFromSensor(FRONT_R).first == CoordType::X);
}

// The field's elements (set by FieldObstacles, or here directly): a reading
// whose beam passes within the margin of one is skipped while its group is
// present and its sensor sees it
TEST(Rcl_FieldBlockersFollowTheirGroupsAndSensors) {
    TestRobot r(at({40.0f, 0.0f, 0.0f}));
    RclTracking& rcl = r.chassis.rcl();
    const float beamY = 5.694f;  // the front-left sensor's beam
    rcl.setFieldBlockers({{60.0f, beamY + 1.2f, 0.0f, 0.0f, 0.5f, 5, 0xFF}}, 1.0f);  // a post 0.7" + 1" off it
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::INVALID);
    rcl.setFieldGroup(5, false);
    CHECK(!rcl.fieldGroupPresent(5));
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::X);
    rcl.setFieldGroup(5, true);
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::INVALID);
    // Only the sensors that see it: not FRONT_L (slot 0)
    rcl.setFieldBlockers({{60.0f, beamY + 1.2f, 0.0f, 0.0f, 0.5f, 5, 0xFE}}, 1.0f);
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::X);
    // A margin it keeps clear of: 0.7" is room enough with none
    rcl.setFieldBlockers({{60.0f, beamY + 1.2f, 0.0f, 0.0f, 0.5f, 5, 0xFF}}, 0.0f);
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::X);
    // clearObstacles() leaves the field's elements alone
    rcl.setFieldBlockers({{55.0f, beamY - 1.0f, 65.0f, beamY + 1.0f, -1.0f, -1, 0xFF}}, 0.0f);  // across the beam
    rcl.clearObstacles();
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::INVALID);
}

// In the south-east corner, facing east: the front sensors give X, the right
// one Y.
TEST(Rcl_FixesOnlyWithinMaxDeltaAndBeyondMinDelta) {
    TestRobot r(at({50.0f, -50.0f, 0.0f}));
    RclTracking& rcl = r.chassis.rcl();

    // 0.15" off: within the sensors' noise, so no new fix
    misplace(r, {50.15f, -50.15f, 0.0f});
    rcl.update();
    Pose est = rcl.latestEstimate();
    CHECK_NEAR(est.x, 50.15f, 1e-4f);
    CHECK_NEAR(est.y, -50.15f, 1e-4f);
    CHECK_EQ(rcl.activeSensorCount(), 3);

    // 6" off in X: the readings disagree too much to trust (maxDelta 4)
    misplace(r, {56.0f, -50.15f, 0.0f});
    rcl.update();
    est = rcl.latestEstimate();
    CHECK_NEAR(est.x, 56.0f, 1e-4f);
    CHECK_EQ(rcl.activeSensorCount(), 1);  // only the Y reading agrees

    // 2" and 1.5" off: fixed
    misplace(r, {52.0f, -51.5f, 0.0f});
    rcl.update();
    est = rcl.latestEstimate();
    fbtest::note(fbtest::format("fix (%.2f, %.2f)", est.x, est.y));
    CHECK_NEAR(est.x, 50.0f, 0.3f);   // two sensors
    CHECK_NEAR(est.y, -50.0f, 0.45f);  // one: about +-0.14" of noise
    // autoSync is off: odometry keeps its own idea
    CHECK_NEAR(r.chassis.getPose().x, 52.0f, 0.01f);

    // Between fixes the estimate moves with the odometry
    r.chassis.moveDistance(10.0f, 3000);
    est = rcl.latestEstimate();
    const Pose truth = r.world.pose();
    fbtest::note(fbtest::format("after 10\": estimate (%.2f, %.2f), truth (%.2f, %.2f), odometry x %.2f", est.x, est.y,
                                truth.x, truth.y, r.chassis.getPose().x));
    CHECK_NEAR(est.x, truth.x, 0.4f);
    CHECK_NEAR(est.y, truth.y, 0.5f);
}

TEST(Rcl_SyncPullsOdometryAtMaxSyncPerSec) {
    RobotOptions o = at({50.0f, -50.0f, 0.0f}, true);
    o.config.rclConfig.maxSyncPerSec = 2.0f;
    TestRobot r(o);
    misplace(r, {52.0f, -50.0f, 0.0f});
    r.chassis.rcl().startTracking();
    pros::delay(500);
    const float half = r.chassis.getPose().x;
    pros::delay(1000);
    const float done = r.chassis.getPose().x;
    r.chassis.rcl().stopTracking();
    fbtest::note(fbtest::format("odometry x: %.2f after 0.5 s, %.2f after 1.5 s", half, done));
    CHECK_NEAR(half, 51.0f, 0.2f);  // 2"/s for 0.5 s
    CHECK_NEAR(done, 50.0f, 0.2f);
    CHECK_NEAR(r.chassis.rcl().latestEstimate().x, 50.0f, 0.2f);
}

// 45" from the east wall a single reading is about +-0.45" (1% noise); the
// average of a second's readings is much tighter.
TEST(Rcl_AccumulateForAveragesTheReadings) {
    TestRobot r(at({20.0f, -50.0f, 0.0f}));
    misplace(r, {22.0f, -51.5f, 0.0f});
    const int used = r.chassis.rcl().accumulateFor(1000);
    const Pose pose = r.chassis.getPose();
    fbtest::note(fbtest::format("%d sensors, odometry now (%.3f, %.3f)", used, pose.x, pose.y));
    CHECK_EQ(used, 3);
    CHECK_NEAR(pose.x, 20.0f, 0.15f);  // applied to the odometry
    CHECK_NEAR(pose.y, -50.0f, 0.15f);

    // With tracking running, its task collects the readings. The task is
    // stopped before the window closes: its ordinary updates take fixes from
    // single readings (about +-0.3" in X here), which would muddy the check.
    misplace(r, {22.0f, -51.5f, 0.0f});
    r.chassis.rcl().startAccumulating();
    r.chassis.rcl().startTracking();
    pros::delay(600);
    CHECK_NEAR(r.chassis.getPose().x, 22.0f, 0.01f);  // no fix while the window is open
    r.chassis.rcl().stopTracking();
    CHECK_EQ(r.chassis.rcl().stopAccumulating(false), 3);
    const Pose est = r.chassis.rcl().latestEstimate();
    CHECK_NEAR(est.x, 20.0f, 0.2f);
    CHECK_NEAR(est.y, -50.0f, 0.2f);
    CHECK_NEAR(r.chassis.getPose().x, 22.0f, 0.01f);  // not applied
}

// A sensor disabled for a while, and an obstacle with a lifetime, come back
// and go by the clock: in a program that never starts RCL's tracking, and only
// resets by the sensors, too.
TEST(Rcl_TimesRunOutWithoutTheTrackingTask) {
    TestRobot r(at({60.0f, 0.0f, 0.0f}));  // the front sensors see the east wall
    RclTracking& rcl = r.chassis.rcl();
    CHECK(!rcl.isTracking());
    rcl.disableSensorFor(FRONT_L, 300.0f);
    rcl.addLineObstacle(66.0f, -10.0f, 66.0f, 0.0f, 300.0f);  // in the front-right sensor's way
    pros::delay(250);
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::INVALID);
    CHECK(r.chassis.resetFromSensor(FRONT_R).first == CoordType::INVALID);
    CHECK_EQ(rcl.accumulateFor(20), 2);  // the left and the right one
    pros::delay(40);
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::X);
    CHECK(r.chassis.resetFromSensor(FRONT_R).first == CoordType::X);
    CHECK_EQ(rcl.accumulateFor(20), 4);

    // One disabled for good stays so, whatever time an earlier call gave it
    rcl.disableSensorFor(FRONT_L, 100.0f);
    rcl.disableSensor(FRONT_L);
    pros::delay(200);
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::INVALID);
    rcl.enableSensor(FRONT_L);
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::X);
}
