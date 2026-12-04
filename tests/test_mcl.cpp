// Monte Carlo localization: the motion noise, and (on the simulated robot
// with distance sensors) tracking and correcting odometry.

#include <cmath>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;

// At rest and with no distance sensors, each update only adds the constant
// sideways jitter. Fresh noise every update spreads the particles like a
// random walk (about sqrt(n)). Noise that repeats from one update to the
// next pushes every particle the same way each time, so the cloud grows
// like n: a steady drift instead of uncertainty.
TEST(Mcl_MotionNoiseIsFreshEachUpdate) {
    RobotOptions o;
    o.config.mclConfig.distResampleVariance = 1e-4f;  // start as a point
    TestRobot r(o);
    MclTracking& mcl = r.chassis.mcl();
    mcl.setPose(r.chassis.getPose());
    for (int i = 0; i < 25; i++) mcl.update();
    const float after25 = mcl.spread().first;  // facing +Y: sideways is X
    for (int i = 0; i < 75; i++) mcl.update();
    const float after100 = mcl.spread().first;
    fbtest::note(fbtest::format("sideways spread: %.3f in after 25 updates, %.3f after 100 (ratio %.2f)", after25,
                                after100, after100 / after25));
    CHECK_GT(after100 / after25, 1.6f);
    CHECK_LT(after100 / after25, 2.6f);  // sqrt(4) = 2; repeating noise gives about 4
}

// Near the south-east corner, facing east: the front sensors see the east
// wall, the right one the south wall. Odometry starts 2" off on both axes;
// MCL finds the robot and pulls the odometry to it.
TEST(Mcl_CorrectsOdometryFromWallReadings) {
    RobotOptions o = fbtest::withDistanceSensors();
    o.start = {55.0f, -45.0f, 0.0f};
    TestRobot r(o);
    r.chassis.setPose({57.0f, -43.0f, 0.0f});
    r.chassis.mcl().startTracking();
    pros::delay(3000);
    const Pose odom = r.chassis.getPose();
    const auto [estimate, nEff] = r.chassis.mcl().getEstimate();
    r.chassis.mcl().stopTracking();
    fbtest::note(fbtest::format("after 3 s: MCL (%.2f, %.2f), odometry (%.2f, %.2f), N_eff %.0f", estimate.x,
                                estimate.y, odom.x, odom.y, nEff));
    // The estimate wobbles with each resample (up to about 0.5" here); the
    // odometry it pulls along is steadier
    CHECK_NEAR(estimate.x, 55.0f, 1.0f);
    CHECK_NEAR(estimate.y, -45.0f, 1.0f);
    CHECK_NEAR(odom.x, 55.0f, 0.5f);
    CHECK_NEAR(odom.y, -45.0f, 0.5f);
}
