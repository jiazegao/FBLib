// The simulation itself: what its distance sensors read, and its walls.

#include <cmath>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "pros/distance.hpp"
#include "sim/drive_world.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;

namespace {

constexpr float MM = 25.4f;

/// Mean of `n` successive readings (each sensor refresh is new noise)
float meanReadingMm(pros::Distance& sensor, int n = 20) {
    float sum = 0.0f;
    for (int i = 0; i < n; i++) {
        sum += static_cast<float>(sensor.get());
        pros::delay(40);
    }
    return sum / static_cast<float>(n);
}

}  // namespace

TEST(Sim_DistanceSensorsSeeWallsElementsAndObjects) {
    sim::DriveSpec spec;
    spec.distanceSensors = {
        {1, 4.0, 0.0, 0.0, false},    // ahead, low
        {2, 0.0, 0.0, PI, false},     // behind, low
        {3, 0.0, 6.0, HALF_PI, true}, // left, high
        {4, 0.0, -6.0, -HALF_PI, false},
    };
    sim::DriveWorld world(spec, {60.0f, 0.0f, 0.0f});  // facing the +X wall
    pros::Distance ahead(1), behind(2), left(3), right(4);

    // 70.2 - 64 = 6.2" to the wall: a near reading, which the sensor doesn't rate
    CHECK_NEAR(meanReadingMm(ahead), 6.2f * MM, 3.0f);
    CHECK_EQ(ahead.get_confidence(), 10);
    // 130" to the far wall is out of range
    CHECK_EQ(behind.get(), 9999);
    CHECK_EQ(behind.get_confidence(), 0);
    // 64.2" to the side walls
    CHECK_NEAR(meanReadingMm(left), 64.2f * MM, 15.0f);
    CHECK_EQ(left.get_confidence(), 63);

    // A field element only blocks the sensors at its height
    MclTracking::FieldMap map;
    map.lowLines = {{{50.0f, -20.0f, 0.0f}, {70.0f, -20.0f, 0.0f}}};
    map.highLines = {{{50.0f, 30.0f, 0.0f}, {70.0f, 30.0f, 0.0f}}};
    world.setField(map);
    CHECK_NEAR(meanReadingMm(right), 14.0f * MM, 4.0f);  // the low line, 20 - 6
    CHECK_NEAR(meanReadingMm(left), 24.0f * MM, 6.0f);   // the high line, 30 - 6

    // Objects block every sensor
    world.setObjects({{66.0f, 0.0f, 1.0f}});
    CHECK_NEAR(meanReadingMm(ahead), 1.0f * MM, 4.0f);
}

TEST(Sim_WallsStopTheRobotAndStallItsWheels) {
    RobotOptions o;
    o.drive.walls = true;
    o.start = {50.0f, 0.0f, 0.0f};  // facing the +X wall, 12.7" from touching it
    TestRobot r(o);
    r.chassis.moveDistance(30.0f, 1500);
    const Pose truth = r.world.pose();
    const Pose believed = r.chassis.getPose();
    fbtest::note(fbtest::format("true x %.2f, odometry x %.2f", truth.x, believed.x));
    CHECK_NEAR(truth.x, 70.2f - 7.5f, 0.01f);  // the footprint's front at the wall
    CHECK_NEAR(believed.x, truth.x, 0.5f);      // stalled wheels: odometry still agrees
    CHECK_LT(std::fabs(r.world.speed()), 0.5);

    // and it drives away again
    r.chassis.moveDistance(-10.0f, 1500);
    CHECK_NEAR(r.world.pose().x, 70.2f - 7.5f - 10.0f, 1.0f);
}
