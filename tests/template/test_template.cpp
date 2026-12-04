// The competition template's route, two ways: as the selector previews it
// (dry-run: only the simulated drivetrain moves), and run for real on the
// simulated field with the template's geometry, sensors and localization, to
// check it still fits in the 15 s autonomous period and ends where it should.

#include <cmath>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "robot/autons.hpp"
#include "robot/config.hpp"
#include "robot/mechanisms.hpp"
#include "sim/drive_world.hpp"

using namespace FBLIB;

namespace {

bool driveMotorsIdle() {
    std::lock_guard<std::mutex> g(fakepros::deviceMutex());
    for (int port : {10, 9, 19, 17}) {
        if (fakepros::motor(port).voltageMv != 0.0) return false;
    }
    return true;
}

/// The template's distance sensors (config.hpp) on the simulated robot
std::vector<sim::DistanceSensorSpec> templateSensors() {
    std::vector<sim::DistanceSensorSpec> out;
    for (int i = 0; i < MAX_DISTANCE_SENSORS; i++) {
        pros::Distance* sensor = robot::chassisConfig.distanceSensors[i];
        if (sensor == nullptr) continue;
        const Pose& mount = robot::chassisConfig.sensorMounts[i];
        out.push_back({sensor->get_port(), mount.x, mount.y, mount.theta, ((robot::HIGH_SENSORS >> i) & 1u) != 0});
    }
    return out;
}

void setUpOnce() {
    static bool done = false;
    if (done) return;
    done = true;
    robot::chassis.calibrate();
    robot::initMechanisms();
    robot::initLocalization();
}

}  // namespace

TEST(Template_Left30PreviewCompletes) {
    setUpOnce();
    robot::chassis.setDryRun(true);
    const std::uint32_t start = pros::millis();
    robot::left30();
    robot::chassis.waitUntilSettled();
    const std::uint32_t took = pros::millis() - start;
    const Pose end = robot::chassis.getPose();
    const std::size_t points = robot::chassis.dryRunPath().size();
    robot::chassis.setDryRun(false);

    fbtest::note(fbtest::format("preview took %u ms of virtual time, %zu points, ends at (%.1f, %.1f)", took, points,
                                end.x, end.y));
    CHECK_LT(took, 2000u);  // previews skip the waits and fast-forward the motions
    CHECK_GT(points, 100u);
    // The last move backs into the neutral base at (45, -26)
    CHECK_LT(std::hypot(end.x - 45.0f, end.y - (-26.0f)), 3.0f);
    CHECK(driveMotorsIdle());
}

// On the simulated field: walls (the toggle rams stop at one) and distance
// sensors that read them and the season's field elements, with MCL running as
// on the robot. The robot is set down 1.5" short of the start in X and 3" off
// in Y: the front-left sensor fixes X at the start, and MCL has to find Y.
TEST(Template_Left30RunsWithinAutonomous) {
    setUpOnce();
    sim::DriveSpec spec;
    spec.leftPorts = {10, 9};
    spec.rightPorts = {-19, -17};
    spec.imuPort = 16;
    spec.trackWidth = 10.4;
    spec.wheelRpm = 360.0;
    spec.imuScale = 360.91 / 360.0;  // what the template's ScaledIMU corrects for
    spec.walls = true;
    spec.distanceSensors = templateSensors();
    sim::DriveWorld world(spec, {58.5f, 3.0f, 0.0f});
    world.setField(robot::fieldMap);
    robot::chassis.calibrate();

    const std::uint32_t start = pros::millis();
    robot::startAutonomous();
    robot::left30();
    robot::chassis.waitUntilSettled();
    const std::uint32_t took = pros::millis() - start;
    robot::chassis.mcl().stopTracking();

    for (const MotionResult& r : robot::chassis.recentResults()) {
        fbtest::note(fbtest::format("#%u %s after %.0f ms, %.2f in / %.2f deg off", r.id, toString(r.exit),
                                    r.durationMs, r.distanceError, r.headingError));
    }
    const Pose truth = world.pose();
    const Pose believed = robot::chassis.getPose();
    fbtest::note(fbtest::format("route took %u ms, ends at (%.2f, %.2f), odometry (%.2f, %.2f)", took, truth.x,
                                truth.y, believed.x, believed.y));
    // Typically 0.3" off the target and 0.4" between odometry and the truth
    // (MCL's particles are random, so a run can do worse); with MCL's
    // correction off, 3.7" and 3.0"
    CHECK_LT(took, 15000u);
    CHECK_LT(std::hypot(truth.x - 45.0f, truth.y - (-26.0f)), 2.0f);
    CHECK_LT(std::hypot(truth.x - believed.x, truth.y - believed.y), 2.0f);
}
