// The competition template's routes, two ways: as the selector previews them
// (dry-run: only the simulated drivetrain moves), and run for real on the
// simulated field with the template's six-bar robot (mixed drive, tracking
// wheel, six distance sensors) and localization, to check they still fit in
// the 15 s autonomous period and end where they should.

#include <cmath>
#include <mutex>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "robot/autons.hpp"
#include "robot/config.hpp"
#include "robot/mechanisms.hpp"
#include "sim/drive_world.hpp"

using namespace FBLIB;

namespace {

const std::vector<int> LEFT_PORTS = {-15, -14, -13};
const std::vector<int> RIGHT_PORTS = {8, 7, 10};

/// No drive motor is being driven: each is braking or at 0 V
bool driveMotorsIdle() {
    std::lock_guard<std::mutex> g(fakepros::deviceMutex());
    for (const auto* ports : {&LEFT_PORTS, &RIGHT_PORTS}) {
        for (int port : *ports) {
            const auto& m = fakepros::motor(port);
            if (m.mode == fakepros::MotorMode::Voltage && m.voltageMv != 0.0) return false;
        }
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
        out.push_back({sensor->get_port(), mount.x, mount.y, mount.theta,
                       ((robot::chassisConfig.mclConfig.highSensors >> i) & 1u) != 0});
    }
    return out;
}

/// The template robot on the simulated field
sim::DriveSpec templateRobot() {
    sim::DriveSpec spec;
    spec.leftPorts = LEFT_PORTS;
    spec.rightPorts = RIGHT_PORTS;
    spec.smallMotorPorts = {-15, 8};  // the 5.5 W motors
    spec.imuPort = 6;
    spec.trackWidth = 11.4135;
    spec.wheelDiameter = 2.75;
    spec.wheelRpm = 450.0;
    spec.imuScale = 354.343 / 360.0;  // what the template's ScaledIMU corrects for
    spec.vertPort = -9;               // the tracking wheel
    spec.vertDiameter = 2.75;
    spec.walls = true;
    spec.distanceSensors = templateSensors();
    return spec;
}

void setUpOnce() {
    static bool done = false;
    if (done) return;
    done = true;
    robot::chassis.calibrate();
    robot::initMechanisms();
    robot::initLocalization();
}

struct Route {
    const char* name;
    void (*run)();
    Pose start;   // the route's start (config.hpp)
    float endX, endY;  // where its last motion goes
};
const Route ROUTES[] = {
    {"left 5 pin AWP", robot::left5pinAWP, robot::leftStart, 47.5f, -23.5f},
    {"right 5 pin AWP", robot::right5pinAWP, robot::rightStart, -23.5f, 47.5f},
};

}  // namespace

TEST(Template_PreviewsComplete) {
    setUpOnce();
    for (const Route& route : ROUTES) {
        robot::chassis.setDryRun(true);
        const std::uint32_t start = pros::millis();
        route.run();
        robot::chassis.waitUntilSettled();
        const std::uint32_t took = pros::millis() - start;
        const Pose end = robot::chassis.getPose();
        const std::size_t points = robot::chassis.dryRunPath().size();
        robot::chassis.setDryRun(false);

        fbtest::note(fbtest::format("%s: preview took %u ms of virtual time, %zu points, ends at (%.1f, %.1f)",
                                    route.name, took, points, end.x, end.y));
        CHECK_LT(took, 2000u);  // previews skip the waits and fast-forward the motions
        CHECK_GT(points, 100u);
        // (The preview skips the routes' open-loop pushes, so only the end of
        // the last motion is checked)
        CHECK_LT(std::hypot(end.x - route.endX, end.y - route.endY), 3.0f);
        CHECK(driveMotorsIdle());
    }
}

// On the simulated field: walls and distance sensors that read them and the
// season's field elements, with MCL running as on the robot. The robot is set
// down 1.5" off the start along the front sensor's beam and 1.5" off across
// it: the front sensor fixes the first at the start, and MCL has to find the
// second.
//
// The routes keep 1239E's LemLib timeline (12/5/26), in which the last motion
// only starts at about 14.1 s on the left and 14.2 s on the right: when
// autonomous ends at 15 s the robot is still backing onto the neutral base
// (about 8" short on the left, 6" on the right, here), and the lift move
// after it never runs in a match. So the robot is checked at 15 s, on its way
// and where odometry thinks it is, and again once the motion has finished.
TEST(Template_RoutesRunWithinAutonomous) {
    setUpOnce();
    for (const Route& route : ROUTES) {
        const float c = std::cos(route.start.theta), s = std::sin(route.start.theta);
        const Pose truth0{route.start.x + 1.5f * c - 1.5f * s, route.start.y + 1.5f * s + 1.5f * c,
                          route.start.theta};
        sim::DriveWorld world(templateRobot(), truth0);
        world.setField(robot::fieldMap);
        robot::chassis.calibrate();

        // What the robot looks like when autonomous ends
        struct AtEnd {
            Pose truth, believed;
            std::uint32_t lastMotionId = 0;
            bool taken = false;
        } atEnd;
        robot::startAutonomous();
        pros::Task watcher([&] {
            while (robot::chassis.autonElapsedMs() < 15000) pros::delay(5);
            atEnd = {world.pose(), robot::chassis.getPose(), 0, true};
        });
        route.run();
        robot::chassis.waitUntilSettled();
        const MclTracking::Stats stats = robot::chassis.mcl().stats();
        robot::chassis.mcl().stopTracking();
        robot::chassis.disarmFinish();
        while (!atEnd.taken) pros::delay(10);

        const Pose truth = world.pose();
        const Pose believed = robot::chassis.getPose();
        const float toTargetAt15 = std::hypot(atEnd.truth.x - route.endX, atEnd.truth.y - route.endY);
        fbtest::note(fbtest::format("%s at 15 s: (%.2f, %.2f), %.2f in from the target, odometry %.2f in off; "
                                    "settled at (%.2f, %.2f), odometry %.2f in off",
                                    route.name, atEnd.truth.x, atEnd.truth.y, toTargetAt15,
                                    std::hypot(atEnd.truth.x - atEnd.believed.x, atEnd.truth.y - atEnd.believed.y),
                                    truth.x, truth.y, std::hypot(truth.x - believed.x, truth.y - believed.y)));
        fbtest::note(fbtest::format("  MCL: %u updates every %.0f ms (at most %.0f), %u resamples, %u collapses",
                                    stats.updates, stats.periodMedianMs, stats.periodMaxMs, stats.resamples,
                                    stats.collapses));
        // Odometry 0.2-0.6" off with MCL, 1.2-1.8" without (its correction off)
        CHECK_LT(toTargetAt15, 16.0f);  // past the last waypoint, 23.5" out
        CHECK_LT(std::hypot(atEnd.truth.x - atEnd.believed.x, atEnd.truth.y - atEnd.believed.y), 1.0f);
        CHECK_LT(std::hypot(truth.x - route.endX, truth.y - route.endY), 1.5f);
        CHECK_LT(std::hypot(truth.x - believed.x, truth.y - believed.y), 1.0f);
        CHECK_EQ(stats.collapses, 0u);
    }
}

// The 5.5 W motors are a fixed 200 rpm: with their gearing set (as
// initialize() does) the drive's encoders still measure the wheels
TEST(Template_MixedDriveIsWithinR11) {
    setUpOnce();
    sim::DriveWorld world(templateRobot(), robot::leftStart);
    CHECK_NEAR(robot::drivetrain.motorWatts(), 55.0f, 1e-4f);
}
