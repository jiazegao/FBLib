// The competition template's route, two ways: as the selector previews it
// (dry-run: only the simulated drivetrain moves), and run for real on the
// simulated drivetrain with the template's geometry, to check it still fits
// in the 15 s autonomous period with the motion exit rules.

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

// The simulation has no field walls and no distance-sensor readings, so the
// toggle rams drive on instead of stopping at the wall and MCL has nothing to
// localize against (left on, it drags odometry toward the field it believes
// the robot is in). Its correction is switched off here; everything else is
// the template as it runs on the robot.
TEST(Template_Left30RunsWithinAutonomous) {
    setUpOnce();
    sim::DriveSpec spec;
    spec.leftPorts = {10, 9};
    spec.rightPorts = {-19, -17};
    spec.imuPort = 16;
    spec.trackWidth = 10.4;
    spec.imuScale = 360.91 / 360.0;  // what the template's ScaledIMU corrects for
    sim::DriveWorld world(spec, {60.0f, 0.0f, 0.0f});
    robot::chassis.calibrate();
    robot::chassis.mcl().setDistSyncProp(0.0f);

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
    fbtest::note(fbtest::format("route took %u ms, ends at (%.1f, %.1f)", took, truth.x, truth.y));
    CHECK_LT(took, 15000u);
    CHECK_LT(std::hypot(truth.x - 45.0f, truth.y - (-26.0f)), 3.0f);
}
