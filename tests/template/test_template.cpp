// The competition template's route, run the way the selector previews it:
// in dry-run mode, so only the simulated drivetrain moves. Checks that the
// route finishes, ends where it should, and never drives the real motors.

#include <cmath>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "robot/autons.hpp"
#include "robot/config.hpp"
#include "robot/mechanisms.hpp"

using namespace FBLIB;

namespace {

bool driveMotorsIdle() {
    std::lock_guard<std::mutex> g(fakepros::deviceMutex());
    for (int port : {10, 9, 19, 17}) {
        if (fakepros::motor(port).voltageMv != 0.0) return false;
    }
    return true;
}

}  // namespace

TEST(Template_Left30PreviewCompletes) {
    robot::chassis.calibrate();
    robot::initMechanisms();
    robot::initLocalization();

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
