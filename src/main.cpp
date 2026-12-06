// ============================================================================
// Competition template — team 1239E's 2026-27 six-bar robot on FBLib
// ============================================================================
//
//   include/robot/config.hpp      ports, sensors, gains, season field data
//   src/robot/mechanisms.cpp      front intake, claw, six-bar lift, wedge
//   src/robot/driver.cpp          driver control (button map in driver.hpp)
//   src/robot/autons.cpp          autonomous routes + localization helpers
//   src/robot/field_image.c       field picture behind the path preview
//
// This file only wires them into the PROS competition lifecycle.
// ============================================================================

#include "main.h"

#include <cstdio>
#include <string>
#include <vector>

#include "FBLib/FB_API.hpp"
#include "robot/autons.hpp"
#include "robot/config.hpp"
#include "robot/driver.hpp"
#include "robot/field_image.h"
#include "robot/mechanisms.hpp"
// Routes drawn in vexsim's autonomous maker (routes/*.yaml), as it exports
// them as routines (`vexsim route export .`, or Export in the maker). Until
// one is exported the file declares none.
#include "vexsim_autons.hpp"

using namespace FBLIB;
using namespace robot;

// Touchscreen selector with a path preview of the selected routine
AutonSelector selector;
PathPreview preview;

/// Runs once on startup, robot disabled. The lift must be all the way down.
void initialize() {
    // The 5.5 W drive motors run at a fixed 200 rpm: tell PROS, or their
    // encoders read 3x off
    leftMotors.set_gearing(pros::MotorGears::green, SMALL_DRIVE_MOTOR);
    rightMotors.set_gearing(pros::MotorGears::green, SMALL_DRIVE_MOTOR);
    if (drivetrain.motorWatts() > 55.0f) {
        std::printf("Warning: the drive has %.1f W of motors; R11 allows 55 W\n", drivetrain.motorWatts());
    }

    chassis.calibrate();  // IMU, ~2 s
    initMechanisms();
    initLocalization();

    selector.registerAuton("Left 5 pin AWP", left5pinAWP);
    selector.registerAuton("Right 5 pin AWP", right5pinAWP);
    vexsim_routes::registerRoutes(selector);  // the exported routes, each under its route's name
    selector.init();
    preview.init(&robot_field_image);
    selector.enableDryRun(chassis, preview);

    // In the vexsim simulator, opcontrol() reads this setting; reading it here
    // too tells vexsim's app of it as the program starts, with the library's
    // (nothing on the robot: see FBLib/Simulator.hpp)
    simulator::group("MCL");
    simulator::choice("localize", {"off", "on", "left", "right"}, "off");
    simulator::group("");
}

/// Runs while disabled (before and between matches). The selector screen
/// handles itself.
void disabled() {}

/// Runs once when the field connects, before autonomous.
void competition_initialize() {}

void autonomous() {
    // In the vexsim simulator, a benchmark gives the robot one motion to make
    // in place of a routine (nothing on the robot: see FBLib/Simulator.hpp)
    if (simulator::runBenchmark(chassis)) return;
    startAutonomous();
    selector.runSelected();
}

void opcontrol() {
    // What MCL cost during autonomous, for the terminal (pros terminal):
    // check it fits in its 25-35 ms period on the Brain
    const MclTracking::Stats mcl = chassis.mcl().stats();
    if (mcl.updates > 0) {
        std::printf("MCL: %lu updates, %.2f ms median, %.2f p95, %.2f max; every %.0f ms (max %.0f); "
                    "%lu resamples, %lu re-seeds\n",
                    static_cast<unsigned long>(mcl.updates), mcl.computeMedianMs, mcl.computeP95Ms, mcl.computeMaxMs,
                    mcl.periodMedianMs, mcl.periodMaxMs, static_cast<unsigned long>(mcl.resamples),
                    static_cast<unsigned long>(mcl.collapses));
    }
    startDriverControl();
    // In the vexsim simulator, a real robot's log can be replayed through
    // this code: a virtual driver drives the simulated robot along the logged
    // path with the sticks (`vexsim run --follow LOG`), and with the setting
    // `localize` MCL starts where the log does, as if a route had started it:
    // `left` or `right` with that route's exclusion lines (a log of that
    // route), `on` with none. (Nothing on the robot: see FBLib/Simulator.hpp.)
    Pose replayStart;
    const std::string localize = simulator::choice("localize", {"off", "on", "left", "right"}, "off");
    if (localize != "off" && simulator::startPose(replayStart)) {
        const std::vector<MclTracking::LineObstacle>* lines = nullptr;
        if (localize == "left") lines = &leftAutonObstacles;
        if (localize == "right") lines = &rightAutonObstacles;
        startLocalization(replayStart, lines, -1);
    }
    while (true) {
        driverControlStep();
        pros::delay(20);
    }
}
