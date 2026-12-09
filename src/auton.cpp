#include "custom/auton.hpp"
#include "custom/configs.hpp"
#include "custom/util_funcs.hpp"
#include "custom/lift_control.hpp"
#include "pros/motors.h"
#include "pros/rtos.h"
#include "pros/rtos.hpp"
#include <cmath>

// FBLib port of the six-bar's routes. moveToPoint(), turnToPoint() and turnToHeading() (util_funcs)
// run FBLib's motions on the LemLib schedule these routes were tuned on; wait() and drive() are
// pros::delay() and the direct drive commands, skipped when FBLib's selector previews a route.
// Poses take radians (FBLIB::vexToStdRad), and a turn that LemLib made with {.forwards = false}
// is {.offset = 180}.
//
// Each routine the selector lists (AutonCollection in auton_selector.hpp) is registered beside it
// too, with FBLIB_AUTON and the same name, so that vexsim's autonomous maker can tell which routine
// each selector name runs. FBLib's selector lists a name once, so this adds nothing on the robot:
// keep the two in step when a routine is added or renamed.

void testPid(){
    chassis.setPose({0, 0, FBLIB::vexToStdRad(0)});
    moveForward(24, 1500, 127, 1, false);
    turnToHeading(90, 1500, {}, false);
    moveForward(-24, 1500, 127, 1, false);
    turnToHeading(270, 1500, {}, false);
}
void toggle() {
    moveForward(15, 400, 127, 100, true);
    moveForward(-5, 300, 127, 60, true);
}


// LEFT
void leftGeneralStart() {
    // Initialize
    if (!chassis.isDryRun()) chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose({57, 6.75, FBLIB::vexToStdRad(90)});

    closeClaw();
    setMclObstacles(&leftAutonObstacles, nullptr);
    startMcl(57, 6.75, 90, true, false, false, false);
    
    // Toggle
    if (!chassis.isDryRun()) enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[FOURTH_STACK]);
    wait(750);

    // Score first pin
    drive(-25, -127);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]+500);
    // drop pin
    wait(700);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    wait(300);
    drive(-30, -15);
    wait(400);
    openClaw(150, 127);
    wait(400);
    setAllianceBaseScored(2, true);

    // Back up then grab second pin
    moveToPoint(35, 17, 800, {}, true);
    wait(150);
    hardResetClaw();
    turnToPoint(23.5, 23.5, 450, {.offset = 180}, true);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    wait(200);
    openClaw(150, 127);
    startClawIntake(127);

    moveToPoint(23.5, 23.5, 600, {.forwards = false, .maxSpeed = 50}, true);
    wait(100);
    clawListen(23.5, 23.5, 10.0f, 2500, 100);
    wait(500);

    // Score second pin
    setPinAndCupDisability(3, true);
    setLift(LIFT_HEIGHTS[FIRST_STACK]);
    turnToHeading(240, 350, {}, true);
    moveToPoint(47, 23, 600, {.forwards = false}, true);
    wait(600);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    moveToPoint(47, 23.5, 500, {.forwards = false, .maxSpeed = 50}, true);
    wait(400);
    openClaw(150, 127);
    // reverseClawIntake(20);
    wait(100);

    // Grab third pin
    moveToPoint(38, 39, 900, {}, true);
    turnToPoint(47.5, 47.5, 450, {.offset = 180}, true);
    moveToPoint(47.5, 47.5, 600, {.forwards = false, .maxSpeed = 50}, true);
    wait(100);
    startClawIntake(127);
    clawListen(47.5, 47.5, 11.0f, 1200, 100);
    wait(500);
}

void left5pin() {
    leftGeneralStart();

    // Score third pin
    setPinAndCupDisability(2, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    turnToPoint(47.5, 23.5, 400, {.offset = 180}, true);
    moveToPoint(47.5, 23.5, 1300, {.forwards = false, .maxSpeed = 60}, true);
    wait(700);
    setLift(LIFT_HEIGHTS[FIRST_STACK]);
    wait(600);
    openClaw(150, 127);
    reverseClawIntake(20);
    wait(100);
    // Grab fourth pin
    moveToPoint(47.5, 38, 800, {.maxSpeed = 80}, true);
    wait(300);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    openClaw(100, 127);
    turnToPoint(66, 23.5, 500, {.offset = 180}, false);
    drive(-55, -55);
    startClawIntake(127);
    wait(550);
    drive(-90, -15);
    wait(300);
    closeClaw(127);
    wait(400);

    // Score fourth pin
    turnToHeading(10, 300, {}, true);
    moveToPoint(47, 0, 700, {.forwards = false, .minSpeed = 50, .earlyExitRange = 3}, true);
    wait(700);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]);
    turnToHeading(250, 400, {.direction = FBLIB::TurnDirection::CCW, .minSpeed = 127}, true);
    turnToPoint(47.5, -23.5, 500, {.direction = FBLIB::TurnDirection::CW, .offset = 180}, true);
    moveToPoint(47.5, -23.5, 2000, {.forwards = false, .maxSpeed = 60}, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]+200);
    wait(800);
    setLift(800.0f);
}
FBLIB_AUTON("L_5P", left5pin);

void left5pinElims() {
    // leftGeneralStart();
    // Initialize
    if (!chassis.isDryRun()) chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose({57, 6.75, FBLIB::vexToStdRad(90)});

    closeClaw();
    setMclObstacles(&leftAutonObstacles, nullptr);
    startMcl(57, 6.75, 90, true, false, false, false);
    
    // Toggle
    if (!chassis.isDryRun()) enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[FOURTH_STACK]);
    wait(750);

      // Score first pin
    drive(-25, -127);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]+500);
    // drop pin
    wait(700);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    wait(300);
    drive(-30, -15);
    wait(400);
    openClaw(150, 127);
    wait(400);
    setAllianceBaseScored(2, true);
    
    // Back up then grab second pin
    moveToPoint(35, 17, 800, {}, true);
    wait(150);
    hardResetClaw();
    turnToPoint(23.5, 23.5, 450, {.offset = 180}, true);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    wait(200);
    openClaw(150, 127);
    startClawIntake(127);

    moveToPoint(23.5, 23.5, 600, {.forwards = false, .maxSpeed = 50}, true);
    wait(100);
    clawListen(23.5, 23.5, 11.5f, 2000, 100);
    wait(500);

    // Score second pin
    setPinAndCupDisability(3, true);
    
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    turnToHeading(240, 350, {}, true);
    moveToPoint(47, 24, 600, {.forwards = false}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    moveToPoint(47, 24, 500, {.forwards = false, .maxSpeed = 50}, true);
    wait(600);
    openClaw(150, 127);
    // reverseClawIntake(20);
    wait(100);

    // Grab third pin
    moveToPoint(38, 39, 900, {}, true);
    turnToPoint(47.5, 47.5, 450, {.offset = 180}, true);
    moveToPoint(47.5, 47.5, 600, {.forwards = false, .maxSpeed = 50}, true);
    wait(100);
    startClawIntake(127);
    clawListen(47.5, 47.5, 11.0f, 1200, 100);
    wait(500);

    // Score third pin
    setPinAndCupDisability(2, true);
    setLift(LIFT_HEIGHTS[THIRD_STACK]);
    turnToPoint(47.5, 23.5, 400, {.offset = 180}, true);
    moveToPoint(47.5, 23.5, 1300, {.forwards = false, .maxSpeed = 60}, true);
    wait(1000);
    setLift(LIFT_HEIGHTS[FIRST_STACK]);
    wait(700);
    openClaw(150, 127);
    // reverseClawIntake(20);

    // Grab fourth pin
    moveToPoint(47.5, 38, 800, {.maxSpeed = 80}, true);
    wait(300);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    openClaw(100, 127);
    turnToPoint(66, 22, 500, {.offset = 180}, false);
    drive(-55, -55);
    startClawIntake(127);
    wait(550);
    drive(-90, -15);
    wait(300);
    closeClaw(127);
    wait(400);

    // Score fourth pin
        setLift(LIFT_HEIGHTS[THIRD_STACK]);

    turnToHeading(10, 400, {}, true);
    turnToPoint(47.5, 23.5, 800, {.offset = 180}, true);
    moveToPoint(47.5, 23.5, 1200, {.forwards = false, .maxSpeed = 40}, true);
    wait(1200);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
}
FBLIB_AUTON("L_5P_E", left5pinElims);

void left5pinAWP() {
    leftGeneralStart();

    // Score third pin
    setPinAndCupDisability(2, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    turnToPoint(23.5, 47.5, 400, {.offset = 180}, true);
    moveToPoint(23.5, 47.5, 1300, {.forwards = false, .maxSpeed = 55}, true);
    wait(700);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    wait(600);
    openClaw(150, 127);
    reverseClawIntake(20);

    // Grab fourth pin
    moveToPoint(47.5, 38, 1100, {.maxSpeed = 80}, true);
    wait(500);
    openClaw(100, 127);
    turnToPoint(64, 22.5, 800, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    wait(550);
    drive(-90, -15);
    wait(300);
    closeClaw(127);
    wait(400);

    // Score fourth pin
    turnToHeading(10, 400, {}, true);
    moveToPoint(47.5, 0, 1000, {.forwards = false}, true);
    wait(700);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]);
    turnToHeading(270, 400, {.direction = FBLIB::TurnDirection::CCW, .minSpeed = 127, .targetTolerance = 3}, true);
    turnToPoint(47.5, -23.5, 500, {.direction = FBLIB::TurnDirection::CW, .offset = 180}, true);
    moveToPoint(47.5, -23.5, 2000, {.forwards = false, .maxSpeed = 60}, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]+100);
    wait(800);
    setLift(800.0f);
}
FBLIB_AUTON("L_5P_A", left5pinAWP);

void left4pin() {
    // Initialize
    if (!chassis.isDryRun()) chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose({57, 6.75, FBLIB::vexToStdRad(90)});

    closeClaw();
    setMclObstacles(&leftAutonObstacles, nullptr);
    startMcl(57, 6.75, 90, true, false, false, false);
    
    // Toggle
    if (!chassis.isDryRun()) enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[FOURTH_STACK]);
    startClawIntake(80);  // start intaking the pin
    wait(750);

    // Score first pin
    drive(-16, -127);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    // drop pin
    wait(1000);
    drive(-50, -15);
    wait(200);
    openClaw(150, 127);
    reverseClawIntake(20);
    wait(200);
    setAllianceBaseScored(2, true);

    // Grab second pin
    moveToPoint(30, 10, 1000, {}, true);
    turnToPoint(47.5, 9, 400, {.offset = 180}, true);
    moveToPoint(47.5, 9, 1000, {.forwards = false, .maxSpeed = 80}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw(127);
    turnToPoint(68, 26, 500, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    openClaw(100, 127);
    wait(550);
    drive(-15, -90);
    wait(190);
    closeClaw(127);
    wait(300);

    // Score second pin
    turnToHeading(190, 400, {}, true);
    moveToPoint(50, 0, 600, {}, true);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]);
    turnToPoint(47.5, -23.5, 600, {.offset = 180}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    moveToPoint(47.5, -23.5, 1200, {.forwards = false, .maxSpeed = 60}, true);
    wait(600);
    setLift(800.0f);
    wait(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab third pin
    turnToPoint(47.5, -4, 200, {}, true);
    moveToPoint(47.5, -4, 1000, {}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw(127);
    turnToPoint(68, -26, 500, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    openClaw(100, 127);
    wait(550);
    drive(-90, -15);
    wait(190);
    closeClaw(127);
    wait(300);

    // Score third pin
    turnToHeading(350, 400, {}, true);
    moveToPoint(50, 0, 600, {}, true);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]);
    turnToPoint(47.5, 23.5, 600, {.offset = 180}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    moveToPoint(47.5, 23.5, 1200, {.forwards = false, .maxSpeed = 60}, true);
    wait(600);
    setLift(800.0f);
    wait(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab fourth pin
    moveToPoint(37.5, 0, 1200, {}, true);
    wait(400);
    turnToPoint(0, 0, 700, {.offset = 180}, true);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);  // drop pin

    moveToPoint(23.5, 0, 500, {.forwards = false, .maxSpeed = 50}, true);
    wait(100);
    startClawIntake(127);
    clawListen(23.5, 0, 12.0f, 1000, 100);
    wait(400);

    // Score fourth pin
    moveToPoint(0, 0, 1300, {.forwards = false, .maxSpeed = 70}, true);
    setLift(LIFT_HEIGHTS[THIRD_STACK]+400);
    wait(700);
    setLift(LIFT_HEIGHTS[FIRST_STACK]);
    wait(600);
    openClaw(150, 127);
    reverseClawIntake(20);
    wait(100);
}
FBLIB_AUTON("L_4P", left4pin);

void left4pinElims() {
    // Initialize
    if (!chassis.isDryRun()) chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose({57, 6.75, FBLIB::vexToStdRad(90)});

    closeClaw();
    setMclObstacles(&leftAutonObstacles, nullptr);
    startMcl(57, 6.75, 90, true, false, false, false);
    
    // Toggle
    if (!chassis.isDryRun()) enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[FOURTH_STACK]);
    startClawIntake(80);  // start intaking the pin
    wait(750);

    // Score first pin
    drive(-16, -127);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    // drop pin
    wait(1000);
    drive(-50, -15);
    wait(200);
    openClaw(150, 127);
    reverseClawIntake(20);
    wait(200);
    setAllianceBaseScored(2, true);

    // Grab second pin
    moveToPoint(30, 10, 1000, {}, true);
    turnToPoint(47.5, 9, 400, {.offset = 180}, true);
    moveToPoint(47.5, 9, 1000, {.forwards = false, .maxSpeed = 80}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw(127);
    turnToPoint(68, 26, 500, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    openClaw(100, 127);
    wait(550);
    drive(-15, -90);
    wait(190);
    closeClaw(127);
    wait(300);

    // Score second pin
    turnToHeading(190, 400, {}, true);
    moveToPoint(50, 0, 600, {}, true);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]);
    turnToPoint(47.5, 23.5, 800, {.offset = 180}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    moveToPoint(47.5, 23.5, 1200, {.forwards = false, .maxSpeed = 60}, true);
    wait(600);
    setLift(800.0f);
    wait(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab third pin
    turnToPoint(47.5, -9, 400, {}, true);
    moveToPoint(47.5, -9, 1200, {}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw(127);
    turnToPoint(68, -26, 500, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    openClaw(100, 127);
    wait(550);
    drive(-90, -15);
    wait(190);
    closeClaw(127);
    wait(300);

    // Score third pin
    turnToHeading(350, 400, {}, true);
    moveToPoint(50, 0, 600, {}, true);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]);
    turnToPoint(47.5, 23.5, 600, {.offset = 180}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    moveToPoint(47.5, 23.5, 1200, {.forwards = false, .maxSpeed = 60}, true);
    wait(600);
    setLift(800.0f);
    wait(500);
}
FBLIB_AUTON("L_4P_E", left4pinElims);

// RIGHT
void rightGeneralStart() {
    // Initialize
    if (!chassis.isDryRun()) chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose({6.75, 57, FBLIB::vexToStdRad(0)});

    closeClaw();
    setMclObstacles(&rightAutonObstacles, nullptr);
    startMcl(6.75, 57, 0, true, false, false, false);
    
    // Toggle
    if (!chassis.isDryRun()) enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[FOURTH_STACK]);
    wait(750);

    // Score first pin
    drive(-127, -25);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    // drop pin
    wait(1000);
    drive(-15, -30);
    wait(300);
    openClaw(150, 127);
    wait(100);
    setAllianceBaseScored(3, true);

    // Back up then grab second pin
    moveToPoint(14, 35, 500, {}, true);
    wait(400);
    hardResetClaw();
    turnToPoint(23.5, 23.5, 450, {.offset = 180}, true);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);  // drop pin

    moveToPoint(23.5, 23.5, 500, {.forwards = false, .maxSpeed = 50}, true);
    wait(100);
    startClawIntake(127);
    openClaw(150, 127);
    clawListen(23.5, 23.5, 12.0f, 1000, 100);
    wait(400);

    // Score second pin
    setPinAndCupDisability(3, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    turnToHeading(210, 400, {}, true);
    moveToPoint(23.5, 47, 500, {.forwards = false}, true);
    moveToPoint(23.5, 47, 600, {.forwards = false, .maxSpeed = 60}, true);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    wait(500);
    openClaw(150, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab third pin
    moveToPoint(38, 38, 900, {}, true);
    wait(200);
    openClaw(150, 127);
    turnToPoint(47.5, 47.5, 450, {.offset = 180}, true);
    moveToPoint(47.5, 47.5, 500, {.forwards = false, .maxSpeed = 50}, true);
    wait(100);
    startClawIntake(127);
    clawListen(47.5, 47.5, 12.0f, 1000, 100);
    wait(400);
}

void right5pin() {
    rightGeneralStart();

    // Score third pin
    setPinAndCupDisability(2, true);
    setLift(LIFT_HEIGHTS[THIRD_STACK]);
    turnToHeading(105, 300, {}, true);
    moveToPoint(23.5, 47.5, 1300, {.forwards = false, .maxSpeed = 70}, true);
    wait(700);
    setLift(LIFT_HEIGHTS[FIRST_STACK]);
    wait(600);
    openClaw(150, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab fourth pin
    moveToPoint(39, 47.5, 1000, {.maxSpeed = 80}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw(127);
    turnToPoint(22, 68, 800, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    openClaw(100, 127);
    wait(600);
    drive(-15, -90);
    wait(190);
    closeClaw(127);
    wait(300);

    // Score fourth pin
    turnToHeading(80, 400, {}, true);
    moveToPoint(0, 47.5, 1000, {.forwards = false}, true);
    wait(700);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]);
    turnToHeading(270, 500, {.direction = FBLIB::TurnDirection::CW}, true);
    turnToPoint(-23.5, 47.5, 700, {.direction = FBLIB::TurnDirection::CW, .offset = 180}, true);
    moveToPoint(-23.5, 47.5, 1600, {.forwards = false, .maxSpeed = 60}, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    wait(1000);
    setLift(800.0f);
}
FBLIB_AUTON("R_5P", right5pin);

void right5pinElims() {
    rightGeneralStart();

    // Score third pin
    setPinAndCupDisability(2, true);
    setLift(LIFT_HEIGHTS[THIRD_STACK]);
    turnToHeading(105, 300, {}, true);
    moveToPoint(23.5, 47.5, 1300, {.forwards = false, .maxSpeed = 70}, true);
    wait(700);
    setLift(LIFT_HEIGHTS[FIRST_STACK]);
    wait(600);
    openClaw(150, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab fourth pin
    moveToPoint(39, 47.5, 1000, {.maxSpeed = 80}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw(127);
    turnToPoint(22, 68, 800, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    openClaw(100, 127);
    wait(600);
    drive(-15, -90);
    wait(190);
    closeClaw(127);
    wait(300);

    // Score fourth pin
    turnToHeading(80, 400, {}, true);
    turnToPoint(23.5, 47.5, 800, {.offset = 180}, true);
    setLift(LIFT_HEIGHTS[FOURTH_STACK]);
    moveToPoint(23.5, 47.5, 1200, {.forwards = false, .maxSpeed = 40}, true);
    wait(1200);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
}
FBLIB_AUTON("R_5P_E", right5pinElims);

void right5pinAWP() {
    rightGeneralStart();

    // Score third pin
    setPinAndCupDisability(2, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    turnToPoint(47.5, 23.5, 400, {.offset = 180}, true);
    moveToPoint(47.5, 23.5, 1100, {.forwards = false, .maxSpeed = 60}, true);
    wait(600);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    wait(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab fourth pin
    moveToPoint(38, 47.5, 1200, {.maxSpeed = 80}, true);
    closeClaw(127);
    turnToPoint(21, 66, 800, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    openClaw(100, 127);
    wait(600);
    drive(-15, -90);
    wait(190);
    closeClaw(127);
    wait(300);

    // Score fourth pin
    turnToHeading(80, 400, {}, true);
    moveToPoint(0, 47.5, 1000, {.forwards = false}, true);
    wait(700);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]);
    turnToHeading(270, 500, {.direction = FBLIB::TurnDirection::CW}, true);
    turnToPoint(-23.5, 47.5, 700, {.direction = FBLIB::TurnDirection::CW, .offset = 180}, true);
    moveToPoint(-23.5, 47.5, 1600, {.forwards = false, .maxSpeed = 60}, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    wait(1000);
    setLift(800.0f);
}
FBLIB_AUTON("R_5P_A", right5pinAWP);

void right4pin() {
    // Initialize
    if (!chassis.isDryRun()) chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose({6.75, 57, FBLIB::vexToStdRad(0)});

    closeClaw();
    setMclObstacles(&rightAutonObstacles, nullptr);
    startMcl(6.75, 57, 0, true, false, false, false);
    
    // Toggle
    if (!chassis.isDryRun()) enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[FOURTH_STACK]);
    startClawIntake(80);  // start intaking the pin
    wait(800);

    // Score first pin
    drive(-127, -16);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    // drop pin
    wait(1000);
    drive(-15, -50);
    wait(200);
    openClaw(150, 127);
    wait(100);
    setAllianceBaseScored(3, true);

    // Grab second pin
    turnToPoint(8, 48.5, 300, {}, true);
    moveToPoint(8, 48.5, 600, {}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    hardResetClaw();
    turnToPoint(23, 68, 500, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    openClaw(100, 127);
    wait(550);
    drive(-90, -15);
    wait(240);
    closeClaw(127);
    wait(300);

    // Score second pin
    turnToHeading(260, 400, {}, true);
    moveToPoint(0, 50, 600, {}, true);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]);
    turnToPoint(-23.5, 47.5, 600, {.offset = 180}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    moveToPoint(-23.5, 47.5, 1200, {.forwards = false, .maxSpeed = 60}, true);
    wait(600);
    setLift(800.0f);
    wait(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab third pin
    moveToPoint(-7, 47.5, 800, {.maxSpeed = 80}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw(127);
    turnToPoint(-23, 68, 500, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    openClaw(100, 127);
    wait(550);
    drive(-15, -90);
    wait(240);
    closeClaw(127);
    wait(300);

    // Score third pin
    turnToHeading(100, 400, {}, true);
    moveToPoint(0, 50, 600, {}, true);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]);
    turnToPoint(23.5, 47.5, 600, {.offset = 180}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    moveToPoint(23.5, 47.5, 1200, {.forwards = false, .maxSpeed = 60}, true);
    wait(600);
    setLift(800.0f);
    wait(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    wait(100);

    // // Grab fourth pin
    // moveToPoint(0, 37.5, 1000, {}, true);
    // wait(400);
    // turnToPoint(0, 0, 700, {.offset = 180}, true);
    // setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);  // drop pin

    // moveToPoint(0, 23.5, 500, {.forwards = false, .maxSpeed = 50}, true);
    // wait(100);
    // startClawIntake(127);
    // clawListen(0, 23.5, 12.0f, 1000, 100);
    // wait(400);

    // // Score fourth pin
    // moveToPoint(0, 0, 1300, {.forwards = false, .maxSpeed = 70}, true);
    // setLift(LIFT_HEIGHTS[THIRD_STACK]);
    // wait(700);
    // setLift(LIFT_HEIGHTS[FIRST_STACK]);
    // wait(600);
    // openClaw(150, 127);
    // reverseClawIntake(20);
    // wait(100);
}
FBLIB_AUTON("R_4P", right4pin);

void right4pinElims() {
    // Initialize
    if (!chassis.isDryRun()) chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose({6.75, 57, FBLIB::vexToStdRad(0)});

    closeClaw();
    setMclObstacles(&rightAutonObstacles, nullptr);
    startMcl(6.75, 57, 0, true, false, false, false);
    
    // Toggle
    if (!chassis.isDryRun()) enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[FOURTH_STACK]);
    startClawIntake(80);  // start intaking the pin
    wait(800);

    // Score first pin
    drive(-127, -16);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    // drop pin
    wait(1000);
    drive(-15, -50);
    wait(200);
    openClaw(150, 127);
    wait(100);
    setAllianceBaseScored(3, true);

    // Grab second pin
    turnToPoint(8, 48.5, 300, {}, true);
    moveToPoint(8, 48.5, 600, {}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    hardResetClaw();
    turnToPoint(23, 68, 500, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    openClaw(100, 127);
    wait(550);
    drive(-90, -15);
    wait(240);
    closeClaw(127);
    wait(300);

    // Score second pin
    turnToHeading(260, 400, {}, true);
    moveToPoint(0, 50, 600, {}, true);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]);
    turnToPoint(23.5, 47.5, 800, {.offset = 180}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    moveToPoint(23.5, 47.5, 1200, {.forwards = false, .maxSpeed = 60}, true);
    wait(600);
    setLift(800.0f);
    wait(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab third pin
    moveToPoint(-7, 47.5, 1600, {}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw(127);
    turnToPoint(-23, 68, 800, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    openClaw(100, 127);
    wait(550);
    drive(-15, -90);
    wait(240);
    closeClaw(127);
    wait(300);

    // Score third pin
    turnToHeading(100, 400, {}, true);
    moveToPoint(0, 50, 600, {}, true);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]);
    turnToPoint(23.5, 47.5, 600, {.offset = 180}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    moveToPoint(23.5, 47.5, 1200, {.forwards = false, .maxSpeed = 60}, true);
    wait(600);
    setLift(800.0f);
    wait(500);
}
FBLIB_AUTON("R_4P_E", right4pinElims);



void soloAWP() {
    // Initialize
    if (!chassis.isDryRun()) chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose({57, 6.75, FBLIB::vexToStdRad(90)});

    closeClaw();
    setMclObstacles(&soloAWPObstacles, nullptr);
    startMcl(57, 6.75, 90, true, false, false, false);
    
    // Toggle
    if (!chassis.isDryRun()) enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[FOURTH_STACK]);
    startClawIntake(80);  // start intaking the pin
    wait(750);

    // Score first pin
    drive(-16, -127);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    // drop pin
    wait(1000);
    drive(-30, -15);
    openClaw(150, 127);
    wait(100);
    setAllianceBaseScored(2, true);

    // Grab second pin
    moveToPoint(47.5, 8, 1500, {.maxSpeed = 80}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw(127);
    turnToPoint(68, 25, 800, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    wait(300);
    openClaw(100, 127);
    wait(300);
    drive(-15, -90);
    wait(190);
    closeClaw(127);
    wait(300);

    // Score second pin
    moveToPoint(47.5, -23.5, 800, {}, true);
    turnToPoint(47.5, -23.5, 700, {.offset = 180}, true);
    moveToPoint(47.5, -23.5, 1000, {.forwards = false, .maxSpeed = 60}, true);
    wait(200);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    moveToPoint(47.5, -23.5, 800, {.forwards = false, .maxSpeed = 50}, true);
    wait(200);
    setLift(800.0f);
    wait(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab third pin
    moveToPoint(47.5, -8, 1000, {.maxSpeed = 80}, true);
    wait(400);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw(127);
    turnToPoint(68, -25, 800, {.offset = 180}, false);
    drive(-50, -50);
    startClawIntake(127);
    wait(300);
    openClaw(100, 127);
    wait(300);
    drive(-90, -15);
    wait(190);
    closeClaw(127);
    wait(300);

    // Score third pin
    moveToPoint(47.5, 23.5, 800, {}, true);
    turnToPoint(47.5, 23.5, 700, {.offset = 180}, true);
    moveToPoint(47.5, 23.5, 1000, {.forwards = false, .maxSpeed = 60}, true);
    wait(200);
    setLift(800.0f);
    wait(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab fourth pin
    moveToPoint(39, 11, 450, {}, true);
    turnToPoint(23.5, 23.5, 350, {.offset = 180}, true);
    hardResetClaw();
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);  // drop pin

    moveToPoint(23.5, 23.5, 700, {.forwards = false, .maxSpeed = 50}, true);
    startClawIntake(127);
    wait(200);
    openClaw(150, 127);
    clawListen(23.5, 23.5, 11.0f, 1000, 100);
    wait(500);

    // Score fourth pin
    setPinAndCupDisability(3, true);
    moveToPoint(-23.5, 47.5, 800, {.forwards = false}, true);
    wait(200);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    moveToPoint(-23.5, 47.5, 800, {.forwards = false, .maxSpeed = 60}, true);
    wait(200);
    setLift(800.0f);
    wait(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    wait(100);

    // Toggle
    moveForward(5, 200, 127, 1, true);
    moveToPoint(0.0, 120.0, 1000, {}, true);

    // Grab fifth pin
    hardResetClaw();
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    moveToPoint(0.0, 23.5, 700, {.forwards = false}, true);
    clawListen(0.0, 23.5, 10.0f, 1000, 100);
    startClawIntake(127);
    moveToPoint(0.0, 23.5, 500, {.forwards = false, .maxSpeed = 45}, true);
    openClaw(150, 127);
    wait(500);

    // Score fifth pin
    moveToPoint(0.0, 0.0, 800, {}, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    wait(800);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
}

void skills() {
    // Initialize
    if (!chassis.isDryRun()) chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose({57, 6.75, FBLIB::vexToStdRad(90)});

    closeClaw();
    startMcl(57, 6.75, 90, true, false, false, false);
    
    // Toggle
    if (!chassis.isDryRun()) enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[THIRD_STACK]*0.5f); // THIRD_STACK
    startClawIntake(80);  // start intaking the pin
    wait(700);

    // Score first pin
    drive(-15, -127);
    // moveToPoint(43, 23.5, 1000, {.forwards = false, .maxSpeed = 70, .minSpeed = 40}, true);
    wait(550);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]*0.5f, 60);
    // drop pin
    wait(450);
    drive(-50, -30);
    wait(750);
    openClaw(150, 127);
    reverseClawIntake(20);
    wait(200);
    setAllianceBaseScored(2, true);

    // Back up then grab second pin
    moveToPoint(37, 12, 900, {}, true);
    turnToPoint(23.5, 23.5, 500, {.offset = 180}, true);
    hardResetClaw();
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]*0.5f);  // drop pin

    moveToPoint(23.5, 23.5, 1100, {.forwards = false, .maxSpeed = 35}, true);
    startClawIntake(127);
    wait(200);
    openClaw(150, 127);
    clawListen(23.5, 23.5, 11.0f, 1000, 100);
    wait(900);

    // Score second pin
    setPinAndCupDisability(3, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]*0.5f);
    turnToHeading(250, 500, {}, true);
    moveToPoint(47, 24, 1500, {.forwards = false, .maxSpeed = 60}, true);
    wait(1200);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]*0.5f);
    wait(500);
    openClaw(150, 127);
    reverseClawIntake(20);

    // Grab third pin
    moveToPoint(38, 38, 1400, {}, true);
    openClaw(150, 127);
    turnToPoint(47.5, 47.5, 500, {.offset = 180}, true);
    moveToPoint(47.5, 47.5, 900, {.forwards = false, .maxSpeed = 40}, true);
    wait(200);
    startClawIntake(127);
    clawListen(47.5, 47.5, 11.0f, 1000, 100);
    wait(700);

    // Score third pin
    setPinAndCupDisability(2, true);
    setLift(LIFT_HEIGHTS[THIRD_STACK]*0.5f);
    turnToHeading(345, 500, {}, true);
    moveToPoint(48, 23.5, 1200, {.forwards = false, .maxSpeed = 50}, true);
    wait(800);
    setLift(LIFT_HEIGHTS[FIRST_STACK]*0.5f);
    wait(600);
    openClaw(130, 127);
    reverseClawIntake(20);
    wait(300);

    // Grab & score fourth and fifth
    std::pair<LIFT_STAGES, LIFT_STAGES> lift_height_config_1[2] = {
        {LIFT_STAGES::THIRD_STACK, LIFT_STAGES::FIRST_STACK}, 
        {LIFT_STAGES::FOURTH_STACK, LIFT_STAGES::SECOND_STACK}
    };

    for (int i = 0; i < 2; i++) {
        auto heights = lift_height_config_1[i];
        
        moveToPoint(47.5, 58.5, 950, {}, true);
        wait(300);
        setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
        turnToHeading(270, 450, {}, false);
        moveToPoint(65, 58.5, 800, {.forwards = false, .maxSpeed=60}, true);
        startClawIntake();
        wait(600);
        closeClaw();
        wait(200);
        
        moveToPoint(47.5, 58.5, 700, {}, true);
        wait(200);
        setLift(LIFT_HEIGHTS[GRAB_HEIGHT]*0.5f);
        turnToHeading(0, 500, {}, true);
        moveToPoint(47.5, 23.5, 1600, {.forwards=false, .maxSpeed=50}, true);
        setLift(LIFT_HEIGHTS[heights.first]*0.5f);
        wait(1200);
        setLift(LIFT_HEIGHTS[heights.second]*0.5f);
        wait(300);
        openClaw(130, 127);
        reverseClawIntake(20);
        wait(100);
    }

    // Start a new stack - Score 1 pin + 3 stacks
    std::pair<LIFT_STAGES, LIFT_STAGES> lift_height_config_2[4] = {
        {LIFT_STAGES::FIRST_STACK, LIFT_STAGES::IDLE_HEIGHT}, 
        {LIFT_STAGES::FIRST_STACK, LIFT_STAGES::IDLE_HEIGHT},
        {LIFT_STAGES::SECOND_STACK, LIFT_STAGES::IDLE_HEIGHT},
        {LIFT_STAGES::THIRD_STACK, LIFT_STAGES::FIRST_STACK}
    };

    for (int i = 0; i < 4; i++) {
        auto heights = lift_height_config_2[i];

        moveToPoint(47.5, 58.5, 900, {}, true);
        wait(300);
        setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
        turnToHeading(270, 600, {}, false);
        moveToPoint(65, 58.5, 800, {.forwards = false, .maxSpeed=60}, true);
        startClawIntake();
        wait(600);
        closeClaw();
        wait(200);
        
        moveToPoint(50, 50, 700, {}, true);
        wait(200);
        setLift(LIFT_HEIGHTS[GRAB_HEIGHT]*0.5f);
        turnToPoint(23.5, 47.5, 600, {.offset = 180}, true);
        setLift(LIFT_HEIGHTS[heights.first]*0.5f);
        moveToPoint(23.5, 47.5, 1300, {.forwards=false, .maxSpeed=50}, true);
        wait(900);
        setLift(LIFT_HEIGHTS[heights.second]*0.5f);
        wait(300);
        openClaw(130, 127);
        reverseClawIntake(20);
        wait(100);
        setAllianceBaseScored(3, true);
    }

    // Grab pin, toggle, then go to middle
    moveToPoint(47.5, 58.5, 1300, {.maxSpeed = 60}, true);
    wait(500);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    turnToHeading(270, 800, {}, false);
    moveToPoint(65, 58.5, 1200, {.forwards = false, .maxSpeed=60}, true);
    startClawIntake();
    wait(1000);
    closeClaw();
    wait(200);

    stopMclSyncing();
    moveToPoint(0, 58.5, 1800, {}, true);
    wait(300);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]*0.5f);
    turnToHeading(0, 600, {}, false);
    startMclSyncing();
    moveForward(15, 1000, 60, 1, true);
    resetLift();
    wait(1000);
    setLift((LIFT_HEIGHTS[THIRD_STACK] + 140.0f/7)*0.5f); // THIRD_STACK + 200 motor deg
    wait(500);

    moveToPoint(12, 23.5, 1000, {.forwards = false}, true);
    moveToPoint(0, 0, 2000, {.forwards = false, .maxSpeed = 80}, true);
    wait(500);
    setLift(LIFT_HEIGHTS[SECOND_STACK]*0.5f);
    wait(1000);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    wait(600);
    openClaw(130, 127);
    reverseClawIntake(20);
    wait(100);
}
