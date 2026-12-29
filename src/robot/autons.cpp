#include "robot/autons.hpp"

#include <cstdint>
#include <string>
#include <vector>

#include "pros/rtos.hpp"
#include "robot/config.hpp"
#include "robot/mechanisms.hpp"

namespace robot {

using namespace FBLIB;

namespace {

// (A preview only needs the path: the routes pause with FBLib's wait(), which it skips)

/// Drive both sides at fixed power (-127..127), as the routes' open-loop
/// pushes do. Not in a preview, which only simulates motions.
void drive(float left, float right) {
    if (!chassis.isDryRun()) drivetrain.setVoltage(left, right);
}

// 1239E's routes were written for LemLib, where every exit range was 0: a
// motion ran for its whole timeout (unless minSpeed let it end on passing
// its target), and a motion call first waited for the previous motion to
// end. An async call then returned 10 ms after starting its motion. The
// Timeline keeps that schedule. FBLib's motions settle sooner and the robot
// holds still until the slot is up, so the lift and claw stay in step with
// the drive as they were tuned.
class Timeline {
public:
    /// Before a motion: wait for the previous motion's time to be up, then
    /// book `ms` for this one
    void next(uint32_t ms) {
        waitForSlot();
        mFreeAt = pros::millis() + ms;
    }
    /// After starting an async motion
    void started() { wait(10); }
    /// A blocking LemLib call returned at the end of its motion's time
    void finish() { waitForSlot(); }

private:
    void waitForSlot() {
        if (chassis.isDryRun()) return;
        const int32_t left = static_cast<int32_t>(mFreeAt - pros::millis());
        if (left > 0) pros::delay(static_cast<uint32_t>(left));
    }
    uint32_t mFreeAt{0};
};

Timeline timeline;

// (A // vexsim: comment says how a helper moves the robot, for vexsim's autonomous maker to
// draw a call of it, and drag its point)

// vexsim: point(x, y)
void moveTo(float x, float y, uint32_t ms, const MoveToPointParams& params = {}) {
    timeline.next(ms);
    chassis.moveToPoint(x, y, static_cast<float>(ms), params, true);
    timeline.started();
}

void turnTo(float x, float y, uint32_t ms, const TurnToPointParams& params = {}) {
    timeline.next(ms);
    chassis.turnToPoint(x, y, static_cast<float>(ms), params, true);
    timeline.started();
}

void turnToHeading(float vexDeg, uint32_t ms, const TurntoHeadingParams& params = {}) {
    timeline.next(ms);
    chassis.turnToHeading(vexDeg, static_cast<float>(ms), params, true);
    timeline.started();
}

/// LemLib's {.forwards = false} for a turn: face away from the point
constexpr float BACK_TO = 180.0f;

}  // namespace

// ============================================================================
// Localization
// ============================================================================

void initLocalization() {
    // MCL's map and RCL's view of the field, from the one declaration, with
    // every group as it starts
    fieldObstacles.attach(chassis);
}

void startLocalization(const Pose& start, const std::vector<MclTracking::LineObstacle>* exclusions,
                       int wallSensor) {
    chassis.setPose(start);
    if (chassis.isDryRun()) return;  // the preview simulates from `start`
    // From here on MCL and RCL both ignore beams across the route's exclusion
    // lines, the wall reset's included
    fieldObstacles.setExclusions(exclusions);
    // Also re-centres MCL's particles and the RCL estimate on the result
    if (wallSensor >= 0) chassis.resetFromSensor(wallSensor);
    if (LOG_MCL && !chassis.mcl().isLogging()) {
        // One log a run, from the first start. With no card in, nextPath() is
        // empty and nothing is logged.
        const std::string path = MclLog::nextPath();
        MclTracking::LogOptions options;
        options.absentGroup = PIN_GROUP;  // the log's "pins off" and "bases scored" masks
        options.absentCount = 12;
        options.presentGroup = ALLIANCE_BASE_GROUP;
        options.presentCount = 4;
        if (!path.empty()) chassis.mcl().startLog(path, options);
    }
    chassis.mcl().startTracking();
}

void startLocalizationHere(RouteLines lines, int wallSensor) {
    const std::vector<MclTracking::LineObstacle>* obstacles = nullptr;
    if (lines == RouteLines::LEFT) obstacles = &leftAutonObstacles;
    if (lines == RouteLines::RIGHT) obstacles = &rightAutonObstacles;
    startLocalization(chassis.getPose(), obstacles, wallSensor);
}

// (fieldObstacles tells MCL, RCL and, where the route runs in the vexsim
// simulator, its field; in a path preview nothing changes)

void setAllianceBaseScored(int index, bool scored) {
    if (index < 0 || index >= ALLIANCE_BASES) return;
    fieldObstacles.setVisible(ALLIANCE_BASE_GROUP + index, scored);
}

void setPinTaken(int index, bool taken) {
    if (index < 0 || index >= PINS) return;
    fieldObstacles.setVisible(PIN_GROUP + index, !taken);
}

void startAutonomous() {
    chassis.startAutonClock();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    setLiftHold(true);
    setClawPosition(CLAW_START);
    // The field as a match starts: the alliance bases unscored, every pin and
    // cup in place, and no route's exclusion lines yet
    fieldObstacles.resetVisibility();
    fieldObstacles.setExclusions(nullptr);
    // The autonomous win point needs the robot off the field perimeter at
    // 15 s: if a route runs long and the robot is near a wall, stop it and
    // back off at 14.7 s
    chassis.finishOffWallAt(14700, 2.0f);
}

// ============================================================================
// Routes
// ============================================================================
//
// Ported from 1239E's six-bar code (LemLib). leftGeneralStart() and
// rightGeneralStart() are the shared openings of their 4- and 5-pin routes.
//
// From the fourth pin on, the drive's times are shorter than 1239E's, by 0.7 s
// on the left and 0.8 s on the right: the last drive ended past the 15 s of
// autonomous. In the simulator it is over by 14.9 s now, as near its goal as
// before. The lift's and the claw's times are 1239E's. Set the drive's on the
// robot.

namespace {

void leftGeneralStart() {
    closeClaw();
    startLocalization(leftStart, &leftAutonObstacles, FRONT);

    // Toggle
    setLift(FOURTH_STACK);
    startClawIntake(80);  // start intaking the pin
    wait(750);

    // Score the first pin: swing back onto the alliance base
    drive(-21.0f, -127.0f);
    setLift(IDLE_HEIGHT);
    wait(1000);  // drop the pin
    drive(-50.0f, -15.0f);
    openClaw(150.0f, 127);
    wait(150);
    reverseClawIntake(20);
    wait(200);
    setAllianceBaseScored(2, true);

    // Back up, then grab the second pin
    moveTo(35.0f, 14.0f, 500);
    wait(250);
    hardResetClaw();
    turnTo(23.5f, 23.5f, 450, {.offset = BACK_TO});
    setLift(IDLE_HEIGHT);
    wait(270);
    openClaw(150.0f, 127);
    startClawIntake(127);

    moveTo(23.5f, 23.5f, 600, {.forwards = false, .maxSpeed = 50.0f});
    wait(100);
    clawListen(23.5f, 23.5f, 12.0f, 1000, 100);
    wait(500);

    // Score the second pin
    setPinTaken(3, true);
    setLift(SECOND_STACK);
    turnToHeading(240.0f, 400);
    moveTo(47.0f, 23.5f, 500, {.forwards = false});
    moveTo(47.0f, 23.5f, 600, {.forwards = false, .maxSpeed = 60.0f});
    setLift(IDLE_HEIGHT);
    wait(500);
    openClaw(150.0f, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab the third pin
    moveTo(38.0f, 38.0f, 800);
    wait(300);
    openClaw(150.0f, 127);
    turnTo(47.5f, 47.5f, 450, {.offset = BACK_TO});
    moveTo(47.5f, 47.5f, 600, {.forwards = false, .maxSpeed = 50.0f});
    wait(100);
    startClawIntake(127);
    clawListen(47.5f, 47.5f, 12.0f, 1000, 100);
    wait(500);
}

void rightGeneralStart() {
    closeClaw();
    startLocalization(rightStart, &rightAutonObstacles, FRONT);

    // Toggle
    setLift(FOURTH_STACK);
    startClawIntake(80);  // start intaking the pin
    wait(750);

    // Score the first pin: swing back onto the alliance base
    drive(-127.0f, -16.0f);
    setLift(IDLE_HEIGHT);
    wait(1000);  // drop the pin
    drive(-15.0f, -50.0f);
    wait(200);
    openClaw(150.0f, 127);
    wait(100);
    setAllianceBaseScored(3, true);

    // Back up, then grab the second pin
    moveTo(14.0f, 35.0f, 500);
    wait(400);
    hardResetClaw();
    turnTo(23.5f, 23.5f, 450, {.offset = BACK_TO});
    setLift(IDLE_HEIGHT);

    moveTo(23.5f, 23.5f, 500, {.forwards = false, .maxSpeed = 50.0f});
    wait(100);
    startClawIntake(127);
    openClaw(150.0f, 127);
    clawListen(23.5f, 23.5f, 12.0f, 1000, 200);
    wait(400);

    // Score the second pin
    setPinTaken(3, true);
    setLift(SECOND_STACK);
    turnToHeading(210.0f, 400);
    moveTo(23.5f, 47.0f, 500, {.forwards = false});
    moveTo(23.5f, 47.0f, 600, {.forwards = false, .maxSpeed = 60.0f});
    setLift(IDLE_HEIGHT);
    wait(500);
    openClaw(150.0f, 127);
    reverseClawIntake(20);
    wait(100);

    // Grab the third pin
    moveTo(38.0f, 38.0f, 900);
    wait(200);
    openClaw(150.0f, 127);
    turnTo(47.5f, 47.5f, 450, {.offset = BACK_TO});
    moveTo(47.5f, 47.5f, 500, {.forwards = false, .maxSpeed = 50.0f});
    wait(100);
    startClawIntake(127);
    clawListen(47.5f, 47.5f, 12.0f, 1000, 200);
    wait(400);
}

}  // namespace

void left5pinAWP() {
    leftGeneralStart();

    // Score the third pin on the neutral base at (23.5, 47.5)
    setPinTaken(2, true);
    setLift(SECOND_STACK);
    turnTo(23.5f, 47.5f, 400, {.offset = BACK_TO});
    moveTo(23.5f, 47.5f, 1100, {.forwards = false, .maxSpeed = 60.0f});
    wait(600);
    setLift(IDLE_HEIGHT);
    wait(500);
    openClaw(130.0f, 200);
    reverseClawIntake(20);
    wait(100);

    // Grab the fourth pin from against the wall
    moveTo(47.5f, 38.0f, 1000, {.maxSpeed = 80.0f});
    closeClaw();
    turnTo(66.0f, 21.0f, 600, {.offset = BACK_TO});
    timeline.finish();  // a blocking call in the original
    drive(-50.0f, -50.0f);
    startClawIntake(127);
    openClaw(100.0f, 200);
    wait(600);
    drive(-90.0f, -15.0f);
    wait(190);
    closeClaw();
    wait(200);

    // Score the fourth pin on the neutral base at (47.5, -23.5)
    turnToHeading(10.0f, 400);
    moveTo(47.5f, 0.0f, 700, {.forwards = false});
    wait(700);
    setLift(GRAB_HEIGHT);
    turnToHeading(180.0f, 400, {.direction = TurnDirection::CCW});
    turnTo(47.5f, -23.5f, 700, {.direction = TurnDirection::CCW, .offset = BACK_TO});
    moveTo(47.5f, -23.5f, 1500, {.forwards = false, .maxSpeed = 50.0f});
    setLift(SECOND_STACK);
    wait(800);
    setLift(800.0f);
}

void right5pinAWP() {
    rightGeneralStart();

    // Score the third pin on the neutral base at (47.5, 23.5)
    setPinTaken(2, true);
    setLift(SECOND_STACK);
    turnTo(47.5f, 23.5f, 400, {.offset = BACK_TO});
    moveTo(47.5f, 23.5f, 1100, {.forwards = false, .maxSpeed = 60.0f});
    wait(600);
    setLift(IDLE_HEIGHT);
    wait(500);
    openClaw(130.0f, 200);
    reverseClawIntake(20);
    wait(100);

    // Grab the fourth pin from against the wall
    moveTo(38.0f, 47.5f, 1000, {.maxSpeed = 80.0f});
    closeClaw();
    turnTo(21.0f, 66.0f, 600, {.offset = BACK_TO});
    timeline.finish();  // a blocking call in the original
    drive(-50.0f, -50.0f);
    startClawIntake(127);
    openClaw(100.0f, 200);
    wait(600);
    drive(-15.0f, -90.0f);
    wait(190);
    closeClaw();
    wait(300);

    // Score the fourth pin on the neutral base at (-23.5, 47.5)
    turnToHeading(80.0f, 400);
    moveTo(0.0f, 47.5f, 700, {.forwards = false});
    wait(700);
    setLift(GRAB_HEIGHT);
    turnToHeading(270.0f, 500, {.direction = TurnDirection::CW});
    turnTo(-23.5f, 47.5f, 600, {.direction = TurnDirection::CW, .offset = BACK_TO});
    moveTo(-23.5f, 47.5f, 1500, {.forwards = false, .maxSpeed = 60.0f});
    setLift(SECOND_STACK);
    wait(1000);
    setLift(800.0f);
}

void left2Pin() {
    chassis.setPose({57.0f, 6.75f, vexToStdRad(90.0f)});
    robot::startLocalizationHere(RouteLines::LEFT, 0);
    chassis.moveToPoint(35.0f, 14.0f, 2000, {.forwards = false});
    chassis.turnToPoint(23.5f, 23.5f, 1000, {.offset = 180.0f});
    robot::openClaw(150.0f, 127);
    chassis.moveToPoint(23.5f, 23.5f, 1200, {.forwards = false, .maxSpeed = 50.0f});
    robot::setPinTaken(3, true);
    robot::liftTo(LiftHeight::SECOND_STACK);
    wait(300);
    chassis.turnToHeading(240.0f, 800);
    chassis.moveToPoint(47.0f, 23.5f, 2500, {.forwards = false, .maxSpeed = 60.0f});
    robot::setAllianceBaseScored(2, true);
    chassis.moveThrough({{40.0f, 29.0f}, {38.0f, 38.0f}}, 2500);
}
FBLIB_AUTON("Left 2 pin", left2Pin);

}  // namespace robot
