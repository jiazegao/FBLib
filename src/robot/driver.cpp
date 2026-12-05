#include "robot/driver.hpp"

#include "robot/config.hpp"
#include "robot/mechanisms.hpp"

namespace robot {

namespace {

// With both lift motors fitted (skills) the lift comes down slower by hand
constexpr int LIFT_DOWN_POWER_TWO_MOTORS = 76;
constexpr int LIFT_DOWN_POWER = 127;

bool held(pros::controller_digital_e_t button) {
    return controller.get_digital(button) != 0;
}

/// A button's press and release edges, from one reading per step
struct Edge {
    bool previous = false;
    bool pressed = false, released = false;
    void update(bool now) {
        pressed = now && !previous;
        released = !now && previous;
        previous = now;
    }
};

Edge shiftEdge, upEdge, downEdge, l2Edge, manualEdge;

}  // namespace

void startDriverControl() {
    chassis.cancelMotion();
    chassis.disarmFinish();
    cancelMacros();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    hardResetClaw();
    setLift(0.0f, 127.0f);  // full speed for the hold (autonomous may have lowered it)
    resetLift();            // the hold takes over at the bottom once the reset is done
    setLiftHold(true);
}

void driverControlStep() {
    // Ignored while a motion is running (e.g. one left over from autonomous)
    chassis.tank(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
                 controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y));

    // Emergency: UP + X re-homes the claw and resets the lift, once a press.
    // Nothing else while it's held.
    const bool shift = held(pros::E_CONTROLLER_DIGITAL_UP) && held(pros::E_CONTROLLER_DIGITAL_X);
    shiftEdge.update(shift);
    if (shiftEdge.pressed) {
        stopClawIntake();
        stopFrontIntake();
        hardResetClaw();
        setLiftHold(true);  // hold the bottom once the reset is done
        resetLift();
    }
    if (shift) return;

    // UP: lift to the toggle height
    upEdge.update(held(pros::E_CONTROLLER_DIGITAL_UP));
    if (upEdge.pressed) {
        abortLiftReset();
        setLift(TOGGLE_STACK);
        setLiftHold(true);
    }

    // DOWN: toggle the wedge
    downEdge.update(held(pros::E_CONTROLLER_DIGITAL_DOWN));
    if (downEdge.pressed) toggleWedge();

    // ---- Intakes and claw ----
    const bool l2 = held(pros::E_CONTROLLER_DIGITAL_L2);
    l2Edge.update(l2);
    if (l2Edge.pressed) {
        setLiftHold(true);
        resetLift();
    }
    const bool b = held(pros::E_CONTROLLER_DIGITAL_B);
    if (l2) {
        closeClaw();
        startFrontIntake(127);
        startClawIntake(127);
    } else if (held(pros::E_CONTROLLER_DIGITAL_L1)) {
        reverseClawIntake();
        openClaw();
    } else if (b) {
        stopClawIntake();
        openClaw();
        reverseFrontIntake();
    } else if (held(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
        openClaw();
        startFrontIntake();
        startClawIntake(50);
    } else {
        stopFrontIntake();
    }
    if (held(pros::E_CONTROLLER_DIGITAL_Y)) openClaw(200.0f);
    if (l2Edge.released && !b) startClawIntake(50);  // keep the pin in

    // ---- Lift by hand ----
    const bool r1 = held(pros::E_CONTROLLER_DIGITAL_R1);
    const bool r2 = held(pros::E_CONTROLLER_DIGITAL_R2);
    if (isLiftResetting()) {
        if (!r1 && !r2) return;  // the reset has the lift
        abortLiftReset();
    }
    manualEdge.update(r1 || r2);
    if (manualEdge.released) holdLiftHere();
    if (r2) {
        lowerLift(liftMotor20.is_installed() ? LIFT_DOWN_POWER_TWO_MOTORS : LIFT_DOWN_POWER);
    } else if (r1) {
        raiseLift();
    }
}

}  // namespace robot
