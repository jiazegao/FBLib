#include "robot/mechanisms.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>

#include "pros/rtos.hpp"
#include "robot/config.hpp"

namespace robot {

namespace {

constexpr uint32_t LOOP_MS = 20;

// Holding the lift never pulls it down harder than this error asks for, so
// lowering is gentle (motor degrees)
constexpr float LIFT_MAX_DOWN_ERROR = -60.0f;

// Lift reset: full speed down until it stalls (not before 200 ms), or 1.5 s
constexpr uint32_t RESET_GRACE_MS = 200;
constexpr uint32_t RESET_TIMEOUT_MS = 1500;
constexpr float RESET_STALL_RPM = 5.0f;

constexpr uint32_t CLAW_HOME_MS = 500;

// Converted from the LemLib PID (kP 1.2, kD 0.5 per 20 ms tick; 1.0 and 0.5
// with both lift motors): FBLib's derivative is per second. Errors are in
// motor degrees.
constexpr FBLIB::PIDGains LIFT_GAINS{1.2f, 0.0f, 0.01f};
constexpr FBLIB::PIDGains LIFT_GAINS_TWO_MOTORS{1.0f, 0.0f, 0.01f};
FBLIB::PID liftPID(LIFT_GAINS.kP, LIFT_GAINS.kI, LIFT_GAINS.kD);

enum class Reset { OFF, RUNNING };

// Shared with the mechanism task. Callers only touch it briefly under the
// mutex: a competition task stopped mid-call must not leave it locked.
pros::Mutex stateMutex;
struct State {
    float liftTarget = 0.0f;  // motor degrees
    float liftMaxSpeed = 127.0f;
    bool liftHold = false;
    bool liftHoldEngaged = false;

    Reset reset = Reset::OFF;
    uint32_t resetStart = 0;
    bool resetAbort = false;

    bool clawHomed = true;
    uint32_t clawHomeStart = 0;

    bool listening = false;  // clawListen
    float listenX = 0.0f, listenY = 0.0f, listenDistance = 0.0f;
    uint32_t listenEnd = 0;
    int listenVelocity = 127;
} state;

pros::Task* mechanismTask = nullptr;

bool previewing() { return chassis.isDryRun(); }

float liftPosition() { return static_cast<float>(liftMotors.get_position()); }

// ---- Mechanism task (caller holds stateMutex) ----

void stepLiftReset(uint32_t now) {
    if (state.reset != Reset::RUNNING) return;
    const uint32_t elapsed = now - state.resetStart;
    const bool stalled = elapsed >= RESET_GRACE_MS && std::fabs(liftMotors.get_actual_velocity()) <= RESET_STALL_RPM;
    if (!state.resetAbort && !stalled && elapsed < RESET_TIMEOUT_MS) {
        liftMotors.move(-127);
        return;
    }
    if (!state.resetAbort) {
        // Only call it the bottom if it got there
        liftMotors.brake();
        liftMotors.tare_position_all();
    }
    state.reset = Reset::OFF;
    state.liftHoldEngaged = false;  // the hold takes over afresh
}

void stepLiftHold(float dt) {
    if (!state.liftHold || state.reset == Reset::RUNNING) {
        state.liftHoldEngaged = false;
        return;
    }
    const float position = liftPosition();
    const float error = std::max(state.liftTarget - position, LIFT_MAX_DOWN_ERROR);
    if (!state.liftHoldEngaged) {
        liftPID.reset();  // just took over: no derivative kick from an old error
        state.liftHoldEngaged = true;
    }
    float output = liftPID.update(error, dt);
    if (output > 0.0f && position >= LIFT_MAX_DEG) output = 0.0f;  // hard stop
    output = std::clamp(output, -state.liftMaxSpeed, state.liftMaxSpeed);
    if (std::fabs(output) > 1.0f) {
        liftMotors.move(static_cast<int>(output));
    } else {
        liftMotors.brake();
    }
}

void stepClaw(uint32_t now) {
    if (!state.clawHomed) {
        if (now - state.clawHomeStart < CLAW_HOME_MS) {
            clawGrippersMotor.move(-127);
        } else {
            clawGrippersMotor.brake();
            clawGrippersMotor.set_zero_position(0.0);
            state.clawHomed = true;
        }
    }
    if (state.listening) {
        if (static_cast<int32_t>(now - state.listenEnd) >= 0) {
            state.listening = false;
        } else if (state.clawHomed) {
            const FBLIB::Pose p = chassis.getPose();
            if (std::hypot(p.x - state.listenX, p.y - state.listenY) < state.listenDistance) {
                clawGrippersMotor.move_absolute(CLAW_CLOSED, state.listenVelocity);
            }
        }
    }
}

void mechanismLoop() {
    uint32_t last = pros::millis();
    while (true) {
        const uint32_t now = pros::millis();
        const float dt = static_cast<float>(now - last) / 1000.0f;
        last = now;
        {
            std::lock_guard<pros::Mutex> lock(stateMutex);
            stepLiftReset(now);
            stepLiftHold(dt);
            stepClaw(now);
        }
        pros::delay(LOOP_MS);
    }
}

bool clawHomed() {
    std::lock_guard<pros::Mutex> lock(stateMutex);
    return state.clawHomed;
}

}  // namespace

void initMechanisms() {
    if (mechanismTask != nullptr) return;
    // The _all versions: the plain MotorGroup setters only change the first motor
    liftMotors.set_encoder_units_all(pros::MotorEncoderUnits::degrees);
    liftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    liftMotors.set_zero_position_all(0.0);
    clawGrippersMotor.set_encoder_units(pros::MotorEncoderUnits::degrees);
    clawGrippersMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);  // keeps its grip when stopped
    if (bothLiftMotorsInstalled()) liftPID.setGains(LIFT_GAINS_TWO_MOTORS);
    mechanismTask = new pros::Task([] { mechanismLoop(); }, TASK_PRIORITY_DEFAULT,
                                   TASK_STACK_DEPTH_DEFAULT, "mechanisms");
}

// ---- Front intake ----

void startFrontIntake(int power) {
    if (!previewing()) frontIntakeMotor.move(power);
}
void reverseFrontIntake(int power) {
    if (!previewing()) frontIntakeMotor.move(-power);
}
void stopFrontIntake() {
    if (!previewing()) frontIntakeMotor.brake();
}

// ---- Claw ----

void startClawIntake(int rpm) {
    if (!previewing()) clawIntakeMotor.move_velocity(rpm);
}
void reverseClawIntake(int rpm) {
    if (!previewing()) clawIntakeMotor.move_velocity(-rpm);
}
void stopClawIntake() {
    if (!previewing()) clawIntakeMotor.brake();
}
void openClaw(float degrees, int velocity) {
    if (previewing() || !clawHomed()) return;
    clawGrippersMotor.move_absolute(degrees, velocity);
}
void closeClaw(int velocity) {
    if (previewing() || !clawHomed()) return;
    clawGrippersMotor.move_absolute(CLAW_CLOSED, velocity);
}
void stopClaw() {
    if (previewing() || !clawHomed()) return;
    clawGrippersMotor.brake();
}
void hardResetClaw() {
    if (previewing()) return;
    std::lock_guard<pros::Mutex> lock(stateMutex);
    state.clawHomed = false;
    state.clawHomeStart = pros::millis();
}
void setClawPosition(float degrees) {
    if (!previewing()) clawGrippersMotor.set_zero_position(degrees);
}
void clawListen(float x, float y, float distance, uint32_t timeoutMs, int velocity) {
    if (previewing()) return;
    std::lock_guard<pros::Mutex> lock(stateMutex);
    state.listening = true;
    state.listenX = x;
    state.listenY = y;
    state.listenDistance = distance;
    state.listenEnd = pros::millis() + timeoutMs;
    state.listenVelocity = velocity;
}

// ---- Lift ----

bool bothLiftMotorsInstalled() {
    return liftMotor19.is_installed() && liftMotor20.is_installed();
}
void setLift(LiftHeight height, float maxSpeed) {
    setLift(LIFT_HEIGHTS[height], maxSpeed);
}
void setLift(float degrees, float maxSpeed) {
    if (previewing()) return;
    if (bothLiftMotorsInstalled()) degrees *= 0.5f;
    std::lock_guard<pros::Mutex> lock(stateMutex);
    state.liftTarget = std::min(degrees, LIFT_MAX_DEG);
    state.liftMaxSpeed = std::clamp(maxSpeed, 0.0f, 127.0f);
}

void liftTo(LiftHeight height, float maxSpeed) {
    setLift(height, maxSpeed);
}
void setLiftHold(bool hold) {
    if (previewing()) return;
    std::lock_guard<pros::Mutex> lock(stateMutex);
    state.liftHold = hold;
}
void resetLift() {
    if (previewing()) return;
    std::lock_guard<pros::Mutex> lock(stateMutex);
    state.liftTarget = 0.0f;
    if (state.reset == Reset::RUNNING) return;  // already going down
    state.reset = Reset::RUNNING;
    state.resetStart = pros::millis();
    state.resetAbort = false;
}
bool isLiftResetting() {
    std::lock_guard<pros::Mutex> lock(stateMutex);
    return state.reset == Reset::RUNNING;
}
void abortLiftReset() {
    if (previewing()) return;
    std::lock_guard<pros::Mutex> lock(stateMutex);
    if (state.reset == Reset::RUNNING) state.resetAbort = true;
}
void raiseLift(int power) {
    if (previewing()) return;
    {
        std::lock_guard<pros::Mutex> lock(stateMutex);
        state.liftHold = false;
    }
    if (liftPosition() >= LIFT_MAX_DEG) {
        liftMotors.brake();  // hard stop: hold instead of driving up
    } else {
        liftMotors.move(power);
    }
}
void lowerLift(int power) {
    if (previewing()) return;
    {
        std::lock_guard<pros::Mutex> lock(stateMutex);
        state.liftHold = false;
    }
    liftMotors.move(-power);
}
void stopLift() {
    if (!previewing()) liftMotors.brake();
}
float liftDegrees() {
    return liftPosition();
}
void holdLiftHere() {
    if (previewing()) return;
    const float here = liftPosition();
    std::lock_guard<pros::Mutex> lock(stateMutex);
    state.liftTarget = std::min(here, LIFT_MAX_DEG);
    state.liftMaxSpeed = 127.0f;
    state.liftHold = true;
}

// ---- Wedge ----

void toggleWedge() {
    if (!previewing()) wedge.toggle();
}

void cancelMacros() {
    std::lock_guard<pros::Mutex> lock(stateMutex);
    state.listening = false;
}

}  // namespace robot
