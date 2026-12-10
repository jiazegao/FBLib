#pragma once

// ============================================================================
// Mechanisms — front intake, claw (grippers and rollers), six-bar lift, wedge
// ============================================================================
//
// One background task (started by initMechanisms()) holds the lift on its
// target and runs the timed macros (lift reset, claw homing, clawListen), so
// the functions below return immediately and are safe to call from any task.
//
// During a selector preview (chassis.isDryRun()) they do nothing: the preview
// runs the routine's code, but should only move the simulated drivetrain.
// ============================================================================

#include <cstdint>

namespace robot {

// Lift presets: degrees of motor 19 above the bottom (1239E tunes them from
// the controller's readout), halved when both lift motors are fitted.
// TOGGLE_STACK is the driver's UP button.
enum LiftHeight { IDLE_HEIGHT, GRAB_HEIGHT, FIRST_STACK, SECOND_STACK, THIRD_STACK, FOURTH_STACK, FIFTH_STACK,
                  TOGGLE_STACK };
constexpr float LIFT_HEIGHTS[8] = {-300.0f, 1086.0f, 1500.0f, 2124.0f, 2968.0f, 3652.0f, 4300.0f, 1650.0f};
constexpr float LIFT_MAX_DEG = 4850.0f;  // software hard stop: never driven above this (max 5000)

// Claw grippers: motor degrees from fully closed
constexpr float CLAW_OPEN = 140.0f;
constexpr float CLAW_CLOSED = -100.0f;  // closeClaw() aims past the closed stop, so the
                                        // grippers squeeze, and the motor holds (HOLD)
constexpr float CLAW_START = 13.0f;  // where the grippers sit at the start of autonomous

/// Set up the mechanism motors and start the mechanism task. Call once from
/// initialize(), with the lift all the way down (that height becomes 0).
void initMechanisms();

// ---- Front intake ----
void startFrontIntake(int power = 127);
void reverseFrontIntake(int power = 127);
void stopFrontIntake();

// ---- Claw ----
void startClawIntake(int rpm = 200);   // rollers in
void reverseClawIntake(int rpm = 200); // rollers out
void stopClawIntake();
/// Grippers to `degrees` from closed (ignored while homing)
void openClaw(float degrees = CLAW_OPEN, int velocity = 200);
/// Grippers to CLAW_CLOSED (ignored while homing)
void closeClaw(int velocity = 200);
void stopClaw();
/// Drive the grippers into their closed stop for 0.5 s and call that 0;
/// open and close are ignored meanwhile
void hardResetClaw();
/// Tell the grippers where they are now (e.g. CLAW_START in autonomous)
void setClawPosition(float degrees);
/// Close the claw once the robot comes within `distance` inches of (x, y),
/// watching for `timeoutMs`
void clawListen(float x, float y, float distance, uint32_t timeoutMs = 1000, int velocity = 127);

// ---- Lift ----
/// Motor 20 is fitted (skills) as well as 19
bool bothLiftMotorsInstalled();
/// Hold the lift at a preset, or at `degrees` of motor 19 (capped at
/// LIFT_MAX_DEG). Both are halved when both lift motors are fitted.
void setLift(LiftHeight height, float maxSpeed = 127.0f);
void setLift(float degrees, float maxSpeed = 127.0f);
/// setLift(height) under a name of its own, for a route made in vexsim's
/// autonomous maker: a step can't call an overloaded function
void liftTo(LiftHeight height, float maxSpeed = 127.0f);
/// Hold the lift on its target (on), or leave it to raiseLift()/lowerLift()
void setLiftHold(bool hold);
/// Drive the lift down until it stalls on the bottom (or 1.5 s), call that 0
/// and hold it there. Doesn't restart one in progress.
void resetLift();
bool isLiftResetting();
/// Stop a reset where it is (the driver took over)
void abortLiftReset();
void raiseLift(int power = 127);  // manual, with the hold off; stops at the hard stop
void lowerLift(int power = 60);
void stopLift();
float liftDegrees();              // measured (motor 19)
/// Hold wherever the lift is now
void holdLiftHere();

// ---- Wedge ----
void toggleWedge();

/// Drop any running macros (e.g. leftovers from autonomous)
void cancelMacros();

}  // namespace robot
