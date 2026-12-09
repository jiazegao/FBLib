#pragma once

#include "configs.hpp"

// ----------------- BASIC MOTOR CONTROL -----------------
void startFrontIntake(int velocity = 127);
void reverseFrontIntake(int velocity = 127);
void stopFrontIntake();

void startClawIntake(int velocity_rpm = 200);
void reverseClawIntake(int velocity_rpm = 200);
void stopClawIntake();

inline float claw_open_position = 140.0;
inline float claw_close_position = 10.0;
// angle = gripper motor degrees from fully closed (defaults to the positions above)
void openClaw(float angle = claw_open_position, int velocity = 200);
void closeClaw(int velocity = 200);
void stopClaw();

void raiseLift(int velocity = 127);
void lowerLift(int velocity = 60);
void stopLift();

// ----------------- BASIC MOTOR MACROS -----------------
enum LIFT_STAGES {IDLE_HEIGHT, GRAB_HEIGHT, FIRST_STACK, SECOND_STACK, THIRD_STACK, FOURTH_STACK, FIFTH_STACK, TOGGLE_STACK};
// Lift-arm degrees above bottom. Written as (motor deg / 7) so you can tune using the P: value on the controller.
// TOGGLE_STACK = teleop UP button macro height
constexpr float LIFT_HEIGHTS[8] = {-300.0, 1086.0f, 1500.0f, 2124.0f, 2968.0f, 3652.0f, 4300.0f, 1650.0f};  // max = 5000 motor deg
// Software hardstop: lift will never be driven above this (motor degrees, same units as the P: value).
constexpr float LIFT_MAX_MOTOR_DEG = 4850.0f;

inline bool enableLiftPID = false;
inline bool clawHomed = true;

/*
    - Must be called within void initialize()
*/
void initLiftPID();

void setLift(LIFT_STAGES newTargetEnum, float newMaxSpeed = 127.0f);
void setLift(float newTargetInch, float newMaxSpeed = 127.0f);
void resetLift();
bool isLiftResetting();
void hardResetClaw();

void clawListen(float target_x, float target_y, float distance, int timeout_ms = 1000, int velocity = 127);

void updateLiftMotors();
