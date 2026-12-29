#pragma once

#include "custom/configs.hpp"
#include "liblvgl/lvgl.h"
#include <string>

// Pneumatics functions
// vexsim: drive(inches)
void moveForward(float inches, int timeout, float maxSpeed=127, float minSpeed=1, bool async=true);
void moveBackward(float inches, int timeout, float maxSpeed, float minSpeed,  bool async);
void jiggle(int repeats, int time, float forward=8.0, float backward=1.5);
void shake(int repeats, int time);

// FBLib port: the routes' chassis.moveToPoint(), turnToPoint() and turnToHeading() calls, run by FBLib
// on LemLib's schedule, and a moveToPoint() that starts within 7.5" of its target driven along the
// heading as LemLib did (see util_funcs.cpp). Same arguments; LemLib's {.forwards = false} for a turn
// is {.offset = 180} in FBLib.
// vexsim: point(x, y)
void moveToPoint(float x, float y, int timeout, FBLIB::MoveToPointParams params = {}, bool async = true);
// vexsim: turn_to_point(x, y)
void turnToPoint(float x, float y, int timeout, FBLIB::TurnToPointParams params = {}, bool async = true);
// vexsim: turn_to_heading(theta)
void turnToHeading(float theta, int timeout, FBLIB::TurntoHeadingParams params = {}, bool async = true);
// pros::delay() and a direct drive command (leftMotors.move(left); rightMotors.move(right);) that a
// selector preview skips
// vexsim: pause(ms)
void wait(int ms);
void drive(int left, int right);

void updateTankDrive();

// Display
LV_IMAGE_DECLARE(FB_Logo);

inline pros::Task* brainDisplayTask = nullptr;
inline pros::Task* controllerDisplayTask = nullptr;
inline void (*brainDisplayFunc)() = [](){};
inline void (*controllerDisplayFunc)() = [](){};
inline int brainDisplayDelay = 50;
inline int controllerDisplayDelay = 100;

void initControllerDisplay();
void initBrainDisplay();
void partnercontrollerVibrate();
void startControllerCoordDisplay();
void startControllerAutonSelectorDisplay();

void startBrainCoordDisplay();
void startBrainFBDisplay();

// Test Functions
void startControllerRCLInfoDisplay();

// MCL Functions
void startMclBenchmark(float x=0, float y=0, float theta=270, float autoReset = true);
void startMcl(float x, float y, float vexTheta, bool resetFront, bool resetLeft, bool resetBack, bool resetRight);
void initLog();
// FBLib port: give FBLib's MCL the field map and RCL its obstacles (the six-bar's had them built in).
// Call once from initialize().
void initLocalization();
// FBLib port: the routes' MclMain calls, on chassis.mcl(). Like the mechanisms, they do nothing in a
// selector preview.
void setMclObstacles(std::vector<Line_>* newLineObstaclesPtr = nullptr, std::vector<Circle>* newCirleObstaclesPtr = nullptr);
void setPinAndCupDisability(int index, bool disabled);
void setAllianceBaseScored(int index, bool scored);
void stopMclSyncing();
void startMclSyncing();

// The vexsim simulator's settings of this program (FBLIB::simulator::choice). Each is the robot's
// value unless a simulated run gives another, so none changes anything on the robot:
//   trackingMode()        what startMcl() starts: "rcl+mcl" (the robot's), "rcl" (the wall resets
//                         only), "mcl" (MCL only) or "odom" (neither)
//   replayLocalization()  "off" (the robot's), or MCL started in opcontrol() where a replayed log
//                         starts: "on", or "left" / "right" with that side's exclusion lines
//   driverBrakeMode()     the drive's brake mode in opcontrol(): "coast" (the robot's), "hold" or
//                         "brake"
std::string trackingMode();
std::string replayLocalization();
std::string driverBrakeMode();

// PID Tuner
void runPIDTuner();
