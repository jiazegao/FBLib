#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "FBLib/Tracking/MCL_Tracking.hpp"
#include "FBLib/Util/Util.hpp"

// ============================================================================
// Simulator — FBLib in the vexsim simulator (github.com/jiazegao/vexsim)
// ============================================================================
//
// vexsim builds a PROS project for a PC and runs it against a simulated robot
// on a simulated field. It defines VEXSIM for that build. On the robot none
// of this does anything: every function returns at once, a setting is always
// its fallback, and the library behaves exactly as without this file.
//
// In a simulated run the library, by itself:
//   - reports the chassis's pose, so vexsim shows FBLib's estimate beside
//     where the robot really is, and measures the difference;
//   - reports each motion's target and how it ended, so vexsim can say how
//     far the robot really was from the target, apart from how far FBLib
//     thought it was (`vexsim run --headless` lists them, `vexsim sweep`
//     sums them up over many runs);
//   - reports after each MCL update which distance sensors' readings it used,
//     and why it didn't use the others (an obstacle in the beam, out of
//     range, ...), so vexsim draws those beams fainter and its readout of the
//     sensors says why;
//   - draws MCL's disabling obstacles (MclTracking::setObstacles) on vexsim's
//     field in red, in the drawing layer mcl_obstacles, and its particles and
//     estimate in the layer mcl_particles;
//   - takes settings from the run in place of ChassisConfig's values (gains,
//     exit conditions, MCL), so a sweep changes them without a rebuild, and
//     tells vexsim which settings it reads, each with the value the code has
//     for it, so vexsim's app offers them as a form in place of typed
//     NAME=value lines;
//   - lets the run pick the selector's routine and alliance, since nobody can
//     tap the simulated screen (AutonSelector, GUI.hpp);
//   - runs the routine vexsim's autonomous maker (or `vexsim route run`, or
//     `--routine`) asks for, by its name, in place of the selected one
//     (runRoute() below), so it needn't be registered or selected;
//   - seeds MCL's random numbers from the run's seed, so a run repeats.
//
// An MCL log (MclTracking::startLog) is written in a simulated run as on the
// robot: to the SD card, which a run has when it is given a folder for one
// (`vexsim run --sd FOLDER`).
//
// A setting comes from an environment variable, FBLIB_ and its name in
// capitals (`vexsim run ... --env FBLIB_LATERAL_KP=12`, a sweep's `vary:`),
// or, in a vexsim benchmark, from the controller's options under its own name
// (`options: {lateral_kp: 12}`). sim/README.md lists them all.
// ============================================================================

namespace FBLIB {

struct ChassisConfig;
struct MotionGoal;
struct MotionResult;
class Chassis;

namespace simulator {

/// Whether this build runs in the simulator
bool active();

/// Whether the run gives the setting `name` ("lateral_kp")
bool has(const char* name);

/// The setting as a number; `fallback` when the run doesn't give it (always,
/// on the robot) or gives something that isn't a number
float number(const char* name, float fallback);

/// The setting as on or off: 1, true, on, yes or 0, false, off, no
bool flag(const char* name, bool fallback);

/// The setting as text
std::string text(const char* name, const std::string& fallback = "");

/// The setting as text that is one of `choices`: vexsim's app offers them
/// where a run picks one
std::string choice(const char* name, const std::vector<std::string>& choices, const std::string& fallback = "");

/// The heading the settings read after this go under in vexsim's app's form
/// of them ("": none), until the next call. A setting is told to vexsim the
/// first time it is read (number(), flag(), text(), choice()), with its
/// fallback as the value the code has for it: read the ones a run can give as
/// the program starts, so that the form has them all.
void group(const char* name);

/// `config` with the run's settings in place of its values. Chassis does this
/// with the config it is given: there is no need to call it.
ChassisConfig configured(const ChassisConfig& config);

/// The run's seed for random numbers, so a simulated run repeats exactly
/// (0: none, as on the robot)
std::uint32_t seed();

/// Where the run put the robot down (`vexsim run --start`, or where the log
/// it follows starts), for code that has to be told: localization started in
/// driver control, to replay a real robot's log through it. False on the
/// robot, and in a run that doesn't say.
bool startPose(Pose& pose);

// ---- Reports to the simulator (Chassis makes them) -------------------------

/// The pose the robot's odometry has
void reportPose(const Pose& pose);

/// A motion started, with what it aims for. `id` is its MotionResult::id.
void motionStarted(std::uint32_t id, const MotionGoal& goal);

/// It ended, this way
void motionEnded(const MotionResult& result);

/// Where the running motion's plan has the robot `seconds` after it started
/// (the planned motions, movePlanned()...): a benchmark scores how closely the
/// robot kept to it. A vexsim from before it took this is told nothing.
void reportPlan(float seconds, float x, float y);

/// A field element the routine took away or put back (a pin picked up, a
/// base scored on): the simulated field's element of this name leaves the
/// field or returns to it, if the field's file lets it change, so the
/// simulated distance sensors see what the real ones would. The simulated
/// mechanisms pick nothing up themselves.
void setElement(const std::string& name, bool present);

// ---- Reports to the simulator (MclTracking makes them) ---------------------

/// Which distance sensors' readings MCL's last update used, and why it didn't
/// use the others: each slot that has a sensor, by the sensor's port, with its
/// status in vexsim's word for it (used, obstacle, out_of_range,
/// low_confidence, wall_angle, near_cut, disabled). vexsim draws the beams of
/// the ones not used fainter, and its readout of the sensors says why.
/// MclTracking::update() reports each update; vexsim passes on only what
/// changed. A vexsim from before it took this (its sim.hpp has no
/// VEXSIM_SENSOR_USE) is told nothing.
void reportSensorUse(const std::array<pros::Distance*, MclTracking::SENSOR_COUNT>& sensors,
                     const std::array<MclTracking::SensorStatus, MclTracking::SENSOR_COUNT>& status);

/// MCL stopped (MclTracking::stopTracking()): vexsim's readout of the sensors
/// no longer says how it uses them
void clearSensorUse();

/// MCL's disabling obstacles (MclTracking::setObstacles()), drawn on vexsim's
/// field in red, in place of the last ones, in the drawing layer
/// mcl_obstacles: none clears it. Where nobody watches (a sweep's trials, a
/// benchmark), nothing is drawn.
void drawObstacles(const std::vector<MclTracking::LineObstacle>* lines,
                   const std::vector<MclTracking::CircleObstacle>* circles);

/// MCL's particles after an update (the first `count`) and the estimate, drawn
/// on vexsim's field in the layer mcl_particles: up to 128 of them, evenly
/// spaced through the set, in place of the last ones; none clears the layer. A
/// task of its own draws the latest every 50 ms, as often as vexsim's
/// recordings keep a frame, so that what drawing takes isn't counted as MCL's
/// in a run that measures its CPU time. Where nobody watches, nothing is drawn
/// and there's no such task.
void drawParticles(const std::array<MclTracking::Particle, MclTracking::PARTICLE_MAX>& particles, int count,
                   const Pose& estimate);

// ---- vexsim's autonomous maker ----------------------------------------------

/// vexsim's autonomous maker edits a routine in the robot's own code (its
/// auton file) and runs it by its name, its steps (the routine's top-level
/// statements) marked as they go, where the selected routine would run. This
/// runs the routine the run has, and returns true once it is over; it returns
/// false at once in a run that has none (always, on the robot).
/// AutonSelector::runSelected() calls it, so a program with a selector needs
/// nothing more. One without calls it where it would call its routine:
///
///     void autonomous() {
///         if (simulator::runRoute()) return;
///         myRoutine();
///     }
bool runRoute();

// ---- vexsim's benchmark ----------------------------------------------------

/// `vexsim bench` gives a robot program one task at a time: a point or a pose
/// to drive to, a heading to turn to, a distance, a path. This runs it with
/// FBLib's motion for it, from the start pose the benchmark gives, and returns
/// true. The setting `motion` picks another of the chassis's motions for the
/// task (`movePlanned` or `movePurePursuit` for a path, `moveArc` for a pose),
/// and the motion's parameters are settings too (max_speed, lead, b_bar, ...).
/// It returns false at once when the run isn't a benchmark: call it first in
/// autonomous().
///
///     void autonomous() {
///         if (simulator::runBenchmark(chassis)) return;
///         selector.runSelected();
///     }
bool runBenchmark(Chassis& chassis);

}  // namespace simulator
}  // namespace FBLIB
