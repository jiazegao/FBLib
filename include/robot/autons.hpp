#pragma once

// ============================================================================
// Autonomous routines and their localization helpers
// ============================================================================

#include <vector>

#include "FBLib/FB_API.hpp"

namespace robot {

/// Give MCL the season's field map and RCL the goal bases and loaders that
/// block wall readings. Call once from initialize().
void initLocalization();

/// Route start: set the starting pose, correct one coordinate from the wall
/// `wallSensor` faces (a DistanceSlot, or -1 for none; see
/// Chassis::resetFromSensor), then start MCL with `mclObstacles`
/// (leftAutonObstacles or rightAutonObstacles from config.hpp: beams crossing
/// them are ignored), logging to the SD card if LOG_MCL says so and a card
/// is in. In a preview only the pose is set.
void startLocalization(const FBLIB::Pose& start,
                       const std::vector<FBLIB::MclTracking::LineObstacle>* mclObstacles,
                       int wallSensor);

/// Call at the start of autonomous(), before the route: the autonomous clock,
/// brakes on hold, the lift holding its target, the claw's starting position,
/// the field's movable elements back where they start, and the win-point
/// safety (backing off a wall the robot may be touching at 14.7 s).
void startAutonomous();

/// Tell MCL what has changed on the field: an alliance base (0-3, see
/// ALLIANCE_BASE_GROUP) blocks the beams once something is scored on it,
/// and a pin or cup (0-11, see PIN_GROUP) no longer does once taken
void setAllianceBaseScored(int index, bool scored);
void setPinTaken(int index, bool taken);

// ---- Routes (1239E's six-bar code as of 12/5/26) ----

/// Left side, from leftStart: pins on the alliance base at (47, 23.5),
/// then at (23.5, 47.5), and the last on the neutral base at (47.5, -23.5).
void left5pinAWP();
/// The left route mirrored across the diagonal, from rightStart: the last
/// pin goes on the neutral base at (-23.5, 47.5).
void right5pinAWP();

}  // namespace robot
