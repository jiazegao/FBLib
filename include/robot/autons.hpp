#pragma once

// ============================================================================
// Autonomous routines and their localization helpers
// ============================================================================

#include <vector>

#include "FBLib/FB_API.hpp"

namespace robot {

/// Give MCL and RCL the season's field (config.hpp's fieldObstacles): MCL its
/// map, RCL the elements that block wall readings. Call once from
/// initialize().
void initLocalization();

/// Route start: set the starting pose, give MCL and RCL the route's
/// `exclusions` (leftAutonObstacles or rightAutonObstacles from config.hpp:
/// beams crossing them are ignored; nullptr for none), correct one
/// coordinate from the wall `wallSensor` faces (a DistanceSlot, or -1 for
/// none; see Chassis::resetFromSensor), then start MCL, logging to the SD
/// card if LOG_MCL says so and a card is in. In a preview only the pose is
/// set.
void startLocalization(const FBLIB::Pose& start,
                       const std::vector<FBLIB::MclTracking::LineObstacle>* exclusions,
                       int wallSensor);

/// For a route made in vexsim's autonomous maker, whose steps can only call
/// functions that take plain values: startLocalization() from the pose the
/// chassis already has (the route sets its start first), with one of the
/// routes' sets of exclusion lines, and the wall sensor to correct from (a
/// DistanceSlot, or -1 for none).
enum class RouteLines { NONE, LEFT, RIGHT };
void startLocalizationHere(RouteLines lines = RouteLines::NONE, int wallSensor = -1);

/// Call at the start of autonomous(), before the route: the autonomous clock,
/// brakes on hold, the lift holding its target, the claw's starting position,
/// the field's movable elements back where they start (and no exclusion
/// lines), and the win-point safety (backing off a wall the robot may be
/// touching at 14.7 s).
void startAutonomous();

/// Tell MCL, RCL and the simulated field what has changed on the field: an
/// alliance base (0-3, see ALLIANCE_BASE_GROUP) blocks the beams once
/// something is scored on it, and a pin or cup (0-11, see PIN_GROUP) no
/// longer does once taken. (1239E's MclMain.setAllianceBaseScored() and
/// setPinAndCupDisability().) Other indices are ignored, and so is a call in
/// a path preview.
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
