#pragma once

// ============================================================================
// Driver control (1239E's six-bar button map)
// ============================================================================
//
// Sticks: tank drive (left Y = left side, right Y = right side).
//   R1 / R2   hold: lift up / down by hand; on release the lift holds that
//             height. Either one stops a lift reset in progress.
//   UP        lift to the toggle height (TOGGLE_STACK)
//   UP + X    emergency: re-home the claw and reset the lift to the bottom
//   DOWN      toggle the wedge
//   L2        hold: pick up — lift reset (once per press), claw closed, both
//             intakes in; on release the claw rollers keep pulling at 50 rpm
//   L1        hold: claw open, rollers out
//   B         hold: claw open, front intake out, rollers stopped
//   RIGHT     hold: claw open, front intake in, rollers in at 50 rpm
//   Y         hold: claw wide open
// ============================================================================

namespace robot {

/// Call once at the start of opcontrol(). Stops whatever autonomous left
/// running (a motion would lock out the sticks), re-homes the claw and
/// resets the lift to the bottom.
void startDriverControl();

/// One step of driver control. Call every 20 ms from opcontrol().
void driverControlStep();

}  // namespace robot
