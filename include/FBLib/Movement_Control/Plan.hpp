#pragma once

#include <cmath>
#include <vector>

#include "FBLib/Movement_Control/Path.hpp"

namespace FBLIB {

// ============================================================================
// Plan — where a robot is to be, and how fast, at each moment of a motion
// ============================================================================
//
// What the planned motions (Planned.hpp) drive: a way to go (a smooth path, an
// arc, a line) timed as fast as the limits allow, with a state every 10 ms.
// Each side's wheels keep under a speed, the robot speeds up and slows down no
// harder than it may and slows for its bends, and with a model of the drive
// (DriveModel, Motion.hpp) the plan asks for no more volts than there are:
// `maxVolts` in all, and `maxDrop` of them over the motors' back EMF, which
// are the ones that drive their current.
//
// It is vexsim's planner (vexsim/bridge/cpp/motions/include/vexsim/
// trajectory.hpp, and trajectory.py step for step), so the plan that vexsim's
// autonomous maker draws is the one the robot drives. A test holds the two
// together. Math only, in inches, seconds and radians counter-clockwise from
// +X; double precision, since a plan adds up hundreds of small steps.
// ============================================================================

/// A moment of a plan
struct PlanState {
    double t{0.0};        // seconds since it starts
    double s{0.0};        // inches along its way
    double x{0.0};        // where the robot is
    double y{0.0};
    double heading{0.0};  // the way it faces (it doesn't jump at +-pi)
    double v{0.0};        // inches/second forwards, negative backwards
    double omega{0.0};    // radians/second
    double a{0.0};        // how fast the two change
    double alpha{0.0};
};

/// Every state is as long after the one before, but for the last
using MotionPlan = std::vector<PlanState>;

/// What a plan keeps to
struct PlanLimits {
    double speed{60.0};            // inches/second, the robot's middle
    double wheelSpeed{60.0};       // ... and either side's wheels, which go faster in a bend
    double maxAccel{120.0};        // in/s², speeding up and slowing down
    double maxLateralAccel{20.0};  // in/s² sideways in a bend: speed² x curvature
    double maxJerk{0.0};           // in/s³, how fast the acceleration may change (planStraight()
                                   // alone; 0 = at once)
    double trackWidth{12.0};       // inches
    double startSpeed{0.0};        // inches/second as it starts and ends, whichever way it drives
    double endSpeed{0.0};
    double maxVolts{10.5};         // the most a side gets
    double maxDrop{5.0};           // ... and over its motors' back EMF
    double kS{0.0};                // the drive model (Motion.hpp)
    double kV{0.0};
    double kA{0.0};
    double kT{0.0};
};

/// A smooth path from (x, y), facing `heading`, through `points`, as
/// curveThrough() has it: it sets off the way the robot faces (backwards: the
/// way its back does), and ends with the robot facing `endHeading` (NaN: the
/// way the last stretch goes). A plan of one state is a place to be: the last
/// point, where it is as good as there already. None at all: `maxVolts` leaves
/// nothing to drive with.
MotionPlan planThrough(double x, double y, double heading, const std::vector<Pose>& points, bool forwards,
                       double endHeading, bool smooth, const PlanLimits& limits);

/// An arc of `radius` inches that turns the robot `turn` radians
/// (counter-clockwise positive), driven either way
MotionPlan planArc(double x, double y, double heading, double radius, double turn, bool forwards,
                   const PlanLimits& limits);

/// `distance` inches straight ahead, or back
MotionPlan planStraight(double x, double y, double heading, double distance, bool forwards,
                        const PlanLimits& limits);

/// Where a plan has the robot `time` seconds in: its first state before it, its last after it
PlanState planAt(const MotionPlan& plan, double time);

/// How much of the scrub a robot turning at `omega` rad/s meets (-1 to 1): all
/// of it but in the gentlest of turns
inline double scrubShare(double omega) {
    return std::tanh(omega / 0.15);
}

// ============================================================================
// The regulator for a plan (LTV)
// ============================================================================
//
// How the robot's speed and turning answer its error from the plan, worked out
// for each moment of it: a finite-horizon discrete LQR on the unicycle's error
// in the robot's frame. A plan's speed decides how much a turn does against an
// error to the side, and so does how much of the plan is left. No solver: one
// pass over the plan as it starts, and another where the robot turns out to
// slide otherwise than it was thought to (some milliseconds on a Brain for a
// long path, by estimate).
// ============================================================================

/// Metres and radians, as the costs are weighed in them
struct PlanGain {
    double vx{0.0}, vy{0.0}, vh{0.0};  // speed for an error ahead, to the left and in heading
    double wx{0.0}, wy{0.0}, wh{0.0};  // turning for them
    double v{0.0}, w{0.0};             // and what the slide still to come asks for, with no error yet
};

/// The gains at each state of a plan, for a robot that slides as it turns: in
/// a hard bend it turns about a point `pivot` inches ahead of its tracking
/// centre, which goes sideways, outwards, by that much for each radian. The
/// regulator knows (its own steering slides the robot too), and gets ready for
/// the slide the plan brings. A bend is hard from `hardest` in/s² sideways.
std::vector<PlanGain> planGains(const MotionPlan& plan, double pivot, double hardest);

/// The same regulator for a straight line that never ends, at `speed` in/s
PlanGain straightGain(double speed);

}  // namespace FBLIB
