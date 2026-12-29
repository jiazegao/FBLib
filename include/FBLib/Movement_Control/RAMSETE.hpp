#pragma once

#include <limits>
#include <vector>

#include "FBLib/Movement_Control/Motion.hpp"
#include "FBLib/Movement_Control/Path.hpp"
#include "FBLib/Movement_Control/PathSpeed.hpp"
#include "FBLib/Movement_Control/Settle.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// Parameter structs
// ============================================================================

/// Defined where RAMSETEParams has approachDist, for code that also builds
/// with an FBLib from before it had it
#define FBLIB_RAMSETE_APPROACH 1

struct RAMSETEParams {
    // How hard the robot steers back onto the path. The gain on a sideways
    // error is b = bBar / trackWidth^2 (rad^2/in^2), so bBar is dimensionless
    // and the same value suits any robot. bBar 2 with zeta 0.7 is the usual
    // starting point (Road Runner's defaults).
    float bBar{2.0f};    // aggressiveness, > 0 (higher = tighter tracking)
    float b{0.0f};       // deprecated: the old meter-based gain (rad^2/m^2, as in
                         // WPILib); > 0 is used instead of bBar. Its old default
                         // of 2 is bBar 0.14 on a 10.4" track: far too soft.
    float zeta{0.7f};    // damping ratio, 0 < zeta < 1
    float maxSpeed{127.0f};            // peak output, motor units (0–127)
    float minSpeed{0.0f};              // floor on the profiled speed, motor units (path entry/exit speed)
    float targetTolerance{1.0f};       // inches
    float headingTolerance{2.0f};      // VEX degrees
    float lookaheadDist{2.0f};         // reference point this far ahead along the path (inches);
                                       // long lookaheads cut corners and override the speed profile
    bool useVelocityProfile{true};     // profile v_d for accel/decel along path
    float maxAccel{100.0f};            // in/s², used when useVelocityProfile: how fast the
                                       // speed rises and falls along the path (a 450 rpm drive
                                       // manages 150+ in a straight line; lower it if wheels
                                       // slip)
    float settlePush{100.0f};          // motor units per second: how fast the output grows
                                       // while the robot is at rest short of where it should
                                       // be, in the settle (PoseSettle) or on the path (PathSpeed);
                                       // 0 = never
    float approachDist{12.0f};         // inches: the last stretch of the path, steered with the
                                       // angular PID at the path ahead (see below). A path
                                       // shorter than it is steered that way from its start;
                                       // 0 = RAMSETE's steering to the end
    float maxLateralAccel{0.0f};       // in/s² sideways, used when useVelocityProfile: how fast
                                       // a bend is taken (lower it if the robot runs wide in
                                       // bends). 0 = the robot's (ChassisConfig), or half of
                                       // maxAccel if it has none; negative = no limit
    bool forwards{true};               // false drives the path backwards
    float earlyExitRange{0.0f};        // end this many inches of path before its end, without
                                       // stopping (0 = off)
};

// ============================================================================
// RamseteMotion — nonlinear SE(2) trajectory tracking along a pose path
// ============================================================================
//
// Path poses need meaningful theta (standard-math radians, the direction of
// travel: driven backwards, the robot faces the other way). The reference is
// the path point `lookaheadDist` inches of arc length ahead of the robot's
// progress, which only ever moves forward; the speed comes from a profile
// along the path (maxSpeed, maxAccel), slowed for the bends and for the end
// (PathSpeed.hpp).
//
// A path sets off the way the robot faces, so one to a point behind it begins
// with a loop or a hook, tighter than any robot can drive. The reference is
// round that bend before the robot is, and the law drives back and forth on the
// spot for it. So a robot that gets no further along its path, by the law and
// not because it is held, steers at the path a little ahead with the angular
// PID: it turns to it first and drives then, until it is on its way there and
// RAMSETE goes on. A path the law can follow never comes to that.
//
// The approach: over the last approachDist inches the robot steers with the
// angular PID at the point of the path a little ahead of it (twice
// lookaheadDist, or 0.3 s of travel if that is more), and at the end point
// itself once that point passes it. RAMSETE's corrections fade with the
// speed: slowing for the end, they come to less than it takes to turn a real
// drive at all, a sideways error is left where it was, and the robot arrives
// beside the end, which only a turn, a drive and a turn back can then put
// right. The angular PID is the gain the robot's turns are tuned with, at
// any speed. So the position comes first: the robot arrives on the end
// point, and what is left is a turn to the end heading. That turn starts as
// the settle does, lookaheadDist before the end, while the robot still
// rolls: the angular PID is not reset there, so its derivative answers the
// change of target with a short push that way. From rest a turn of a few
// degrees takes several times the output, and waits for settlePush. (No
// approach with minSpeed > 0, which hands over at speed, nor with no
// lateral gains.)
//
// Within lookaheadDist of the end (or once past it) the motion stops
// tracking and settles on the final pose (PoseSettle, Settle.hpp), then ends
// like any other motion (see ExitConditions). With minSpeed > 0 it is chained
// instead and ends on reaching or passing the end, without stopping.
// ============================================================================

class RamseteMotion : public Motion {
public:
    RamseteMotion(const std::vector<Pose>& path, const RAMSETEParams& params);

    /// Through `points`, along the path pathThrough() makes from the pose the
    /// robot has when the motion starts: wherever the motion before left it,
    /// facing whichever way (Chassis::moveThrough).
    RamseteMotion(const std::vector<Pose>& points, const PathParams& path, const RAMSETEParams& params);

    void start(const Pose& pose, const MotionContext& ctx) override;
    MotionOutput update(const Pose& pose, float dt, const MotionContext& ctx) override;
    MotionGoal goal() const override;

private:
    /// Both for a robot that drives the path forwards: one that drives it
    /// backwards is given to them turned round (Motion.hpp)
    void plan(const Pose& pose, const MotionContext& ctx);
    MotionOutput track(const Pose& pose, float dt, const MotionContext& ctx);

    void settle();  // on the path's last pose

    std::vector<Pose> mPath;
    RAMSETEParams mParams;
    bool mThrough{false};         // the path is made at the start, through mPoints
    bool mTurnsOnly{false};       // the robot is there already: only its end heading is left
    std::vector<Pose> mPoints;
    PathParams mPathParams;
    bool mHolds{false};           // it has a limit for its bends: its wheels are held to their speeds
    SpeedHold mHold{1.0f, 0.0f};  // (its law steers back what is still lacking)
    SpeedHold mTurn;              // to turn under a low maxSpeed
    PathSpeed mSpeed;             // where it is along the path, and how fast it drives there
    float mEndTangent{0.0f};      // direction of travel at the endpoint
    float mB{0.0f};               // gain b in rad^2/in^2
    bool mSettling{false};        // reached the end: settling on the final pose
    PoseSettle mSettle;
    bool mStuck{false};           // the law got no further: steered with the angular PID, too
    float mStuckAt{0.0f};         // inches along the path, where that was
    bool mApproaching{false};     // the last stretch: steered with the angular PID
};

}  // namespace FBLIB
