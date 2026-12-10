#pragma once

#include <limits>
#include <vector>

#include "FBLib/Movement_Control/Motion.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// RAMSETE utility functions
// ============================================================================

/// Find the closest point index on a path to a given pose
int closestPathIndex(const std::vector<Pose>& path, const Pose& pose);

/// Find the lookahead point index on a path (first point beyond lookaheadDist)
int lookaheadIndex(const std::vector<Pose>& path, const Pose& pose,
                   float lookaheadDist);

// ============================================================================
// A path through points
// ============================================================================

/// Defined where the library has pathThrough() and Chassis::moveThrough(),
/// for code that also builds with an FBLib from before it had them
#define FBLIB_MOVE_THROUGH 1

/// How pathThrough() shapes its path
struct PathParams {
    float endHeading{std::numeric_limits<float>::quiet_NaN()};  // VEX degrees: the heading the
                             // path ends at. NaN = the way its last stretch goes
    float spacing{0.5f};     // inches between the path's poses
};

/// A smooth path for moveRAMSETE from `start` through `points` (their x and
/// y; a point's theta isn't used). It sets off the way `start` faces, bends
/// through each point as a Catmull-Rom curve does, and ends the way its last
/// stretch goes or at params.endHeading. A pose about every params.spacing
/// inches, each with the direction of travel there. With no point to go to
/// (none, or all of them where it starts) it is `start` alone.
std::vector<Pose> pathThrough(const Pose& start, const std::vector<Pose>& points, const PathParams& params = {});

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
                                       // speed rises and falls along the path; a bend is
                                       // taken at half of it sideways (a 450 rpm drive
                                       // manages 150+ in a straight line; lower it if wheels
                                       // slip, or if the robot runs wide in bends)
    float settlePush{100.0f};          // motor units per second: how fast the output grows
                                       // while the robot is at rest short of where it should
                                       // be, in the settle or on the path (see below); 0 = never
    float approachDist{12.0f};         // inches: the last stretch of the path, steered with the
                                       // angular PID at the path ahead (see below). A path
                                       // shorter than it is steered that way from its start;
                                       // 0 = RAMSETE's steering to the end
};

// ============================================================================
// RamseteMotion — nonlinear SE(2) trajectory tracking along a pose path
// ============================================================================
//
// Path poses need meaningful theta (standard-math radians, the direction of
// travel). The reference is the path point `lookaheadDist` inches of arc
// length ahead of the robot's progress, which only ever moves forward; the
// speed comes from a profile along the path (maxSpeed, maxAccel).
//
// The start: the profile rises with the distance covered and with the time
// since the start, whichever asks for more. By distance alone a robot that
// its first command doesn't move (a tenth of the top speed is under many
// drives' static friction) would never be asked for more.
//
// Bends: the profile is no faster than a sideways acceleration of half of
// maxAccel allows (speed^2 x curvature), and it slows down for a bend ahead
// of it. Half: a drive that turns as it goes has less left to hold its speed
// with, and a robot that enters a bend faster than it can turn runs wide and
// slips, which its odometry then can't see.
//
// The stop: on the way to the end of the path the forward command is never
// more than the lateral PID's for the distance left, so the robot slows down
// as it does in every other motion, with the gains tuned for that. The
// profile's fall alone is a plan the drive follows late (it is commanded
// open-loop, and a drive lags its command by about a tenth of a second:
// 10 in/s at maxAccel 100), and with no profile nothing slowed it down
// before the end. (Not with minSpeed > 0, which doesn't stop, nor with no
// lateral gains.)
//
// Sitting still short of the end (its command there is under the drive's
// static friction: a low top speed's edge speed, a brake that asks for
// little), the forward command grows by settlePush a second until it moves.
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
// tracking and settles on the final pose, then ends like any other motion
// (see ExitConditions). It drives what is left along its heading and turns
// to the final theta. If, once it has come to rest, the end point is off to
// the side of the heading by more than targetTolerance (e.g. a localization
// fix moved the pose late in the path), it turns in place to face the point
// (or to back onto it, once past it), drives there, and turns to the final
// theta again. It only aims at rest, and only drives once that turn has come
// to rest: turning on the spot while still rolling swings the robot round
// the point instead of onto it, and driving off mid-turn takes the turn's
// damping away. With minSpeed > 0 it is chained instead and ends on reaching
// or passing the end, without stopping.
//
// The last inch and the last degrees: there a P output is smaller than the
// drive's static friction, and the robot would sit outside its tolerance
// until the motion ended Stopped. So while it is at rest there (as
// ExitConditions measures it, which a creep of a few degrees a second is
// too), the output on that axis grows by settlePush a second, whatever the
// gains are, until the robot moves; inside the tolerance, or across the
// target, it starts over. It gives up at half of maxSpeed (a robot that
// doesn't move then is held), and the motion ends Stopped or Stalled as
// before.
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
    /// Arc length from path[0] to the robot's projection near path[mClosest].
    float progressAlongPath(const Pose& pose) const;

    /// The most the path's bends allow `progress` inches along it, in/s
    float bendSpeedAt(float progress) const;

    /// The settle on the final pose (see above)
    enum class SettlePhase {
        Aim,    // turning in place to face the end point
        Drive,  // driving to it, holding the heading it was aimed with
        Turn    // driving what's left along the heading, turning to the final theta
    };
    MotionOutput settle(const Pose& pose, float dt, const MotionContext& ctx, float distToEnd,
                        float endHeadingError);
    void startAim(float along, const MotionContext& ctx);

    /// The push on one axis (see above)
    struct Push {
        float output{0.0f};   // motor units, >= 0: added toward the target
        float waited{0.0f};   // seconds the robot has been at rest, out of tolerance
        float sign{0.0f};     // which side of the target the error is on
    };
    float push(Push& state, float error, float tolerance, bool atRest, float dt);
    float trackPush(bool atRest, float dt);

    std::vector<Pose> mPath;
    RAMSETEParams mParams;
    bool mThrough{false};         // the path is made at the start, through mPoints
    std::vector<Pose> mPoints;
    PathParams mPathParams;
    std::vector<float> mCumLen;   // arc length from path[0] to path[i]
    std::vector<float> mBendSpeed;  // the most the bends allow at path[i], in/s (empty: no limit)
    float mTotalLen{0.0f};
    float mCruise{0.0f};          // peak speed, in/s
    float mEndTangent{0.0f};      // direction of travel at the endpoint
    float mB{0.0f};               // gain b in rad^2/in^2
    int mClosest{0};
    bool mSettling{false};        // reached the end: settling on the final pose
    SettlePhase mPhase{SettlePhase::Turn};
    bool mSettleBackwards{false}; // Aim/Drive: backing onto the end point
    float mSettleHeading{0.0f};   // Drive: the heading it was aimed with
    bool mRestartProgress{false}; // a settle phase began: tell Chassis (MotionOutput)
    float mRisen{0.0f};           // the speed the profile's rise has reached by the clock, in/s
    Push mTrackPush;              // the push along the path, while tracking
    bool mApproaching{false};     // the last stretch: steered with the angular PID
    Push mDrivePush;              // the settle's pushes along the heading
    Push mTurnPush;               //   and about it
};

}  // namespace FBLIB
