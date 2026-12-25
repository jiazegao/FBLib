#pragma once

#include <vector>

#include "FBLib/Movement_Control/Motion.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// PathSpeed — how far along a path the robot is, and how fast it drives there
// ============================================================================
//
// What the motions that follow a path of poses (RAMSETE, pure pursuit) have in
// common, whatever they steer by. Poses need meaningful theta (standard-math
// radians, the direction of travel), and the robot drives the path forwards:
// one that drives it backwards is given turned round (Motion.hpp).
//
// The place: the pose of the path closest to the robot, which only moves
// forward, searched within a window, so a path that passes near itself can't
// make the progress jump ahead or back.
//
// The start: the profile rises with the distance covered and with the time
// since the start, whichever asks for more. By distance alone a robot that
// its first command doesn't move (a tenth of the top speed is under many
// drives' static friction) would never be asked for more. A robot that is
// moving as the motion starts, as one that takes over from a chained motion
// is, goes on from the speed it has.
//
// Bends: the profile is no faster than maxLateralAccel allows sideways
// (speed^2 x curvature), and it slows down for a bend ahead of it. Without a
// limit, half of maxAccel: a drive that turns as it goes has less left to
// hold its speed with, and a robot that enters a bend faster than it can turn
// runs wide and slips, which its odometry then can't see.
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
// little), the forward command grows by `push` a second until it moves.
// ============================================================================

class PathSpeed {
public:
    struct Options {
        float maxSpeed{127.0f};       // motor units
        float minSpeed{0.0f};         // motor units: the least the profile starts and ends at, and
                                      // > 0 = it doesn't stop at the end
        float maxAccel{100.0f};       // in/s²; 0 = no profile
        float maxLateralAccel{0.0f};  // in/s² sideways: 0 = the robot's (ChassisConfig), or half of
                                      // maxAccel if it has none; negative = no limit
        float push{100.0f};           // motor units per second (see above); 0 = never
        float lag{0.0f};              // seconds the drive is late: it slows for a bend that much
                                      // earlier than the profile says
    };

    /// How fast to drive now
    struct Command {
        float speed{0.0f};   // in/s along the path, never 0
        float brake{0.0f};   // motor units: the most the forward command may be, for the stop
                             // (infinite for a motion that doesn't stop at the end)
        bool stops{false};   // it stops at the end
    };

    /// Drive `path` from where the robot is. The path is given again to
    /// place(): the motion keeps it.
    void start(const std::vector<Pose>& path, const Pose& pose, const Options& options, const MotionContext& ctx);

    /// Where the robot is along the path: searched up to `window` inches past
    /// where it was. Needs two poses. Returns progress().
    float place(const std::vector<Pose>& path, const Pose& pose, float window);

    int closest() const { return mClosest; }                    // the path's pose closest to the robot
    float progress() const { return mProgress; }                // inches along the path
    float total() const { return mTotalLen; }                   // the path's length, inches
    float left() const { return total() - progress(); }         // inches
    float lengthTo(int i) const { return mCumLen[i]; }          // inches from path[0] to path[i]
    /// The place `along` inches along the path (its x and y), from the robot's
    /// on: past the path's end, the end
    Pose at(const std::vector<Pose>& path, float along) const;

    float bendLimit() const { return mBendLimit; }              // in/s² sideways; 0 = no limit

    /// One control tick, once place() has run
    Command update(float dt, const MotionContext& ctx);

    /// What to add to the forward command, while the robot sits still short
    /// of the end (motor units, see above). Once a tick.
    float push(bool atRest, float dt);

private:
    /// Arc length from path[0] to the robot's projection near path[mClosest].
    float progressAlongPath(const std::vector<Pose>& path, const Pose& pose) const;

    /// The most the path's bends allow `progress` inches along it, in/s
    float bendSpeedAt(float progress) const;

    /// The push along the path
    struct Push {
        float output{0.0f};   // motor units
        float waited{0.0f};   // seconds the robot has been at rest
    };

    Options mOptions;
    std::vector<float> mCumLen;     // arc length from path[0] to path[i]
    std::vector<float> mBendSpeed;  // the most the bends allow at path[i], in/s (empty: no limit)
    float mBendLimit{0.0f};
    float mTotalLen{0.0f};
    float mCruise{0.0f};            // peak speed, in/s
    float mRisen{0.0f};             // the speed the profile's rise has reached by the clock, in/s
    float mProgress{0.0f};
    int mClosest{0};
    Push mPush;
};

// ============================================================================
// SpeedHold — the wheels held to the speeds a path is driven with
// ============================================================================
//
// What follows a path works in speeds, and a drive is told volts. The volts of
// a speed only get it on a drive without friction: a real one goes slower, and
// in a turn, where its wheels scrub sideways, it turns less than it is told. By
// how much is the robot's: on 1239E's six-bar as its logs show it, half as
// much in a slow bend, and it ran inches wide of its paths. So what the wheels
// lack, by the speeds the drive motors measure, is asked for on top. What each
// inch a second lacks counts for (`turning`), and with `scrub` it adds up
// until the robot turns as it should, however hard that is.
//
// Nothing is added in a preview, whose drive does what it is told, nor where
// the motors' speeds aren't known. All in motor units: a speed as a share of
// the drivetrain's top speed, 127 being that.
// ============================================================================

class SpeedHold {
public:
    /// `turning`: added for each unit a side lacks. `scrub`: and a second.
    SpeedHold(float turning, float scrub) : mTurning(turning), mScrub(scrub) {}

    /// What to add to a forward command for the robot to go `speed`: as much
    /// again as it lacks. Never less than 0: it doesn't brake.
    float forward(float speed, const MotionContext& ctx) const;

    /// What to add to a turning command for each side's wheels to go `speed`
    /// faster (right) or slower (left) than the robot's middle. Once a tick.
    float turning(float speed, float dt, const MotionContext& ctx);

    void reset() { mAdded = 0.0f; }

private:
    float mTurning;
    float mScrub;
    float mAdded{0.0f};  // against the scrub, so far
};

}  // namespace FBLIB
