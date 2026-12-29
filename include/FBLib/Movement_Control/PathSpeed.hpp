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

    /// Whether the robot is getting on though `remaining`, what the motion has
    /// left, doesn't shrink: it swings wide where its path sets off away from
    /// where it leads, turns to it first, or is on its way back from a shove.
    /// That is so while it gets somewhere (2 inches or 9 degrees in half a
    /// second), for three seconds at most, or as much longer as its top speed
    /// is under 60 in/s: MotionOutput::underway. Once a tick.
    bool underway(float remaining, const Pose& pose, float dt);

    /// Seconds since `remaining` last shrank
    float idle() const { return mSince; }

    /// `remaining` as the stall exit should hear it: in steps of a quarter
    /// inch. A robot that a wall holds and that creeps along it, by a tenth of
    /// an inch a second, isn't getting there.
    float told(float remaining);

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
    float mLeast{0.0f};             // the least there was left, inches
    float mSince{0.0f};             // seconds since then
    Pose mWas;                      // where the robot was when that was last looked at,
    float mLooked{0.0f};            // so many seconds ago,
    bool mMoves{false};             // and whether it had got anywhere by then
    float mTold{0.0f};              // the last there was told to be left, inches
};

}  // namespace FBLIB
