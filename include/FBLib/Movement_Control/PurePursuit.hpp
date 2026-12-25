#pragma once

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

struct PurePursuitParams {
    bool forwards{true};            // false drives the path backwards
    float lookahead{8.0f};          // inches ahead along the path that it steers at: a short one
                                    // keeps closer to the path, a long one cuts corners
    float maxSpeed{127.0f};
    float minSpeed{0.0f};           // > 0: never slow below this; ends on reaching or passing
                                    // the end without stopping (chaining)
    float maxAccel{100.0f};         // in/s²: how fast its speed rises and falls along the path
    float maxLateralAccel{0.0f};    // in/s² sideways in a bend. 0 = the robot's (ChassisConfig),
                                    // or half of maxAccel if it has none; negative = no limit
    float targetTolerance{1.0f};    // inches
    float headingTolerance{2.0f};   // VEX degrees
    float earlyExitRange{0.0f};     // end this many inches of path before its end, without
                                    // stopping (0 = off)
};

// ============================================================================
// PurePursuitMotion — steering at a point a little ahead on the path
// ============================================================================
//
// Every tick it steers at the point of the path `lookahead` inches of path
// ahead of the robot, on the arc that leaves along its heading and passes
// that point. How far along the path the robot is only ever grows, so a path
// that passes near itself doesn't confuse it.
//
// The steering is each side's wheel speed for that arc, not the angular PID,
// which turns the robot to face the point long before it gets there and so
// cuts the corner. But told those speeds as voltages a robot turns less than
// it should, since its wheels scrub sideways in a turn, and it runs wide. So
// the difference between the two sides is held to what the arc needs, by the
// speeds the drive motors measure. (On the simulated six-bar that halves how
// far it strays from the path, from 1.1 to 0.6 in, and saves half a second.)
//
// The speed is the path's (PathSpeed.hpp): it rises and falls by maxAccel,
// slows for a bend ahead by maxLateralAccel, and for the end as every other
// motion does, with the lateral PID. The bend it steers itself, back onto the
// path after a shove say, is kept to maxLateralAccel too: a robot that is too
// fast for it slows down first and turns then. It would slide otherwise, and
// its odometry doesn't see that.
//
// The end: over the last stretch the lookahead shortens to half of the path
// left, so that the robot is on the path there and faces the way it goes, not
// just heading for the end from the side. In the last inches the point runs on
// straight past the end. Within two inches of it PoseSettle takes over
// (Settle.hpp) and the motion ends like any other (ExitConditions), or, with
// minSpeed > 0, on reaching or passing the end.
// ============================================================================

class PurePursuitMotion : public Motion {
public:
    /// Through `points`, along the path pathThrough() makes from the pose the
    /// robot has when the motion starts
    PurePursuitMotion(const std::vector<Pose>& points, const PathParams& path, const PurePursuitParams& params);

    void start(const Pose& pose, const MotionContext& ctx) override;
    MotionOutput update(const Pose& pose, float dt, const MotionContext& ctx) override;
    MotionGoal goal() const override;

private:
    /// Both for a robot that drives the path forwards: one that drives it
    /// backwards is given to them turned round (Motion.hpp)
    void plan(const Pose& pose, const MotionContext& ctx);
    MotionOutput pursue(const Pose& pose, float dt, const MotionContext& ctx);

    /// The point to steer at
    Pose aim() const;

    /// The wheel travel left, for the stall exit: the path's, the way back to
    /// it, and `turn`, to face the point. Shoved off the path (or back along
    /// it) the robot has more to do than before, and shouldn't end Stalled on
    /// its way back: it counts afresh, a few times at most.
    void report(MotionOutput& out, const Pose& pose, float turn);

    std::vector<Pose> mPoints;
    PathParams mPathParams;
    PurePursuitParams mParams;
    std::vector<Pose> mPath;
    PathSpeed mSpeed;             // where it is along the path, and how fast it drives there
    float mDriven{0.0f};          // the last forward command, motor units
    float mLeast{0.0f};           // the least travel left since it last counted afresh, inches
    int mShoves{0};               // how often it did
    bool mSettling{false};        // reached the end: settling on the final pose
    PoseSettle mSettle;
};

}  // namespace FBLIB
