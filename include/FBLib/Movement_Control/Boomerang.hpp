#pragma once

#include "FBLib/Movement_Control/Motion.hpp"
#include "FBLib/Movement_Control/Settle.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// Parameter structs
// ============================================================================

struct BoomerangParams {
    bool forwards{true};            // false approaches the pose driving backwards
    float maxSpeed{127.0f};
    float minSpeed{0.0f};           // > 0: never slow below this; ends on reaching or passing
                                    // the target without stopping (chaining)
    float targetTolerance{1.0f};    // inches
    float headingTolerance{2.0f};   // VEX degrees
    float lead{0.5f};               // carrot offset as a fraction of the distance to the target
    float leadDecay{0.0f};          // fraction of the carrot offset dropped while far from the target
                                    // (0 = constant lead; larger values straighten the approach
                                    // early but leave less room to line up with the final heading)
    float maxLateralAccel{0.0f};    // in/s² sideways while it curves: it slows down for that.
                                    // 0 = the robot's (ChassisConfig), negative = no limit
    float earlyExitRange{0.0f};     // end as soon as within this range, without stopping (0 = off)
    float slew{0.0f};               // motor units per second its command may grow by. 0 = the
                                    // robot's (ChassisConfig), negative = no limit
};

// ============================================================================
// BoomerangMotion — curved approach to a pose
// ============================================================================
//
// Chases a "carrot" point placed behind the target along its final heading
// (in front of it when driving backwards), which bends the path so the
// robot arrives facing the requested direction. Between 12" and
// MOTION_CLOSE_RANGE the steering blends from the carrot to the final
// heading; inside it the robot only holds the final heading and drives on
// the signed distance, so it cannot orbit the target. Arrival needs both the
// true distance and the heading in tolerance. A robot that has come to rest
// beside the target turns to it, drives there and turns back (PoseSettle,
// Settle.hpp), unless it is chained (minSpeed > 0).
//
// So near, a robot that would have to turn well round to arrive as it should
// has no curve left to drive: the carrot is behind it, or the way to it and the
// final heading are opposite ways. It goes straight to the target from there
// and turns on it. A chained one goes on to the target, and past it, facing
// another way than it was asked to.
// ============================================================================

class BoomerangMotion : public Motion {
public:
    /// @param thetaRad  final heading, standard-math radians
    BoomerangMotion(float x, float y, float thetaRad, const BoomerangParams& params);

    MotionOutput update(const Pose& pose, float dt, const MotionContext& ctx) override;
    MotionGoal goal() const override;

private:
    void settle(const MotionContext& ctx, bool there);

    float mTargetX;
    float mTargetY;
    float mTargetTheta;
    BoomerangParams mParams;
    bool mClose{false};
    bool mPast{false};   // chained: it is past the carrot, and goes for the target itself
    bool mFaced{false};  // ... which it has faced since
    PoseSettle mSettle;  // once it is close
    SpeedHold mHold;     // on its curve: at the bend limit, and to turn at all
    Slew mSlew;
};

}  // namespace FBLIB
