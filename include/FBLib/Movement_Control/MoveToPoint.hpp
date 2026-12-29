#pragma once

#include "FBLib/Movement_Control/Motion.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// Parameter structs
// ============================================================================

struct MoveDistanceParams {
    bool forwards{true};            // false drives the distance backwards
    float maxSpeed{127.0f};
    float minSpeed{0.0f};           // > 0: never slow below this; ends on reaching or passing
                                    // the target without stopping (chaining)
    float targetTolerance{1.0f};    // inches
    float earlyExitRange{0.0f};     // end as soon as within this range, without stopping (0 = off)
    float slew{0.0f};               // motor units per second its command may grow by. 0 = the
                                    // robot's (ChassisConfig), negative = no limit
};

struct MoveToPointParams {
    bool forwards{true};            // false approaches the point driving backwards
    float maxSpeed{127.0f};
    float minSpeed{0.0f};           // > 0: never slow below this; ends on reaching or passing
                                    // the target without stopping (chaining)
    float targetTolerance{1.0f};    // inches
    float earlyExitRange{0.0f};     // end as soon as within this range, without stopping (0 = off)
    float lead{0.0f};               // no effect: a point has no final heading to curve into.
                                    // Use moveBoomerang() for a curved approach.
    float maxLateralAccel{0.0f};    // in/s² sideways while it curves to the point: it slows down
                                    // for that. 0 = the robot's (ChassisConfig), negative = no limit
    float slew{0.0f};               // motor units per second its command may grow by (likewise)
};

// ============================================================================
// MoveDistanceMotion — drive a signed distance, holding the start heading
// ============================================================================
//
// The target is fixed once at start(): `distance` inches along the heading
// the robot has at that moment (negative distance, or forwards=false, drives
// backwards). Progress is measured as the signed projection onto that
// heading, so the robot never turns around to chase the target point.
// ============================================================================

class MoveDistanceMotion : public Motion {
public:
    MoveDistanceMotion(float distance, const MoveDistanceParams& params);

    void start(const Pose& pose, const MotionContext& ctx) override;
    MotionOutput update(const Pose& pose, float dt, const MotionContext& ctx) override;
    MotionGoal goal() const override;

private:
    float mDistance;
    MoveDistanceParams mParams;
    float mHeading{0.0f};     // heading held for the whole motion (rad)
    float mTargetX{0.0f};
    float mTargetY{0.0f};
    float mTravelSign{1.0f};  // +1 driving forwards, -1 backwards
    Slew mSlew;
};

// ============================================================================
// MoveToPointMotion — drive to a field coordinate
// ============================================================================
//
// Steers at the target while far away and drives on the signed projection
// of the error (negative when the target is behind). Inside
// MOTION_CLOSE_RANGE it first turns in place until it is aimed at the
// target, then stops steering and drives straight, holding that heading, so
// overshooting backs the robot up instead of spinning it around the point.
// Arrival is judged on the true distance to the point.
//
// Under a low maxSpeed a target well off to the side needs a turn that maxSpeed
// alone may not leave it (SpeedHold::mix()): it gets that from 30 degrees off
// until it is aimed within 10. Not for less, nor close in: there it drives as
// it always has, since routines have their timeouts, and their short second
// approaches onto a goal, tuned to that.
// ============================================================================

class MoveToPointMotion : public Motion {
public:
    MoveToPointMotion(float x, float y, const MoveToPointParams& params);

    MotionOutput update(const Pose& pose, float dt, const MotionContext& ctx) override;
    MotionGoal goal() const override;

private:
    float mTargetX;
    float mTargetY;
    MoveToPointParams mParams;
    bool mLocked{false};         // aimed at the target inside MOTION_CLOSE_RANGE: heading held
    float mLockedHeading{0.0f};  // the heading held once locked (rad)
    bool mTurning{false};        // it faces well away from the target: turning to it
    SpeedHold mHold;             // on its way round to the point: at the bend limit, and to turn at all
    Slew mSlew;
};

}  // namespace FBLIB
