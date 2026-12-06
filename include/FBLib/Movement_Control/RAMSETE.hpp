#pragma once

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
// Parameter structs
// ============================================================================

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
    float maxAccel{100.0f};            // in/s², used when useVelocityProfile (a 450 rpm
                                       // drive manages 150+; lower it if wheels slip)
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
// Within lookaheadDist of the end (or once past it) the motion stops
// tracking and settles on the final pose, then ends like any other motion
// (see ExitConditions). If the end point is off to the side of the heading
// by more than targetTolerance (e.g. a localization fix moved the pose late
// in the path), it first turns in place to face the point (or to back onto
// it, once past it) and drives there; then it drives what is left along its
// heading and turns to the final theta, aiming again whenever it is out of
// tolerance to the side. With minSpeed > 0 it is chained instead and ends
// on reaching or passing the end, without stopping.
// ============================================================================

class RamseteMotion : public Motion {
public:
    RamseteMotion(const std::vector<Pose>& path, const RAMSETEParams& params);

    void start(const Pose& pose, const MotionContext& ctx) override;
    MotionOutput update(const Pose& pose, float dt, const MotionContext& ctx) override;
    MotionGoal goal() const override;

private:
    /// Arc length from path[0] to the robot's projection near path[mClosest].
    float progressAlongPath(const Pose& pose) const;

    /// The settle on the final pose (see above)
    enum class SettlePhase {
        Aim,    // turning in place to face the end point
        Drive,  // driving to it, holding the heading it was aimed with
        Turn    // driving what's left along the heading, turning to the final theta
    };
    MotionOutput settle(const Pose& pose, float dt, const MotionContext& ctx, float distToEnd,
                        float endHeadingError);
    void startAim(float along, const MotionContext& ctx);

    std::vector<Pose> mPath;
    RAMSETEParams mParams;
    std::vector<float> mCumLen;   // arc length from path[0] to path[i]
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
};

}  // namespace FBLIB
