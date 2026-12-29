#include "FBLib/Movement_Control/MoveToPoint.hpp"

#include <algorithm>
#include <cmath>

#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// MoveDistanceMotion
// ============================================================================

MoveDistanceMotion::MoveDistanceMotion(float distance, const MoveDistanceParams& params)
    : mDistance(distance), mParams(params) {}

void MoveDistanceMotion::start(const Pose& pose, const MotionContext& ctx) {
    (void)ctx;
    // Fix the target ONCE. Re-anchoring it to the live pose every tick keeps
    // the error pinned at the requested distance and the motion never ends.
    float travel = mDistance * (mParams.forwards ? 1.0f : -1.0f);
    mTravelSign = (travel >= 0.0f) ? 1.0f : -1.0f;
    mHeading = pose.theta;
    mTargetX = pose.x + travel * std::cos(mHeading);
    mTargetY = pose.y + travel * std::sin(mHeading);
}

MotionGoal MoveDistanceMotion::goal() const {
    MotionGoal goal;
    goal.name = "moveDistance";
    goal.x = mTargetX;
    goal.y = mTargetY;
    goal.tolerance = std::max(mParams.targetTolerance, mParams.earlyExitRange);
    return goal;
}

MotionOutput MoveDistanceMotion::update(const Pose& pose, float dt, const MotionContext& ctx) {
    // Signed distance still to go along the held heading (+ = ahead of the robot)
    float remaining = (mTargetX - pose.x) * std::cos(mHeading) +
                      (mTargetY - pose.y) * std::sin(mHeading);

    float lateral = clamp(ctx.lateralPID.update(remaining, dt), -mParams.maxSpeed, mParams.maxSpeed);
    lateral = applyMinSpeed(mSlew(lateral, mParams.slew, dt, ctx), mParams.minSpeed, mTravelSign);
    float angular = clamp(ctx.angularPID.update(angleDiffRad(pose.theta, mHeading), dt),
                          -mParams.maxSpeed, mParams.maxSpeed);

    MotionOutput out = mixDrive(lateral, angular, mParams.maxSpeed);
    // The request is a distance along the start heading, so that's what is
    // measured: sideways drift isn't an error here.
    const float error = std::fabs(remaining);
    out.remaining = error;
    out.distanceError = error;
    out.proximity = proximityOf(error, mParams.targetTolerance, ctx.nearFactor);

    if (mParams.earlyExitRange > 0.0f && error < mParams.earlyExitRange) {
        out.done = true;
        out.exit = MotionExit::EarlyExit;
    } else if (mParams.minSpeed > 0.0f &&
               (out.proximity == Proximity::InTolerance || remaining * mTravelSign < 0.0f)) {
        // With a minimum speed the robot can't stop on the target: hand over
        // to the next motion once it gets there or drives past it.
        out.done = true;
        out.exit = MotionExit::Passed;
    }
    return out;
}

// ============================================================================
// MoveToPointMotion
// ============================================================================

MoveToPointMotion::MoveToPointMotion(float x, float y, const MoveToPointParams& params)
    : mTargetX(x), mTargetY(y), mParams(params) {}

MotionGoal MoveToPointMotion::goal() const {
    MotionGoal goal;
    goal.name = "moveToPoint";
    goal.x = mTargetX;
    goal.y = mTargetY;
    goal.tolerance = std::max(mParams.targetTolerance, mParams.earlyExitRange);
    return goal;
}

namespace {
/// Inside MOTION_CLOSE_RANGE the heading is only locked once the robot points
/// within this of the target; until then it turns in place toward it.
constexpr float AIM_TOLERANCE = 10.0f * DEG_TO_RAD;
/// It turns to a target further off its heading than this before all else
constexpr float FACES_AWAY = 30.0f * DEG_TO_RAD;
}  // namespace

MotionOutput MoveToPointMotion::update(const Pose& pose, float dt, const MotionContext& ctx) {
    float dx = mTargetX - pose.x;
    float dy = mTargetY - pose.y;
    float dist = std::sqrt(dx * dx + dy * dy);
    float bearing = std::atan2(dy, dx);

    // Driving backwards, the robot's "front" is its back.
    float travelHeading = mParams.forwards ? pose.theta : wrapRad(pose.theta + PI);
    float angularError = angleDiffRad(travelHeading, bearing);
    // Signed projection onto the robot's forward axis: negative once the
    // target is behind the robot, so an overshoot backs up.
    float lateralError = dist * std::cos(angleDiffRad(pose.theta, bearing));

    bool close = dist < MOTION_CLOSE_RANGE;
    if (!mLocked && close && std::fabs(angularError) < AIM_TOLERANCE) {
        mLocked = true;
        mLockedHeading = pose.theta;
        ctx.angularPID.reset();  // new error source: no derivative jump from the old one
    }

    float lateral = clamp(ctx.lateralPID.update(lateralError, dt), -mParams.maxSpeed, mParams.maxSpeed);
    float turn;  // what the angular PID asks for
    if (mLocked) {
        // Stop steering at the point (see MOTION_CLOSE_RANGE); just hold the
        // heading it was aimed with, so a bump doesn't send it off sideways.
        turn = ctx.angularPID.update(angleDiffRad(pose.theta, mLockedHeading), dt);
    } else {
        turn = ctx.angularPID.update(angularError, dt);
        if (close) {
            // Close but not aimed (e.g. started a few inches beside the target):
            // turn in place first. Rotating doesn't move the bearing, so this is
            // stable; driving while steering this close to the point is not.
            lateral = 0.0f;
        } else if (mParams.forwards) {
            lateral = std::max(lateral, 0.0f);  // turn toward a target behind instead of reversing
        } else {
            lateral = std::min(lateral, 0.0f);
        }
        const float most = steeringSpeed(bendLimit(mParams.maxLateralAccel, ctx), dist, angularError, ctx);
        lateral = mHold.within(lateral, most, 0.5f, dt, ctx);
    }
    lateral = applyMinSpeed(mSlew(lateral, mParams.slew, dt, ctx), mParams.minSpeed, mParams.forwards ? 1.0f : -1.0f);

    const float angular = clamp(turn, -mParams.maxSpeed, mParams.maxSpeed);
    // Facing well away from the target, it gets nowhere before it has turned,
    // however little maxSpeed leaves of that (see the header)
    if (close || std::fabs(angularError) < AIM_TOLERANCE) {
        mTurning = false;
    } else if (std::fabs(angularError) > FACES_AWAY) {
        mTurning = true;
    }
    MotionOutput out = mTurning ? mHold.mix(lateral, angular, turn, mParams.maxSpeed, dt, ctx)
                                : mixDrive(lateral, angular, mParams.maxSpeed);
    // Remaining wheel travel: distance plus the turn still needed
    out.remaining = (mLocked ? std::fabs(lateralError) : dist) +
                    (mLocked ? 0.0f : std::fabs(angularError) * ctx.trackWidth * 0.5f);
    // Arrival is judged on the true distance. Once locked the controller only
    // drives along its heading, so a robot that locked a little to one side
    // ends Stopped with that miss as its error instead of reporting success.
    out.distanceError = dist;
    out.proximity = proximityOf(dist, mParams.targetTolerance, ctx.nearFactor);

    float travelSign = mParams.forwards ? 1.0f : -1.0f;
    if (mParams.earlyExitRange > 0.0f && dist < mParams.earlyExitRange) {
        out.done = true;
        out.exit = MotionExit::EarlyExit;
    } else if (mParams.minSpeed > 0.0f && (out.proximity == Proximity::InTolerance ||
                                           (mLocked && lateralError * travelSign < 0.0f))) {
        // With a minimum speed the robot can't stop on the target: hand over
        // once it gets there or drives past it.
        out.done = true;
        out.exit = MotionExit::Passed;
    }
    return out;
}

}  // namespace FBLIB
