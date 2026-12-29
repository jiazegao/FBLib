#include "FBLib/Movement_Control/TurnToPoint.hpp"

#include <algorithm>
#include <cmath>

#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// TurnToPoint — rotational movement utilities
// ============================================================================

/// Resolve the signed angular error given a desired turn direction.
/// Positive = CCW, Negative = CW.
float resolveTurnError(float rawErrorRad, TurnDirection direction) {
    switch (direction) {
    case TurnDirection::CCW:
        if (rawErrorRad < 0.0f) rawErrorRad += TWO_PI;
        break;
    case TurnDirection::CW:
        if (rawErrorRad > 0.0f) rawErrorRad -= TWO_PI;
        break;
    case TurnDirection::SHORTEST:
    default:
        break;
    }
    return rawErrorRad;
}

/// Compute heading error to face a target point from current pose.
float headingToPoint(const Pose& current, float targetX, float targetY) {
    float desiredHeadingRad = bearingToPoint(current, targetX, targetY);
    return angleDiffRad(current.theta, desiredHeadingRad);
}

/// Compute heading error with an angular offset (positive = CCW).
float headingToPointOffset(const Pose& current, float targetX, float targetY,
                            float offsetDeg) {
    float desiredHeadingRad = bearingToPoint(current, targetX, targetY) + degToRad(offsetDeg);
    return angleDiffRad(current.theta, desiredHeadingRad);
}

/// Check if heading error is within tolerance.
bool headingWithinTolerance(float headingErrorRad, float toleranceRad) {
    return std::fabs(headingErrorRad) < toleranceRad;
}

// ============================================================================
// TurnDirectionResolver
// ============================================================================

float TurnDirectionResolver::resolve(float rawErrorRad) {
    mCrossed = false;
    if (mHasPrevious && ((rawErrorRad > 0.0f) != (mPreviousRaw > 0.0f))) {
        // The shortest-path error changes sign either when the robot passes
        // the target (small error) or the point opposite it (|error| ~ pi).
        // Either way the forced direction has done its job: from here the
        // shortest path IS the requested direction, or the robot overshot.
        mSettling = true;
        mCrossed = std::fabs(rawErrorRad) < HALF_PI;
    }
    mPreviousRaw = rawErrorRad;
    mHasPrevious = true;

    if (mDirection == TurnDirection::SHORTEST || mSettling) return rawErrorRad;
    return resolveTurnError(rawErrorRad, mDirection);
}

// ============================================================================
// Shared turn controller
// ============================================================================

namespace {

struct TurnCommand {
    float angular;  // CCW-positive command, limited to maxSpeed
    float asked;    // what the PID asked for
    float error;    // resolved heading error (rad)
};

TurnCommand computeTurn(float rawErrorRad, TurnDirectionResolver& resolver, float maxSpeed,
                        float minSpeed, float dt, const MotionContext& ctx) {
    TurnCommand cmd{};
    cmd.error = resolver.resolve(rawErrorRad);
    cmd.asked = ctx.angularPID.update(cmd.error, dt);
    cmd.angular = clamp(cmd.asked, -maxSpeed, maxSpeed);
    // Toward the target; on the tick it is crossed (the motion's last), keep
    // turning the way it was
    float toward = (cmd.error >= 0.0f) ? 1.0f : -1.0f;
    if (resolver.crossedTarget()) toward = -toward;
    cmd.angular = applyMinSpeed(cmd.angular, minSpeed, toward);
    return cmd;
}

/// Heading error, proximity and the exits that don't stop, shared by every turn.
void reportTurn(MotionOutput& out, const TurnCommand& cmd, const TurnDirectionResolver& resolver,
                float minSpeed, float toleranceDeg, float earlyExitDeg, const MotionContext& ctx) {
    const float errorDeg = std::fabs(radToDeg(cmd.error));
    out.headingError = errorDeg;
    out.proximity = proximityOf(errorDeg, toleranceDeg, ctx.nearFactor);
    if (earlyExitDeg > 0.0f && errorDeg < earlyExitDeg) {
        out.done = true;
        out.exit = MotionExit::EarlyExit;
        return;
    }
    // With a minimum speed the robot can't stop on the heading: hand over to
    // the next motion once it gets there or passes it.
    if (minSpeed > 0.0f && (out.proximity == Proximity::InTolerance || resolver.crossedTarget())) {
        out.done = true;
        out.exit = MotionExit::Passed;
    }
}

MotionOutput inPlaceTurn(const TurnCommand& cmd, float maxSpeed, SpeedHold& hold, float dt, const MotionContext& ctx) {
    MotionOutput out = hold.mix(0.0f, cmd.angular, cmd.asked, maxSpeed, dt, ctx);
    out.remaining = std::fabs(cmd.error) * ctx.trackWidth * 0.5f;  // wheel arc length
    return out;
}

/// One tick of a swing with `error` radians to go
template <class Params>
MotionOutput swing(float error, SwingSide side, const Params& params, TurnDirectionResolver& resolver, SpeedHold& hold,
                   float dt, const MotionContext& ctx) {
    const TurnCommand cmd = computeTurn(error, resolver, params.maxSpeed, params.minSpeed, dt, ctx);
    const float drives = hold.swing(cmd.angular, cmd.asked, params.maxSpeed, dt, ctx);
    MotionOutput out;
    // Pivoting on a stationary side: the moving side alone sets the rotation.
    // Counter-clockwise needs the right side forward or the left side back.
    if (side == SwingSide::Left) {
        out.brakeLeft = true;
        out.right = drives;
    } else {
        out.left = -drives;
        out.brakeRight = true;
    }
    out.remaining = std::fabs(cmd.error) * ctx.trackWidth;  // the moving wheel's arc
    reportTurn(out, cmd, resolver, params.minSpeed, params.targetTolerance, params.earlyExitRange, ctx);
    return out;
}

}  // namespace

// ============================================================================
// TurnToHeadingMotion
// ============================================================================

TurnToHeadingMotion::TurnToHeadingMotion(float targetHeadingRad, const TurntoHeadingParams& params)
    : mTarget(targetHeadingRad), mParams(params), mResolver(params.direction) {}

MotionGoal TurnToHeadingMotion::goal() const {
    MotionGoal goal;
    goal.name = "turnToHeading";
    goal.theta = mTarget;
    goal.headingTolerance = std::max(mParams.targetTolerance, mParams.earlyExitRange);
    return goal;
}

MotionOutput TurnToHeadingMotion::update(const Pose& pose, float dt, const MotionContext& ctx) {
    TurnCommand cmd = computeTurn(angleDiffRad(pose.theta, mTarget), mResolver, mParams.maxSpeed,
                                  mParams.minSpeed, dt, ctx);
    MotionOutput out = inPlaceTurn(cmd, mParams.maxSpeed, mHold, dt, ctx);
    reportTurn(out, cmd, mResolver, mParams.minSpeed, mParams.targetTolerance, mParams.earlyExitRange, ctx);
    return out;
}

// ============================================================================
// TurnToPointMotion
// ============================================================================

TurnToPointMotion::TurnToPointMotion(float x, float y, const TurnToPointParams& params)
    : mTargetX(x), mTargetY(y), mParams(params), mResolver(params.direction) {}

MotionGoal TurnToPointMotion::goal() const {
    MotionGoal goal;
    goal.name = "turnToPoint";
    goal.x = mTargetX;
    goal.y = mTargetY;
    goal.facing = true;
    goal.theta = -degToRad(mParams.offset);  // the offset is clockwise
    goal.headingTolerance = std::max(mParams.targetTolerance, mParams.earlyExitRange);
    return goal;
}

MotionOutput TurnToPointMotion::update(const Pose& pose, float dt, const MotionContext& ctx) {
    // Offset is clockwise in VEX degrees; standard-math angles grow CCW.
    float desired = bearingToPoint(pose, mTargetX, mTargetY) - degToRad(mParams.offset);
    TurnCommand cmd = computeTurn(angleDiffRad(pose.theta, desired), mResolver, mParams.maxSpeed,
                                  mParams.minSpeed, dt, ctx);
    MotionOutput out = inPlaceTurn(cmd, mParams.maxSpeed, mHold, dt, ctx);
    reportTurn(out, cmd, mResolver, mParams.minSpeed, mParams.targetTolerance, mParams.earlyExitRange, ctx);
    return out;
}

// ============================================================================
// SwingMotion
// ============================================================================

SwingMotion::SwingMotion(float targetHeadingRad, SwingSide side, const SwingParams& params)
    : mTarget(targetHeadingRad), mSide(side), mParams(params), mResolver(params.direction) {}

MotionGoal SwingMotion::goal() const {
    MotionGoal goal;
    goal.name = "swingToHeading";
    goal.theta = mTarget;
    goal.headingTolerance = std::max(mParams.targetTolerance, mParams.earlyExitRange);
    return goal;
}

MotionOutput SwingMotion::update(const Pose& pose, float dt, const MotionContext& ctx) {
    return swing(angleDiffRad(pose.theta, mTarget), mSide, mParams, mResolver, mHold, dt, ctx);
}

// ============================================================================
// SwingToPointMotion
// ============================================================================

SwingToPointMotion::SwingToPointMotion(float x, float y, SwingSide side, const TurnToPointParams& params)
    : mTargetX(x), mTargetY(y), mSide(side), mParams(params), mResolver(params.direction) {}

MotionGoal SwingToPointMotion::goal() const {
    MotionGoal goal = TurnToPointMotion(mTargetX, mTargetY, mParams).goal();
    goal.name = "swingToPoint";
    return goal;
}

MotionOutput SwingToPointMotion::update(const Pose& pose, float dt, const MotionContext& ctx) {
    // Its centre moves as it swings, and the way to the point with it
    const float desired = bearingToPoint(pose, mTargetX, mTargetY) - degToRad(mParams.offset);
    return swing(angleDiffRad(pose.theta, desired), mSide, mParams, mResolver, mHold, dt, ctx);
}

}  // namespace FBLIB
