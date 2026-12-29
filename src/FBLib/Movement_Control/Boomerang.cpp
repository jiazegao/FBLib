#include "FBLib/Movement_Control/Boomerang.hpp"

#include <algorithm>
#include <cmath>

#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// BoomerangMotion — carrot-point guidance with lead decay
// ============================================================================
//
// Reference: LemLib boomerang controller (clean-room implementation).
// ============================================================================

namespace {
constexpr float BOOMERANG_MAX_LEAD = 24.0f;      // inches, cap on the carrot offset
constexpr float BOOMERANG_BLEND_RANGE = 12.0f;   // inches, start blending to the final heading
// So near, there is no curve left to drive if the way to the carrot and the
// final heading are this far apart, or if the robot has to turn this far yet
constexpr float OPPOSITE = 150.0f * DEG_TO_RAD;
constexpr float TOO_FAR_ROUND = 120.0f * DEG_TO_RAD;
}  // namespace

BoomerangMotion::BoomerangMotion(float x, float y, float thetaRad, const BoomerangParams& params)
    : mTargetX(x), mTargetY(y), mTargetTheta(thetaRad), mParams(params) {}

MotionGoal BoomerangMotion::goal() const {
    MotionGoal goal;
    goal.name = "moveBoomerang";
    goal.x = mTargetX;
    goal.y = mTargetY;
    goal.theta = mTargetTheta;
    goal.tolerance = std::max(mParams.targetTolerance, mParams.earlyExitRange);
    goal.headingTolerance = mParams.headingTolerance;
    return goal;
}

void BoomerangMotion::settle(const MotionContext& ctx, bool there) {
    mClose = true;
    mSettle.start({mTargetX, mTargetY, mTargetTheta},
                  {.maxSpeed = mParams.maxSpeed,
                   .targetTolerance = mParams.targetTolerance,
                   .headingTolerance = mParams.headingTolerance,
                   .maxLateralAccel = bendLimit(mParams.maxLateralAccel, ctx)},
                  there);
}

MotionOutput BoomerangMotion::update(const Pose& pose, float dt, const MotionContext& ctx) {
    float dx = mTargetX - pose.x;
    float dy = mTargetY - pose.y;
    float dist = std::sqrt(dx * dx + dy * dy);
    if (mParams.earlyExitRange > 0.0f && dist < mParams.earlyExitRange) {
        MotionOutput out;
        out.done = true;
        out.exit = MotionExit::EarlyExit;
        out.distanceError = dist;
        out.headingError = std::fabs(radToDeg(angleDiffRad(pose.theta, mTargetTheta)));
        return out;
    }
    if (!mClose && dist < MOTION_CLOSE_RANGE) settle(ctx, false);
    // Close, it holds the final heading and drives on the signed distance, and
    // puts a sideways miss right once it is at rest
    if (mClose && !(mParams.minSpeed > 0.0f)) return mSettle.update(pose, dt, ctx);

    // Direction of travel on arrival, and the robot's current direction of
    // travel (its back when driving backwards).
    float arrival = mParams.forwards ? mTargetTheta : wrapRad(mTargetTheta + PI);
    float travelHeading = mParams.forwards ? pose.theta : wrapRad(pose.theta + PI);
    float finalError = angleDiffRad(travelHeading, arrival);

    float angularError;
    float lateralError;
    float away = dist;         // inches, to what it steers at
    float stillToTurn = 0.0f;  // radians, on the way to the target
    bool passed = false;
    if (mPast) {
        // The target itself. It turns to it first and drives then: with both
        // at once it can go round it for good.
        angularError = angleDiffRad(travelHeading, std::atan2(dy, dx));
        const bool faces = std::fabs(angularError) < HALF_PI;
        passed = mFaced && !faces;
        mFaced = mFaced || faces;
        lateralError = dist * std::max(std::cos(angularError), 0.0f) * (mParams.forwards ? 1.0f : -1.0f);
        stillToTurn = std::fabs(angularError);
    } else if (mClose) {
        // Chained: hold the final heading and drive on the signed distance.
        angularError = finalError;
        lateralError = dist * std::cos(angleDiffRad(pose.theta, std::atan2(dy, dx)));
    } else {
        // Carrot: behind the target along the arrival direction. Offsetting it
        // along the FINAL heading (not the bearing to the target) is what
        // bends the approach so the robot arrives facing the right way.
        float offset = std::min(mParams.lead * dist, BOOMERANG_MAX_LEAD);
        float far = (mParams.lead > 1e-6f) ? std::min(dist / (mParams.lead * 12.0f), 1.0f) : 1.0f;
        offset *= 1.0f - far * mParams.leadDecay;
        float carrotX = mTargetX - offset * std::cos(arrival);
        float carrotY = mTargetY - offset * std::sin(arrival);
        float carrotBearing = std::atan2(carrotY - pose.y, carrotX - pose.x);
        float carrotDist = std::sqrt((carrotX - pose.x) * (carrotX - pose.x) +
                                     (carrotY - pose.y) * (carrotY - pose.y));

        // Steer at the carrot, blending to the final heading as the target
        // nears. Interpolate along the shortest arc: a plain average of two
        // angles either side of +-pi points the wrong way. Only blend once
        // the carrot is in front: with it behind (no forward drive), turning
        // toward the carrot and toward the final heading can cancel out and
        // leave the robot sitting still.
        float carrotError = angleDiffRad(travelHeading, carrotBearing);
        float weight = clamp((dist - MOTION_CLOSE_RANGE) / (BOOMERANG_BLEND_RANGE - MOTION_CLOSE_RANGE),
                             0.0f, 1.0f);
        // (Opposite ways, there's nothing between the two to steer at)
        const bool chained = mParams.minSpeed > 0.0f;
        const bool behind = std::fabs(carrotError) > HALF_PI;
        const bool opposite = std::fabs(angleDiffRad(carrotError, finalError)) > OPPOSITE;
        const bool late = !chained && std::fabs(finalError) > TOO_FAR_ROUND;
        if (dist < BOOMERANG_BLEND_RANGE && (behind || opposite || late)) {  // no curve left (see the header)
            mPast = chained;
            if (!mPast) {
                settle(ctx, true);
                return mSettle.update(pose, dt, ctx);
            }
        }
        if (behind) weight = 1.0f;
        angularError = wrapRad(carrotError + (1.0f - weight) * angleDiffRad(carrotError, finalError));

        // To face the carrot, and from there to the final heading
        stillToTurn = std::fabs(carrotError) + std::fabs(angleDiffRad(carrotBearing, arrival));

        // Distance to the carrot, negative when it is behind the robot.
        float facing = std::cos(angleDiffRad(pose.theta, carrotBearing));
        lateralError = (facing >= 0.0f) ? carrotDist : -carrotDist;
        away = carrotDist;
    }

    float lateral = clamp(ctx.lateralPID.update(lateralError, dt), -mParams.maxSpeed, mParams.maxSpeed);
    const float turn = ctx.angularPID.update(angularError, dt);
    if (!mClose || mPast) {
        // Far away, turn toward a carrot on the wrong side instead of reversing.
        lateral = mParams.forwards ? std::max(lateral, 0.0f) : std::min(lateral, 0.0f);
        // Within the limit for the turn it is making, and for all the turning
        // still to come on the way: by the first alone it speeds up whenever
        // it points at the carrot, and has to turn away again at speed
        const float limit = bendLimit(mParams.maxLateralAccel, ctx);
        const float now = steeringSpeed(limit, away, angularError, ctx);
        const float ahead = bendSpeed(limit, stillToTurn / std::max(dist, 1.0f), ctx);
        lateral = mHold.within(lateral, std::min(now, ahead), ahead <= now ? 1.0f : 0.5f, dt, ctx);
    }
    lateral = applyMinSpeed(mSlew(lateral, mParams.slew, dt, ctx), mParams.minSpeed, mParams.forwards ? 1.0f : -1.0f);

    MotionOutput out = mHold.mix(lateral, clamp(turn, -mParams.maxSpeed, mParams.maxSpeed), turn, mParams.maxSpeed, dt, ctx);
    // Distance plus the turn still needed toward the current steering target
    out.remaining = dist + std::fabs(angularError) * ctx.trackWidth * 0.5f;

    // Arrival needs the true distance AND the final heading.
    out.distanceError = dist;
    out.headingError = std::fabs(radToDeg(angleDiffRad(pose.theta, mTargetTheta)));
    out.proximity = furthest(proximityOf(dist, mParams.targetTolerance, ctx.nearFactor),
                             proximityOf(out.headingError, mParams.headingTolerance, ctx.nearFactor));

    float travelSign = mParams.forwards ? 1.0f : -1.0f;
    passed = passed || (mClose && !mPast && lateralError * travelSign < 0.0f);
    if (mParams.minSpeed > 0.0f && (out.proximity == Proximity::InTolerance || passed)) {
        // With a minimum speed the robot can't stop on the target: hand over
        // once it gets there or drives past it.
        out.done = true;
        out.exit = MotionExit::Passed;
    }
    return out;
}

}  // namespace FBLIB
