#include "FBLib/Movement_Control/Settle.hpp"

#include <algorithm>
#include <cmath>

namespace FBLIB {

namespace {
/// Aim: facing the target within this, start driving to it
constexpr float AIM_TOLERANCE = 10.0f * DEG_TO_RAD;
/// Aiming goes on for no longer than this (seconds): where the robot turns
/// about isn't known to the inch, and so close to its target the way there may
/// turn as the robot does
constexpr float AIMS_S = 1.5f;
/// The push: it starts once the robot has been at rest this long, and stops
/// this far inside the tolerance
constexpr float PUSH_WAIT_S = 0.1f;
constexpr float PUSH_INSIDE = 0.75f;
/// About how long going back to the target takes: the turns there and back
/// (rad/s), the way (in/s), and coming to rest in between (seconds)
constexpr float TURNS_AT = 2.5f;
constexpr float DRIVES_AT = 15.0f;
constexpr float RESTS_S = 0.4f;
/// Where it turns about is known better than it was by this much (inches)
constexpr float AHEAD_CHANGED = 0.5f;
/// What holds the robot where it is as it turns on the spot: motor units for
/// each in/s it rolls along its heading. A robot whose weight is ahead of the
/// point it turns about is thrown forwards as it does.
constexpr float HOLD = 3.0f;
}  // namespace

void PoseSettle::start(const Pose& end, const Options& options) {
    mEnd = end;
    mOptions = options;
    mPhase = Phase::Turn;  // (it aims, if it has to, once it is at rest)
    mTried = 0;
    mRestartProgress = true;  // the settle counts turning, which what led to it may not have
    mDrivePush = {};
    mTurnPush = {};
}

void PoseSettle::aim(float along, const MotionContext& ctx) {
    mPhase = Phase::Aim;
    mTried++;
    mBackwards = along < 0.0f;  // past the target: back onto it instead of turning around
    mRestartProgress = true;    // the turns there and back are new work
    mDrivePush = {};
    mTurnPush = {};
    ctx.angularPID.reset();
}

void PoseSettle::turnBack(const MotionContext& ctx) {
    mPhase = Phase::Turn;
    mDrivePush = {};
    mTurnPush = {};
    ctx.angularPID.reset();
}

float PoseSettle::push(Push& state, float error, float tolerance, bool atRest, float dt) {
    const float size = std::fabs(error);
    const float sign = error < 0.0f ? -1.0f : 1.0f;
    if (!(mOptions.push > 0.0f) || size <= PUSH_INSIDE * tolerance || sign != state.sign) {
        state = {0.0f, 0.0f, sign};  // inside, or across the target: start over
        return 0.0f;
    }
    state.waited = atRest ? state.waited + dt : 0.0f;
    const float limit = 0.5f * clamp(mOptions.maxSpeed, 0.0f, 127.0f);
    if (state.waited >= PUSH_WAIT_S && state.output < limit) {
        state.output = std::min(state.output + mOptions.push * dt, limit);
        mRestartProgress = true;  // still working on it: not Stopped yet (MotionOutput)
    }
    return sign * state.output;
}

MotionOutput PoseSettle::update(const Pose& pose, float dt, const MotionContext& ctx) {
    const float tol = mOptions.targetTolerance;
    const float dist = distanceToPoint(pose, mEnd.x, mEnd.y);
    const float headingError = angleDiffRad(pose.theta, mEnd.theta);
    const float ahead = ctx.ahead;
    if (std::fabs(ahead - mAhead) > AHEAD_CHANGED) {  // what's left is another way now: no lack of progress
        mAhead = ahead;
        mRestartProgress = true;
    }

    // The way that's left for the point it turns about (see the header)
    const float toX = mEnd.x - pose.x + ahead * (std::cos(pose.theta) - std::cos(mEnd.theta));
    const float toY = mEnd.y - pose.y + ahead * (std::sin(pose.theta) - std::sin(mEnd.theta));
    const float way = std::hypot(toX, toY);
    const float bearing = std::atan2(toY, toX);
    const float offAxis = angleDiffRad(pose.theta, bearing);
    // Along the heading (negative once past the target, so an overshoot backs
    // up), and off to the side
    const float along = way * std::cos(offAxis);
    const float sideways = way * std::sin(offAxis);
    const float halfTrack = ctx.trackWidth * 0.5f;

    // Out of tolerance, and not for what's left along the heading: aim. Inside
    // the tolerance this can't trigger, so it doesn't dither; and only at rest,
    // with the time for it (see the header).
    const bool aside = std::fabs(sideways) > tol ||
                       (std::fabs(sideways) > 0.5f * tol && std::fabs(along) <= PUSH_INSIDE * tol);
    if (mPhase == Phase::Turn && mTried < TRIES && ctx.atRest && dist > tol && aside) {
        const float there = along < 0.0f ? wrapRad(bearing + PI) : bearing;  // the heading it drives there with
        const float turns = std::fabs(angleDiffRad(pose.theta, there)) + std::fabs(angleDiffRad(there, mEnd.theta));
        if (turns / TURNS_AT + way / DRIVES_AT + RESTS_S < ctx.timeLeft) aim(along, ctx);
    }
    // Swung onto it while aiming, or no nearer to facing it: back
    mAiming = mPhase == Phase::Aim ? mAiming + dt : 0.0f;
    if (mPhase == Phase::Aim && (way < 0.5f * tol || mAiming > AIMS_S)) turnBack(ctx);
    // Or out of time: the heading first
    if (mPhase != Phase::Turn && std::fabs(headingError) / TURNS_AT + 0.5f * RESTS_S > ctx.timeLeft) {
        mTried = TRIES;
        turnBack(ctx);
    }

    // Turning on the spot: the PID's command within TURN_SPEED, and what a
    // robot that this doesn't move needs on top
    const float turnMost = std::min(TURN_SPEED, mOptions.maxSpeed);
    auto turn = [&](float error, float tolerance) {
        return clamp(ctx.angularPID.update(error, dt), -turnMost, turnMost) +
               push(mTurnPush, error, tolerance, ctx.atRest, dt);
    };

    float lateral = 0.0f;
    float angular = 0.0f;
    float remaining = 0.0f;  // wheel travel left, for the stall and "Stopped" exits
    if (mPhase == Phase::Aim) {
        const float facing = mBackwards ? wrapRad(pose.theta + PI) : pose.theta;
        const float aimError = angleDiffRad(facing, bearing);
        angular = turn(aimError, AIM_TOLERANCE);
        const float rolling = 0.5f * (ctx.leftSpeed + ctx.rightSpeed);
        lateral = std::isfinite(rolling) && !ctx.preview ? -HOLD * rolling : 0.0f;
        const float back = angleDiffRad(wrapRad(bearing + (mBackwards ? PI : 0.0f)), mEnd.theta);
        remaining = way + (std::fabs(aimError) + std::fabs(back)) * halfTrack;
        if (std::fabs(aimError) < AIM_TOLERANCE && ctx.atRest) {
            mPhase = Phase::Drive;
            mRestartProgress = true;  // (it may have been shoved further off as it turned)
            mHeading = pose.theta;
            mTurnPush = {};
            ctx.lateralPID.reset();
            ctx.angularPID.reset();
        }
    }
    if (mPhase == Phase::Drive) {
        lateral = ctx.lateralPID.update(along, dt) + push(mDrivePush, along, tol, ctx.atRest, dt);
        angular = ctx.angularPID.update(angleDiffRad(pose.theta, mHeading), dt);
        remaining = way + std::fabs(headingError) * halfTrack;
        // Reached it, or drew level with it: what's left is along the heading.
        // Or at rest beside it, nearer along the heading than the push works
        // (a localization fix moved the pose on the way): it aims again.
        const bool level = mBackwards ? along >= 0.0f : along <= 0.0f;
        if (way <= tol || level || (ctx.atRest && std::fabs(along) <= PUSH_INSIDE * tol)) turnBack(ctx);
    } else if (mPhase == Phase::Turn) {
        lateral = ctx.lateralPID.update(along, dt) + push(mDrivePush, along, tol, ctx.atRest, dt);
        angular = turn(headingError, degToRad(mOptions.headingTolerance));
        remaining = std::fabs(along) + std::fabs(headingError) * halfTrack;
    }

    MotionOutput out = mixDrive(clamp(lateral, -mOptions.maxSpeed, mOptions.maxSpeed),
                                clamp(angular, -mOptions.maxSpeed, mOptions.maxSpeed), mOptions.maxSpeed);
    out.remaining = remaining;
    out.restartProgress = mRestartProgress;
    mRestartProgress = false;
    out.distanceError = dist;
    out.headingError = std::fabs(radToDeg(headingError));
    out.proximity = furthest(proximityOf(dist, tol, ctx.nearFactor),
                             proximityOf(out.headingError, mOptions.headingTolerance, ctx.nearFactor));
    return out;
}

}  // namespace FBLIB
