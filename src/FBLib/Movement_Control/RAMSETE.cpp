#include "FBLib/Movement_Control/RAMSETE.hpp"

#include <algorithm>
#include <cmath>

#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// RamseteMotion
// ============================================================================
//
// Standard unicycle tracking law (WPILib / De Luca convention):
//   k  = 2ζ·√(ω_d² + b·v_d²)
//   v  = v_d·cos(e_θ) + k·e_x                          [in/s]
//   ω  = ω_d + b·v_d·sinc(e_θ)·e_y + k·e_θ             [rad/s]
//
// Everything is in real units: v/v_d in inches/second, ω/ω_d in
// radians/second, b in rad²/in². v_d comes from a velocity profile over the
// path (accel/decel), NOT a constant.
//
// b has units of 1/length², so a fixed value means different things on
// different robots: WPILib's b = 2 assumes metres and a ~1 m track. Scaling
// it by the track width (b = b̄/W², Road Runner's form) makes b̄ ≈ 2 right
// for any robot. On a 10.4" VEX track, WPILib's b = 2 is b̄ ≈ 0.14: in the
// host simulation it left 2 of a 3" offset uncorrected after 24".
// ============================================================================

namespace {
/// The approach: it steers at the path this many seconds of travel ahead (at
/// least twice lookaheadDist)
constexpr float APPROACH_AIM_S = 0.3f;
/// How late a drive slows down for a bend (seconds)
constexpr float LAG_S = 0.1f;
/// Stuck: this many seconds with no way made along the path, and the law asks for
/// less than this share of the path's speed (a robot that is held, or that
/// friction holds, is asked for more)
constexpr float STUCK_S = 0.3f;
constexpr float STUCK_SHARE = 0.5f;
/// It steers at the path this far ahead then (inches), until it is this much
/// further along it and faces within this of the way it goes
constexpr float STUCK_AIM = 8.0f;
constexpr float FREED = 1.0f;
constexpr float FREED_WITHIN = 45.0f * DEG_TO_RAD;
}  // namespace

RamseteMotion::RamseteMotion(const std::vector<Pose>& path, const RAMSETEParams& params)
    : mPath(path), mParams(params) {}

RamseteMotion::RamseteMotion(const std::vector<Pose>& points, const PathParams& path, const RAMSETEParams& params)
    : mParams(params), mThrough(true), mPoints(points), mPathParams(path) {}

MotionGoal RamseteMotion::goal() const {
    MotionGoal goal;
    goal.name = mThrough ? "moveThrough" : "moveRAMSETE";
    if (!mPath.empty()) {  // the path's last pose, with its heading
        goal.x = mPath.back().x;
        goal.y = mPath.back().y;
        goal.theta = mParams.forwards ? mPath.back().theta : wrapRad(mPath.back().theta + PI);
    }
    goal.tolerance = std::max(mParams.targetTolerance, mParams.earlyExitRange);
    goal.headingTolerance = mParams.headingTolerance;
    return goal;
}

void RamseteMotion::start(const Pose& pose, const MotionContext& ctx) {
    if (mParams.forwards) {
        plan(pose, ctx);
    } else {
        plan(turnedRound(pose), turnedRound(ctx));
    }
}

MotionOutput RamseteMotion::update(const Pose& pose, float dt, const MotionContext& ctx) {
    if (mParams.forwards) return track(pose, dt, ctx);
    return turnedRound(track(turnedRound(pose), dt, turnedRound(ctx)));
}

void RamseteMotion::plan(const Pose& pose, const MotionContext& ctx) {
    if (mThrough) {  // from where the robot is now
        PathParams shape = mPathParams;
        if (!mParams.forwards) shape.endHeading += 180.0f;  // (the robot's; its back leads)
        mPath = pathThrough(pose, mPoints, shape);
        // Nowhere to go: what's left is the turn to the end heading, if it has one
        mTurnsOnly = mPath.size() == 1 && !std::isnan(shape.endHeading);
        if (mTurnsOnly) mPath[0].theta = vexToStdRad(shape.endHeading);
    }
    PathSpeed::Options speed;
    speed.maxSpeed = mParams.maxSpeed;
    speed.minSpeed = mParams.minSpeed;
    speed.maxAccel = mParams.useVelocityProfile ? mParams.maxAccel : 0.0f;
    speed.maxLateralAccel = mParams.maxLateralAccel;
    // With a limit for its bends, the robot's or its own, it slows for them as
    // much earlier as the drive is late, and its wheels are held to the speeds
    // it asks for. Without one the limit is maxAccel's share, and paths have
    // been tuned with how a drive falls short of both.
    mHolds = bendLimit(mParams.maxLateralAccel, ctx) > 0.0f;
    speed.lag = mHolds ? LAG_S : 0.0f;
    mHold.reset();
    mTurn.reset();
    speed.push = mParams.settlePush;
    mSpeed.start(mPath, pose, speed, ctx);

    // Gain on sideways error, rad²/in² (see above); the old meter-based b,
    // if set, keeps its exact old meaning.
    const float width = std::max(ctx.trackWidth, 1.0f);
    mB = mParams.b > 0.0f ? mParams.b * (INCH_TO_METER * INCH_TO_METER)
                          : std::max(mParams.bBar, 0.0f) / (width * width);
    mSettling = false;
    mStuck = false;
    mApproaching = false;

    // Direction of travel at the end: last segment with non-zero length.
    const size_t n = mPath.size();
    mEndTangent = n > 0 ? mPath.back().theta : 0.0f;
    for (size_t i = n; i >= 2; --i) {
        float dx = mPath[i - 1].x - mPath[i - 2].x;
        float dy = mPath[i - 1].y - mPath[i - 2].y;
        if (dx * dx + dy * dy > 1e-6f) {
            mEndTangent = std::atan2(dy, dx);
            break;
        }
    }
}

void RamseteMotion::settle() {
    mSettling = true;
    mSettle.start(mPath.back(), {.maxSpeed = mParams.maxSpeed,
                                 .targetTolerance = mParams.targetTolerance,
                                 .headingTolerance = mParams.headingTolerance,
                                 .push = mParams.settlePush,
                                 .maxLateralAccel = mHolds ? mSpeed.bendLimit() : 0.0f});
}

MotionOutput RamseteMotion::track(const Pose& pose, float dt, const MotionContext& ctx) {
    MotionOutput out;
    const int n = static_cast<int>(mPath.size());
    if (n < 2) {
        if (mTurnsOnly && !(mParams.minSpeed > 0.0f)) {
            if (!mSettling) settle();
            return mSettle.update(pose, dt, ctx);
        }
        out.done = true;
        out.exit = MotionExit::Finished;
        return out;
    }

    // — Progress: searched within a lookahead-sized window (as far as it steers,
    //   where it leaves a loop out) —
    const float window = mStuck ? std::max(mParams.lookaheadDist, STUCK_AIM) : mParams.lookaheadDist;
    const float progress = mSpeed.place(mPath, pose, window);
    const float total = mSpeed.total();

    // — The end: errors to the final pose, reported throughout —
    const Pose& end = mPath.back();
    const float distToEnd = distanceToPoint(pose, end.x, end.y);
    const float aheadOfEnd =
        (end.x - pose.x) * std::cos(mEndTangent) + (end.y - pose.y) * std::sin(mEndTangent);
    const float endHeadingError = angleDiffRad(pose.theta, end.theta);
    out.distanceError = distToEnd;
    out.headingError = std::fabs(radToDeg(endHeadingError));
    const Proximity atEnd = furthest(proximityOf(distToEnd, mParams.targetTolerance, ctx.nearFactor),
                                     proximityOf(out.headingError, mParams.headingTolerance, ctx.nearFactor));
    const bool passedEnd = mSpeed.closest() == n - 1 && aheadOfEnd < 0.0f;

    if (mParams.earlyExitRange > 0.0f && total - progress <= mParams.earlyExitRange) {
        out.done = true;
        out.exit = MotionExit::EarlyExit;
        return out;
    }
    if (mParams.minSpeed > 0.0f) {
        // Chained: hand over at speed on reaching or passing the end.
        if (passedEnd || atEnd == Proximity::InTolerance) {
            out.done = true;
            out.exit = MotionExit::Passed;
            return out;
        }
    } else if (!mSettling && (passedEnd || total - progress <= std::max(mParams.lookaheadDist, 0.5f))) {
        // The reference has reached the end of the path: RAMSETE has nothing
        // left to track (its gain fades with the reference speed), so settle
        // on the final pose instead of rolling through it.
        settle();
        // (The angular PID goes on from the approach as it is, on purpose: its
        // derivative answers the change of target, from the way to the end
        // point to the end heading, with a short push that way, and the turn
        // starts while the robot still rolls. See the header.)
    }

    if (mSettling) return mSettle.update(pose, dt, ctx);

    // — Reference pose: lookaheadDist of arc length ahead of the progress —
    int targetIdx = mSpeed.closest();
    while (targetIdx < n - 1 && mSpeed.lengthTo(targetIdx) - progress < mParams.lookaheadDist) ++targetIdx;
    const Pose& target = mPath[targetIdx];

    // — Desired forward speed v_d (in/s): the profile's, and for the stop no
    //   more than the lateral PID's command for the distance left. The
    //   reference slows with it, so the steering stays the path's. —
    const float toMotor = (ctx.maxSpeedInPerSec > 1e-3f) ? (127.0f / ctx.maxSpeedInPerSec) : 0.0f;
    const PathSpeed::Command speed = mSpeed.update(dt, ctx);
    const float v_d = speed.speed;

    // — Reference angular velocity ω_d = v_d · curvature (rad/s) —
    float w_d = 0.0f;
    if (targetIdx > 0 && targetIdx < n - 1) {
        const Pose& prev = mPath[targetIdx - 1];
        const Pose& next = mPath[targetIdx + 1];
        float segDist = distanceToPoint(prev, next.x, next.y);
        if (segDist > 1e-3f) {
            w_d = v_d * angleDiffRad(prev.theta, next.theta) / segDist;
        }
    }

    const auto report = [&](MotionOutput drive) {
        drive.distanceError = out.distanceError;
        drive.headingError = out.headingError;
        drive.remaining = std::max(total - progress, 0.0f) + (mSpeed.closest() == n - 1 ? distToEnd : 0.0f);
        drive.underway = mSpeed.underway(drive.remaining, pose, dt);
        drive.remaining = mSpeed.told(drive.remaining);
        return drive;
    };

    // — Steering with the angular PID, at the path `at` inches along it (its end,
    //   past that). The speed is the profile's and the brake's, less while the
    //   robot points away from where it is going. —
    const auto steer = [&](float at) {
        const Pose aim = mSpeed.at(mPath, at);
        const float aimError = angleDiffRad(pose.theta, std::atan2(aim.y - pose.y, aim.x - pose.x));
        float lateral = std::min(v_d * toMotor * std::max(std::cos(aimError), 0.0f), speed.brake);
        lateral += mSpeed.push(ctx.atRest, dt);  // (sitting still short of the end)
        const float turn = ctx.angularPID.update(aimError, dt);
        return report(mTurn.mix(lateral, clamp(turn, -mParams.maxSpeed, mParams.maxSpeed), turn, mParams.maxSpeed, dt, ctx));
    };

    // — The approach (see the header): over the last stretch, at the path a
    //   little ahead, and at the end itself once that is past it —
    if (speed.stops && mParams.approachDist > 0.0f && total - progress <= mParams.approachDist) {
        if (!mApproaching) {
            mApproaching = true;
            ctx.angularPID.reset();
        }
        const float at = progress + std::max(2.0f * mParams.lookaheadDist, v_d * APPROACH_AIM_S);
        if (at >= total && distToEnd < mParams.targetTolerance && total - progress > 2.0f * distToEnd) {
            // On the end already, with a loop of the path still to go: from so
            // near, the way to it turns as the robot does
            settle();
            return mSettle.update(pose, dt, ctx);
        }
        return steer(at);
    }

    // — Pose error in the robot frame. The reference sits ahead of the
    //   robot's own progress by design; that arc length is not a position
    //   error, so it comes off e_x. Left in, k·e_x would add k × lookahead
    //   (20+ in/s at the default gain) to the speed and override the profile. —
    float dx = target.x - pose.x;
    float dy = target.y - pose.y;
    float e_x = dx * std::cos(pose.theta) + dy * std::sin(pose.theta) - std::max(mSpeed.lengthTo(targetIdx) - progress, 0.0f);
    float e_y = -dx * std::sin(pose.theta) + dy * std::cos(pose.theta);
    float e_theta = angleDiffRad(pose.theta, target.theta);

    // — RAMSETE gains + law —
    float k = 2.0f * mParams.zeta * std::sqrt(w_d * w_d + mB * v_d * v_d);
    float sinc = (std::fabs(e_theta) < 1e-4f) ? 1.0f : std::sin(e_theta) / e_theta;
    float v = v_d * std::cos(e_theta) + k * e_x;           // in/s
    float w = w_d + mB * v_d * sinc * e_y + k * e_theta;   // rad/s

    // — Stuck where the path turns too sharply for that (see the header) —
    if (!mStuck && mSpeed.idle() > STUCK_S && v < STUCK_SHARE * v_d) {
        mStuck = true;
        mStuckAt = progress;
        ctx.angularPID.reset();
    } else if (mStuck && progress > mStuckAt + FREED &&
               std::fabs(angleDiffRad(pose.theta, mPath[mSpeed.closest()].theta)) < FREED_WITHIN) {
        mStuck = false;
    }
    if (mStuck) return steer(progress + STUCK_AIM);

    // — (v, ω) → wheel speeds → motor units. CCW ω speeds up the right side. —
    float halfTrack = ctx.trackWidth * 0.5f;
    float lateral = std::min(v * toMotor, speed.brake);  // (below the reference's floor too: it brakes)
    lateral += mSpeed.push(ctx.atRest, dt);  // (sitting still short of the end)
    float angular = w * halfTrack * toMotor;
    if (mHolds) {
        lateral = std::min(lateral + mHold.forward(lateral, ctx), std::max(speed.brake, lateral));
        angular += mHold.turning(angular, dt, ctx);
    }
    return report(mTurn.mix(lateral, angular, 127.0f, mParams.maxSpeed, dt, ctx));
}

}  // namespace FBLIB
