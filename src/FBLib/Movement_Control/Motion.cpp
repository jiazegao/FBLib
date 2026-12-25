#include "FBLib/Movement_Control/Motion.hpp"

#include <algorithm>
#include <cmath>

namespace FBLIB {

void Motion::start(const Pose& pose, const MotionContext& ctx) {
    (void)pose;
    (void)ctx;
}

MotionGoal Motion::goal() const {
    return {};
}

float bendLimit(float own, const MotionContext& ctx) {
    if (own < 0.0f) return 0.0f;
    return own > 0.0f ? own : std::max(ctx.maxLateralAccel, 0.0f);
}

float bendSpeed(float limit, float curvature, const MotionContext& ctx) {
    const float bend = std::fabs(curvature);
    if (!(limit > 0.0f) || !(bend > 1e-6f) || !(ctx.maxSpeedInPerSec > 0.0f)) return 127.0f;
    return std::min(127.0f * std::sqrt(limit / bend) / ctx.maxSpeedInPerSec, 127.0f);
}

float curvatureTo(float distance, float error) {
    // (a point behind the robot's shoulder is as tight a turn as one beside it)
    return 2.0f * std::sin(clamp(error, -HALF_PI, HALF_PI)) / std::max(distance, 1.0f);
}

float steeringSpeed(float limit, float distance, float error, const MotionContext& ctx) {
    const float most = bendSpeed(limit, curvatureTo(distance, error), ctx);
    const float turning = std::fabs(ctx.turnRate);  // (sideways it is speed x turn rate)
    if (!(limit > 0.0f) || !(turning > 1e-3f) || !(ctx.maxSpeedInPerSec > 0.0f)) return most;
    return std::min(most, 127.0f * limit / turning / ctx.maxSpeedInPerSec);
}

float Slew::operator()(float command, float own, float dt, const MotionContext& ctx) {
    if (!mStarted) {
        mStarted = true;
        const float rolling = 0.5f * (ctx.leftSpeed + ctx.rightSpeed);
        if (std::isfinite(rolling) && ctx.maxSpeedInPerSec > 0.0f) mLast = 127.0f * rolling / ctx.maxSpeedInPerSec;
    }
    const float rate = own != 0.0f ? own : ctx.slew;
    const float from = command * mLast > 0.0f ? std::fabs(mLast) : 0.0f;  // (the other way, from rest)
    if (rate > 0.0f) command = std::copysign(std::min(std::fabs(command), from + rate * dt), command);
    mLast = command;
    return command;
}

void TurningPoint::start(const Pose& pose, float known) {
    *this = {};
    mLast = pose;
    mAhead = known;
    mTurned = 10.0f;  // (what was known counts for a little of it: rad²/s²)
    mSwung = known * mTurned;
}

void TurningPoint::update(const Pose& pose, float dt) {
    constexpr float SMOOTHING_S = 0.03f, MEMORY_S = 0.3f;
    constexpr float TURNS = 1.0f, ON_THE_SPOT = 4.0f;  // rad/s at least, in/s at most
    constexpr float FURTHEST = 8.0f;                   // inches: further off is a push
    constexpr float STEADY = 20.0f;                    // in/s²: a slide that no longer changes
    if (!(dt > 0.0f)) return;
    const float turned = angleDiffRad(mLast.theta, pose.theta), mid = mLast.theta + 0.5f * turned;
    const float dx = pose.x - mLast.x, dy = pose.y - mLast.y, c = std::cos(mid), s = std::sin(mid);
    const float weight = 1.0f - std::exp(-dt / SMOOTHING_S);
    const float asideWas = mAside, spinWas = mSpin;
    mForward += weight * ((dx * c + dy * s) / dt - mForward);
    mAside += weight * ((dy * c - dx * s) / dt - mAside);
    mSpin += weight * (turned / dt - mSpin);
    mAsideRate += weight * ((mAside - asideWas) / dt - mAsideRate);
    mSpinRate += weight * ((mSpin - spinWas) / dt - mSpinRate);
    mLast = pose;
    if (std::fabs(mSpin) < TURNS || std::fabs(mForward) > ON_THE_SPOT) return;
    const float now = mAside / mSpin;
    if (std::fabs(now) > FURTHEST || std::fabs(mAsideRate - now * mSpinRate) > STEADY) return;
    const float keep = std::exp(-dt / MEMORY_S);
    mSwung = keep * mSwung + mAside * mSpin;
    mTurned = keep * mTurned + mSpin * mSpin;
    mAhead = mSwung / mTurned;
}

Pose turnedRound(const Pose& pose) {
    return {pose.x, pose.y, wrapRad(pose.theta + PI)};
}

MotionContext turnedRound(const MotionContext& ctx) {
    MotionContext turned = ctx;
    turned.leftSpeed = -ctx.rightSpeed;
    turned.rightSpeed = -ctx.leftSpeed;
    turned.ahead = -ctx.ahead;
    return turned;
}

MotionOutput turnedRound(const MotionOutput& output) {
    MotionOutput turned = output;
    turned.left = -output.right;
    turned.right = -output.left;
    turned.brakeLeft = output.brakeRight;
    turned.brakeRight = output.brakeLeft;
    return turned;
}

MotionOutput mixDrive(float lateral, float angular, float maxSpeed) {
    // Differential drive: omega = (vRight - vLeft) / trackWidth, so turning
    // counter-clockwise (positive angular) needs the right side faster.
    float left = lateral - angular;
    float right = lateral + angular;

    float limit = std::fabs(maxSpeed);
    if (limit > 127.0f) limit = 127.0f;
    float largest = std::max(std::fabs(left), std::fabs(right));
    if (largest > limit && largest > 0.0f) {
        float scale = limit / largest;
        left *= scale;
        right *= scale;
    }

    MotionOutput out;
    out.left = left;
    out.right = right;
    return out;
}

float applyMinSpeed(float command, float minSpeed) {
    float floor = std::fabs(minSpeed);
    if (command > 0.0f && command < floor) return floor;
    if (command < 0.0f && command > -floor) return -floor;
    return command;
}

float applyMinSpeed(float command, float minSpeed, float towardSign) {
    const float floor = std::fabs(minSpeed);
    if (floor == 0.0f || command == 0.0f) return command;
    const float toward = (towardSign < 0.0f) ? -1.0f : 1.0f;
    return (command * toward < floor) ? toward * floor : command;
}

Proximity proximityOf(float error, float tolerance, float nearFactor) {
    if (error < tolerance) return Proximity::InTolerance;
    if (error < tolerance * std::max(nearFactor, 1.0f)) return Proximity::Near;
    return Proximity::Far;
}

Proximity furthest(Proximity a, Proximity b) {
    return static_cast<std::uint8_t>(a) < static_cast<std::uint8_t>(b) ? a : b;
}

const char* toString(MotionExit exit) {
    switch (exit) {
        case MotionExit::Pending: return "pending";
        case MotionExit::Settled: return "settled";
        case MotionExit::Stopped: return "stopped";
        case MotionExit::Passed: return "passed";
        case MotionExit::EarlyExit: return "early exit";
        case MotionExit::Finished: return "finished";
        case MotionExit::Stalled: return "stalled";
        case MotionExit::Timeout: return "timeout";
        case MotionExit::Cancelled: return "cancelled";
    }
    return "?";
}

bool MotionResult::reached() const {
    return exit == MotionExit::Settled || exit == MotionExit::Passed || exit == MotionExit::EarlyExit ||
           exit == MotionExit::Finished;
}

}  // namespace FBLIB
