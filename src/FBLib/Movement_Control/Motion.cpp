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

float turningSpeed(float limit, const MotionContext& ctx) {
    const float turning = std::fabs(ctx.turnRate);  // (sideways it is speed x turn rate)
    if (!(limit > 0.0f) || !(turning > 1e-3f) || !(ctx.maxSpeedInPerSec > 0.0f)) return 127.0f;
    return std::min(127.0f * limit / turning / ctx.maxSpeedInPerSec, 127.0f);
}

float steeringSpeed(float limit, float distance, float error, const MotionContext& ctx) {
    return std::min(bendSpeed(limit, curvatureTo(distance, error), ctx), turningSpeed(limit, ctx));
}

namespace {

/// The most a SpeedHold adds up against scrub or friction (motor units): 5 V
constexpr float MOST_HELD = 50.0f;
/// ... against friction, for each unit the robot goes slower, a second
constexpr float FRICTION = 5.0f;
/// The share of a turn's speed that mix() holds the wheels to, at most
constexpr float LEAST_TURN = 0.5f;

/// Motor units for an in/s of the wheels; 0 where they aren't to be compared
/// with what they're told (see SpeedHold)
float unitsPerSpeed(const MotionContext& ctx) {
    const bool known = std::isfinite(ctx.leftSpeed) && std::isfinite(ctx.rightSpeed);
    return !ctx.preview && known && ctx.maxSpeedInPerSec > 1e-3f ? 127.0f / ctx.maxSpeedInPerSec : 0.0f;
}

}  // namespace

float SpeedHold::forward(float speed, const MotionContext& ctx) const {
    const float units = unitsPerSpeed(ctx);
    if (!(units > 0.0f)) return 0.0f;
    const float goes = std::max(0.5f * (ctx.leftSpeed + ctx.rightSpeed) * units, 0.0f);
    return std::max(speed - goes, 0.0f);
}

float SpeedHold::turning(float speed, float dt, const MotionContext& ctx) {
    const float units = unitsPerSpeed(ctx);
    if (!(units > 0.0f)) return 0.0f;
    const float lacks = speed - 0.5f * (ctx.rightSpeed - ctx.leftSpeed) * units;
    if (mAdded * speed < 0.0f) mAdded = 0.0f;  // the other way now: scrub is against that as well
    mAdded = clamp(mAdded + mScrub * lacks * dt, -MOST_HELD, MOST_HELD);
    return mTurning * lacks + mAdded;
}

float SpeedHold::within(float command, float most, float share, float dt, const MotionContext& ctx) {
    const float asked = std::fabs(command);
    const float units = unitsPerSpeed(ctx);
    if (asked <= most) {
        mFriction = 0.0f;
        return command;
    }
    const float way = command < 0.0f ? -1.0f : 1.0f;
    if (!(units > 0.0f)) return way * most;
    const float lacks = share * most - way * 0.5f * (ctx.leftSpeed + ctx.rightSpeed) * units;
    mFriction = clamp(mFriction + FRICTION * lacks * dt, 0.0f, MOST_HELD);
    return way * std::min(asked, most + std::max(lacks, 0.0f) + mFriction);
}

float SpeedHold::more(float turn, float spare, float maxSpeed, float dt, const MotionContext& ctx) {
    if (std::fabs(maxSpeed) >= 127.0f || turn == 0.0f) return 0.0f;
    const float way = turn < 0.0f ? -1.0f : 1.0f;
    const float share = std::min(LEAST_TURN, 1.0f - std::fabs(maxSpeed) / 127.0f);
    return way * clamp(way * turning(share * turn, dt, ctx), 0.0f, std::max(spare, 0.0f));
}

MotionOutput SpeedHold::mix(float lateral, float angular, float most, float maxSpeed, float dt, const MotionContext& ctx) {
    MotionOutput out = mixDrive(lateral, angular, maxSpeed);
    const float turn = 0.5f * (out.right - out.left);
    const float battery = 127.0f - std::max(std::fabs(out.left), std::fabs(out.right));
    const float added = more(turn, std::min(std::fabs(most) - std::fabs(turn), battery), maxSpeed, dt, ctx);
    out.left -= added;
    out.right += added;
    return out;
}

float SpeedHold::swing(float side, float most, float maxSpeed, float dt, const MotionContext& ctx) {
    // (one side's speed is a turn of half of it about the robot's middle)
    const float spare = std::min(std::fabs(most), 127.0f) - std::fabs(side);
    return side + 2.0f * more(0.5f * side, 0.5f * spare, maxSpeed, dt, ctx);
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
