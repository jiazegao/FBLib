#include "FBLib/Movement_Control/PurePursuit.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "FBLib/Util/Util.hpp"

namespace FBLIB {

namespace {
/// The end: the lookahead is this share of the path left at most, and this
/// many inches at least
constexpr float LOOK_SHARE = 0.5f;
constexpr float LOOK_LEAST = 4.0f;
/// Within this many inches of path of the end it settles on it. Or as near to it
/// with the point it steers at past the end: a path that turns back on itself
/// there would have it go round in front of that.
constexpr float SETTLE_RANGE = 2.0f;
/// Bends: a drive is about this late in slowing down, and with the speed it
/// still has then the robot may turn at up to this many times the limit
constexpr float LAG_S = 0.1f;
constexpr float OVER = 1.5f;
/// Shoved: this many inches more to go than it had, this many times at most
constexpr float SHOVED = 3.0f;
constexpr int SHOVES = 8;
}  // namespace

PurePursuitMotion::PurePursuitMotion(const std::vector<Pose>& points, const PathParams& path,
                                     const PurePursuitParams& params)
    : mPoints(points), mPathParams(path), mParams(params) {}

MotionGoal PurePursuitMotion::goal() const {
    MotionGoal goal;
    goal.name = "movePurePursuit";
    if (!mPath.empty()) {  // the path's last pose, with its heading
        goal.x = mPath.back().x;
        goal.y = mPath.back().y;
        goal.theta = mParams.forwards ? mPath.back().theta : wrapRad(mPath.back().theta + PI);
    }
    goal.tolerance = std::max(mParams.targetTolerance, mParams.earlyExitRange);
    goal.headingTolerance = mParams.headingTolerance;
    return goal;
}

void PurePursuitMotion::start(const Pose& pose, const MotionContext& ctx) {
    if (mParams.forwards) {
        plan(pose, ctx);
    } else {
        plan(turnedRound(pose), turnedRound(ctx));
    }
}

MotionOutput PurePursuitMotion::update(const Pose& pose, float dt, const MotionContext& ctx) {
    if (mParams.forwards) return pursue(pose, dt, ctx);
    return turnedRound(pursue(turnedRound(pose), dt, turnedRound(ctx)));
}

void PurePursuitMotion::plan(const Pose& pose, const MotionContext& ctx) {
    PathParams shape = mPathParams;
    if (!mParams.forwards) shape.endHeading += 180.0f;  // (the robot's; its back leads)
    mPath = pathThrough(pose, mPoints, shape);
    // Nowhere to go: what's left is the turn to the end heading, if it has one
    if (mPath.size() == 1 && !std::isnan(shape.endHeading)) mPath[0].theta = vexToStdRad(shape.endHeading);

    PathSpeed::Options speed;
    speed.maxSpeed = mParams.maxSpeed;
    speed.minSpeed = mParams.minSpeed;
    speed.maxAccel = mParams.maxAccel;
    speed.maxLateralAccel = mParams.maxLateralAccel;
    speed.lag = LAG_S;
    mSpeed.start(mPath, pose, speed, ctx);
    mDriven = std::numeric_limits<float>::infinity();  // (its first command is the path's, which goes
                                                       // on from the speed the robot has)
    mHold.reset();
    mTurn.reset();
    mLeast = std::numeric_limits<float>::infinity();
    mShoves = 0;
    mSettling = false;
}

Pose PurePursuitMotion::aim() const {
    const float most = std::max(1.0f, mParams.lookahead);
    const float look = clamp(LOOK_SHARE * mSpeed.left(), std::min(LOOK_LEAST, most), most);
    Pose at = mSpeed.at(mPath, mSpeed.progress() + look);
    const float beyond = std::max(look - mSpeed.left(), 0.0f);
    at.x += beyond * std::cos(mPath.back().theta);
    at.y += beyond * std::sin(mPath.back().theta);
    return at;
}

void PurePursuitMotion::report(MotionOutput& out, const Pose& pose, float turn) {
    const Pose& closest = mPath[mSpeed.closest()];
    out.remaining = std::max(mSpeed.left(), 0.0f) + distanceToPoint(pose, closest.x, closest.y) + std::fabs(turn);
    if (out.remaining > mLeast + SHOVED && mShoves < SHOVES) {
        mShoves++;
        mLeast = out.remaining;
        out.restartProgress = true;
    }
    mLeast = std::min(mLeast, out.remaining);
}

MotionOutput PurePursuitMotion::pursue(const Pose& pose, float dt, const MotionContext& ctx) {
    // — Where it is along the path, and the errors to its end —
    const bool nowhere = mPath.size() < 2;
    const Pose& end = mPath.back();
    const float left = mSpeed.total() - mSpeed.place(mPath, pose, std::max(LOOK_LEAST, mParams.lookahead));
    const float distToEnd = distanceToPoint(pose, end.x, end.y);
    const float headingError = std::fabs(radToDeg(angleDiffRad(pose.theta, end.theta)));
    const Proximity atEnd = furthest(proximityOf(distToEnd, mParams.targetTolerance, ctx.nearFactor),
                                     proximityOf(headingError, mParams.headingTolerance, ctx.nearFactor));
    const float aheadOfEnd = (end.x - pose.x) * std::cos(end.theta) + (end.y - pose.y) * std::sin(end.theta);
    const bool passed = mSpeed.closest() + 1 == static_cast<int>(mPath.size()) && aheadOfEnd < 0.0f;

    MotionOutput out;
    out.distanceError = distToEnd;
    out.headingError = headingError;
    if (mParams.earlyExitRange > 0.0f && left <= mParams.earlyExitRange) {
        out.done = true;
        out.exit = MotionExit::EarlyExit;
        return out;
    }
    if (mParams.minSpeed > 0.0f) {
        // Chained: hand over at speed on reaching or passing the end.
        if (nowhere || passed || atEnd == Proximity::InTolerance) {
            out.done = true;
            out.exit = MotionExit::Passed;
            return out;
        }
    } else if (!mSettling && (passed || left <= SETTLE_RANGE || (left <= LOOK_LEAST && distToEnd <= SETTLE_RANGE))) {
        mSettling = true;
        mSettle.start(end, {.maxSpeed = mParams.maxSpeed,
                            .targetTolerance = mParams.targetTolerance,
                            .headingTolerance = mParams.headingTolerance,
                            .maxLateralAccel = mSpeed.bendLimit()});
    }
    if (mSettling) return mSettle.update(pose, dt, ctx);

    // — The arc to the point ahead —
    const Pose at = aim();
    const float error = angleDiffRad(pose.theta, bearingToPoint(pose, at.x, at.y));
    const float curvature = curvatureTo(distanceToPoint(pose, at.x, at.y), error);

    // — The speed: the path's, and no more than this arc's bend allows, which
    //   it rises from by maxAccel —
    const float toMotor = (ctx.maxSpeedInPerSec > 1e-3f) ? (127.0f / ctx.maxSpeedInPerSec) : 0.0f;
    const PathSpeed::Command speed = mSpeed.update(dt, ctx);
    float lateral = std::min(speed.speed * toMotor, bendSpeed(mSpeed.bendLimit(), curvature, ctx));
    if (mParams.maxAccel > 0.0f) lateral = std::min(lateral, mDriven + mParams.maxAccel * dt * toMotor);
    mDriven = lateral;
    lateral = std::min(lateral, speed.brake);  // (below the path's lowest speed too: it brakes)
    lateral = applyMinSpeed(lateral, std::min(mParams.minSpeed, mParams.maxSpeed), 1.0f);
    lateral += mSpeed.push(ctx.atRest, dt);  // (sitting still short of the end)

    // — The turn: the wheels' speeds for the arc, at the speed it is told or,
    //   while it brakes, the one it still has; and held to them (see the
    //   header). Not in a preview, whose drive does what it is told. —
    const float halfTrack = 0.5f * ctx.trackWidth;
    const float going = 0.5f * (ctx.leftSpeed + ctx.rightSpeed);
    const float rolling = std::max(going * toMotor, 0.0f);  // (pushed back, it turns to the point all the same)
    float forward = lateral;
    float angular = lateral * curvature * halfTrack;
    if (!ctx.preview && std::isfinite(going)) {
        // Too fast for an arc this tight, it slows down first and turns then
        const float sharp = std::max(lateral, bendSpeed(mSpeed.bendLimit(), curvature, ctx));  // (minSpeed may be more)
        const float share = std::min(1.0f, OVER * sq(sharp / std::max(rolling, 1.0f)));
        const float perSide = share * curvature * halfTrack;  // each side's share of the forward speed
        angular = std::max(lateral, rolling) * perSide + mHold.turning(rolling * perSide, dt, ctx);
        forward = std::min(lateral + mHold.forward(lateral, ctx), std::max(speed.brake, lateral));
    }

    MotionOutput drive = mTurn.mix(forward, angular, 127.0f, mParams.maxSpeed, dt, ctx);
    drive.distanceError = distToEnd;
    drive.headingError = headingError;
    report(drive, pose, error * halfTrack);
    drive.underway = mSpeed.underway(drive.remaining, pose, dt);
    drive.remaining = mSpeed.told(drive.remaining);
    return drive;
}

}  // namespace FBLIB
