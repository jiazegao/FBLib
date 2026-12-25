#include "FBLib/Movement_Control/PathSpeed.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "FBLib/Movement_Control/Path.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

namespace {
/// A bend: the share of maxAccel the path's speed may ask for sideways, where
/// neither the motion nor the robot has a limit
constexpr float BEND_SHARE = 0.5f;
/// The push along the path: it starts once the robot has been at rest this long
constexpr float PUSH_WAIT_S = 0.1f;
/// SpeedHold: the most it adds up against the scrub (motor units): 5 V
constexpr float MOST_SCRUB = 50.0f;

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
    mAdded = clamp(mAdded + mScrub * lacks * dt, -MOST_SCRUB, MOST_SCRUB);
    return mTurning * lacks + mAdded;
}

void PathSpeed::start(const std::vector<Pose>& path, const Pose& pose, const Options& options, const MotionContext& ctx) {
    mOptions = options;
    const size_t n = path.size();
    mCumLen.assign(n, 0.0f);
    for (size_t i = 1; i < n; ++i) {
        mCumLen[i] = mCumLen[i - 1] + distance(path[i - 1].x, path[i - 1].y, path[i].x, path[i].y);
    }
    mTotalLen = n > 0 ? mCumLen.back() : 0.0f;
    mCruise = ctx.maxSpeedInPerSec * clamp(mOptions.maxSpeed, 0.0f, 127.0f) / 127.0f;
    mClosest = std::max(closestPathIndex(path, pose), 0);
    mProgress = 0.0f;

    // The bends (see the header): at each point no faster than the limit
    // allows sideways on the path's curvature there, then no faster than the
    // robot can slow down to that from the point before, and speed up from it
    // to the point after.
    const float accel = mOptions.maxAccel;
    const float limit = FBLIB::bendLimit(mOptions.maxLateralAccel, ctx);
    mBendLimit = mOptions.maxLateralAccel < 0.0f || limit > 0.0f ? limit : BEND_SHARE * std::max(accel, 0.0f);
    mBendSpeed.clear();
    if (accel > 0.0f && n >= 3) {
        const float floor = std::min(mCruise, 0.1f * mCruise + 1.0f);
        mBendSpeed.assign(n, mCruise);
        for (size_t i = 1; i + 1 < n; ++i) {
            const float span = mCumLen[i + 1] - mCumLen[i - 1];
            if (span < 1e-3f) continue;
            const float curvature = std::fabs(angleDiffRad(path[i - 1].theta, path[i + 1].theta)) / span;
            if (curvature > 1e-6f && mBendLimit > 0.0f) {
                mBendSpeed[i] = clamp(std::sqrt(mBendLimit / curvature), floor, mCruise);
            }
        }
        for (size_t i = n - 1; i-- > 0;) {
            const float reach = std::sqrt(mBendSpeed[i + 1] * mBendSpeed[i + 1] + 2.0f * accel * (mCumLen[i + 1] - mCumLen[i]));
            mBendSpeed[i] = std::min(mBendSpeed[i], reach);
        }
        for (size_t i = 1; i < n; ++i) {
            const float reach = std::sqrt(mBendSpeed[i - 1] * mBendSpeed[i - 1] + 2.0f * accel * (mCumLen[i] - mCumLen[i - 1]));
            mBendSpeed[i] = std::min(mBendSpeed[i], reach);
        }
    }

    // As fast as it goes already, along the path (a chained motion before it)
    const float going = 0.5f * (ctx.leftSpeed + ctx.rightSpeed);
    mRisen = std::isfinite(going) ? clamp(going, 0.0f, mCruise) : 0.0f;
    mPush = {};
}

float PathSpeed::place(const std::vector<Pose>& path, const Pose& pose, float window) {
    const int n = static_cast<int>(path.size());
    float bestDist = distanceToPoint(pose, path[mClosest].x, path[mClosest].y);
    for (int i = mClosest + 1; i < n; ++i) {
        float d = distanceToPoint(pose, path[i].x, path[i].y);
        if (d < bestDist) {
            bestDist = d;
            mClosest = i;
        }
        if (mCumLen[i] - mCumLen[mClosest] > window) break;
    }
    mProgress = progressAlongPath(path, pose);
    return mProgress;
}

Pose PathSpeed::at(const std::vector<Pose>& path, float along) const {
    if (!(along < mTotalLen)) return path.back();
    const int n = static_cast<int>(path.size());
    int i = mClosest;
    while (i + 1 < n - 1 && mCumLen[i + 1] < along) ++i;
    const float span = mCumLen[i + 1] - mCumLen[i];
    const float f = span > 1e-6f ? clamp((along - mCumLen[i]) / span, 0.0f, 1.0f) : 0.0f;
    return {path[i].x + f * (path[i + 1].x - path[i].x), path[i].y + f * (path[i + 1].y - path[i].y), path[i].theta};
}

float PathSpeed::progressAlongPath(const std::vector<Pose>& path, const Pose& pose) const {
    // Project onto the segment after the closest point (or before it, if the
    // robot hasn't reached that point yet) for progress that moves smoothly
    // between points instead of jumping at each one.
    const int n = static_cast<int>(path.size());
    auto project = [&](int a) {
        const Pose& p0 = path[a];
        const Pose& p1 = path[a + 1];
        float sx = p1.x - p0.x, sy = p1.y - p0.y;
        float len2 = sx * sx + sy * sy;
        if (len2 < 1e-9f) return mCumLen[a];
        float t = ((pose.x - p0.x) * sx + (pose.y - p0.y) * sy) / len2;
        return mCumLen[a] + clamp(t, 0.0f, 1.0f) * std::sqrt(len2);
    };
    if (mClosest + 1 < n) {
        float ahead = project(mClosest);
        if (ahead > mCumLen[mClosest] || mClosest == 0) return ahead;
    }
    if (mClosest > 0) return project(mClosest - 1);
    return mCumLen[mClosest];
}

float PathSpeed::bendSpeedAt(float progress) const {
    if (mBendSpeed.empty()) return mCruise;
    const int n = static_cast<int>(mCumLen.size());
    int i = clamp(mClosest, 0, n - 1);
    while (i + 1 < n && mCumLen[i + 1] < progress) ++i;
    while (i > 0 && mCumLen[i] > progress) --i;
    if (i + 1 >= n) return mBendSpeed[n - 1];
    const float span = mCumLen[i + 1] - mCumLen[i];
    const float t = span > 1e-6f ? clamp((progress - mCumLen[i]) / span, 0.0f, 1.0f) : 0.0f;
    return mBendSpeed[i] + t * (mBendSpeed[i + 1] - mBendSpeed[i]);
}

PathSpeed::Command PathSpeed::update(float dt, const MotionContext& ctx) {
    // The profile starts and ends at a small non-zero speed: at exactly zero
    // RAMSETE's tracking gain is zero too, and the robot would never leave the
    // start of the path.
    float minSpeedInPerSec = ctx.maxSpeedInPerSec * clamp(mOptions.minSpeed, 0.0f, 127.0f) / 127.0f;
    float edgeSpeed = std::min(mCruise, std::max(0.1f * mCruise, minSpeedInPerSec));
    Command command;
    command.speed = mCruise;
    if (mOptions.maxAccel > 0.0f) {
        // The rise: by the distance covered or by the clock, whichever asks
        // for more (see the header). The fall: by the distance left.
        const float accel = mOptions.maxAccel;
        const float rise = std::max(std::sqrt(edgeSpeed * edgeSpeed + 2.0f * accel * mProgress), mRisen);
        const float fall = std::sqrt(edgeSpeed * edgeSpeed + 2.0f * accel * std::max(left(), 0.0f));
        command.speed = std::min({mCruise, bendSpeedAt(mProgress), rise, fall});
        const float going = 0.5f * (ctx.leftSpeed + ctx.rightSpeed);
        if (mOptions.lag > 0.0f && going > 0.0f) {  // (false where the wheels' speeds aren't known)
            command.speed = std::min(command.speed, bendSpeedAt(mProgress + going * mOptions.lag));
        }
        mRisen = std::min(mCruise, std::max(mRisen, edgeSpeed) + accel * dt);  // (from the next tick on)
    }

    // The stop (see the header): no faster than the lateral PID's command for
    // the distance left. The speed to steer by slows with it, but never to
    // rest: RAMSETE's gain fades with it.
    const float toMotor = (ctx.maxSpeedInPerSec > 1e-3f) ? (127.0f / ctx.maxSpeedInPerSec) : 0.0f;
    command.stops = mOptions.minSpeed <= 0.0f && toMotor > 0.0f && ctx.lateralPID.getGains().kP > 0.0f;
    command.brake = std::numeric_limits<float>::infinity();
    if (command.stops) {
        command.brake = ctx.lateralPID.update(std::max(left(), 0.0f), dt);
        command.speed = std::min(command.speed, std::max(command.brake / toMotor, edgeSpeed));
    }
    return command;
}

float PathSpeed::push(bool atRest, float dt) {
    Push& state = mPush;
    if (!(mOptions.push > 0.0f) || mOptions.minSpeed > 0.0f) return 0.0f;
    const float limit = 0.5f * clamp(mOptions.maxSpeed, 0.0f, 127.0f);
    if (atRest) {
        state.waited += dt;
        if (state.waited >= PUSH_WAIT_S) state.output = std::min(state.output + mOptions.push * dt, limit);
    } else {  // moving along: it fades
        state.waited = 0.0f;
        state.output = std::max(state.output - mOptions.push * dt, 0.0f);
    }
    return state.output;
}

}  // namespace FBLIB
