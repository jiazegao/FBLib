#include "FBLib/Movement_Control/RAMSETE.hpp"

#include <algorithm>
#include <cmath>

#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// RAMSETE — nonlinear SE(2) trajectory tracking path utilities
// ============================================================================

/// Find the closest point index on a path to a given pose.
int closestPathIndex(const std::vector<Pose>& path, const Pose& pose) {
    if (path.empty()) return -1;

    int bestIdx = 0;
    float bestDist = distanceToPoint(pose, path[0].x, path[0].y);

    for (size_t i = 1; i < path.size(); i++) {
        float d = distanceToPoint(pose, path[i].x, path[i].y);
        if (d < bestDist) {
            bestDist = d;
            bestIdx = static_cast<int>(i);
        }
    }
    return bestIdx;
}

/// Find the lookahead point on a path (first point beyond lookaheadDist).
int lookaheadIndex(const std::vector<Pose>& path, const Pose& pose,
                   float lookaheadDist) {
    if (path.empty()) return -1;
    int closest = closestPathIndex(path, pose);
    for (size_t i = static_cast<size_t>(closest); i < path.size(); i++) {
        if (distanceToPoint(pose, path[i].x, path[i].y) >= lookaheadDist) {
            return static_cast<int>(i);
        }
    }
    return static_cast<int>(path.size()) - 1;
}

// ============================================================================
// A path through points
// ============================================================================
//
// A cubic Hermite spline through the start and the points. The tangent at the
// start is along the start's heading, as long as the way to the first point;
// at a point between two others it is half the way from the one before to the
// one after (Catmull-Rom); at the end it is the last stretch, or along the end
// heading and as long as that stretch. The curve is sampled every quarter inch
// or closer, then walked at an even spacing.
//
// It is the path vexsim's autonomous maker draws for a step through the same
// points (vexsim/algorithms/control/trajectory.py), so a route drives what
// its plan shows.

std::vector<Pose> pathThrough(const Pose& start, const std::vector<Pose>& points, const PathParams& params) {
    struct Point {
        double x, y;
    };
    struct Sample {
        double s, x, y, heading;
    };
    constexpr double STEP = 0.25;  // inches between the curve's samples, at most
    auto apart = [](const Point& a, const Point& b) { return std::hypot(b.x - a.x, b.y - a.y); };

    std::vector<Point> q{{start.x, start.y}};
    for (const Pose& p : points) {
        const Point next{p.x, p.y};
        if (apart(q.back(), next) > 1e-6) q.push_back(next);
    }
    if (q.size() < 2) return {start};

    const std::size_t last = q.size() - 1;
    const double travel = start.theta;
    std::vector<Point> tangent;
    tangent.reserve(q.size());
    const double first = apart(q[0], q[1]);
    tangent.push_back({std::cos(travel) * first, std::sin(travel) * first});
    for (std::size_t i = 1; i < last; i++) {
        tangent.push_back({(q[i + 1].x - q[i - 1].x) / 2.0, (q[i + 1].y - q[i - 1].y) / 2.0});
    }
    if (std::isnan(params.endHeading)) {
        tangent.push_back({q[last].x - q[last - 1].x, q[last].y - q[last - 1].y});
    } else {
        const double end = vexToStdRad(params.endHeading);
        const double stretch = apart(q[last - 1], q[last]);
        tangent.push_back({std::cos(end) * stretch, std::sin(end) * stretch});
    }

    std::vector<Sample> curve;
    double s = 0.0;
    double previous = travel;
    for (std::size_t i = 0; i < last; i++) {
        const Point& p0 = q[i];
        const Point& p1 = q[i + 1];
        const Point& m0 = tangent[i];
        const Point& m1 = tangent[i + 1];
        const int count = std::max(4, static_cast<int>(std::ceil(apart(p0, p1) / STEP)));
        for (int k = (i == 0 ? 0 : 1); k <= count; k++) {
            const double u = static_cast<double>(k) / count;
            const double u2 = u * u;
            const double u3 = u2 * u;
            const double h00 = 2 * u3 - 3 * u2 + 1, h10 = u3 - 2 * u2 + u, h01 = -2 * u3 + 3 * u2, h11 = u3 - u2;
            const double d00 = 6 * u2 - 6 * u, d10 = 3 * u2 - 4 * u + 1, d01 = -6 * u2 + 6 * u, d11 = 3 * u2 - 2 * u;
            const double px = h00 * p0.x + h10 * m0.x + h01 * p1.x + h11 * m1.x;
            const double py = h00 * p0.y + h10 * m0.y + h01 * p1.y + h11 * m1.y;
            const double dx = d00 * p0.x + d10 * m0.x + d01 * p1.x + d11 * m1.x;
            const double dy = d00 * p0.y + d10 * m0.y + d01 * p1.y + d11 * m1.y;
            double heading = previous;
            if (std::hypot(dx, dy) > 1e-12) {  // (unwound: it doesn't jump at +-pi)
                heading = previous + std::remainder(std::atan2(dy, dx) - previous, 2.0 * static_cast<double>(PI));
            }
            if (!curve.empty()) s += std::hypot(px - curve.back().x, py - curve.back().y);
            curve.push_back({s, px, py, heading});
            previous = heading;
        }
    }

    const double total = curve.back().s;
    const double spacing = std::max(static_cast<double>(params.spacing), 0.05);
    const int count = total > 1e-9 ? std::max(1, static_cast<int>(std::lround(total / spacing))) : 0;
    std::vector<Pose> path;
    path.reserve(static_cast<std::size_t>(count) + 1);
    std::size_t j = 1;
    for (int k = 0; k <= count; k++) {
        const double at = count > 0 ? total * k / count : 0.0;
        while (j + 1 < curve.size() && curve[j].s < at) j++;
        const Sample& a = curve[j - 1];
        const Sample& b = curve[j];
        const double span = b.s - a.s;
        const double f = span > 1e-12 ? std::clamp((at - a.s) / span, 0.0, 1.0) : 0.0;
        path.push_back({static_cast<float>(a.x + f * (b.x - a.x)), static_cast<float>(a.y + f * (b.y - a.y)),
                        wrapRad(static_cast<float>(a.heading + f * (b.heading - a.heading)))});
    }
    return path;
}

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
/// A bend: the share of maxAccel the path's speed may ask for sideways
constexpr float BEND_SHARE = 0.5f;
/// The approach: it steers at the path this many seconds of travel ahead (at
/// least twice lookaheadDist)
constexpr float APPROACH_AIM_S = 0.3f;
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
        goal.theta = mPath.back().theta;
    }
    goal.tolerance = mParams.targetTolerance;
    goal.headingTolerance = mParams.headingTolerance;
    return goal;
}

void RamseteMotion::start(const Pose& pose, const MotionContext& ctx) {
    if (mThrough) mPath = pathThrough(pose, mPoints, mPathParams);  // from where the robot is now
    const size_t n = mPath.size();
    mCumLen.assign(n, 0.0f);
    for (size_t i = 1; i < n; ++i) {
        mCumLen[i] = mCumLen[i - 1] + distance(mPath[i - 1].x, mPath[i - 1].y, mPath[i].x, mPath[i].y);
    }
    mTotalLen = n > 0 ? mCumLen.back() : 0.0f;
    mCruise = ctx.maxSpeedInPerSec * clamp(mParams.maxSpeed, 0.0f, 127.0f) / 127.0f;
    mClosest = std::max(closestPathIndex(mPath, pose), 0);

    // The bends (see the header): at each point no faster than a sideways
    // acceleration of BEND_SHARE of maxAccel allows on the path's curvature
    // there, then no faster than the robot can slow down to that from the
    // point before, and speed up from it to the point after.
    mBendSpeed.clear();
    if (mParams.useVelocityProfile && mParams.maxAccel > 0.0f && n >= 3) {
        const float accel = mParams.maxAccel;
        const float floor = std::min(mCruise, 0.1f * mCruise + 1.0f);
        mBendSpeed.assign(n, mCruise);
        for (size_t i = 1; i + 1 < n; ++i) {
            const float span = mCumLen[i + 1] - mCumLen[i - 1];
            if (span < 1e-3f) continue;
            const float curvature = std::fabs(angleDiffRad(mPath[i - 1].theta, mPath[i + 1].theta)) / span;
            if (curvature > 1e-6f) mBendSpeed[i] = clamp(std::sqrt(BEND_SHARE * accel / curvature), floor, mCruise);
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

    // Gain on sideways error, rad²/in² (see above); the old meter-based b,
    // if set, keeps its exact old meaning.
    const float width = std::max(ctx.trackWidth, 1.0f);
    mB = mParams.b > 0.0f ? mParams.b * (INCH_TO_METER * INCH_TO_METER)
                          : std::max(mParams.bBar, 0.0f) / (width * width);
    mSettling = false;
    mApproaching = false;
    mRisen = 0.0f;
    mTrackPush = {};
    mDrivePush = {};
    mTurnPush = {};

    // Direction of travel at the end: last segment with non-zero length.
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

float RamseteMotion::progressAlongPath(const Pose& pose) const {
    // Project onto the segment after the closest point (or before it, if the
    // robot hasn't reached that point yet) for progress that moves smoothly
    // between points instead of jumping at each one.
    const int n = static_cast<int>(mPath.size());
    auto project = [&](int a) {
        const Pose& p0 = mPath[a];
        const Pose& p1 = mPath[a + 1];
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

float RamseteMotion::bendSpeedAt(float progress) const {
    if (mBendSpeed.empty()) return mCruise;
    const int n = static_cast<int>(mPath.size());
    int i = clamp(mClosest, 0, n - 1);
    while (i + 1 < n && mCumLen[i + 1] < progress) ++i;
    while (i > 0 && mCumLen[i] > progress) --i;
    if (i + 1 >= n) return mBendSpeed[n - 1];
    const float span = mCumLen[i + 1] - mCumLen[i];
    const float t = span > 1e-6f ? clamp((progress - mCumLen[i]) / span, 0.0f, 1.0f) : 0.0f;
    return mBendSpeed[i] + t * (mBendSpeed[i + 1] - mBendSpeed[i]);
}

MotionOutput RamseteMotion::update(const Pose& pose, float dt, const MotionContext& ctx) {
    MotionOutput out;
    const int n = static_cast<int>(mPath.size());
    if (n < 2) {
        out.done = true;
        out.exit = MotionExit::Finished;
        return out;
    }

    // — Progress: the closest point only moves forward, searched within a
    //   lookahead-sized window, so a path that passes near itself can't make
    //   progress jump ahead or back. —
    float bestDist = distanceToPoint(pose, mPath[mClosest].x, mPath[mClosest].y);
    for (int i = mClosest + 1; i < n; ++i) {
        float d = distanceToPoint(pose, mPath[i].x, mPath[i].y);
        if (d < bestDist) {
            bestDist = d;
            mClosest = i;
        }
        if (mCumLen[i] - mCumLen[mClosest] > mParams.lookaheadDist) break;
    }
    float progress = progressAlongPath(pose);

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
    const bool passedEnd = mClosest == n - 1 && aheadOfEnd < 0.0f;

    if (mParams.minSpeed > 0.0f) {
        // Chained: hand over at speed on reaching or passing the end.
        if (passedEnd || atEnd == Proximity::InTolerance) {
            out.done = true;
            out.exit = MotionExit::Passed;
            return out;
        }
    } else if (!mSettling && (passedEnd || mTotalLen - progress <= std::max(mParams.lookaheadDist, 0.5f))) {
        // The reference has reached the end of the path: RAMSETE has nothing
        // left to track (its gain fades with the reference speed), so settle
        // on the final pose instead of rolling through it.
        mSettling = true;
        mRestartProgress = true;  // the settle counts turning, which tracking didn't
        mPhase = SettlePhase::Turn;  // (it aims, if it has to, once it is at rest: settle())
        // (The angular PID goes on from the approach as it is, on purpose: its
        // derivative answers the change of target, from the way to the end
        // point to the end heading, with a short push that way, and the turn
        // starts while the robot still rolls. See the header.)
    }

    if (mSettling) {
        MotionOutput settled = settle(pose, dt, ctx, distToEnd, endHeadingError);
        settled.distanceError = out.distanceError;
        settled.headingError = out.headingError;
        settled.proximity = atEnd;
        return settled;
    }

    // — Reference pose: lookaheadDist of arc length ahead of the progress —
    int targetIdx = mClosest;
    while (targetIdx < n - 1 && mCumLen[targetIdx] - progress < mParams.lookaheadDist) ++targetIdx;
    const Pose& target = mPath[targetIdx];

    // — Desired forward speed v_d (in/s). The profile starts and ends at a
    //   small non-zero speed: at exactly zero the tracking gain k is zero too
    //   and the robot would never leave the start of the path. —
    float minSpeedInPerSec = ctx.maxSpeedInPerSec * clamp(mParams.minSpeed, 0.0f, 127.0f) / 127.0f;
    float edgeSpeed = std::min(mCruise, std::max(0.1f * mCruise, minSpeedInPerSec));
    float v_d = mCruise;
    if (mParams.useVelocityProfile && mParams.maxAccel > 0.0f) {
        // The rise: by the distance covered or by the clock, whichever asks
        // for more (see the header). The fall: by the distance left.
        const float accel = mParams.maxAccel;
        const float left = std::max(mTotalLen - progress, 0.0f);
        const float rise = std::max(std::sqrt(edgeSpeed * edgeSpeed + 2.0f * accel * progress), mRisen);
        const float fall = std::sqrt(edgeSpeed * edgeSpeed + 2.0f * accel * left);
        v_d = std::min(std::min(mCruise, bendSpeedAt(progress)), std::min(rise, fall));
        mRisen = std::min(mCruise, std::max(mRisen, edgeSpeed) + accel * dt);  // (from the next tick on)
    }

    // — The stop (see the header): no faster than the lateral PID's command
    //   for the distance left. The reference slows with it, so the steering
    //   stays the path's, but never to rest: the gain k fades with v_d. —
    const float toMotor = (ctx.maxSpeedInPerSec > 1e-3f) ? (127.0f / ctx.maxSpeedInPerSec) : 0.0f;
    const bool stops = mParams.minSpeed <= 0.0f && toMotor > 0.0f && ctx.lateralPID.getGains().kP > 0.0f;
    float brake = 0.0f;  // motor units
    if (stops) {
        brake = ctx.lateralPID.update(std::max(mTotalLen - progress, 0.0f), dt);
        v_d = std::min(v_d, std::max(brake / toMotor, edgeSpeed));
    }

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

    // — The approach (see the header): over the last stretch, steer with the
    //   angular PID at the path a little ahead, and at the end itself once
    //   that is past it. The speed is the profile's and the brake's, less
    //   while the robot points away from where it is going. —
    if (stops && mParams.approachDist > 0.0f && mTotalLen - progress <= mParams.approachDist) {
        if (!mApproaching) {
            mApproaching = true;
            ctx.angularPID.reset();
        }
        const float at = progress + std::max(2.0f * mParams.lookaheadDist, v_d * APPROACH_AIM_S);
        float aimX = end.x;
        float aimY = end.y;
        if (at < mTotalLen) {
            int i = mClosest;
            while (i + 1 < n - 1 && mCumLen[i + 1] < at) ++i;
            const float span = mCumLen[i + 1] - mCumLen[i];
            const float f = span > 1e-6f ? clamp((at - mCumLen[i]) / span, 0.0f, 1.0f) : 0.0f;
            aimX = mPath[i].x + f * (mPath[i + 1].x - mPath[i].x);
            aimY = mPath[i].y + f * (mPath[i + 1].y - mPath[i].y);
        }
        const float aimError = angleDiffRad(pose.theta, std::atan2(aimY - pose.y, aimX - pose.x));
        float lateral = std::min(v_d * toMotor * std::max(std::cos(aimError), 0.0f), brake);
        lateral += trackPush(ctx.atRest, dt);  // (sitting still short of the end)
        const float angular = clamp(ctx.angularPID.update(aimError, dt), -mParams.maxSpeed, mParams.maxSpeed);
        MotionOutput approach = mixDrive(lateral, angular, mParams.maxSpeed);
        approach.distanceError = out.distanceError;
        approach.headingError = out.headingError;
        approach.remaining = std::max(mTotalLen - progress, 0.0f) + (mClosest == n - 1 ? distToEnd : 0.0f);
        return approach;
    }

    // — Pose error in the robot frame. The reference sits ahead of the
    //   robot's own progress by design; that arc length is not a position
    //   error, so it comes off e_x. Left in, k·e_x would add k × lookahead
    //   (20+ in/s at the default gain) to the speed and override the profile. —
    float dx = target.x - pose.x;
    float dy = target.y - pose.y;
    float e_x = dx * std::cos(pose.theta) + dy * std::sin(pose.theta) - std::max(mCumLen[targetIdx] - progress, 0.0f);
    float e_y = -dx * std::sin(pose.theta) + dy * std::cos(pose.theta);
    float e_theta = angleDiffRad(pose.theta, target.theta);

    // — RAMSETE gains + law —
    float k = 2.0f * mParams.zeta * std::sqrt(w_d * w_d + mB * v_d * v_d);
    float sinc = (std::fabs(e_theta) < 1e-4f) ? 1.0f : std::sin(e_theta) / e_theta;
    float v = v_d * std::cos(e_theta) + k * e_x;           // in/s
    float w = w_d + mB * v_d * sinc * e_y + k * e_theta;   // rad/s

    // — (v, ω) → wheel speeds → motor units. CCW ω speeds up the right side. —
    float halfTrack = ctx.trackWidth * 0.5f;
    float lateral = v * toMotor;
    if (stops) lateral = std::min(lateral, brake);  // (below the reference's floor too: it brakes)
    lateral += trackPush(ctx.atRest, dt);  // (sitting still short of the end)
    float angular = w * halfTrack * toMotor;
    MotionOutput track = mixDrive(lateral, angular, mParams.maxSpeed);
    track.distanceError = out.distanceError;
    track.headingError = out.headingError;
    track.remaining = std::max(mTotalLen - progress, 0.0f) + (mClosest == n - 1 ? distToEnd : 0.0f);
    return track;
}

// ============================================================================
// The settle on the final pose
// ============================================================================

namespace {
/// Aim: facing the end point within this, start driving to it
constexpr float SETTLE_AIM_TOLERANCE = 10.0f * DEG_TO_RAD;
/// The push: it starts once the robot has been at rest this long, and stops
/// this far inside the tolerance
constexpr float PUSH_WAIT_S = 0.1f;
constexpr float PUSH_INSIDE = 0.75f;
}  // namespace

void RamseteMotion::startAim(float along, const MotionContext& ctx) {
    mPhase = SettlePhase::Aim;
    mSettleBackwards = along < 0.0f;  // past the end: back onto it instead of turning around
    mRestartProgress = true;          // the turns there and back are new work
    mDrivePush = {};
    mTurnPush = {};
    ctx.angularPID.reset();
}

float RamseteMotion::trackPush(bool atRest, float dt) {
    Push& state = mTrackPush;
    if (!(mParams.settlePush > 0.0f) || mParams.minSpeed > 0.0f) return 0.0f;
    const float limit = 0.5f * clamp(mParams.maxSpeed, 0.0f, 127.0f);
    if (atRest) {
        state.waited += dt;
        if (state.waited >= PUSH_WAIT_S) state.output = std::min(state.output + mParams.settlePush * dt, limit);
    } else {  // moving along: it fades
        state.waited = 0.0f;
        state.output = std::max(state.output - mParams.settlePush * dt, 0.0f);
    }
    return state.output;
}

float RamseteMotion::push(Push& state, float error, float tolerance, bool atRest, float dt) {
    const float size = std::fabs(error);
    const float sign = error < 0.0f ? -1.0f : 1.0f;
    if (!(mParams.settlePush > 0.0f) || size <= PUSH_INSIDE * tolerance || sign != state.sign) {
        state = {0.0f, 0.0f, sign};  // inside, or across the target: start over
        return 0.0f;
    }
    state.waited = atRest ? state.waited + dt : 0.0f;
    const float limit = 0.5f * clamp(mParams.maxSpeed, 0.0f, 127.0f);
    if (state.waited >= PUSH_WAIT_S && state.output < limit) {
        state.output = std::min(state.output + mParams.settlePush * dt, limit);
        mRestartProgress = true;  // still working on it: not Stopped yet (MotionOutput)
    }
    return sign * state.output;
}

MotionOutput RamseteMotion::settle(const Pose& pose, float dt, const MotionContext& ctx, float distToEnd,
                                   float endHeadingError) {
    const Pose& end = mPath.back();
    const float tol = mParams.targetTolerance;
    const float bearing = std::atan2(end.y - pose.y, end.x - pose.x);
    const float offAxis = angleDiffRad(pose.theta, bearing);
    // Signed distance to the end along the heading (negative once past it,
    // so an overshoot backs up), and how far it is off to the side
    const float along = distToEnd * std::cos(offAxis);
    const float sideways = distToEnd * std::sin(offAxis);
    const float halfTrack = ctx.trackWidth * 0.5f;

    // Out of tolerance, and not along the heading: driving along it can't get
    // there (it came off the path, a bump, a localization fix moving the pose,
    // or what an aim within SETTLE_AIM_TOLERANCE left over), so aim. Inside
    // the tolerance this can't trigger, so it doesn't dither. And only at
    // rest: turning on the spot while the robot still rolls swings it round
    // the point, and it ends further off than it began.
    if (mPhase == SettlePhase::Turn && ctx.atRest && distToEnd > tol && std::fabs(sideways) > tol) {
        startAim(along, ctx);
    }

    float lateral = 0.0f;
    float angular = 0.0f;
    float remaining = 0.0f;  // wheel travel left, for the stall and "Stopped" exits
    if (mPhase == SettlePhase::Aim) {
        // Driving along the heading can't remove a sideways error: face the
        // point first (turning in place doesn't move it)
        const float facing = mSettleBackwards ? wrapRad(pose.theta + PI) : pose.theta;
        const float aimError = angleDiffRad(facing, bearing);
        angular = ctx.angularPID.update(aimError, dt);
        remaining = distToEnd + (std::fabs(aimError) + std::fabs(angleDiffRad(wrapRad(bearing + (mSettleBackwards ? PI : 0.0f)),
                                                                              end.theta))) * halfTrack;
        if (std::fabs(aimError) < SETTLE_AIM_TOLERANCE && ctx.atRest) {
            mPhase = SettlePhase::Drive;
            mSettleHeading = pose.theta;
            ctx.lateralPID.reset();
            ctx.angularPID.reset();
        }
    }
    if (mPhase == SettlePhase::Drive) {
        lateral = ctx.lateralPID.update(along, dt) + push(mDrivePush, along, tol, ctx.atRest, dt);
        angular = ctx.angularPID.update(angleDiffRad(pose.theta, mSettleHeading), dt);
        remaining = distToEnd + std::fabs(endHeadingError) * halfTrack;
        // Reached it, or drew level with it: what's left is along the heading
        if (distToEnd <= tol || (mSettleBackwards ? along >= 0.0f : along <= 0.0f)) {
            mPhase = SettlePhase::Turn;
            mDrivePush = {};
            ctx.angularPID.reset();
        }
    } else if (mPhase == SettlePhase::Turn) {
        lateral = ctx.lateralPID.update(along, dt) + push(mDrivePush, along, tol, ctx.atRest, dt);
        angular = ctx.angularPID.update(endHeadingError, dt) +
                  push(mTurnPush, endHeadingError, degToRad(mParams.headingTolerance), ctx.atRest, dt);
        remaining = std::fabs(along) + std::fabs(endHeadingError) * halfTrack;
    }

    MotionOutput out = mixDrive(clamp(lateral, -mParams.maxSpeed, mParams.maxSpeed),
                                clamp(angular, -mParams.maxSpeed, mParams.maxSpeed), mParams.maxSpeed);
    out.remaining = remaining;
    out.restartProgress = mRestartProgress;
    mRestartProgress = false;
    return out;
}

}  // namespace FBLIB
