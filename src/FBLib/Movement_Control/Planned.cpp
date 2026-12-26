#include "FBLib/Movement_Control/Planned.hpp"

#include <algorithm>
#include <cmath>

namespace FBLIB {

namespace {

constexpr double TURN = 2.0 * M_PI;
constexpr double M_PER_IN = 0.0254;             // the regulators' gains are in metres
constexpr double UNIT_VOLTS = 0.094488;         // volts of a motor unit: 127 is 12 V
constexpr double MOST_VOLTS = 11.5;             // what a side is told at most
constexpr double SMOOTHING_S = 0.030;           // of the speeds measured from the poses

constexpr double UNLIMITED = 1e6;               // in/s² sideways: no limit

// Waiting for the robot
constexpr double LEAD = 2.0, LEAD_FADE = 4.0;   // inches: it slows once the robot is so far behind, and
                                                // waits that much further on
constexpr double STILL = 2.0, TOLD_TO_GO = 10.0;  // in/s: held is a robot that goes slower than the first
constexpr double HELD_S = 0.150;                  // though it's told more than the second, for so long

// What counts as progress
constexpr double CARRIED = 2.0, CLOSER = 0.05;  // inches further from its target than it was, and nearer
constexpr double PATIENCE_S = 0.75;             // how long it goes on without coming nearer
constexpr int CARRIES = 8;                      // how often what counts as progress starts over for it

// Holding it to the plan
constexpr double SPEED_AHEAD_S = 0.010;         // the plan's speed is taken a tick ahead: it's when the
                                                // wheels have it
constexpr double SPIN_AHEAD_S = 0.040;          // and the heading's error that much ahead
constexpr double PUSH_AHEAD_S = 0.40;           // drift that the bend doesn't account for is a push, met
constexpr double PUSH_UNSURE = 8.0;             // before it has moved the robot far; under so much (in/s)
                                                // it may be the bend's after all

// How it slides
constexpr double MOST_PIVOT = 6.0, NO_PIVOT = 8.0;  // inches (further off than the second: a push)
constexpr double MOST_SLIDE = 0.12, LEARNING_S = 0.25;
constexpr double PIVOT_CHANGED = 0.5;               // inches: the gains are worked out again

// Coming to rest
constexpr double CLOSE = 0.6, CLOSEST = 0.5;    // what it goes for: this share of the tolerance, and no
                                                // more than so many inches
constexpr double PER_INCH = 9.0;                // in/s for each inch still to go...
constexpr double FASTEST = 24.0;                // ... at most
constexpr double PER_RADIAN = 12.0, PER_RADIAN_AIMING = 9.0, DAMPING = 0.2;
constexpr double FASTEST_TURN = 3.5;            // rad/s: quicker, grippy wheels at one end lose their hold
constexpr double ON_COURSE = M_PI / 6.0;        // it drives once it faces its way within this
constexpr double AIM_S = 1.5;                   // how long one try may take, and its way at FASTEST
constexpr int TRIES = 4;
constexpr double LATE_S = 0.3;                  // a turn back is over this long before the timeout
constexpr double ON_THE_SPOT = 1.5, AT_REST = 3.0;  // rad/s, in/s: such a turn waits for such a robot
constexpr double REST_S = 0.4, RESTS_S = 2.0;       // at most so long, and in all

double signOf(double value) {
    return value > 1e-3 ? 1.0 : value < -1e-3 ? -1.0 : 0.0;
}

/// Between two sets of gains
PlanGain blend(const PlanGain& from, const PlanGain& to, double f) {
    auto mix = [f](double a, double b) { return a + f * (b - a); };
    return {mix(from.vx, to.vx), mix(from.vy, to.vy), mix(from.vh, to.vh), mix(from.wx, to.wx),
            mix(from.wy, to.wy), mix(from.wh, to.wh), mix(from.v, to.v),   mix(from.w, to.w)};
}

}  // namespace

// ============================================================================
// What it was asked for
// ============================================================================

std::unique_ptr<PlannedMotion> PlannedMotion::through(const std::vector<Pose>& points, const PathParams& path,
                                                      const PlanParams& params) {
    std::unique_ptr<PlannedMotion> motion(new PlannedMotion(Kind::Path, params));
    motion->mPoints = points;
    motion->mPath = path;
    return motion;
}

std::unique_ptr<PlannedMotion> PlannedMotion::arc(float radius, float degrees, const PlanParams& params) {
    std::unique_ptr<PlannedMotion> motion(new PlannedMotion(Kind::Arc, params));
    motion->mRadius = radius;
    motion->mDegrees = degrees;
    return motion;
}

std::unique_ptr<PlannedMotion> PlannedMotion::straight(float distance, const PlanParams& params) {
    std::unique_ptr<PlannedMotion> motion(new PlannedMotion(Kind::Straight, params));
    motion->mDistance = distance;
    return motion;
}

std::unique_ptr<PlannedMotion> PlannedMotion::settle(float x, float y, const SettleParams& params) {
    PlanParams plan;
    plan.targetTolerance = params.targetTolerance;
    plan.headingTolerance = params.headingTolerance;
    std::unique_ptr<PlannedMotion> motion(new PlannedMotion(Kind::Point, plan));
    motion->mPoints = {{x, y, 0.0f}};
    motion->mPath.endHeading = params.heading;
    motion->mFaces = !std::isnan(params.heading);
    return motion;
}

MotionGoal PlannedMotion::goal() const {
    static constexpr const char* NAMES[] = {"movePlanned", "movePlannedArc", "movePlannedDistance", "settleAt"};
    MotionGoal goal;
    goal.name = NAMES[static_cast<std::size_t>(mKind)];
    if (!mPlan.empty()) {
        goal.x = static_cast<float>(mPlan.back().x);
        goal.y = static_cast<float>(mPlan.back().y);
        if (mFaces) goal.theta = wrapRad(static_cast<float>(mPlan.back().heading));
    } else if (!mPoints.empty()) {
        goal.x = mPoints.back().x;
        goal.y = mPoints.back().y;
        if (!std::isnan(mPath.endHeading)) goal.theta = vexToStdRad(mPath.endHeading);
    }
    goal.tolerance = std::max(mParams.targetTolerance, mParams.earlyExitRange);
    if (mFaces) goal.headingTolerance = mParams.headingTolerance;
    return goal;
}

// ============================================================================
// The plan
// ============================================================================

PlanLimits PlannedMotion::limits(const MotionContext& ctx) const {
    auto first = [](float own, float robot, double usual) {
        return own > 0.0f ? own : robot > 0.0f ? robot : usual;
    };
    const DriveModel& drive = ctx.drive;
    const double top = std::max(ctx.maxSpeedInPerSec, 1.0f);
    PlanLimits limits;
    limits.wheelSpeed = first(drive.maxVelocity, 0.0f, 0.8 * top);
    limits.speed = first(mParams.maxVelocity, 0.0f, limits.wheelSpeed);
    limits.maxAccel = first(mParams.maxAccel, drive.maxAccel, 120.0);
    limits.maxLateralAccel =
        mParams.maxLateralAccel < 0.0f ? UNLIMITED : first(bendLimit(mParams.maxLateralAccel, ctx), 0.0f, 20.0);
    limits.maxJerk = mParams.maxJerk;
    limits.trackWidth = ctx.trackWidth;
    limits.maxVolts = mParams.maxVolts;
    limits.kS = drive.kS;
    // (Near 12 V at its top speed, a drive's. One given in other units had the robot run away.)
    limits.kV = std::clamp(first(drive.kV, 0.0f, 12.0 / top), 0.5 * 12.0 / top, 1.5 * 12.0 / top);
    limits.kA = drive.kA;
    limits.kT = drive.kT;
    limits.endSpeed = std::max(mParams.endVelocity, 0.0f);
    return limits;
}

void PlannedMotion::start(const Pose& pose, const MotionContext& ctx) {
    mLast = pose;
    mSlides = ctx.slides != nullptr ? *ctx.slides : SlideEstimate{0.0f, 0.0f};
    mLimits = limits(ctx);

    // A target that isn't a number is no way to go, and a plan to it had no end
    bool known = std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta) &&
                 std::isfinite(mRadius) && std::isfinite(mDegrees) && std::isfinite(mDistance) &&
                 !std::isinf(mPath.endHeading);
    for (const Pose& point : mPoints) known = known && std::isfinite(point.x) && std::isfinite(point.y);
    if (!known) return;  // (with no plan it ends at once: update())

    // A line's sign is the way it goes, as moveDistance()'s is
    const bool forwards = mKind == Kind::Straight ? mParams.forwards == (mDistance >= 0.0f) : mParams.forwards;
    if (std::isnan(mParams.startVelocity)) {
        const double speed = (ctx.leftSpeed + ctx.rightSpeed) / 2.0;
        mLimits.startSpeed = std::isfinite(speed) ? std::max(forwards ? speed : -speed, 0.0) : 0.0;
    } else {
        mLimits.startSpeed = mParams.startVelocity;
    }
    const double endHeading = std::isnan(mPath.endHeading) ? std::nan("") : vexToStdRad(mPath.endHeading);
    switch (mKind) {
        case Kind::Path:
            mPlan = planThrough(pose.x, pose.y, pose.theta, mPoints, forwards, endHeading, mPath.smooth, mLimits);
            break;
        case Kind::Arc:
            mPlan = planArc(pose.x, pose.y, pose.theta, mRadius, -degToRad(mDegrees), forwards, mLimits);
            break;
        case Kind::Straight:
            mPlan = planStraight(pose.x, pose.y, pose.theta, mDistance, forwards, mLimits);
            break;
        case Kind::Point:
            mPlan = {{.x = mPoints.back().x, .y = mPoints.back().y, .heading = mFaces ? endHeading : pose.theta}};
            break;
    }

    mRamsete = !mParams.ltv || !std::isnan(mParams.bBar) || !std::isnan(mParams.zeta);
    if (mRamsete) {
        const double width = std::max(ctx.trackWidth, 1.0f) * M_PER_IN;
        mBeta = (std::isnan(mParams.bBar) ? 2.0 : mParams.bBar) / (width * width);
        mZeta = std::isnan(mParams.zeta) ? 0.7 : mParams.zeta;
    } else if (mPlan.size() > 1) {
        mGainsPivot = mSlides.pivot;
        mGains = planGains(mPlan, mGainsPivot, 0.7 * mLimits.maxLateralAccel);
    }
}

// ============================================================================
// How the robot moves
// ============================================================================
//
// In a bend, omni wheels slide until those at the front hold: the robot turns
// about a point that far ahead of its tracking centre, which goes sideways,
// outwards. How far ahead is its sideways speed over its turning, measured in
// hard bends (in gentle ones it hardly slides). (The point it turns about on the
// spot is another, which Chassis measures: TurningPoint, Motion.hpp.)
// ============================================================================

void PlannedMotion::measure(const Pose& pose, double dt, const MotionContext& ctx) {
    if (!(dt > 0.0)) return;
    const double turned = angleDiffRad(mLast.theta, pose.theta), mid = mLast.theta + turned / 2.0;
    const double dx = pose.x - mLast.x, dy = pose.y - mLast.y, c = std::cos(mid), s = std::sin(mid);
    const double weight = 1.0 - std::exp(-dt / SMOOTHING_S);
    mForward += weight * ((dx * c + dy * s) / dt - mForward);
    mAside += weight * ((dy * c - dx * s) / dt - mAside);
    mSpin += weight * (turned / dt - mSpin);
    mLast = pose;

    // (a bend slides it outwards: inwards is a push)
    const double bend = mForward * mSpin;
    if (mPlan.size() < 2 || std::fabs(bend) < 0.7 * mLimits.maxLateralAccel || bend * mAside > 0.0) return;
    const double learned = 1.0 - std::exp(-dt / LEARNING_S), pivot = std::fabs(mAside / mSpin);
    mSlides.slide += static_cast<float>(learned * (std::min(-mAside / bend, MOST_SLIDE) - mSlides.slide));
    if (pivot < NO_PIVOT) {
        mSlides.pivot += static_cast<float>(learned * (std::min(pivot, MOST_PIVOT) - mSlides.pivot));
    }
    if (ctx.slides != nullptr) {
        ctx.slides->slide = mSlides.slide;
        ctx.slides->pivot = mSlides.pivot;
    }
}

// ============================================================================
// A tick
// ============================================================================

MotionOutput PlannedMotion::update(const Pose& pose, float dt, const MotionContext& ctx) {
    MotionOutput out;
    if (mPlan.empty()) {  // no volts to go with
        out.done = true;
        out.exit = MotionExit::Stalled;
        return out;
    }
    const double tick = mBegun ? dt : 0.0;  // (the first is at the moment it was planned)
    measure(pose, tick, ctx);
    mElapsed += tick;
    mTime += tick * mRate;

    const PlanState& end = mPlan.back();
    const double miss = std::hypot(end.x - pose.x, end.y - pose.y);
    out.distanceError = static_cast<float>(miss);
    if (mFaces) {
        out.headingError =
            static_cast<float>(std::fabs(std::remainder(end.heading - pose.theta, TURN)) * 180.0 / M_PI);
    }
    const bool held = mElapsed >= SMOOTHING_S && ctx.speed < STILL && std::fabs(mTold) > TOLD_TO_GO;
    mHeld = !held ? -1.0 : mHeld < 0.0 ? 0.0 : mHeld + tick;

    const double range = mParams.earlyExitRange;
    Command command;
    if (mTime < end.t) {
        const PlanState want = planAt(mPlan, mTime);
        out.planX = static_cast<float>(want.x);
        out.planY = static_cast<float>(want.y);
        // (Its proximity stays Far: the motion isn't over before its plan is)
        out.remaining = static_cast<float>(end.s - want.s + std::hypot(want.x - pose.x, want.y - pose.y));
        if (range > 0.0 && miss < range && out.remaining < 2.0 * range) {
            out.done = true;
            out.exit = MotionExit::EarlyExit;
            return out;
        }
        command = track(pose, want);
    } else {
        if (mLimits.endSpeed > 0.0 || !mParams.settle) {
            out.done = true;
            out.exit = MotionExit::Passed;
            return out;
        }
        if (range > 0.0 && miss < range) {
            out.done = true;
            out.exit = MotionExit::EarlyExit;
            return out;
        }
        command = comeToRest(pose, tick, ctx, out);
        out.proximity = proximityOf(out.distanceError, mParams.targetTolerance, ctx.nearFactor);
        if (mFaces) {
            out.proximity = furthest(out.proximity,
                                     proximityOf(out.headingError, mParams.headingTolerance, ctx.nearFactor));
        }
    }
    countProgress(command, tick, out);
    drive(command, ctx, out);
    mBegun = true;
    return out;
}

/// What the stall and "Stopped" exits should know besides the wheel travel left
void PlannedMotion::countProgress(const Command& command, double dt, MotionOutput& out) {
    // Carried off, as by another robot, it can't come any nearer: what counts starts over. By
    // where it is, not by how it turns, and a few times only: at a wall short of its target a
    // robot can swing to and fro for good. (One that's held isn't carried anywhere, and stalls.)
    const double away = mArrived ? out.distanceError : out.remaining;  // (no turning in either)
    if (out.restartProgress) mNearest = away;
    if (away > mNearest + CARRIED && mCarried < CARRIES) {
        mCarried++;
        mNearest = away;
        out.restartProgress = true;
    }
    mNearest = std::min(mNearest, away);
    if (out.restartProgress || out.remaining < mLeast - CLOSER) {
        mLeast = out.remaining;
        mStuck = 0.0;
        return;
    }
    mStuck += dt;
    // Close to its target and still driving at it, it hasn't stopped there: something holds it
    // for a moment, or friction does
    const bool trying = command.v != 0.0 || command.w != 0.0;
    if (out.proximity == Proximity::Near && trying && mStuck < PATIENCE_S) out.restartProgress = true;
}

// ============================================================================
// Held to the plan
// ============================================================================

PlannedMotion::Command PlannedMotion::track(const Pose& pose, const PlanState& want) {
    const double dx = want.x - pose.x, dy = want.y - pose.y;
    const double behind =
        (dx * std::cos(want.heading) + dy * std::sin(want.heading)) * (want.v < 0.0 ? -1.0 : 1.0);
    if (mParams.timeScaling) {
        // The plan's clock slows; the robot keeps its drive to catch up with, even at a stand
        mRate = mHeld >= HELD_S ? 0.0 : std::clamp(1.0 - (behind - LEAD) / LEAD_FADE, 0.0, 1.0);
    }

    const double c = std::cos(pose.theta), s = std::sin(pose.theta);
    const double ex = (c * dx + s * dy) * M_PER_IN, ey = (c * dy - s * dx) * M_PER_IN;
    // RAMSETE faces the way the plan goes once the robot has slid (at rest it doesn't yet)
    const PlanState led =
        mRamsete ? planAt(mPlan, mTime + std::min<double>(mSlides.slide, 0.5 * mTime)) : want;
    const double eh = std::remainder(led.heading - pose.theta, TURN);
    const double heading = eh - (mSpin - want.omega) * SPIN_AHEAD_S;
    const double speed = planAt(mPlan, mTime + SPEED_AHEAD_S).v * M_PER_IN;

    // Going sideways faster than its bend explains, it's pushed. (No bend slides it inwards.)
    const double slid = mRamsete ? mSlides.slide * mForward : std::copysign(mSlides.pivot, mForward);
    const double drift = mAside + mSpin * slid;
    const double excess = std::max(std::fabs(drift) - PUSH_UNSURE, 0.0);
    const bool inwards = mAside * want.v * want.omega > 0.0;
    const double push = std::copysign(inwards ? std::fabs(drift) : excess, drift);
    const double aside = ey - push * M_PER_IN * PUSH_AHEAD_S;

    Command command{0.0, 0.0, want.a, want.alpha};
    if (mRamsete) {
        const double k = 2.0 * mZeta * std::sqrt(want.omega * want.omega + mBeta * speed * speed);
        const double sinc = std::fabs(eh) > 1e-6 ? std::sin(eh) / eh : 1.0;
        command.v = (speed * std::cos(eh) + k * ex) / M_PER_IN;
        command.w = led.omega + k * heading + mBeta * speed * sinc * aside;
    } else {
        const double hardest = 0.7 * mLimits.maxLateralAccel;
        if (std::fabs(mSlides.pivot - mGainsPivot) > PIVOT_CHANGED) {
            mGainsPivot = mSlides.pivot;
            mGains = planGains(mPlan, mGainsPivot, hardest);
        }
        const std::size_t now = std::min(mGains.size() - 2, static_cast<std::size_t>(mTime / mPlan[1].t));
        // The gains are for small errors, and for as long as the plan has left. (Near its end
        // it turns away from an error, which swings the robot's middle the right way.) Further
        // off than any plan it keeps to, the robot has longer, for the plan waits.
        const double off = std::max({std::fabs(ey) / 0.04, std::fabs(ex) / 0.10, std::fabs(eh) / 0.5});  // m, m, rad
        const PlanGain line = straightGain(std::copysign(std::max(10.0, std::fabs(want.v)), want.v));
        const PlanGain u = blend(mGains[now], line, std::clamp(off - 1.0, 0.0, 1.0));
        // And with a large one it would turn right round, or stop where its terms cancel: it
        // comes back to the path at most so steeply, and the rest is held to what the gains are
        // good for.
        constexpr double STEEPEST = 1.2, FURTHEST = 0.3, SMALL = 1.5 * M_PER_IN;  // rad, m, m
        const double most = std::max(1e-6, STEEPEST * std::fabs(u.wh));
        // For a slide to come it would back up first where a bend is near and tight, by inches
        const double pace = std::fabs(speed), ready = std::clamp(u.v, -0.5 * pace, 0.5 * pace);
        // And in a bend it would put an error to the side right by going ahead or behind, until
        // the bend has turned the one into the other. For a small one that isn't worth much: it
        // took a grippy robot past the end of a short arc by an inch, and where MCL's corrections
        // move the pose about, to and fro all the way.
        const double shunt = std::clamp(u.vy * aside, -0.25 * pace, 0.25 * pace) +
                             u.vy * (std::clamp(aside, -FURTHEST, FURTHEST) - std::clamp(aside, -SMALL, SMALL));
        // Where the plan all but waits for it, it doesn't turn on with the plan either: that
        // and its way back can cancel out, and it stood there
        const double turning = std::min(1.0, 2.0 * mRate) * (want.omega + u.w);
        command.v = (speed * std::cos(eh) + ready + shunt + u.vx * ex + u.vh * std::clamp(heading, -1.0, 1.0)) /
                    M_PER_IN;
        command.w = turning + u.wx * std::clamp(ex, -FURTHEST, FURTHEST) + u.wh * heading +
                    most * std::tanh(u.wy * aside / most);
    }
    // Catching up, it isn't asked for speed and turning together beyond what holds it: that
    // slides it further. And thrown sideways, it needs its wheels' grip to stop that first:
    // turning on at speed with the plan, it slides for seconds.
    double most = std::max(50.0, std::fabs(want.v * want.omega));
    if (!mRamsete) most = std::max(mLimits.maxLateralAccel / 4.0, most - excess / 0.2);
    if (std::fabs(command.v * command.w) > most) {
        command.v = std::copysign(most / std::fabs(command.w), command.v);
    }
    return command;
}

// ============================================================================
// Coming to rest
// ============================================================================

PlannedMotion::Command PlannedMotion::comeToRest(const Pose& pose, double dt, const MotionContext& ctx,
                                                 MotionOutput& out) {
    Command command;
    const PlanState& goal = mPlan.back();
    const double tolerance = mParams.targetTolerance, near = std::min(CLOSE * tolerance, CLOSEST);
    const double turn = mFaces ? std::remainder(goal.heading - pose.theta, TURN) : 0.0;
    const double c = std::cos(pose.theta), s = std::sin(pose.theta);
    if (!mArrived) {
        mArrived = true;
        out.restartProgress = true;
    }

    // It's the point it turns about that has a way to go: in line with the target or, if
    // it has a way to face, to where that turn leaves its tracking centre on it.
    const double ahead = ctx.ahead;
    const double tx = goal.x - pose.x + ahead * (c - (mFaces ? std::cos(goal.heading) : 0.0));
    const double ty = goal.y - pose.y + ahead * (s - (mFaces ? std::sin(goal.heading) : 0.0));
    const double away = mFaces ? std::hypot(tx, ty) : out.distanceError;
    const double along = tx * c + ty * s - (mFaces ? 0.0 : ahead);
    const double bearing0 = std::remainder(std::atan2(ty, tx) - pose.theta, TURN);
    // Is that beside the line it has to end along? Then it has to turn, go there and turn
    // back. (With no way to face, any miss is one.)
    const double beside =
        mFaces ? std::fabs(ty * std::cos(goal.heading) - tx * std::sin(goal.heading)) : away;
    // How far it would turn in all to go there in a gear, and then face the way it has to
    auto turning = [&](bool back) {
        const double first = std::remainder(bearing0 + (back ? M_PI : 0.0), TURN);
        return std::fabs(first) + (mFaces ? std::fabs(std::remainder(turn - first, TURN)) : 0.0);
    };
    // (With the motion's timeout near, facing the way it should counts for more: it sets off
    // only with the time to be back, and turns back while there's time for that.)
    const bool late = mFaces && std::fabs(turn) / FASTEST_TURN + LATE_S > ctx.timeLeft;
    if (mAiming) {
        const bool there = away < CLOSE * near || (away <= near && ctx.speed < STILL);
        if (there || late || mElapsed >= mAimBy) {  // (or it won't get there: it has yet to turn back)
            mAiming = false;
            out.restartProgress = true;
        }
    } else if (beside > tolerance && mTries < TRIES && (mTries == 0 || std::fabs(turn) < ON_COURSE)) {
        // (Until it has all but turned back, where that leaves it hangs on how well it knows
        // the point it turns about)
        const bool back = turning(true) < turning(false);
        const double takes = turning(back) / FASTEST_TURN + away / FASTEST;
        if (!mFaces || 1.2 * takes + LATE_S < ctx.timeLeft) {
            mAiming = true;
            mTries++;
            mReverse = back;
            mAimBy = mElapsed + AIM_S + away / FASTEST;
            out.restartProgress = true;
        }
    }

    double toFace = turn;  // before it drives
    double perRadian = PER_RADIAN;
    if (mAiming) {
        // The point, in the gear that turns it least. An error to the side is removed by turning
        // first, never by projecting it away. But only until driving straight on ends well inside:
        // so near a point, the way to it swings with every tenth of an inch.
        if (turning(!mReverse) + 0.35 < turning(mReverse)) mReverse = !mReverse;
        const double bearing = std::remainder(bearing0 + (mReverse ? M_PI : 0.0), TURN);
        const double enough = std::asin(std::min(1.0, near / 2.0 / std::max(away, 1e-9)));
        toFace = std::copysign(std::max(std::fabs(bearing) - enough, 0.0), bearing);
        if (away <= near) toFace = 0.0;
        perRadian = PER_RADIAN_AIMING;
    } else if (std::fabs(turn) <= degToRad(mParams.headingTolerance) / 2.0) {
        toFace = 0.0;
    }
    if (toFace != 0.0) {
        command.w = std::clamp(perRadian * toFace - DAMPING * mSpin, -FASTEST_TURN, FASTEST_TURN);
    }
    // Its speed tapers to nothing at ON_COURSE: a step there can carry the robot across the
    // target before it turns. (Inside the tolerance it goes on taking up what's left, while it
    // comes to rest.)
    if (std::fabs(toFace) <= ON_COURSE && away > 0.3 * near) {
        command.v = std::clamp(PER_INCH * along, -FASTEST, FASTEST) * std::cos(3.0 * toFace);
    }
    const double turnBack = mAiming && mFaces ? std::fabs(std::remainder(turn - toFace, TURN)) : 0.0;
    out.remaining = static_cast<float>(out.distanceError + (std::fabs(toFace) + turnBack) * ctx.trackWidth / 2.0);

    // Driven while it turns harder than its wheels hold it, it would swing round the point.
    // (They hold twice what a plan asks of them in a bend.)
    const double hold = 2.0 * mLimits.maxLateralAccel / std::max(std::fabs(mSpin), 0.1);
    command.v = std::clamp(command.v, -hold, hold);
    // On four omni wheels nothing stops a robot that slides while it turns on the spot: those
    // in front push one way, those behind the other. So it comes to rest first, for a moment
    // at most: one that's pushed all the while turns as it can.
    if (std::fabs(command.w) < ON_THE_SPOT || std::fabs(command.v) > 1.0) {
        mPivoting = false;
        mResting = 0.0;
    } else if (!mPivoting) {
        mPivoting = std::hypot(mForward, mAside) < AT_REST || mResting >= REST_S;
        if (!mPivoting) {
            command.w = 0.0;
            mResting += dt;
            mRested += dt;
            mAimBy += dt;
            if (mRested < RESTS_S) out.restartProgress = true;  // (this isn't a robot that gave up)
        }
    }
    return command;
}

// ============================================================================
// To the drive
// ============================================================================

void PlannedMotion::drive(const Command& command, const MotionContext& ctx, MotionOutput& out) {
    mTold = command.v;
    const double half = ctx.trackWidth / 2.0;
    double sides[2];  // left, right: motor units
    double most = 127.0;
    for (std::size_t i = 0; i < 2; i++) {
        const double outside = i == 0 ? -1.0 : 1.0;  // of a turn to the left
        const double v = command.v + outside * command.w * half;
        if (ctx.preview) {  // (an ideal drive: a command is a speed)
            sides[i] = v * 127.0 / std::max(ctx.maxSpeedInPerSec, 1.0f);
            continue;
        }
        const double a = command.a + outside * command.alpha * half;
        const double now = i == 0 ? ctx.leftSpeed : ctx.rightSpeed;
        const bool known = std::isfinite(now);
        // The wheels' speeds are two ticks old by the time the volts they ask for act. So
        // they're compared with what the wheels were told two ticks ago: with what they're told
        // now, they'd be behind whenever the plan speeds up, and get volts for it that it has
        // already.
        std::array<double, 2>& told = mToldSides[i];
        if (!mBegun) told.fill(known ? now : 0.0);
        const double kP = ctx.drive.kP > 0.0f ? ctx.drive.kP : 4.0 * mLimits.kV;
        const double lacks = known ? (mRamsete ? v : told[1]) - now : 0.0;
        told = {v, told[0]};
        double volts = mLimits.kS * signOf(v) + mLimits.kV * v + mLimits.kA * a +
                       outside * mLimits.kT * scrubShare(command.w) + kP * lacks;
        if (known) {
            // What's over the motors' back EMF drives their current, which their firmware limits
            // (at about 6.8 V). The plan keeps to PlanLimits::maxDrop; the rest is for putting
            // errors right.
            const double drop = std::max(6.5, mLimits.kS + mLimits.kT + 1.5), emf = mLimits.kV * now;
            volts = std::clamp(volts, emf - drop, emf + drop);
        }
        sides[i] = volts / UNIT_VOLTS;
        most = MOST_VOLTS / UNIT_VOLTS;
    }
    const double biggest = std::max(std::fabs(sides[0]), std::fabs(sides[1]));
    const double scale = biggest > most ? most / biggest : 1.0;  // both, so that it bends as it should
    out.left = static_cast<float>(sides[0] * scale);
    out.right = static_cast<float>(sides[1] * scale);
}

}  // namespace FBLIB
