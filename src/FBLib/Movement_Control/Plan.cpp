#include "FBLib/Movement_Control/Plan.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace FBLIB {

namespace {

constexpr double PERIOD = 0.01;       // seconds between a plan's states
constexpr double MOST_STATES = 6000;  // a minute's: a longer plan has them further apart
constexpr double SAME_TIME = 1e-9;    // seconds: a state this near the end is the end
constexpr double STEP = 0.25;         // inches between the places a line or an arc is timed at
constexpr double EASE = 1.0;          // inches either way that a path's bend is averaged over
constexpr double LONGEST = 2000.0;    // inches: no way to go is longer, and a Brain has no room for its plan
constexpr double M_PER_IN = 0.0254;

/// A path's bend, averaged over EASE either way. Where two of its pieces join,
/// it jumps from one place to the next. No robot's turning can, and a plan that
/// keeps its wheels within their volts would all but stop there.
void ease(std::vector<PathPoint>& path) {
    const std::size_t n = path.size();
    if (n < 3) return;
    std::vector<double> turned(n, 0.0);  // up to each place (radians)
    std::vector<double> bend(n);
    for (std::size_t j = 0; j < n; j++) bend[j] = path[j].curvature;
    for (std::size_t j = 1; j < n; j++) {
        turned[j] = turned[j - 1] + (bend[j] + bend[j - 1]) / 2.0 * (path[j].s - path[j - 1].s);
    }
    std::size_t from = 1, to = 1;  // the places just past either end of the stretch
    auto turnedBy = [&](double s, std::size_t& j) {
        while (j < n - 1 && path[j].s <= s) j++;
        const double before = path[j - 1].s, ds = path[j].s - before;
        const double there = bend[j - 1] + (ds > 1e-12 ? (s - before) / ds : 0.0) * (bend[j] - bend[j - 1]);
        return turned[j - 1] + (bend[j - 1] + there) / 2.0 * (s - before);
    };
    for (std::size_t j = 1; j + 1 < n; j++) {
        const double s = path[j].s;
        const double reach = std::min(EASE, std::min(s - path[0].s, path[n - 1].s - s));
        if (reach > 1e-9) {
            const double start = turnedBy(s - reach, from), end = turnedBy(s + reach, to);
            path[j].curvature = (end - start) / (2.0 * reach);
        }
    }
}

/// A line or an arc: `length` inches from (x, y), setting off in the direction
/// `travel` and bending `bend` radians an inch
std::vector<PathPoint> bentLine(double x, double y, double travel, double length, double bend) {
    const int count = std::max(2, static_cast<int>(std::ceil(length / STEP)));
    const double c = std::cos(travel), s = std::sin(travel);
    std::vector<PathPoint> path;
    path.reserve(static_cast<std::size_t>(count) + 1);
    for (int i = 0; i <= count; i++) {
        const double at = length * i / count;
        const double heading = travel + bend * at;
        if (std::fabs(bend) > 1e-12) {
            path.push_back({at, x + (std::sin(heading) - s) / bend, y - (std::cos(heading) - c) / bend, heading, bend});
        } else {
            path.push_back({at, x + at * c, y + at * s, heading, bend});
        }
    }
    return path;
}

/// A place to be, and no way to go
MotionPlan standing(double x, double y, double heading) {
    PlanState state;
    state.x = x;
    state.y = y;
    state.heading = heading;
    return {state};
}

/// The path timed: as fast as the limits let the robot go at each of its
/// places, then with a state every PERIOD, and at the end
MotionPlan timed(const std::vector<PathPoint>& path, bool forwards, const PlanLimits& limits) {
    const std::size_t n = path.size();
    const double turnedRound = forwards ? 0.0 : M_PI;  // the robot's heading, against the path's
    if (n == 0) return {PlanState{}};
    if (n < 2) return standing(path[0].x, path[0].y, path[0].heading - turnedRound);
    const double half = limits.trackWidth / 2.0, budget = limits.maxVolts - limits.kS - limits.kT;
    if (!(budget > 0.0)) return {};

    std::vector<double> v(n), t(n, 0.0), accel(n, 0.0);
    for (std::size_t j = 0; j < n; j++) {
        const double bend = std::fabs(path[j].curvature);
        v[j] = std::min(limits.speed, limits.wheelSpeed / (1.0 + bend * half));
        if (bend > 1e-9) v[j] = std::min(v[j], std::sqrt(limits.maxLateralAccel / bend));
    }
    // The most the speed may be at one end of the stretch up to place j with `u`
    // at its other end (left out: coasting), for either side's wheels throughout.
    // With w the faster end, |a| = (w² - u²) / (2 ds), so each budget is a
    // quadratic in w: the volts a side gets, and those of them over its back EMF
    // (kV v). Friction takes its share of the second too, scrub only in a bend. A
    // drive that scrubs hard always keeps a volt to go with.
    constexpr double COASTING = -1.0;
    auto reach = [&](std::size_t j, double u) {
        const double ds = path[j].s - path[j - 1].s;
        double most = std::numeric_limits<double>::infinity();
        if (ds <= 1e-12) return u < 0.0 ? most : u;
        const double p = path[j - 1].curvature, q = path[j].curvature;
        const double bend = std::max(std::fabs(p), std::fabs(q)), outside = 1.0 + half * bend;
        const double scrub =
            limits.kT > 0.0 && bend > 0.0 ? limits.kT * scrubShare(bend * std::max(v[j - 1], v[j])) : 0.0;
        double a = limits.kA * half * std::fabs(q - p) / ds;
        const double b = limits.kV * outside;
        double c = budget, d = std::max(1.0, limits.maxDrop - limits.kS - scrub);
        if (u >= 0.0) {
            const double r = limits.kA * outside / (2.0 * ds);
            a += r;
            c += r * u * u;
            d += r * u * u;
            most = std::sqrt(u * u + 2.0 * limits.maxAccel * ds);
        }
        if (a > 0.0 || b > 0.0) most = std::min(most, 2.0 * c / (b + std::sqrt(b * b + 4.0 * a * c)));
        if (a > 0.0) most = std::min(most, std::sqrt(d / a));
        return most;
    };
    v.front() = std::min(v.front(), std::max(0.0, limits.startSpeed));
    v.back() = std::min(v.back(), std::max(0.0, limits.endSpeed));
    for (std::size_t j = 1; j < n; j++) {
        const double most = reach(j, COASTING);
        v[j - 1] = std::min(v[j - 1], most);
        v[j] = std::min(v[j], most);
    }
    for (std::size_t j = 1; j < n; j++) v[j] = std::min(v[j], reach(j, v[j - 1]));
    for (std::size_t j = n - 1; j > 0; j--) v[j - 1] = std::min(v[j - 1], reach(j, v[j]));
    for (std::size_t j = 1; j < n; j++) {
        const double ds = path[j].s - path[j - 1].s, sum = v[j] + v[j - 1];
        t[j] = t[j - 1] + (sum > 1e-12 ? 2.0 * ds / sum : 0.0);
        accel[j] = ds > 1e-12 ? (v[j] * v[j] - v[j - 1] * v[j - 1]) / (2.0 * ds) : 0.0;
    }

    const double end = t[n - 1], side = forwards ? 1.0 : -1.0;
    if (!std::isfinite(end)) return {};
    const double period = std::max(PERIOD, end / MOST_STATES);
    MotionPlan plan;
    plan.reserve(static_cast<std::size_t>(end / period) + 2);
    std::size_t j = 1;  // the places j - 1 and j are either side of the time
    for (long k = 0;; k++) {
        double time = static_cast<double>(k) * period;
        const bool last = time > end - SAME_TIME;
        if (last) time = end;
        while (j < n - 1 && t[j] < time + SAME_TIME) j++;  // (at a place, what comes after it)
        const PathPoint& p = path[j - 1];
        const PathPoint& q = path[j];
        const double tau = time - t[j - 1], ds = q.s - p.s;
        const double s = std::clamp(p.s + v[j - 1] * tau + 0.5 * accel[j] * tau * tau, p.s, q.s);
        const double f = ds > 1e-12 ? (s - p.s) / ds : 0.0;
        const double speed = last ? v.back() : std::max(0.0, v[j - 1] + accel[j] * tau);
        const double a = last ? 0.0 : accel[j];
        const double curvature = p.curvature + f * (q.curvature - p.curvature);
        const double slope = ds > 1e-12 ? (q.curvature - p.curvature) / ds : 0.0;
        plan.push_back({time, s, p.x + f * (q.x - p.x), p.y + f * (q.y - p.y),
                        p.heading + f * (q.heading - p.heading) - turnedRound, side * speed, curvature * speed,
                        side * a, curvature * a + slope * speed * speed});
        if (last) return plan;
    }
}

/// The most the acceleration of a plan along a line changes over `n` states
double sharpest(const MotionPlan& plan, long n) {
    const long last = static_cast<long>(plan.size()) - 1;
    double most = 0.0;
    for (long k = 0; k <= last + n; k++) {
        const double now = k < last ? plan[static_cast<std::size_t>(k)].a : 0.0;
        const double then = k - n >= 0 && k - n < last ? plan[static_cast<std::size_t>(k - n)].a : 0.0;
        most = std::max(most, std::fabs(now - then));
    }
    return most;
}

/// A plan along a line, going on before and after it at its first and last
/// speeds, averaged over the last `n` states at each moment: `length` inches
MotionPlan averaged(const MotionPlan& plan, long n, double length, bool forwards) {
    const PlanState& front = plan.front();
    const PlanState& back = plan.back();
    const long ends = static_cast<long>(plan.size()) - 1;
    const double step = plan[1].t, over = static_cast<double>(n) * step, end = back.t + over;
    const double way = forwards ? 1.0 : -1.0;
    const double c = way * std::cos(front.heading), d = way * std::sin(front.heading);
    auto at = [&](long k) -> PlanState {
        PlanState state = k < 0 ? front : k >= ends ? back : plan[static_cast<std::size_t>(k)];
        if (k < 0 || k >= ends) {
            state.s += way * state.v * (static_cast<double>(k) * step - state.t);
            state.a = 0.0;
        }
        return state;
    };
    double sum = 0.0;  // of s over the states averaged, those at the ends by half
    for (long k = -n; k < 0; k++) sum += (at(k).s + at(k + 1).s) / 2.0;
    MotionPlan out;
    out.reserve(static_cast<std::size_t>(ends + n) + 1);
    auto add = [&](double t, double s, double v, double a) {
        out.push_back({t, s, front.x + s * c, front.y + s * d, front.heading, v, 0.0, a, 0.0});
    };
    for (long k = 0; static_cast<double>(k) * step < end - SAME_TIME; k++) {
        const PlanState now = at(k), then = at(k - n);
        const double s = sum / static_cast<double>(n) + way * front.v * over / 2.0;
        add(static_cast<double>(k) * step, std::clamp(s, 0.0, length), way * (now.s - then.s) / over,
            (now.v - then.v) / over);
        sum += (now.s + at(k + 1).s - then.s - at(k - n + 1).s) / 2.0;
    }
    add(end, length, back.v, 0.0);
    return out;
}

}  // namespace

MotionPlan planThrough(double x, double y, double heading, const std::vector<Pose>& points, bool forwards,
                       double endHeading, bool smooth, const PlanLimits& limits) {
    const double turnedRound = forwards ? 0.0 : M_PI;
    std::vector<PathPoint> path = curveThrough(x, y, heading + turnedRound, points, endHeading + turnedRound, smooth);
    if (path.size() < 2) {  // nowhere to go but the last fraction of an inch: no curve for that
        if (points.empty()) return standing(x, y, heading);
        return standing(points.back().x, points.back().y, std::isnan(endHeading) ? heading : endHeading);
    }
    if (path.back().s > LONGEST) return {};
    ease(path);
    return timed(path, forwards, limits);
}

MotionPlan planArc(double x, double y, double heading, double radius, double turn, bool forwards,
                   const PlanLimits& limits) {
    const double length = std::fabs(radius * turn);
    if (length < 1e-6) return standing(x, y, heading + turn);
    if (!(length <= LONGEST)) return {};
    return timed(bentLine(x, y, heading + (forwards ? 0.0 : M_PI), length, turn / length), forwards, limits);
}

MotionPlan planStraight(double x, double y, double heading, double distance, bool forwards,
                        const PlanLimits& limits) {
    const double length = std::fabs(distance), jerk = limits.maxJerk;
    if (length < 1e-6) return standing(x, y, heading);
    if (!(length <= LONGEST)) return {};
    auto line = [&](double inches, double accel) {
        PlanLimits within = limits;
        within.maxAccel = accel;
        return timed(bentLine(x, y, heading + (forwards ? 0.0 : M_PI), inches, 0.0), forwards, within);
    };
    const MotionPlan quick = line(length, limits.maxAccel);
    if (!(jerk > 0.0) || quick.size() < 3) return quick;

    // A limit on how fast the acceleration changes: the plan without one,
    // averaged over the last n states at each moment. So its speed bends into and
    // out of each ramp (an S-curve), and its speed, acceleration and volts, which
    // were within their limits at each of those states, still are. (Which is why
    // it isn't generateSCurve(): that knows no volts, and starts and ends at
    // rest.) It takes longer by the time it's averaged over, in which it covers
    // the way its first and its last speed do in half of that each. A short line
    // is over soonest at a gentler acceleration, which takes less averaging.
    const double step = quick[1].t, first = std::fabs(quick.front().v), last = std::fabs(quick.back().v);
    auto same = [](double speed, double wanted) { return std::fabs(std::fabs(speed) - wanted) < 1e-6; };
    for (const double accel : {std::min(limits.maxAccel, std::cbrt(length * jerk * jerk / 4.0)), limits.maxAccel}) {
        MotionPlan plan;
        long n = 0;
        for (double needs = accel / (jerk * step); needs > static_cast<double>(n) + 1e-6;
             needs = sharpest(plan, n) / (jerk * step)) {
            n = std::max(n + 1, static_cast<long>(std::ceil(needs)));
            const double left = length - (first + last) / 2.0 * static_cast<double>(n) * step;
            plan = left < STEP ? MotionPlan{} : line(left, accel);
            if (plan.size() < 2 || !same(plan.front().v, first) || !same(plan.back().v, last)) {
                plan.clear();
                break;
            }
        }
        if (!plan.empty()) return averaged(plan, n, length, forwards);
    }
    return quick;  // no room to be gentle in: it stops, or gets up to speed, as it can
}

PlanState planAt(const MotionPlan& plan, double time) {
    if (plan.empty()) return {};
    if (time <= plan.front().t) return plan.front();
    if (time >= plan.back().t) return plan.back();
    const std::size_t i = std::min(plan.size() - 2, static_cast<std::size_t>(time / plan[1].t));
    const PlanState& p = plan[i];
    const PlanState& q = plan[i + 1];
    const double f = q.t > p.t ? (time - p.t) / (q.t - p.t) : 0.0;
    auto between = [f](double from, double to) { return from + f * (to - from); };
    return {time, between(p.s, q.s), between(p.x, q.x), between(p.y, q.y), between(p.heading, q.heading),
            between(p.v, q.v), between(p.omega, q.omega), between(p.a, q.a), between(p.alpha, q.alpha)};
}

// ============================================================================
// The regulator
// ============================================================================

std::vector<PlanGain> planGains(const MotionPlan& plan, double pivot, double hardest) {
    const std::size_t n = plan.size();
    std::vector<PlanGain> gains(n);
    if (n == 0) return gains;
    // The slide for each radian of turning (metres). It lasts as long as the
    // robot goes on turning that way; and braking puts the weight on the wheels
    // in front, and the point it turns about further ahead: by half as much
    // again when it brakes as hard as it can (0.4 g).
    std::vector<double> slide(n, 0.0);
    double turning = 0.0, hard = 0.0;
    for (std::size_t i = 0; i < n; i++) {
        const PlanState& state = plan[i];
        if (state.omega * turning <= 0.0) hard = 0.0;  // it turns the other way now
        turning = state.omega;
        hard = std::max(hard, hardest > 0.0 ? std::min(1.0, std::fabs(state.v * state.omega) / hardest) : 1.0);
        const double way = state.v < 0.0 ? -1.0 : 1.0;
        const double braking = std::clamp(-state.a * way / 160.0, 0.0, 1.0);
        slide[i] = way * pivot * M_PER_IN * hard * (1.0 + braking / 2.0);
    }
    // The cost of an error (ahead, to the side, in heading), against speed and
    // turning that cost 1. Where a plan ends counts for more than how it gets
    // there: a motion that doesn't settle ends as its plan does.
    constexpr double QX = 25.0, QY = 196.0, QH = 12.0;
    double xx = QX * 4.0, xy = 0.0, xh = 0.0, yy = QY * 4.0, yh = 0.0, hh = QH * 0.25;  // P
    double ox = 0.0, oy = 0.0, oh = 0.0;  // the cost's part that is linear in the error
    for (std::size_t i = n - 1; i > 0; i--) {
        const PlanState& state = plan[i - 1];
        const double dt = plan[i].t - state.t, p = slide[i - 1];
        const double w = dt * state.omega, v = dt * state.v * M_PER_IN;
        // A = [1 w 0; -w 1 v; 0 0 1], B = dt [e_x, e_heading - p e_y], and the
        // plan's own turning adds p w to the error sideways. dt is cancelled
        // from (dt I + B' P B)^-1 B' before the 2 x 2 is solved.
        const double a = 1.0 + dt * xx, b = dt * (xh - p * xy), d = 1.0 + dt * (hh - 2.0 * p * yh + p * p * yy);
        const double inverse = 1.0 / (a * d - b * b);
        const double r = xy - w * yy, t = yy + w * xy, z = yh + v * yy;
        const double f = xx - w * xy, g = xy + w * xx, h = xh + v * xy;
        const double j = xh - w * yh - p * r, k = yh + w * xh - p * t, l = hh + v * yh - p * z;
        const double ex = ox + p * w * xy, ey = oy + p * w * yy, eh = oh + p * w * yh, m = eh - p * ey;
        const PlanGain u{(d * f - b * j) * inverse, (d * g - b * k) * inverse, (d * h - b * l) * inverse,
                         (a * j - b * f) * inverse, (a * k - b * g) * inverse, (a * l - b * h) * inverse,
                         (d * ex - b * m) * inverse, (a * m - b * ex) * inverse};
        gains[i - 1] = u;
        ox = ex - w * ey - dt * (u.vx * ex + u.wx * m);
        oy = ey + w * ex - dt * (u.vy * ex + u.wy * m);
        oh = eh + v * ey - dt * (u.vh * ex + u.wh * m);
        // P = dt Q + A' P A - (B' P A)' K, its upper triangle
        const double q = hh + v * yh;
        xx = f - w * r + dt * (QX - f * u.vx - j * u.wx);
        xy = g - w * t - dt * (f * u.vy + j * u.wy);
        xh = h - w * z - dt * (f * u.vh + j * u.wh);
        yy = t + w * g + dt * (QY - g * u.vy - k * u.wy);
        yh = z + w * h - dt * (g * u.vh + k * u.wh);
        hh = q + v * z + dt * (QH - h * u.vh - l * u.wh);
    }
    return gains;
}

PlanGain straightGain(double speed) {
    constexpr double WY = 14.0;  // the roots of planGains()' costs
    PlanGain gain;
    gain.vx = 5.0;
    gain.wy = speed < 0.0 ? -WY : WY;
    gain.wh = std::sqrt(12.0 + 2.0 * WY * std::fabs(speed) * M_PER_IN);
    return gain;
}

}  // namespace FBLIB
