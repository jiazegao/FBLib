#include "FBLib/Movement_Control/Path.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace FBLIB {

// ============================================================================
// Looking a path up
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
// start is along the way it sets off, as long as the way to the first point;
// at a point between two others it is half the way from the one before to the
// one after (Catmull-Rom), or, for a smooth path, what makes its second
// derivative go on through the point; at the end it is the last stretch, or
// along the end heading and as long as that stretch.
//
// It is the path vexsim's autonomous maker draws for a step through the same
// points, and its exported motions plan (vexsim/algorithms/control/
// trajectory.py), so a route drives what its plan shows. A test holds it to
// vexsim's numbers.

namespace {

constexpr double STEP = 0.25;        // inches between the curve's places, at most
constexpr double MERGE = 0.5;        // inches: a point nearer than this to the one before is the same
constexpr double MERGE_START = 1.5;  // ... and one nearer than this to the start: it is there

struct Point {
    double x{0.0}, y{0.0};
};

double apart(const Point& a, const Point& b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

/// The points the path goes through, the start first, without those that
/// nearly coincide with the one before. The start alone: nowhere to go.
std::vector<Point> stops(double x, double y, const std::vector<Pose>& points) {
    std::vector<Point> q{{x, y}};
    if (points.empty()) return q;
    for (std::size_t i = 0; i + 1 < points.size(); i++) {
        const Point next{points[i].x, points[i].y};
        if (!std::isfinite(next.x) || !std::isfinite(next.y)) continue;
        if (apart(q.back(), next) >= (q.size() < 2 ? MERGE_START : MERGE)) q.push_back(next);
    }
    const Point last{points.back().x, points.back().y};
    if (!std::isfinite(last.x) || !std::isfinite(last.y)) return {q.front()};  // no way to go
    while (q.size() > 1 && apart(q.back(), last) < MERGE) q.pop_back();
    if (apart(q.back(), last) >= MERGE) q.push_back(last);
    return q;
}

/// The tangents at the inner points of a smooth (C²) path over the straight
/// distances between its points: the tridiagonal system of a clamped cubic
/// spline. Over the points' number instead, a short piece between long ones
/// would loop. `tangent` holds the two at the ends, per inch.
void smoothTangents(const std::vector<Point>& q, const std::vector<double>& length, std::vector<Point>& tangent) {
    const std::size_t m = q.size() - 1;
    std::vector<double> upper(m, 0.0);
    for (std::size_t i = 1; i < m; i++) {
        const double before = length[i - 1], after = length[i];
        const double r = 1.0 / (2.0 * (before + after) - after * upper[i - 1]);
        auto known = [&](double p, double at, double n, double last) {
            return (3.0 * (after / before * (at - p) + before / after * (n - at)) - after * last) * r;
        };
        upper[i] = before * r;
        tangent[i] = {known(q[i - 1].x, q[i].x, q[i + 1].x, tangent[i - 1].x),
                      known(q[i - 1].y, q[i].y, q[i + 1].y, tangent[i - 1].y)};
    }
    for (std::size_t i = m - 1; i > 0; i--) {
        tangent[i].x -= upper[i] * tangent[i + 1].x;
        tangent[i].y -= upper[i] * tangent[i + 1].y;
    }
}

}  // namespace

std::vector<PathPoint> curveThrough(double x, double y, double travel, const std::vector<Pose>& points,
                                    double endTravel, bool smooth) {
    const std::vector<Point> q = stops(x, y, points);
    if (q.size() < 2) return {{0.0, x, y, travel, 0.0}};

    const std::size_t m = q.size() - 1;  // pieces, each a cubic Hermite curve
    std::vector<double> length(m);
    for (std::size_t i = 0; i < m; i++) length[i] = apart(q[i], q[i + 1]);
    std::vector<Point> tangent(m + 1);
    tangent[0] = {std::cos(travel) * length[0], std::sin(travel) * length[0]};
    for (std::size_t i = 1; i < m; i++) {
        tangent[i] = {(q[i + 1].x - q[i - 1].x) / 2.0, (q[i + 1].y - q[i - 1].y) / 2.0};
    }
    if (std::isnan(endTravel)) {
        tangent[m] = {q[m].x - q[m - 1].x, q[m].y - q[m - 1].y};
    } else {
        tangent[m] = {std::cos(endTravel) * length[m - 1], std::sin(endTravel) * length[m - 1]};
    }
    std::vector<double> per(m, 1.0);  // what a piece's tangents are per: a smooth path's are per inch
    if (smooth) {
        per = length;
        tangent[0] = {tangent[0].x / length[0], tangent[0].y / length[0]};
        tangent[m] = {tangent[m].x / length[m - 1], tangent[m].y / length[m - 1]};
        smoothTangents(q, length, tangent);
    }

    std::vector<PathPoint> curve;
    double s = 0.0;
    double previous = travel;
    for (std::size_t i = 0; i < m; i++) {
        const Point& p0 = q[i];
        const Point& p1 = q[i + 1];
        const Point m0{tangent[i].x * per[i], tangent[i].y * per[i]};
        const Point m1{tangent[i + 1].x * per[i], tangent[i + 1].y * per[i]};
        const int count = std::max(4, static_cast<int>(std::ceil(length[i] / STEP)));
        for (int k = (i == 0 ? 0 : 1); k <= count; k++) {
            const double u = static_cast<double>(k) / count;
            const double u2 = u * u;
            const double u3 = u2 * u;
            const double h00 = 2 * u3 - 3 * u2 + 1, h10 = u3 - 2 * u2 + u, h01 = -2 * u3 + 3 * u2, h11 = u3 - u2;
            const double d00 = 6 * u2 - 6 * u, d10 = 3 * u2 - 4 * u + 1, d01 = -6 * u2 + 6 * u, d11 = 3 * u2 - 2 * u;
            const double e00 = 12 * u - 6, e10 = 6 * u - 4, e01 = -12 * u + 6, e11 = 6 * u - 2;
            const double px = h00 * p0.x + h10 * m0.x + h01 * p1.x + h11 * m1.x;
            const double py = h00 * p0.y + h10 * m0.y + h01 * p1.y + h11 * m1.y;
            const double dx = d00 * p0.x + d10 * m0.x + d01 * p1.x + d11 * m1.x;
            const double dy = d00 * p0.y + d10 * m0.y + d01 * p1.y + d11 * m1.y;
            const double ex = e00 * p0.x + e10 * m0.x + e01 * p1.x + e11 * m1.x;
            const double ey = e00 * p0.y + e10 * m0.y + e01 * p1.y + e11 * m1.y;
            const double rate = std::hypot(dx, dy);
            double heading = previous;
            double curvature = 0.0;
            if (rate > 1e-12) {
                heading = previous + std::remainder(std::atan2(dy, dx) - previous, 2.0 * M_PI);
                curvature = (dx * ey - dy * ex) / (rate * rate * rate);
            }
            if (!curve.empty()) s += std::hypot(px - curve.back().x, py - curve.back().y);
            curve.push_back({s, px, py, heading, curvature});
            previous = heading;
        }
    }
    return curve;
}

std::vector<Pose> pathThrough(const Pose& start, const std::vector<Pose>& points, const PathParams& params) {
    const double end = std::isnan(params.endHeading) ? std::nan("") : vexToStdRad(params.endHeading);
    const std::vector<PathPoint> curve = curveThrough(start.x, start.y, start.theta, points, end, params.smooth);
    if (curve.size() < 2) return {start};

    // The curve again at an even spacing
    const double total = curve.back().s;
    const double spacing = std::max(static_cast<double>(params.spacing), 0.05);
    const int count = std::max(1, static_cast<int>(std::lround(total / spacing)));
    std::vector<Pose> path;
    path.reserve(static_cast<std::size_t>(count) + 1);
    std::size_t j = 1;
    for (int k = 0; k <= count; k++) {
        const double at = total * k / count;
        while (j + 1 < curve.size() && curve[j].s < at) j++;
        const PathPoint& a = curve[j - 1];
        const PathPoint& b = curve[j];
        const double span = b.s - a.s;
        const double f = span > 1e-12 ? std::clamp((at - a.s) / span, 0.0, 1.0) : 0.0;
        path.push_back({static_cast<float>(a.x + f * (b.x - a.x)), static_cast<float>(a.y + f * (b.y - a.y)),
                        wrapRad(static_cast<float>(a.heading + f * (b.heading - a.heading)))});
    }
    return path;
}

}  // namespace FBLIB
