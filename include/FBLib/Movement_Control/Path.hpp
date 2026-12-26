#pragma once

#include <limits>
#include <vector>

#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// Looking a path up
// ============================================================================

/// Find the closest point index on a path to a given pose
int closestPathIndex(const std::vector<Pose>& path, const Pose& pose);

/// Find the lookahead point index on a path (first point beyond lookaheadDist)
int lookaheadIndex(const std::vector<Pose>& path, const Pose& pose,
                   float lookaheadDist);

// ============================================================================
// A path through points
// ============================================================================

/// Defined where the library has pathThrough() and Chassis::moveThrough(),
/// for code that also builds with an FBLib from before it had them
#define FBLIB_MOVE_THROUGH 1

/// How a path through points is shaped
struct PathParams {
    float endHeading{std::numeric_limits<float>::quiet_NaN()};  // VEX degrees: the heading the
                             // robot ends at. NaN = the way the path's last stretch goes
    float spacing{0.5f};     // inches between the path's poses
    bool smooth{false};      // how sharply it bends changes gradually at the points too, for a
                             // rounder path that swings a little wider of the straight lines
                             // between them (a C² spline in place of Catmull-Rom's)
};

/// A smooth path for moveRAMSETE from `start` through `points` (their x and
/// y; a point's theta isn't used). It sets off the way `start` faces, bends
/// through each point as a Catmull-Rom curve does, and ends the way its last
/// stretch goes or at params.endHeading. A pose about every params.spacing
/// inches, each with the direction of travel there. With no point to go to
/// (none, or all of them where it starts) it is `start` alone.
///
/// Points that nearly coincide are one: a curve between two of them would be
/// a tight little loop. A point within half an inch of the one before is
/// left out, and within an inch and a half of the start, where a robot that
/// is already there only needs to go on. The path always ends at its last.
std::vector<Pose> pathThrough(const Pose& start, const std::vector<Pose>& points, const PathParams& params = {});

/// A place on a path: how far along it is (inches), where, which way the path
/// goes there (radians, unwound: it doesn't jump at +-pi) and how it bends
/// (1/inches, to the left positive)
struct PathPoint {
    double s{0.0}, x{0.0}, y{0.0}, heading{0.0}, curvature{0.0};
};

/// The same path, a place at least every quarter inch, for motions that need
/// to know how it bends. It sets off from (x, y) in the direction `travel`
/// (radians) and ends in the direction `endTravel` (NaN: the way its last
/// stretch goes). One place alone if there is nowhere to go.
std::vector<PathPoint> curveThrough(double x, double y, double travel, const std::vector<Pose>& points,
                                    double endTravel, bool smooth = false);

}  // namespace FBLIB
