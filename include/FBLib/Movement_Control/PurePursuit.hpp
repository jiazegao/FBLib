#pragma once

#include <vector>

#include "FBLib/Movement_Control/Motion.hpp"
#include "FBLib/Movement_Control/Path.hpp"
#include "FBLib/Movement_Control/Settle.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// Parameter structs
// ============================================================================

struct PurePursuitParams {
    bool forwards{true};            // false drives the path backwards
    float lookahead{12.0f};         // inches ahead along the path that it steers at: a short one
                                    // keeps closer to the path and weaves, a long one cuts corners
    float maxSpeed{127.0f};
    float minSpeed{0.0f};           // > 0: never slow below this; ends on reaching or passing
                                    // the end without stopping (chaining)
    float maxAccel{100.0f};         // in/s²: how fast its speed rises and falls along the path
    float maxLateralAccel{0.0f};    // in/s² sideways in a bend. 0 = the robot's (ChassisConfig),
                                    // negative = no limit
    float targetTolerance{1.0f};    // inches
    float headingTolerance{2.0f};   // VEX degrees
    float earlyExitRange{0.0f};     // end this many inches of path before its end, without
                                    // stopping (0 = off)
};

// ============================================================================
// PurePursuitMotion — steering at a point a little ahead on the path
// ============================================================================

class PurePursuitMotion : public Motion {
public:
    /// Through `points`, along the path pathThrough() makes from the pose the
    /// robot has when the motion starts
    PurePursuitMotion(const std::vector<Pose>& points, const PathParams& path, const PurePursuitParams& params);

    void start(const Pose& pose, const MotionContext& ctx) override;
    MotionOutput update(const Pose& pose, float dt, const MotionContext& ctx) override;
    MotionGoal goal() const override;

private:
    std::vector<Pose> mPoints;
    PathParams mPathParams;
    PurePursuitParams mParams;
    std::vector<Pose> mPath;
};

}  // namespace FBLIB
