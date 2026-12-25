#include "FBLib/Movement_Control/PurePursuit.hpp"

namespace FBLIB {

PurePursuitMotion::PurePursuitMotion(const std::vector<Pose>& points, const PathParams& path,
                                     const PurePursuitParams& params)
    : mPoints(points), mPathParams(path), mParams(params) {}

void PurePursuitMotion::start(const Pose& pose, const MotionContext&) {
    mPath = pathThrough(pose, mPoints, mPathParams);
}

MotionGoal PurePursuitMotion::goal() const {
    MotionGoal goal;
    goal.name = "movePurePursuit";
    return goal;
}

MotionOutput PurePursuitMotion::update(const Pose&, float, const MotionContext&) {
    MotionOutput out;
    out.done = true;  // PLACEHOLDER
    return out;
}

}  // namespace FBLIB
