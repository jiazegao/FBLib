#include "FBLib/Movement_Control/Planned.hpp"

namespace FBLIB {

std::unique_ptr<Motion> PlannedMotion::through(const std::vector<Pose>&, const PathParams&, const PlanParams&) {
    return std::make_unique<PlannedMotion>();  // PLACEHOLDER
}

std::unique_ptr<Motion> PlannedMotion::arc(float, float, const PlanParams&) {
    return std::make_unique<PlannedMotion>();
}

std::unique_ptr<Motion> PlannedMotion::straight(float, const PlanParams&) {
    return std::make_unique<PlannedMotion>();
}

std::unique_ptr<Motion> PlannedMotion::settle(float, float, const SettleParams&) {
    return std::make_unique<PlannedMotion>();
}

MotionOutput PlannedMotion::update(const Pose&, float, const MotionContext&) {
    MotionOutput out;
    out.done = true;
    return out;
}

}  // namespace FBLIB
