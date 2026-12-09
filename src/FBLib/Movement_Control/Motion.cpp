#include "FBLib/Movement_Control/Motion.hpp"

#include <algorithm>
#include <cmath>

namespace FBLIB {

void Motion::start(const Pose& pose, const MotionContext& ctx) {
    (void)pose;
    (void)ctx;
}

MotionGoal Motion::goal() const {
    return {};
}

MotionOutput mixDrive(float lateral, float angular, float maxSpeed) {
    // Differential drive: omega = (vRight - vLeft) / trackWidth, so turning
    // counter-clockwise (positive angular) needs the right side faster.
    float left = lateral - angular;
    float right = lateral + angular;

    float limit = std::fabs(maxSpeed);
    if (limit > 127.0f) limit = 127.0f;
    float largest = std::max(std::fabs(left), std::fabs(right));
    if (largest > limit && largest > 0.0f) {
        float scale = limit / largest;
        left *= scale;
        right *= scale;
    }

    MotionOutput out;
    out.left = left;
    out.right = right;
    return out;
}

float applyMinSpeed(float command, float minSpeed) {
    float floor = std::fabs(minSpeed);
    if (command > 0.0f && command < floor) return floor;
    if (command < 0.0f && command > -floor) return -floor;
    return command;
}

float applyMinSpeed(float command, float minSpeed, float towardSign) {
    const float floor = std::fabs(minSpeed);
    if (floor == 0.0f || command == 0.0f) return command;
    const float toward = (towardSign < 0.0f) ? -1.0f : 1.0f;
    return (command * toward < floor) ? toward * floor : command;
}

Proximity proximityOf(float error, float tolerance, float nearFactor) {
    if (error < tolerance) return Proximity::InTolerance;
    if (error < tolerance * std::max(nearFactor, 1.0f)) return Proximity::Near;
    return Proximity::Far;
}

Proximity furthest(Proximity a, Proximity b) {
    return static_cast<std::uint8_t>(a) < static_cast<std::uint8_t>(b) ? a : b;
}

const char* toString(MotionExit exit) {
    switch (exit) {
        case MotionExit::Pending: return "pending";
        case MotionExit::Settled: return "settled";
        case MotionExit::Stopped: return "stopped";
        case MotionExit::Passed: return "passed";
        case MotionExit::EarlyExit: return "early exit";
        case MotionExit::Finished: return "finished";
        case MotionExit::Stalled: return "stalled";
        case MotionExit::Timeout: return "timeout";
        case MotionExit::Cancelled: return "cancelled";
    }
    return "?";
}

bool MotionResult::reached() const {
    return exit == MotionExit::Settled || exit == MotionExit::Passed || exit == MotionExit::EarlyExit ||
           exit == MotionExit::Finished;
}

}  // namespace FBLIB
