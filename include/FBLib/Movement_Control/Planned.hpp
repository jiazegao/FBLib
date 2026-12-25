#pragma once

#include <limits>
#include <memory>
#include <vector>

#include "FBLib/Movement_Control/Motion.hpp"
#include "FBLib/Movement_Control/Path.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// Parameter structs
// ============================================================================

struct PlanParams {
    bool forwards{true};            // false drives it backwards
    float maxVelocity{0.0f};        // in/s, the most either side's wheels go (0 = the drive model's)
    float maxAccel{0.0f};           // in/s², speeding up and slowing down (0 = the drive model's)
    float maxLateralAccel{0.0f};    // in/s² sideways in a bend. 0 = the robot's (ChassisConfig)
    float startVelocity{std::numeric_limits<float>::quiet_NaN()};  // in/s as it starts. NaN = as
                                    // fast as the robot goes then
    float endVelocity{0.0f};        // in/s as it ends: > 0 hands over to the next motion at that
                                    // speed, without stopping (chaining)
    float maxVolts{10.5f};          // the most the plan asks of a side's motors
    float maxJerk{0.0f};            // in/s³: how fast a straight line's acceleration may change, for
                                    // a gentler start and stop (an S-curve). 0 = at once.
                                    // movePlannedDistance() alone
    float targetTolerance{1.0f};    // inches
    float headingTolerance{3.0f};   // VEX degrees
    float earlyExitRange{0.0f};     // end as soon as within this range of the target, without
                                    // stopping (0 = off)
    bool settle{true};              // come to rest on the target and put right what's left there;
                                    // false = end when the plan does
    bool timeScaling{true};         // the plan waits for a robot that falls behind it
    bool ltv{true};                 // held to the plan by the regulator worked out for it (LTV);
                                    // false = by RAMSETE's law, as is a gain below
    float bBar{std::numeric_limits<float>::quiet_NaN()};  // RAMSETE's gains (2 and 0.7)
    float zeta{std::numeric_limits<float>::quiet_NaN()};
};

struct SettleParams {
    float targetTolerance{0.5f};    // inches
    float heading{std::numeric_limits<float>::quiet_NaN()};  // VEX degrees to end facing. NaN =
                                    // whichever way it got there
    float headingTolerance{3.0f};   // VEX degrees
};

// ============================================================================
// PlannedMotion — a motion planned as it starts, and held to its plan
// ============================================================================

class PlannedMotion : public Motion {
public:
    static std::unique_ptr<Motion> through(const std::vector<Pose>& points, const PathParams& path, const PlanParams& params);
    static std::unique_ptr<Motion> arc(float radius, float degrees, const PlanParams& params);
    static std::unique_ptr<Motion> straight(float distance, const PlanParams& params);
    static std::unique_ptr<Motion> settle(float x, float y, const SettleParams& params);

    MotionOutput update(const Pose& pose, float dt, const MotionContext& ctx) override;
};

}  // namespace FBLIB
