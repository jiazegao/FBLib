#pragma once

#include <cstdint>

namespace FBLIB {

struct PIDGains {
    float kP = 0.0f;
    float kI = 0.0f;
    float kD = 0.0f;
};

/// How the integral and derivative terms behave. The defaults are a plain PID
/// with an unlimited integral and FBLib's usual derivative smoothing.
struct PIDOptions {
    /// The integral only builds while |error| < integralZone, and is cleared
    /// outside it, so it can't wind up on the way to a far target (LemLib's
    /// windupRange works this way). 0 = everywhere.
    float integralZone{0.0f};
    /// Upper bound on |integral of error dt|. 0 = no limit.
    float integralLimit{0.0f};
    /// Clear the integral when the error changes sign, i.e. on crossing the
    /// target, so it stops pushing the robot past it.
    bool signFlipReset{false};
    /// Weight of each new derivative sample, in (0, 1]: 1 = no smoothing,
    /// 0.1 = a ~95 ms time constant at a 10 ms loop. A value <= 0 counts as 1.
    /// LemLib doesn't smooth its derivative: use 1 for gains ported from it.
    float derivativeFilter{0.1f};
};

class PID {
public:
    PID(const PIDGains& gains, const PIDOptions& options = {});
    PID(float kP, float kI, float kD, const PIDOptions& options = {});

    /// Deprecated, kept for one release: windupRange is
    /// PIDOptions::integralLimit and flipReset is PIDOptions::signFlipReset.
    /// (flipReset used to negate the integral on reset(); Chassis resets at
    /// both ends of a motion, so the integral silently carried over.)
    [[deprecated("use PID(gains, PIDOptions{.integralLimit = ..., .signFlipReset = ...})")]]
    PID(const PIDGains& gains, float windupRange, bool flipReset = false);
    [[deprecated("use PID(kP, kI, kD, PIDOptions{.integralLimit = ..., .signFlipReset = ...})")]]
    PID(float kP, float kI, float kD, float windupRange, bool flipReset = false);

    PIDGains getGains() const;
    void setGains(const PIDGains& gains);
    PIDOptions getOptions() const;
    void setOptions(const PIDOptions& options);

    /// Update with an explicit time step in seconds. Motion controllers use
    /// this so the loop period (real or simulated) drives the I and D terms.
    float update(float error, float dt);

    /// Update using the wall clock (pros::millis()) to measure the time step.
    float update(float error);

    /// Start over: clears the integral, the previous error and the
    /// derivative smoothing. The next update() has no derivative term.
    void reset();

    [[deprecated("use setOptions() with PIDOptions::signFlipReset")]]
    void setFlipReset(bool flipReset);
    [[deprecated("use setOptions() with PIDOptions::integralLimit")]]
    void setWindupRange(float windupRange);
    [[deprecated("use getOptions().integralLimit")]]
    float getWindupRange() const;

private:
    PIDGains mGains;
    PIDOptions mOptions;
    float mIntegral = 0.0f;
    float mPreviousError = 0.0f;
    float mFilteredDerivative = 0.0f;
    bool mHasPreviousError = false;  // false until the first update after construction/reset
    uint32_t mPreviousTime = 0;      // Previous time in milliseconds
};

}  // namespace FBLIB
