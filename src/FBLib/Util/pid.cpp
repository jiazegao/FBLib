#include "FBLib/Util/pid.hpp"

#include <cmath>

#include "FBLib/Util/Util.hpp"
#include "pros/rtos.hpp"

namespace FBLIB {

PID::PID(const PIDGains& gains, const PIDOptions& options)
    : mGains(gains), mOptions(options), mPreviousTime(pros::millis()) {}

PID::PID(float kP, float kI, float kD, const PIDOptions& options)
    : PID(PIDGains{kP, kI, kD}, options) {}

PID::PID(const PIDGains& gains, float windupRange, bool flipReset)
    : PID(gains, PIDOptions{.integralLimit = windupRange, .signFlipReset = flipReset}) {}

PID::PID(float kP, float kI, float kD, float windupRange, bool flipReset)
    : PID(PIDGains{kP, kI, kD}, PIDOptions{.integralLimit = windupRange, .signFlipReset = flipReset}) {}

PIDGains PID::getGains() const { return mGains; }

void PID::setGains(const PIDGains& gains) { mGains = gains; }

PIDOptions PID::getOptions() const { return mOptions; }

void PID::setOptions(const PIDOptions& options) { mOptions = options; }

float PID::update(float error, float dt) {
    // Clamp dt to prevent integral windup after a long pause between
    // updates (e.g., the first update after construction or calibration).
    if (dt > 0.1f) dt = 0.1f;
    if (dt < 0.0f) dt = 0.0f;

    // Proportional
    const float p = mGains.kP * error;

    // Integral: cleared on crossing the target (if enabled) and outside the
    // integral zone, then built up and limited.
    const bool crossed = mHasPreviousError && ((error > 0.0f && mPreviousError < 0.0f) ||
                                               (error < 0.0f && mPreviousError > 0.0f));
    if (mOptions.signFlipReset && crossed) mIntegral = 0.0f;
    if (mOptions.integralZone > 0.0f && std::fabs(error) >= mOptions.integralZone) {
        mIntegral = 0.0f;
    } else {
        mIntegral += error * dt;
    }
    if (mOptions.integralLimit > 0.0f) {
        mIntegral = clamp(mIntegral, -mOptions.integralLimit, mOptions.integralLimit);
    }
    const float i = mGains.kI * mIntegral;

    // Derivative of the error, smoothed. The first update after
    // construction/reset has no previous error to difference against —
    // treating it as 0 produced a derivative "kick" of error/dt at the start
    // of every motion.
    float d = 0.0f;
    if (mHasPreviousError && dt > 1e-6f) {
        const float derivative = (error - mPreviousError) / dt;
        const float weight = (mOptions.derivativeFilter > 0.0f && mOptions.derivativeFilter < 1.0f)
                                 ? mOptions.derivativeFilter
                                 : 1.0f;  // <= 0, >= 1 or NaN: no smoothing
        mFilteredDerivative = weight * derivative + (1.0f - weight) * mFilteredDerivative;
        d = mGains.kD * mFilteredDerivative;
    }

    mPreviousError = error;
    mHasPreviousError = true;
    return p + i + d;
}

float PID::update(float error) {
    // Get current time in milliseconds and compute dt
    uint32_t currentTime = pros::millis();
    float dt = (currentTime - mPreviousTime) / 1000.0f;  // Convert to seconds
    mPreviousTime = currentTime;
    return update(error, dt);
}

void PID::reset() {
    mIntegral = 0.0f;
    mPreviousError = 0.0f;
    mHasPreviousError = false;
    mFilteredDerivative = 0.0f;
    mPreviousTime = pros::millis();
}

void PID::setFlipReset(bool flipReset) { mOptions.signFlipReset = flipReset; }

void PID::setWindupRange(float windupRange) { mOptions.integralLimit = windupRange; }

float PID::getWindupRange() const { return mOptions.integralLimit; }

}  // namespace FBLIB
