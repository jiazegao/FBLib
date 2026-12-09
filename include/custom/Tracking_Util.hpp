#ifndef TRACKING_UTIL_HPP
#define TRACKING_UTIL_HPP

#include <chrono>
#include <math.h>

// FBLib port: the angle conversions and constants that used to be here (vexToStd, stdToVex, botToTrig,
// degToRad, mmToInch, INV_PI, FIELD_HALF_LENGTH, ...) are FBLib's now: FBLIB::vexToStdRad(),
// FBLIB::stdRadToVexDeg(), FBLIB::botHeadingToTrig(), FBLIB::degToRad(), FBLIB::MM_TO_INCH,
// FBLIB::Field::FIELD_HALF_WALL. Only the Timer is left, for the MCL log and benchmark.

// Timer
enum class TimeUnit { SECOND, MILLISECOND };

class Timer {
    public:
        Timer(float timeoutMs_ = 0) : timeoutMs(timeoutMs_), startTime(std::chrono::high_resolution_clock::now()) {};

        void reset() {
            startTime = std::chrono::high_resolution_clock::now();
        };

        void hardReset(float newTimeoutMs) {
            timeoutMs = newTimeoutMs;
            reset();
        };

        bool timeIsUp() const {
            return elapsedMs() > timeoutMs;
        };

        float timeLeft(TimeUnit unit = TimeUnit::MILLISECOND) const {
            float e = elapsedMs();
            if (unit == TimeUnit::SECOND) return e < timeoutMs ? ((timeoutMs - e) * 0.001f) : 0.0f;
            return e < timeoutMs ? (timeoutMs - e) : 0;
        };

        float elapsed(TimeUnit unit = TimeUnit::MILLISECOND) const {
            float ms = elapsedMs();
            return (unit == TimeUnit::SECOND) ? (ms * 0.001f) : ms;
        };

        float timeoutMs;
        std::chrono::high_resolution_clock::time_point startTime;

        float elapsedMs() const {
            auto dt = std::chrono::high_resolution_clock::now() - startTime;
            return std::chrono::duration<float, std::milli>(dt).count();
        };
};

#endif
