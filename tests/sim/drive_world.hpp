#pragma once

// Simulated tank drive for the host tests.
//
// Each side's wheel speed follows its motors' voltage with a first-order lag
// (time constant `timeConstant`) after `staticVolts` are lost to friction, so
// a P controller near its target stalls short of it, and a robot commanded to
// stop keeps rolling for about speed x timeConstant. The motors and IMU report
// every 10 ms like the real ones, and motor encoders count in whole ticks.
//
// The world installs itself as the kernel's physics step: it only moves while
// virtual time advances, i.e. while every task is blocked.

#include <cstdint>
#include <mutex>
#include <vector>

#include "FBLib/Util/Util.hpp"

namespace sim {

struct DriveSpec {
    std::vector<int> leftPorts{1, 2, 3};
    std::vector<int> rightPorts{-4, -5, -6};
    int imuPort{10};
    double trackWidth{12.0};          // inches, wheel to wheel
    double wheelDiameter{3.25};       // inches
    double wheelRpm{450.0};           // wheel speed at 12 V, no load
    double cartridgeRpm{600.0};       // the motors' cartridge (blue)
    double timeConstant{0.10};        // seconds for the speed to cover 63% of a change
    double staticVolts{1.0};          // volts that only overcome friction
    std::uint32_t sensorPeriodMs{10}; // motors and IMU report this often
    bool quantizeEncoders{true};      // whole encoder ticks (300 per rev on blue)
    double imuScale{1.0};             // the IMU reports imuScale x the real rotation
    // Tracking wheels on V5 rotation sensors; port 0 = not fitted.
    // Offsets follow FBLib: vertical +right of centre, horizontal +ahead.
    int vertPort{0};
    double vertOffset{0.0};
    double vertDiameter{2.0};
    int horizPort{0};
    double horizOffset{0.0};
    double horizDiameter{2.0};
};

class DriveWorld {
public:
    /// `start` is the robot's true field pose (standard-math radians).
    DriveWorld(const DriveSpec& spec, const FBLIB::Pose& start);
    ~DriveWorld();
    DriveWorld(const DriveWorld&) = delete;
    DriveWorld& operator=(const DriveWorld&) = delete;

    /// True pose, theta wrapped to [-pi, pi]
    FBLIB::Pose pose() const;
    /// True speeds: inches/second along the heading, and rad/s counter-clockwise
    double speed() const;
    double turnRate() const;
    /// The last voltages the physics saw, logical (+ drives forward)
    double leftVolts() const;
    double rightVolts() const;
    /// Move the robot without turning its wheels (a push, or wheel slip)
    void shove(double dx, double dy, double dTheta = 0.0);

    const DriveSpec& spec() const { return mSpec; }
    double freeSpeed() const;  // in/s at 12 V

private:
    void step(double dt);

    DriveSpec mSpec;
    mutable std::mutex mMutex;
    double mX, mY, mTheta;           // pose; theta continuous
    double mThetaTotal{0.0};         // rotation since construction (IMU)
    double mVL{0.0}, mVR{0.0};       // wheel surface speeds, in/s
    double mSL{0.0}, mSR{0.0};       // wheel travel, in
    double mSVert{0.0}, mSHoriz{0.0};
    double mVoltsL{0.0}, mVoltsR{0.0};
    double mSinceSampleMs{0.0};
};

}  // namespace sim
