#pragma once

// Test-side access to the host PROS stand-in: the virtual clock, the physics
// hook and the state behind every fake device. Tests and tests/sim use this;
// library code only sees the pros/*.hpp headers.

#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

namespace fakepros {

// ---------------------------------------------------------------------------
// Virtual time
// ---------------------------------------------------------------------------

/// Current virtual time in microseconds (pros::millis() is this / 1000).
std::uint64_t nowUs();

/// Install the physics step. The kernel calls it with dt in seconds, in steps
/// of at most 1 ms, whenever virtual time advances — always while every task
/// is blocked, so the step never runs alongside library code. Pass nullptr to
/// remove it. The step must not call any pros:: function.
void setWorldStep(std::function<void(double dt)> step);

/// Tasks that have been started and have not finished (the main thread
/// included). Used by tests to check that a Chassis shuts its tasks down.
int liveTaskCount();

/// Their names ("task" for one without)
std::vector<std::string> liveTaskNames();

// ---------------------------------------------------------------------------
// Device state. Every field is guarded by deviceMutex(); the pros::* fakes and
// the physics both lock it. Ports are 1-21; the sign of a port is ignored here
// (the fakes apply it).
// ---------------------------------------------------------------------------

std::mutex& deviceMutex();

enum class MotorMode { Voltage, Velocity, Brake, Position };

struct MotorState {
    // Command, in the motor's own frame (a reversed port's command is already
    // negated by the time it gets here)
    MotorMode mode{MotorMode::Voltage};
    double voltageMv{0.0};
    double velocityRpm{0.0};    // target, Velocity mode (and Position mode's speed)
    double targetPositionDeg{0.0};  // target, Position mode (move_absolute)
    std::uint32_t brakeCalls{0};
    // Feedback, motor frame, written by the physics
    double rawPositionDeg{0.0};
    double actualRpm{0.0};
    // Configuration
    double zeroOffsetDeg{0.0};  // get_position() = rawPositionDeg - zeroOffsetDeg
    int gearset{2};             // 0 red, 1 green, 2 blue
    int type{0};                // 0 an 11 W motor, 1 a 5.5 W one
    int brakeMode{0};           // 0 coast, 1 brake, 2 hold
    int encoderUnits{0};        // 0 degrees, 1 rotations, 2 counts
    bool connected{true};
};

struct ImuState {
    double rawRotationDeg{0.0};  // clockwise positive, continuous (written by the physics)
    double zeroDeg{0.0};         // reset() makes the reported rotation 0
    std::uint64_t calibratedAtUs{0};  // readings are PROS_ERR_F until this time
    bool connected{true};
    std::uint32_t resets{0};
};

struct RotationState {
    double rawCentideg{0.0};     // written by the physics
    double zeroCentideg{0.0};
    bool connected{true};
};

struct DistanceState {
    std::int32_t mm{9999};       // 9999 = nothing in range (what the V5 sensor reports)
    std::int32_t confidence{0};
    std::int32_t objectSize{0};  // 0-400
    bool connected{true};
};

struct ControllerState {
    std::int32_t analog[4]{};    // LEFT_X, LEFT_Y, RIGHT_X, RIGHT_Y
    bool digital[16]{};          // indexed by controller_digital_e_t (L1 = 6 ... A = 17)
};

MotorState& motor(int port);
ImuState& imu(int port);
RotationState& rotation(int port);
DistanceState& distance(int port);
ControllerState& controller();

/// Put every device back to its power-on state (zero positions, no commands).
void resetDevices();

}  // namespace fakepros
