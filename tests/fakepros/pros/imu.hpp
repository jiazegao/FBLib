#pragma once

// Host stand-in for pros::Imu (tests only). Readings come from
// fakepros::imu(port), which tests/sim keeps in step with the simulated robot.

#include <cstdint>

#include "pros/rtos.hpp"

namespace pros {
inline namespace v5 {

class Imu {
public:
    Imu(std::uint8_t port) : mPort(port) {}
    virtual ~Imu() = default;

    /// Zeroes the rotation and calibrates for 2 s (of virtual time); readings
    /// are PROS_ERR_F meanwhile. blocking = true waits for it to finish.
    virtual std::int32_t reset(bool blocking = false) const;
    virtual double get_rotation() const;   // degrees, clockwise positive, continuous
    virtual double get_heading() const;    // get_rotation() wrapped to [0, 360)
    virtual bool is_calibrating() const;
    std::uint8_t get_port() const { return mPort; }

private:
    std::uint8_t mPort;
};

}  // namespace v5
}  // namespace pros
