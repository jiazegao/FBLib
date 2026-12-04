#pragma once

// Host stand-in for pros::Rotation (tests only). A negative port is reversed.

#include <cstdint>

#include "pros/rtos.hpp"

namespace pros {
inline namespace v5 {

class Rotation {
public:
    Rotation(std::int8_t port) : mPort(port) {}
    virtual ~Rotation() = default;

    virtual std::int32_t get_position() const;  // centidegrees since the last reset
    virtual std::int32_t reset_position() const;
    std::uint8_t get_port() const { return static_cast<std::uint8_t>(mPort < 0 ? -mPort : mPort); }

private:
    std::int8_t mPort;
};

}  // namespace v5
}  // namespace pros
