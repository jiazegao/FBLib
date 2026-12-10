#pragma once

// Host stand-in for pros::Distance (tests only). Readings come from
// fakepros::distance(port).

#include <cstdint>

#include "pros/rtos.hpp"

namespace pros {
inline namespace v5 {

class Distance {
public:
    Distance(std::uint8_t port) : mPort(port) {}
    virtual ~Distance() = default;

    virtual std::int32_t get();             // millimetres, 9999 = nothing in range
    virtual std::int32_t get_distance() { return get(); }
    virtual std::int32_t get_confidence();  // 0-63
    virtual std::int32_t get_object_size(); // 0-400, roughly how big the target looks
    virtual double get_object_velocity() { return 0.0; }  // m/s: the stand-in's targets don't move
    std::uint8_t get_port() const { return mPort; }

private:
    std::uint8_t mPort;
};

}  // namespace v5
}  // namespace pros
