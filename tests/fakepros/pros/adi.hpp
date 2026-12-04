#pragma once

// Host stand-in for pros::adi::Encoder (tests only). Always reads 0: the
// tests use V5 rotation sensors for tracking wheels.

#include <cstdint>

#include "pros/rtos.hpp"

namespace pros {
namespace adi {

class Encoder {
public:
    explicit Encoder(std::uint8_t top, std::uint8_t bottom, bool reversed = false) {
        (void)top;
        (void)bottom;
        (void)reversed;
    }

    std::int32_t reset() const { return 1; }
    std::int32_t get_value() const { return 0; }
};

}  // namespace adi
}  // namespace pros
