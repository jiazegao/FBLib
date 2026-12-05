#pragma once

// Host stand-ins for pros::adi::Encoder (always reads 0: the tests use V5
// rotation sensors for tracking wheels) and pros::adi::Pneumatics (tests only).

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

/// A pneumatic solenoid on an ADI port. Only remembers its state.
class Pneumatics {
public:
    explicit Pneumatics(std::uint8_t port, bool startExtended, bool extendedIsLow = false)
        : mExtended(startExtended) {
        (void)port;
        (void)extendedIsLow;
    }
    std::int32_t extend() { mExtended = true; return 1; }
    std::int32_t retract() { mExtended = false; return 1; }
    std::int32_t toggle() { mExtended = !mExtended; return 1; }
    bool is_extended() const { return mExtended; }

private:
    bool mExtended;
};
}  // namespace adi
}  // namespace pros
