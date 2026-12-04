#pragma once

// Host stand-in for pros::Controller (tests only). Input comes from
// fakepros::controller().

#include <cstdint>

#include "pros/rtos.hpp"

namespace pros {

enum controller_id_e_t { E_CONTROLLER_MASTER = 0, E_CONTROLLER_PARTNER };

enum controller_analog_e_t {
    E_CONTROLLER_ANALOG_LEFT_X = 0,
    E_CONTROLLER_ANALOG_LEFT_Y,
    E_CONTROLLER_ANALOG_RIGHT_X,
    E_CONTROLLER_ANALOG_RIGHT_Y
};

enum controller_digital_e_t {
    E_CONTROLLER_DIGITAL_L1 = 6,
    E_CONTROLLER_DIGITAL_L2,
    E_CONTROLLER_DIGITAL_R1,
    E_CONTROLLER_DIGITAL_R2,
    E_CONTROLLER_DIGITAL_UP,
    E_CONTROLLER_DIGITAL_DOWN,
    E_CONTROLLER_DIGITAL_LEFT,
    E_CONTROLLER_DIGITAL_RIGHT,
    E_CONTROLLER_DIGITAL_X,
    E_CONTROLLER_DIGITAL_B,
    E_CONTROLLER_DIGITAL_Y,
    E_CONTROLLER_DIGITAL_A,
    E_CONTROLLER_DIGITAL_POWER
};

inline namespace v5 {

class Controller {
public:
    explicit Controller(controller_id_e_t id) { (void)id; }

    std::int32_t get_analog(controller_analog_e_t channel);
    std::int32_t get_digital(controller_digital_e_t button);
    std::int32_t get_digital_new_press(controller_digital_e_t button);
    std::int32_t get_digital_new_release(controller_digital_e_t button);

private:
    bool mLastPress[16]{};
    bool mLastRelease[16]{};
};

}  // namespace v5
}  // namespace pros
