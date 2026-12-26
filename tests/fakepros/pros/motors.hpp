#pragma once

// Host stand-in for PROS's motor API (tests only): the enums and the subset of
// pros::Motor used by FBLib and the template. State lives in
// fakepros::motor(port); tests/sim moves it.

#include <cstdint>
#include <initializer_list>
#include <vector>

#include "pros/rtos.hpp"

namespace pros {

enum motor_brake_mode_e { E_MOTOR_BRAKE_COAST = 0, E_MOTOR_BRAKE_BRAKE = 1, E_MOTOR_BRAKE_HOLD = 2,
                          E_MOTOR_BRAKE_INVALID = INT32_MAX };
using motor_brake_mode_e_t = motor_brake_mode_e;

enum motor_encoder_units_e { E_MOTOR_ENCODER_DEGREES = 0, E_MOTOR_ENCODER_ROTATIONS = 1, E_MOTOR_ENCODER_COUNTS = 2,
                             E_MOTOR_ENCODER_INVALID = INT32_MAX };
using motor_encoder_units_e_t = motor_encoder_units_e;

enum motor_gearset_e { E_MOTOR_GEARSET_36 = 0, E_MOTOR_GEAR_RED = 0, E_MOTOR_GEARSET_18 = 1, E_MOTOR_GEAR_GREEN = 1,
                       E_MOTOR_GEARSET_06 = 2, E_MOTOR_GEAR_BLUE = 2, E_MOTOR_GEARSET_INVALID = INT32_MAX };
using motor_gearset_e_t = motor_gearset_e;

inline namespace v5 {

enum class MotorBrake { coast = 0, brake = 1, hold = 2, invalid = INT32_MAX };

enum class MotorEncoderUnits { degrees = 0, deg = 0, rotations = 1, counts = 2, invalid = INT32_MAX };
using MotorUnits = MotorEncoderUnits;

enum class MotorGears {
    ratio_36_to_1 = 0, red = 0, rpm_100 = 0,
    ratio_18_to_1 = 1, green = 1, rpm_200 = 1,
    ratio_6_to_1 = 2, blue = 2, rpm_600 = 2,
    invalid = INT32_MAX
};
enum class MotorType { v5 = 0, exp = 1, invalid = INT32_MAX };  // 11 W, 5.5 W
using MotorGearset = MotorGears;
using MotorCart = MotorGears;
using MotorCartridge = MotorGears;
using MotorGear = MotorGears;

/// A set of motor ports driven together; pros::Motor is the one-port case.
/// A negative port is reversed: its commands and readings are negated.
class MotorGroup {
public:
    MotorGroup(std::initializer_list<std::int8_t> ports, MotorGears gearset = MotorGears::invalid,
               MotorUnits units = MotorUnits::invalid);
    MotorGroup(const std::vector<std::int8_t>& ports, MotorGears gearset = MotorGears::invalid,
               MotorUnits units = MotorUnits::invalid);
    virtual ~MotorGroup() = default;

    std::int32_t move(std::int32_t voltage) const;  // -127..127
    std::int32_t move_voltage(std::int32_t millivolts) const;
    std::int32_t move_velocity(std::int32_t rpm) const;
    std::int32_t brake() const;
    std::int32_t move_absolute(double position, std::int32_t velocity) const;  // the mechanisms aren't simulated
    bool is_installed() const;

    double get_position(std::uint8_t index = 0) const;
    std::vector<double> get_position_all() const;
    double get_actual_velocity(std::uint8_t index = 0) const;
    std::vector<double> get_actual_velocity_all() const;
    MotorGears get_gearing(std::uint8_t index = 0) const;
    std::vector<MotorGears> get_gearing_all() const;
    MotorType get_type(std::uint8_t index = 0) const;
    std::vector<MotorType> get_type_all() const;

    std::int32_t set_zero_position(double position, std::uint8_t index = 0) const;
    std::int32_t set_zero_position_all(double position) const;
    std::int32_t tare_position(std::uint8_t index = 0) const;
    std::int32_t tare_position_all() const;
    std::int32_t set_encoder_units(MotorUnits units, std::uint8_t index = 0) const;
    std::int32_t set_encoder_units(motor_encoder_units_e_t units, std::uint8_t index = 0) const;
    std::int32_t set_encoder_units_all(MotorUnits units) const;
    std::int32_t set_encoder_units_all(motor_encoder_units_e_t units) const;
    std::int32_t set_brake_mode(MotorBrake mode, std::uint8_t index = 0) const;
    std::int32_t set_brake_mode(motor_brake_mode_e_t mode, std::uint8_t index = 0) const;
    std::int32_t set_brake_mode_all(MotorBrake mode) const;
    std::int32_t set_brake_mode_all(motor_brake_mode_e_t mode) const;
    MotorBrake get_brake_mode(std::uint8_t index = 0) const;
    std::vector<MotorBrake> get_brake_mode_all() const;
    std::int32_t set_gearing(MotorGears gearset, std::uint8_t index = 0) const;
    std::int32_t set_gearing_all(MotorGears gearset) const;

    std::int8_t size() const { return static_cast<std::int8_t>(mPorts.size()); }
    std::vector<std::int8_t> get_port_all() const { return mPorts; }

private:
    std::vector<std::int8_t> mPorts;
};

class Motor : public MotorGroup {
public:
    Motor(std::int8_t port, MotorGears gearset = MotorGears::invalid, MotorUnits units = MotorUnits::invalid)
        : MotorGroup({port}, gearset, units) {}
};

}  // namespace v5
}  // namespace pros
