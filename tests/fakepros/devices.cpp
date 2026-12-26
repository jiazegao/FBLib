// Fake V5 devices for the host tests. Each device class reads and writes the
// state in fakepros::*State; tests/sim/drive_world.cpp moves that state with
// the simulated robot.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "fakepros.hpp"
#include "pros/adi.hpp"
#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/misc.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

namespace fakepros {
namespace {

constexpr int PORTS = 22;  // index 1..21

struct Devices {
    std::array<MotorState, PORTS> motors{};
    std::array<ImuState, PORTS> imus{};
    std::array<RotationState, PORTS> rotations{};
    std::array<DistanceState, PORTS> distances{};
    ControllerState controller{};
};

Devices& D() {
    static Devices* devices = new Devices;
    return *devices;
}

int index(int port) {
    int p = std::abs(port);
    if (p < 1 || p > 21) {
        std::fprintf(stderr, "fakepros: port %d is not a V5 smart port (1-21)\n", port);
        std::abort();
    }
    return p;
}

constexpr std::uint64_t IMU_CALIBRATION_US = 2'000'000;

}  // namespace

std::mutex& deviceMutex() {
    static std::mutex* m = new std::mutex;
    return *m;
}

MotorState& motor(int port) { return D().motors[index(port)]; }
ImuState& imu(int port) { return D().imus[index(port)]; }
RotationState& rotation(int port) { return D().rotations[index(port)]; }
DistanceState& distance(int port) { return D().distances[index(port)]; }
ControllerState& controller() { return D().controller; }

void resetDevices() {
    std::lock_guard<std::mutex> lock(deviceMutex());
    Devices& d = D();
    d.motors.fill(MotorState{});
    d.imus.fill(ImuState{});
    d.rotations.fill(RotationState{});
    d.distances.fill(DistanceState{});
    d.controller = ControllerState{};
}

}  // namespace fakepros

namespace pros {
inline namespace v5 {

using fakepros::deviceMutex;
using Guard = std::lock_guard<std::mutex>;

namespace {

double sgn(std::int8_t port) { return port < 0 ? -1.0 : 1.0; }

/// Reading in the units the motor is set to (degrees, rotations or counts).
double toUnits(const fakepros::MotorState& s, double degrees) {
    switch (s.encoderUnits) {
        case 1: return degrees / 360.0;
        case 2: {
            const double countsPerRev = s.gearset == 0 ? 1800.0 : (s.gearset == 1 ? 900.0 : 300.0);
            return std::floor(degrees / 360.0 * countsPerRev);
        }
        default: return degrees;
    }
}

}  // namespace

MotorGroup::MotorGroup(std::initializer_list<std::int8_t> ports, MotorGears gearset, MotorUnits units)
    : MotorGroup(std::vector<std::int8_t>(ports), gearset, units) {}

MotorGroup::MotorGroup(const std::vector<std::int8_t>& ports, MotorGears gearset, MotorUnits units)
    : mPorts(ports) {
    Guard g(deviceMutex());
    for (std::int8_t p : mPorts) {
        auto& s = fakepros::motor(p);
        if (gearset != MotorGears::invalid) s.gearset = static_cast<int>(gearset);
        if (units != MotorUnits::invalid) s.encoderUnits = static_cast<int>(units);
    }
}

std::int32_t MotorGroup::move(std::int32_t voltage) const {
    return move_voltage(static_cast<std::int32_t>(std::lround(std::clamp(voltage, -127, 127) * 12000.0 / 127.0)));
}

std::int32_t MotorGroup::move_voltage(std::int32_t millivolts) const {
    const double mv = std::clamp(millivolts, -12000, 12000);
    Guard g(deviceMutex());
    for (std::int8_t p : mPorts) {
        auto& s = fakepros::motor(p);
        s.mode = fakepros::MotorMode::Voltage;
        s.voltageMv = sgn(p) * mv;
    }
    return 1;
}

std::int32_t MotorGroup::move_velocity(std::int32_t rpm) const {
    Guard g(deviceMutex());
    for (std::int8_t p : mPorts) {
        auto& s = fakepros::motor(p);
        s.mode = fakepros::MotorMode::Velocity;
        s.velocityRpm = sgn(p) * rpm;
    }
    return 1;
}

std::int32_t MotorGroup::brake() const {
    Guard g(deviceMutex());
    for (std::int8_t p : mPorts) {
        auto& s = fakepros::motor(p);
        s.mode = fakepros::MotorMode::Brake;
        s.brakeCalls++;
    }
    return 1;
}

std::int32_t MotorGroup::move_absolute(double position, std::int32_t velocity) const {
    Guard g(deviceMutex());
    for (std::int8_t p : mPorts) {
        auto& s = fakepros::motor(p);
        s.mode = fakepros::MotorMode::Position;
        s.targetPositionDeg = sgn(p) * position;
        s.velocityRpm = velocity;
    }
    return 1;
}

bool MotorGroup::is_installed() const {
    if (mPorts.empty()) return false;
    Guard g(deviceMutex());
    return fakepros::motor(mPorts[0]).connected;
}

double MotorGroup::get_position(std::uint8_t index) const {
    if (index >= mPorts.size()) return PROS_ERR_F;
    Guard g(deviceMutex());
    const std::int8_t p = mPorts[index];
    const auto& s = fakepros::motor(p);
    if (!s.connected) return PROS_ERR_F;
    return sgn(p) * toUnits(s, s.rawPositionDeg - s.zeroOffsetDeg);
}

std::vector<double> MotorGroup::get_position_all() const {
    std::vector<double> out;
    for (std::uint8_t i = 0; i < mPorts.size(); i++) out.push_back(get_position(i));
    return out;
}

double MotorGroup::get_actual_velocity(std::uint8_t index) const {
    if (index >= mPorts.size()) return PROS_ERR_F;
    Guard g(deviceMutex());
    const std::int8_t p = mPorts[index];
    const auto& s = fakepros::motor(p);
    if (!s.connected) return PROS_ERR_F;
    return sgn(p) * s.actualRpm;
}

std::vector<double> MotorGroup::get_actual_velocity_all() const {
    std::vector<double> out;
    for (std::uint8_t i = 0; i < mPorts.size(); i++) out.push_back(get_actual_velocity(i));
    return out;
}

MotorBrake MotorGroup::get_brake_mode(std::uint8_t index) const {
    if (index >= mPorts.size()) return MotorBrake::invalid;
    return static_cast<MotorBrake>(fakepros::motor(mPorts[index]).brakeMode);
}

std::vector<MotorBrake> MotorGroup::get_brake_mode_all() const {
    std::vector<MotorBrake> out;
    for (std::uint8_t i = 0; i < mPorts.size(); i++) out.push_back(get_brake_mode(i));
    return out;
}

MotorGears MotorGroup::get_gearing(std::uint8_t index) const {
    if (index >= mPorts.size()) return MotorGears::invalid;
    Guard g(deviceMutex());
    const auto& s = fakepros::motor(mPorts[index]);
    if (!s.connected) return MotorGears::invalid;
    return static_cast<MotorGears>(s.gearset);
}

std::vector<MotorGears> MotorGroup::get_gearing_all() const {
    std::vector<MotorGears> out;
    for (std::uint8_t i = 0; i < mPorts.size(); i++) out.push_back(get_gearing(i));
    return out;
}

MotorType MotorGroup::get_type(std::uint8_t index) const {
    if (index >= mPorts.size()) return MotorType::invalid;
    Guard g(deviceMutex());
    const auto& s = fakepros::motor(mPorts[index]);
    if (!s.connected) return MotorType::invalid;
    return static_cast<MotorType>(s.type);
}

std::vector<MotorType> MotorGroup::get_type_all() const {
    std::vector<MotorType> out;
    for (std::uint8_t i = 0; i < mPorts.size(); i++) out.push_back(get_type(i));
    return out;
}

std::int32_t MotorGroup::set_zero_position(double position, std::uint8_t index) const {
    if (index >= mPorts.size()) return PROS_ERR;
    Guard g(deviceMutex());
    const std::int8_t p = mPorts[index];
    auto& s = fakepros::motor(p);
    // Make get_position() (units: degrees here) read `position` from now on
    s.zeroOffsetDeg = s.rawPositionDeg - sgn(p) * position;
    return 1;
}

std::int32_t MotorGroup::set_zero_position_all(double position) const {
    for (std::uint8_t i = 0; i < mPorts.size(); i++) set_zero_position(position, i);
    return 1;
}

std::int32_t MotorGroup::tare_position(std::uint8_t index) const { return set_zero_position(0.0, index); }
std::int32_t MotorGroup::tare_position_all() const { return set_zero_position_all(0.0); }

std::int32_t MotorGroup::set_encoder_units(MotorUnits units, std::uint8_t index) const {
    if (index >= mPorts.size()) return PROS_ERR;
    Guard g(deviceMutex());
    fakepros::motor(mPorts[index]).encoderUnits = static_cast<int>(units);
    return 1;
}

std::int32_t MotorGroup::set_encoder_units(motor_encoder_units_e_t units, std::uint8_t index) const {
    return set_encoder_units(static_cast<MotorUnits>(static_cast<int>(units)), index);
}

std::int32_t MotorGroup::set_encoder_units_all(MotorUnits units) const {
    for (std::uint8_t i = 0; i < mPorts.size(); i++) set_encoder_units(units, i);
    return 1;
}

std::int32_t MotorGroup::set_encoder_units_all(motor_encoder_units_e_t units) const {
    return set_encoder_units_all(static_cast<MotorUnits>(static_cast<int>(units)));
}

std::int32_t MotorGroup::set_brake_mode(MotorBrake mode, std::uint8_t index) const {
    if (index >= mPorts.size()) return PROS_ERR;
    Guard g(deviceMutex());
    fakepros::motor(mPorts[index]).brakeMode = static_cast<int>(mode);
    return 1;
}

std::int32_t MotorGroup::set_brake_mode(motor_brake_mode_e_t mode, std::uint8_t index) const {
    return set_brake_mode(static_cast<MotorBrake>(static_cast<int>(mode)), index);
}

std::int32_t MotorGroup::set_brake_mode_all(MotorBrake mode) const {
    for (std::uint8_t i = 0; i < mPorts.size(); i++) set_brake_mode(mode, i);
    return 1;
}

std::int32_t MotorGroup::set_brake_mode_all(motor_brake_mode_e_t mode) const {
    return set_brake_mode_all(static_cast<MotorBrake>(static_cast<int>(mode)));
}

std::int32_t MotorGroup::set_gearing(MotorGears gearset, std::uint8_t index) const {
    if (index >= mPorts.size()) return PROS_ERR;
    Guard g(deviceMutex());
    fakepros::motor(mPorts[index]).gearset = static_cast<int>(gearset);
    return 1;
}

std::int32_t MotorGroup::set_gearing_all(MotorGears gearset) const {
    for (std::uint8_t i = 0; i < mPorts.size(); i++) set_gearing(gearset, i);
    return 1;
}

// ---------------------------------------------------------------------------
// IMU
// ---------------------------------------------------------------------------

std::int32_t Imu::reset(bool blocking) const {
    // Read the clock before taking the device lock: the kernel takes its own
    // lock first and then the device lock, so the reverse order could deadlock.
    const std::uint64_t until = fakepros::nowUs() + fakepros::IMU_CALIBRATION_US;
    {
        Guard g(deviceMutex());
        auto& s = fakepros::imu(mPort);
        s.zeroDeg = s.rawRotationDeg;
        s.calibratedAtUs = until;
        s.resets++;
    }
    if (blocking) pros::delay(static_cast<std::uint32_t>(fakepros::IMU_CALIBRATION_US / 1000));
    return 1;
}

double Imu::get_rotation() const {
    const std::uint64_t now = fakepros::nowUs();
    Guard g(deviceMutex());
    const auto& s = fakepros::imu(mPort);
    if (!s.connected || now < s.calibratedAtUs) return PROS_ERR_F;
    return s.rawRotationDeg - s.zeroDeg;
}

double Imu::get_heading() const {
    const double rotation = Imu::get_rotation();
    if (!std::isfinite(rotation)) return rotation;
    double heading = std::fmod(rotation, 360.0);
    if (heading < 0.0) heading += 360.0;
    return heading;
}

bool Imu::is_calibrating() const {
    const std::uint64_t now = fakepros::nowUs();
    Guard g(deviceMutex());
    return now < fakepros::imu(mPort).calibratedAtUs;
}

// ---------------------------------------------------------------------------
// Rotation sensor, distance sensor
// ---------------------------------------------------------------------------

std::int32_t Rotation::get_position() const {
    Guard g(deviceMutex());
    const auto& s = fakepros::rotation(mPort);
    if (!s.connected) return PROS_ERR;
    const double value = (s.rawCentideg - s.zeroCentideg) * (mPort < 0 ? -1.0 : 1.0);
    return static_cast<std::int32_t>(std::lround(value));
}

std::int32_t Rotation::reset_position() const {
    Guard g(deviceMutex());
    auto& s = fakepros::rotation(mPort);
    s.zeroCentideg = s.rawCentideg;
    return 1;
}

std::int32_t Distance::get() {
    Guard g(deviceMutex());
    const auto& s = fakepros::distance(mPort);
    return s.connected ? s.mm : PROS_ERR;
}

std::int32_t Distance::get_confidence() {
    Guard g(deviceMutex());
    const auto& s = fakepros::distance(mPort);
    return s.connected ? s.confidence : PROS_ERR;
}

std::int32_t Distance::get_object_size() {
    Guard g(deviceMutex());
    const auto& s = fakepros::distance(mPort);
    return s.connected ? s.objectSize : PROS_ERR;
}

// ---------------------------------------------------------------------------
// Controller
// ---------------------------------------------------------------------------

std::int32_t Controller::get_analog(controller_analog_e_t channel) {
    Guard g(deviceMutex());
    return fakepros::controller().analog[channel];
}

std::int32_t Controller::get_digital(controller_digital_e_t button) {
    Guard g(deviceMutex());
    return fakepros::controller().digital[button] ? 1 : 0;
}

std::int32_t Controller::get_digital_new_press(controller_digital_e_t button) {
    const bool now = get_digital(button) != 0;
    const bool pressed = now && !mLastPress[button];
    mLastPress[button] = now;
    return pressed ? 1 : 0;
}

std::int32_t Controller::get_digital_new_release(controller_digital_e_t button) {
    const bool now = get_digital(button) != 0;
    const bool released = !now && mLastRelease[button];
    mLastRelease[button] = now;
    return released ? 1 : 0;
}

}  // namespace v5
}  // namespace pros
