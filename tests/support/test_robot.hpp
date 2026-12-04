#pragma once

// A complete simulated robot for Chassis tests: physics, fake motors, IMU and
// optional tracking wheels, a Drivetrain and a Chassis, calibrated and placed
// at the start pose. Destroying it shuts the Chassis tasks down first.

#include <memory>

#include "FBLib/FB_API.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
#include "sim/drive_world.hpp"

namespace fbtest {

struct RobotOptions {
    sim::DriveSpec drive{};
    FBLIB::Pose start{0.0f, 0.0f, FBLIB::HALF_PI};  // true and believed start pose (facing +Y)
    FBLIB::ChassisConfig config{};
    bool trackingWheels{false};  // vertical + horizontal wheels on rotation sensors 11 and 12
};

class TestRobot {
public:
    explicit TestRobot(const RobotOptions& options = {});
    ~TestRobot();

    sim::DriveWorld world;
    pros::MotorGroup left;
    pros::MotorGroup right;
    pros::Imu imu;
    std::unique_ptr<pros::Rotation> vertRotation;
    std::unique_ptr<pros::Rotation> horizRotation;
    std::unique_ptr<FBLIB::TrackingWheel> vertWheel;
    std::unique_ptr<FBLIB::TrackingWheel> horizWheel;
    FBLIB::Drivetrain drivetrain;
    FBLIB::OdomSensors sensors;
    FBLIB::Chassis chassis;

    /// Distance from the robot's true position to a point
    float trueDistanceTo(float x, float y) const;
    /// True heading in VEX degrees
    float trueHeadingDeg() const;
};

/// The options with tracking wheels fitted (ports 11, 12)
RobotOptions withTrackingWheels(RobotOptions options = {});

}  // namespace fbtest
