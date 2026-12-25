#pragma once

// A complete simulated robot for Chassis tests: physics, fake motors, IMU and
// optional tracking wheels, a Drivetrain and a Chassis, calibrated and placed
// at the start pose. Destroying it shuts the Chassis tasks down first.

#include <memory>
#include <vector>

#include "FBLib/FB_API.hpp"
#include "pros/distance.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
#include "sim/drive_world.hpp"

namespace fbtest {

/// Gains tuned for the simulated robot (sim::DriveSpec defaults: 12" track,
/// 450 rpm on 3.25" wheels, 1 V of friction), the way a real robot would be
/// tuned. The library defaults are weaker: their angular kP can't push a turn
/// the last 6 degrees against that friction.
FBLIB::ChassisConfig simTunedConfig();

struct RobotOptions {
    sim::DriveSpec drive{};  // its distance sensors go in the chassis's slots, in order
    FBLIB::Pose start{0.0f, 0.0f, FBLIB::HALF_PI};  // true and believed start pose (facing +Y)
    FBLIB::ChassisConfig config{simTunedConfig()};
    bool trackingWheels{false};  // vertical + horizontal wheels on rotation sensors 11 and 12
    float turnsBehind{0.0f};     // with those: the point it turns about is this many inches behind the tracking
                                 // centre its wheels' offsets are given from, as with grippy wheels at the back.
                                 // (Its true pose is that point's: trueCentre() is the tracking centre's)
};

class TestRobot {
public:
    explicit TestRobot(const RobotOptions& options = {});
    ~TestRobot();

    const float turnsBehind;

    sim::DriveWorld world;
    pros::MotorGroup left;
    pros::MotorGroup right;
    pros::Imu imu;
    std::unique_ptr<pros::Rotation> vertRotation;
    std::unique_ptr<pros::Rotation> horizRotation;
    std::unique_ptr<FBLIB::TrackingWheel> vertWheel;
    std::unique_ptr<FBLIB::TrackingWheel> horizWheel;
    std::vector<std::unique_ptr<pros::Distance>> distanceSensors;
    FBLIB::Drivetrain drivetrain;
    FBLIB::OdomSensors sensors;
    FBLIB::Chassis chassis;

    /// The true pose of its tracking centre (RobotOptions::turnsBehind)
    FBLIB::Pose trueCentre() const;
    /// Distance from the robot's true position to a point
    float trueDistanceTo(float x, float y) const;
    /// True heading in VEX degrees
    float trueHeadingDeg() const;
    /// Absolute difference between the true heading and a VEX heading (wraps)
    float trueHeadingErrorDeg(float targetVexDeg) const;
};

/// The options with tracking wheels fitted (ports 11, 12)
RobotOptions withTrackingWheels(RobotOptions options = {});

/// Distance sensor slots of withDistanceSensors()
enum SensorSlot { FRONT_L, FRONT_R, LEFT, BACK, RIGHT };

/// The options with five distance sensors, as on 1239E's earlier robot
/// (ports 13-17, in SensorSlot order; the front two and the back one mounted
/// high). The template's six-bar robot is tests/template's.
RobotOptions withDistanceSensors(RobotOptions options = {});

}  // namespace fbtest
