#include "support/test_robot.hpp"

#include <cmath>

namespace fbtest {
namespace {

std::vector<std::int8_t> ports(const std::vector<int>& in) {
    return std::vector<std::int8_t>(in.begin(), in.end());
}

FBLIB::OdomSensors buildSensors(const RobotOptions& o, FBLIB::TrackingWheel* vert, FBLIB::TrackingWheel* horiz,
                                pros::Imu* imu, FBLIB::Drivetrain* drivetrain) {
    FBLIB::OdomSensors s;
    if (o.trackingWheels) {
        s.vertWheelCollection = {vert};
        s.horizWheelCollection = {horiz};
    }
    s.imuCollection = {imu};
    s.drivetrain = drivetrain;
    return s;
}

}  // namespace

FBLIB::ChassisConfig simTunedConfig() {
    FBLIB::ChassisConfig config;
    config.lateralGains = {20.0f, 0.0f, 1.0f};
    config.angularGains = {400.0f, 0.0f, 15.0f};
    return config;
}

RobotOptions withTrackingWheels(RobotOptions options) {
    options.trackingWheels = true;
    options.drive.vertPort = 11;
    options.drive.vertOffset = 1.5;   // right of centre
    options.drive.horizPort = 12;
    options.drive.horizOffset = -3.0;  // behind centre
    return options;
}

TestRobot::TestRobot(const RobotOptions& o)
    : world(o.drive, o.start),
      left(ports(o.drive.leftPorts), pros::MotorGears::invalid),
      right(ports(o.drive.rightPorts), pros::MotorGears::invalid),
      imu(static_cast<std::uint8_t>(o.drive.imuPort)),
      vertRotation(o.trackingWheels ? std::make_unique<pros::Rotation>(o.drive.vertPort) : nullptr),
      horizRotation(o.trackingWheels ? std::make_unique<pros::Rotation>(o.drive.horizPort) : nullptr),
      vertWheel(o.trackingWheels ? std::make_unique<FBLIB::TrackingWheel>(
                                       *vertRotation, static_cast<float>(o.drive.vertDiameter),
                                       static_cast<float>(o.drive.vertOffset))
                                 : nullptr),
      horizWheel(o.trackingWheels ? std::make_unique<FBLIB::TrackingWheel>(
                                        *horizRotation, static_cast<float>(o.drive.horizDiameter),
                                        static_cast<float>(o.drive.horizOffset))
                                  : nullptr),
      drivetrain(&left, &right, static_cast<float>(o.drive.trackWidth), static_cast<float>(o.drive.wheelDiameter),
                 static_cast<float>(o.drive.wheelRpm)),
      sensors(buildSensors(o, vertWheel.get(), horizWheel.get(), &imu, &drivetrain)),
      chassis(drivetrain, sensors, o.config) {
    chassis.calibrate();
    chassis.setPose(o.start);
}

TestRobot::~TestRobot() = default;

float TestRobot::trueDistanceTo(float x, float y) const {
    const FBLIB::Pose p = world.pose();
    return std::hypot(p.x - x, p.y - y);
}

float TestRobot::trueHeadingDeg() const { return FBLIB::stdRadToVexDeg(world.pose().theta); }

float TestRobot::trueHeadingErrorDeg(float targetVexDeg) const {
    return std::fabs(FBLIB::radToDeg(FBLIB::angleDiffRad(world.pose().theta, FBLIB::vexToStdRad(targetVexDeg))));
}

}  // namespace fbtest
