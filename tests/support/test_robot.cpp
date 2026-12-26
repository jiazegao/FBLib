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

std::vector<std::unique_ptr<pros::Distance>> makeDistanceSensors(const RobotOptions& o) {
    std::vector<std::unique_ptr<pros::Distance>> out;
    for (const auto& d : o.drive.distanceSensors) out.push_back(std::make_unique<pros::Distance>(d.port));
    return out;
}

/// The chassis config with the simulated distance sensors in its slots
FBLIB::ChassisConfig withSensors(const RobotOptions& o, const std::vector<std::unique_ptr<pros::Distance>>& sensors) {
    FBLIB::ChassisConfig config = o.config;
    for (std::size_t i = 0; i < sensors.size() && i < static_cast<std::size_t>(FBLIB::MAX_DISTANCE_SENSORS); i++) {
        const auto& d = o.drive.distanceSensors[i];
        config.distanceSensors[i] = sensors[i].get();
        config.sensorMounts[i] = {static_cast<float>(d.x), static_cast<float>(d.y), static_cast<float>(d.theta)};
        if (d.high) config.mclConfig.highSensors |= static_cast<uint8_t>(1u << i);
    }
    return config;
}

}  // namespace

FBLIB::ChassisConfig simTunedConfig() {
    FBLIB::ChassisConfig config;
    config.lateralGains = {20.0f, 0.0f, 1.0f};
    config.angularGains = {400.0f, 0.0f, 15.0f};
    return config;
}

RobotOptions withDistanceSensors(RobotOptions options) {
    options.drive.distanceSensors = {
        {13, 4.656, 5.694, 0.0, true},             // FRONT_L
        {14, 4.656, -5.694, 0.0, true},            // FRONT_R
        {15, -3.000, 5.857, FBLIB::HALF_PI, false},  // LEFT
        {16, -0.920, 5.694, FBLIB::PI, true},      // BACK
        {17, -3.000, -5.857, -FBLIB::HALF_PI, false},  // RIGHT
    };
    return options;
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
    : turnsBehind(o.turnsBehind),
      world(o.drive, o.start),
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
                                        static_cast<float>(o.drive.horizOffset) - o.turnsBehind)
                                  : nullptr),
      distanceSensors(makeDistanceSensors(o)),
      drivetrain(&left, &right, static_cast<float>(o.drive.trackWidth), static_cast<float>(o.drive.wheelDiameter),
                 static_cast<float>(o.drive.wheelRpm)),
      sensors(buildSensors(o, vertWheel.get(), horizWheel.get(), &imu, &drivetrain)),
      chassis(drivetrain, sensors, withSensors(o, distanceSensors)) {
    chassis.calibrate();
    chassis.setPose(trueCentre());
}

TestRobot::~TestRobot() = default;

FBLIB::Pose TestRobot::trueCentre() const {
    FBLIB::Pose p = world.pose();
    p.x += turnsBehind * std::cos(p.theta);
    p.y += turnsBehind * std::sin(p.theta);
    return p;
}

float TestRobot::trueDistanceTo(float x, float y) const {
    const FBLIB::Pose p = trueCentre();
    return std::hypot(p.x - x, p.y - y);
}

float TestRobot::trueHeadingDeg() const { return FBLIB::stdRadToVexDeg(world.pose().theta); }

float TestRobot::trueHeadingErrorDeg(float targetVexDeg) const {
    return std::fabs(FBLIB::radToDeg(FBLIB::angleDiffRad(world.pose().theta, FBLIB::vexToStdRad(targetVexDeg))));
}

}  // namespace fbtest
