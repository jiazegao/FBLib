#pragma once

// ============================================================================
// Robot configuration — hardware, tuning and season field data
// ============================================================================
//
// Template competition program, ported from team 1239E's 2026-27 robot
// (LemLib 0.5.6). Change the ports, offsets, gains and field data here for
// your robot; the rest of src/robot/ works from these objects.
//
// Field frame (same as LemLib): inches from the field centre. Headings passed
// to FBLib calls are VEX degrees (0 = +Y, clockwise); Pose.theta is radians
// (0 = +X, counter-clockwise), so use vexToStdRad() to build a Pose.
// Every object is `inline`: one instance shared by every file.
// ============================================================================

#include <cstdint>
#include <vector>

#include "FBLib/FB_API.hpp"
#include "pros/distance.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"

namespace robot {

// ----------------------------------------------------------------------------
// Controller
// ----------------------------------------------------------------------------

inline pros::Controller controller(pros::E_CONTROLLER_MASTER);

// ----------------------------------------------------------------------------
// Drivetrain: 2 + 2 blue motors, 3.25" wheels at 360 rpm
// ----------------------------------------------------------------------------

inline pros::MotorGroup leftMotors({10, 9}, pros::MotorGearset::blue);
inline pros::MotorGroup rightMotors({-19, -17}, pros::MotorGearset::blue);

// The wheel rpm turns motor encoder counts into inches for odometry, so MCL
// and every motion depend on it being right
inline FBLIB::Drivetrain drivetrain(&leftMotors, &rightMotors,
                                    10.4f,   // track width (inches)
                                    3.25f,   // wheel diameter (inches)
                                    360.0f,  // wheel RPM
                                    2.0f);   // horizontal drift

// ----------------------------------------------------------------------------
// Mechanisms (driven by mechanisms.cpp)
// ----------------------------------------------------------------------------

inline pros::MotorGroup liftMotors({-7, 21}, pros::MotorGearset::blue);
inline pros::Motor frontIntakeMotor(20, pros::MotorGearset::blue);
inline pros::Motor effectorIntakeMotor(-5, pros::MotorGearset::green);
inline pros::Motor effectorRotateMotor(-4, pros::MotorGearset::green);

// ----------------------------------------------------------------------------
// Sensors
// ----------------------------------------------------------------------------

// This IMU reports 360.91° for one real turn
inline FBLIB::ScaledIMU imu(16, 360.0, 360.91);

// Distance sensors, in their MCL/RCL slot order
enum DistanceSlot { FRONT_L, FRONT_R, LEFT, BACK, RIGHT };
inline pros::Distance frontLeftDist(1);
inline pros::Distance frontRightDist(8);
inline pros::Distance leftDist(18);
inline pros::Distance backDist(2);
inline pros::Distance rightDist(3);

// FRONT_L, FRONT_R and BACK sit 9.12" up, LEFT and RIGHT 4.19": the low goal
// bases pass under the high sensors' beams (see fieldMap below)
constexpr uint8_t HIGH_SENSORS = (1u << FRONT_L) | (1u << FRONT_R) | (1u << BACK);

// No tracking wheels: the drive motor encoders measure travel
inline FBLIB::OdomSensors odomSensors = {
    .vertWheelCollection = {},
    .horizWheelCollection = {},
    .imuCollection = {&imu},
    .drivetrain = &drivetrain,
};

// ----------------------------------------------------------------------------
// Chassis
// ----------------------------------------------------------------------------

inline FBLIB::ChassisConfig chassisConfig = {
    // Converted from the LemLib gains (lateral kP 10, kD 20; angular kP 3,
    // kD 19.5): LemLib's derivative is per 10 ms tick and its angular error
    // is in degrees; FBLib's derivative is per second and its angular error
    // in radians. The controllers differ, so retune on the robot.
    .lateralGains = {10.0f, 0.0f, 0.2f},
    .angularGains = {171.9f, 0.0f, 11.17f},

    // Same values and formula as the LemLib ExpoDriveCurves. Tank drive uses
    // the throttle curve on both sticks.
    .throttleCurve = {.deadband = 15.0f, .minOutput = 20.0f, .curve = 1.05f},
    .steerCurve = {.deadband = 10.0f, .minOutput = 30.0f, .curve = 1.3f},

    .distanceSensors = {&frontLeftDist, &frontRightDist, &leftDist, &backDist, &rightDist,
                        nullptr, nullptr, nullptr},
    // Mount offsets: x forward, y left (inches from the tracking centre),
    // theta = direction the sensor points (radians, CCW from forward)
    .sensorMounts = {{
        {4.656f, 5.694f, 0.0f},                 // FRONT_L
        {4.656f, -5.694f, 0.0f},                // FRONT_R
        {-3.000f, 5.857f, FBLIB::HALF_PI},      // LEFT
        {-0.920f, 5.694f, FBLIB::PI},           // BACK
        {-3.000f, -5.857f, -FBLIB::HALF_PI},    // RIGHT
    }},

    // Each route starts MCL itself (startLocalization); RCL is only used for
    // one-off wall resets (chassis.resetFromSensor)
    .useMclTracking = false,
    .useRclTracking = false,
    .mclConfig = {
        .particleCount = 2048,
        .resampleThreshold = 1024,
        .distResampleVariance = 1.0f,
        .thetaResampleVariance = 0.0f,
        .maxThetaDeviation = 0.0f,      // particles keep the IMU heading
        .trackingWheelVariance = 0.05f,
        .imeVariance = 0.05f,           // the drive encoders measure travel here
        .imuVariance = 0.0f,
        .horizDependentVarianceProp = 0.02f,
        .horizConstantNoise = 0.02f,
        .distSyncProp = 0.05f,
        .updatePeriodMs = 30.0f,
        .confidenceThreshold = 20,
        .minSensorRange = 10.0f,
        .highSensors = HIGH_SENSORS,
        .sensorCountScaling = 0.20f,
    },
    // For RCL tracking, if enabled: a fix a second, never synced on its own
    .rclConfig = {
        .updatePeriodMs = 1000.0f,
        .angleTolerance = 15.0f,
        .confidenceThreshold = 60,
        .autoSync = false,
        .maxSyncPerSec = 6.0f,
        .minDelta = 0.5f,
        .maxDelta = 4.0f,
    },
};

inline FBLIB::Chassis chassis(drivetrain, odomSensors, chassisConfig);

// ----------------------------------------------------------------------------
// Season field data (2026-27)
// ----------------------------------------------------------------------------

// What the distance sensors can see inside the walls, for MCL. A beam is
// matched against the elements at its sensor's height first, then the match
// loaders, then the walls.
inline const FBLIB::MclTracking::FieldMap fieldMap = {
    // High sensors: the centre base's post
    .highLines = {},
    .highCircles = {{0.0f, 0.0f, 1.594f}},

    // Low sensors: the centre base's low part and the neutral bases (5" squares)
    .lowLines = {
        {{2.806f, 2.806f}, {2.806f, -2.806f}},    {{2.806f, -2.806f}, {-2.806f, -2.806f}},
        {{-2.806f, -2.806f}, {-2.806f, 2.806f}},  {{-2.806f, 2.806f}, {2.806f, 2.806f}},
        {{-44.5f, 26.0f}, {-44.5f, 21.0f}},  {{-44.5f, 21.0f}, {-49.5f, 21.0f}},
        {{-49.5f, 21.0f}, {-49.5f, 26.0f}},  {{-49.5f, 26.0f}, {-44.5f, 26.0f}},
        {{-21.0f, 49.5f}, {-21.0f, 44.5f}},  {{-21.0f, 44.5f}, {-26.0f, 44.5f}},
        {{-26.0f, 44.5f}, {-26.0f, 49.5f}},  {{-26.0f, 49.5f}, {-21.0f, 49.5f}},
        {{44.5f, -26.0f}, {44.5f, -21.0f}},  {{44.5f, -21.0f}, {49.5f, -21.0f}},
        {{49.5f, -21.0f}, {49.5f, -26.0f}},  {{49.5f, -26.0f}, {44.5f, -26.0f}},
        {{21.0f, -49.5f}, {21.0f, -44.5f}},  {{21.0f, -44.5f}, {26.0f, -44.5f}},
        {{26.0f, -44.5f}, {26.0f, -49.5f}},  {{26.0f, -49.5f}, {21.0f, -49.5f}},
    },
    .lowCircles = {},

    // Every sensor: the match loaders, one 4" x 4" box per corner
    .universalLines = {
        {{70.5f, 56.75f}, {66.5f, 56.75f}},     {{66.5f, 56.75f}, {66.5f, 60.75f}},
        {{66.5f, 60.75f}, {70.5f, 60.75f}},
        {{-70.5f, 56.75f}, {-66.5f, 56.75f}},   {{-66.5f, 56.75f}, {-66.5f, 60.75f}},
        {{-66.5f, 60.75f}, {-70.5f, 60.75f}},
        {{-70.5f, -56.75f}, {-66.5f, -56.75f}}, {{-66.5f, -56.75f}, {-66.5f, -60.75f}},
        {{-66.5f, -60.75f}, {-70.5f, -60.75f}},
        {{70.5f, -56.75f}, {66.5f, -56.75f}},   {{66.5f, -56.75f}, {66.5f, -60.75f}},
        {{66.5f, -60.75f}, {70.5f, -60.75f}},
    },
    .universalCircles = {},
};

// MCL ignores sensor beams that cross these lines, so on each side of the
// field its readings only come from the walls near the route. Pass a set to
// startLocalization(); it must outlive the route.
inline const std::vector<FBLIB::MclTracking::LineObstacle> leftAutonObstacles = {
    {{-72.0f, 72.0f}, {32.0f, -32.0f}},
    {{32.0f, 32.0f}, {-72.0f, -72.0f}},
    {{32.0f, -32.0f}, {32.0f, -72.0f}},
    {{32.0f, 32.0f}, {32.0f, 72.0f}},
};
// 1239E's right-side set. It is the left set turned 90° about the centre, not
// 180° (the field's symmetry): at the right start (-60, 0) facing -X it
// blocks the left, right and back beams, leaving MCL only the front sensors
// on the west wall, where the left set leaves a left start the side walls
// too. Check which you want.
inline const std::vector<FBLIB::MclTracking::LineObstacle> rightAutonObstacles = {
    {{-72.0f, -72.0f}, {32.0f, 32.0f}},
    {{32.0f, 32.0f}, {72.0f, 32.0f}},
    {{72.0f, -72.0f}, {-32.0f, 32.0f}},
    {{-32.0f, 32.0f}, {-72.0f, 32.0f}},
};

// Goal bases block wall readings for RCL resets: {x, y, radius}
struct BaseCircle {
    float x, y, radius;
};
inline const std::vector<BaseCircle> rclBlockers = {
    {0.0f, 0.0f, 4.0f},   {-47.0f, 23.5f, 4.0f}, {-23.5f, 47.0f, 4.0f},   // neutral bases
    {47.0f, -23.5f, 4.0f}, {23.5f, -47.0f, 4.0f},
    {23.5f, 47.0f, 4.0f},  {47.0f, 23.5f, 4.0f},                          // alliance bases
    {-23.5f, -47.0f, 4.0f}, {-47.0f, -23.5f, 4.0f},
};

}  // namespace robot
