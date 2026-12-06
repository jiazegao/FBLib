#pragma once

// ============================================================================
// Robot configuration — hardware, tuning and season field data
// ============================================================================
//
// Template competition program, ported from team 1239E's 2026-27 six-bar
// robot (LemLib 0.5.6, six-bar branch, 12/5/26). Change the ports, offsets,
// gains and field data here for your robot; the rest of src/robot/ works
// from these objects.
//
// Field frame (same as LemLib): inches from the field centre. Headings passed
// to FBLib calls are VEX degrees (0 = +Y, clockwise); Pose.theta is radians
// (0 = +X, counter-clockwise), so use vexToStdRad() to build a Pose.
// Every object is `inline`: one instance shared by every file.
// ============================================================================

#include <cstdint>
#include <vector>

#include "FBLib/FB_API.hpp"
#include "pros/adi.hpp"
#include "pros/distance.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

namespace robot {

// ----------------------------------------------------------------------------
// Controller
// ----------------------------------------------------------------------------

inline pros::Controller controller(pros::E_CONTROLLER_MASTER);

// ----------------------------------------------------------------------------
// Drivetrain: 2.75" wheels at 450 rpm, three motors a side. The first motor
// of each side (15 and 8) is a 5.5 W motor (a fixed 200 rpm), the others
// 600 rpm 11 W ones: 4 x 11 + 2 x 5.5 = 55 W, R11's limit. initialize() sets
// the 5.5 W motors' gearing to green so PROS reports their degrees right;
// FBLib converts each motor's encoder by its own ratio.
// ----------------------------------------------------------------------------

inline pros::MotorGroup leftMotors({-15, -14, -13}, pros::MotorGearset::blue);
inline pros::MotorGroup rightMotors({8, 7, 10}, pros::MotorGearset::blue);
constexpr std::uint8_t SMALL_DRIVE_MOTOR = 0;  // index of the 5.5 W motor in each group

inline FBLIB::Drivetrain drivetrain(&leftMotors, &rightMotors,
                                    11.4135f,  // track width (inches)
                                    2.75f,     // wheel diameter (inches)
                                    450.0f,    // wheel RPM
                                    2.0f);     // horizontal drift

// ----------------------------------------------------------------------------
// Mechanisms (driven by mechanisms.cpp)
// ----------------------------------------------------------------------------

// Six-bar lift. Motor 19 is always plugged in and is the one measured; 20
// is only fitted for skills. With both (bothLiftMotorsInstalled()), the
// presets are halved and the gains softened.
inline pros::MotorGroup liftMotors({-19, 20}, pros::MotorGearset::blue);
inline pros::Motor liftMotor19(-19, pros::MotorGearset::blue);
inline pros::Motor liftMotor20(20, pros::MotorGearset::blue);
inline pros::Motor frontIntakeMotor(17, pros::MotorGearset::blue);
inline pros::Motor clawGrippersMotor(18, pros::MotorGearset::green);
inline pros::Motor clawIntakeMotor(-16, pros::MotorGearset::green);
inline pros::adi::Pneumatics wedge('A', false);  // single-acting, starts retracted

// ----------------------------------------------------------------------------
// Sensors
// ----------------------------------------------------------------------------

// This IMU reports 354.343° for one real turn
inline FBLIB::ScaledIMU imu(6, 360.0, 354.343);

// One vertical tracking wheel (2.75", on the tracking centre); no sideways one
inline pros::Rotation vertRotation(-9);
inline FBLIB::TrackingWheel vertWheel(vertRotation, 2.75f, 0.0f);

inline FBLIB::OdomSensors odomSensors = {
    .vertWheelCollection = {&vertWheel},
    .horizWheelCollection = {},
    .imuCollection = {&imu},
    .drivetrain = &drivetrain,
};

// Distance sensors, in their MCL/RCL slot order. The back corners' point 45°
// out, toward the field's corners.
enum DistanceSlot { FRONT, BACK, LEFT, RIGHT, BACK_LEFT, BACK_RIGHT };
inline pros::Distance frontDist(2);
inline pros::Distance backDist(21);
inline pros::Distance leftDist(3);
inline pros::Distance rightDist(5);
inline pros::Distance backLeftDist(4);
inline pros::Distance backRightDist(11);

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

    .distanceSensors = {&frontDist, &backDist, &leftDist, &rightDist, &backLeftDist, &backRightDist,
                        nullptr, nullptr},
    // Mount offsets: x forward, y left (inches from the tracking centre),
    // theta = direction the sensor points (radians, CCW from forward).
    // Heights: front 3.33", back 3.03", sides 2.08", back corners 5.53".
    .sensorMounts = {{
        {2.754921f, 6.500079f, 0.0f},                   // FRONT
        {-5.374094f, -4.756890f, FBLIB::PI},            // BACK
        {0.289449f, 6.759719f, FBLIB::HALF_PI},         // LEFT
        {0.289449f, -6.759720f, -FBLIB::HALF_PI},       // RIGHT
        {-5.833577f, 6.104867f, 0.75f * FBLIB::PI},     // BACK_LEFT
        {-5.833577f, -6.104868f, -0.75f * FBLIB::PI},   // BACK_RIGHT
    }},
    // Distance sensors can read a few percent off, each its own way. Fit
    // each one from readings at three or more distances measured by hand
    // (SensorCalibration::fit) and enter it here.
    .sensorCalibration = {},

    // Each route starts MCL itself (startLocalization); RCL is only used for
    // one-off wall resets (chassis.resetFromSensor)
    .useMclTracking = false,
    .useRclTracking = false,
    // 1239E's six-bar tuning; the rest are the library defaults, which are
    // its values too
    .mclConfig = {
        .particleCount = 2048,
        .resampleThreshold = 1024,
        .criticalResampleThreshold = 512,
        .nearCuts = {{
            {200, 24},   // FRONT: a near reading of something small is the lift
            {200, 400},  // BACK: anything nearer than 200 mm is the claw
        }},
        .highSensors = 0,  // every sensor sees the same elements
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

// Field elements that come and go, as MCL field groups (setFieldGroup):
// the alliance bases only block the beams once something is scored on them,
// and pins and cups are taken off the field. See autons.hpp's
// setAllianceBaseScored() and setPinTaken().
// MCL writes a log of every update to the SD card, when one is in: a new
// numbered file each time the program starts localizing (mcl_log<N>.1239e,
// the format and the numbering of 1239E's logs; see FBLib/Tracking/MclLog.hpp)
constexpr bool LOG_MCL = true;

constexpr int ALLIANCE_BASE_GROUP = 0;  // + 0-3: (-47, -23.5), (-23.5, -47), (47, 23.5), (23.5, 47)
constexpr int PIN_GROUP = 4;            // + 0-11, see makeFieldMap() below

namespace detail {
using Line = FBLIB::MclTracking::LineObstacle;

/// A square goal base's four sides
inline void addBase(std::vector<Line>& out, float cx, float cy, int group = -1) {
    const float h = 2.5f;
    out.push_back({{cx + h, cy + h}, {cx + h, cy - h}, group});
    out.push_back({{cx + h, cy - h}, {cx - h, cy - h}, group});
    out.push_back({{cx - h, cy - h}, {cx - h, cy + h}, group});
    out.push_back({{cx - h, cy + h}, {cx + h, cy + h}, group});
}

/// A pin or cup: a 4" cross
inline void addPin(std::vector<Line>& out, float cx, float cy, int group) {
    out.push_back({{cx - 2.0f, cy}, {cx + 2.0f, cy}, group});
    out.push_back({{cx, cy - 2.0f}, {cx, cy + 2.0f}, group});
}

/// The pins and cups standing against a wall: an 11" x 4.6" box open to the
/// wall, `along0`-`along1` along it. onX: the left or right wall (`side`
/// -1 or +1); otherwise the bottom or top one.
inline void addWallPins(std::vector<Line>& out, float along0, float along1, bool onX, float side) {
    const float wall = 72.0f * side, inner = 67.4f * side;
    auto pt = [&](float along, float across) {
        return onX ? FBLIB::Pose{across, along} : FBLIB::Pose{along, across};
    };
    out.push_back({pt(along0, wall), pt(along0, inner)});
    out.push_back({pt(along0, inner), pt(along1, inner)});
    out.push_back({pt(along1, inner), pt(along1, wall)});
}

inline FBLIB::MclTracking::FieldMap makeFieldMap() {
    FBLIB::MclTracking::FieldMap map;
    auto& objects = map.lowLines;  // every sensor sees them (highSensors = 0)

    // Neutral bases: always there
    addBase(objects, -47.0f, 23.5f);
    addBase(objects, -23.5f, 47.0f);
    addBase(objects, 47.0f, -23.5f);
    addBase(objects, 23.5f, -47.0f);
    // Alliance bases: only once scored, for every sensor. 1239E finds no
    // sensor sees one without a pin on it, though the sensor heights in
    // chassisConfig don't obviously say so: to double-check, see
    // https://github.com/jiazegao/FBLib/issues/2
    addBase(objects, -47.0f, -23.5f, ALLIANCE_BASE_GROUP + 0);
    addBase(objects, -23.5f, -47.0f, ALLIANCE_BASE_GROUP + 1);
    addBase(objects, 47.0f, 23.5f, ALLIANCE_BASE_GROUP + 2);
    addBase(objects, 23.5f, 47.0f, ALLIANCE_BASE_GROUP + 3);
    // Pins and cups against the walls, 18-29" each side of each centre line
    for (float side : {1.0f, -1.0f}) {
        for (bool onX : {false, true}) {
            addWallPins(objects, -29.0f, -18.0f, onX, side);
            addWallPins(objects, 18.0f, 29.0f, onX, side);
        }
    }
    // Pins and cups on the field, until taken (PIN_GROUP + index)
    const float pins[12][2] = {
        {-47.5f, 47.5f}, {-23.5f, 23.5f}, {47.5f, 47.5f}, {23.5f, 23.5f},      // 0-3
        {-47.5f, -47.5f}, {-23.5f, -23.5f}, {47.5f, -47.5f}, {23.5f, -23.5f},  // 4-7
        {0.0f, 23.5f}, {0.0f, -23.5f}, {23.5f, 0.0f}, {-23.5f, 0.0f},          // 8-11
    };
    for (int i = 0; i < 12; i++) addPin(objects, pins[i][0], pins[i][1], PIN_GROUP + i);
    // The centre base: only its post, for every sensor. 1239E's map leaves
    // the low part out (also to double-check: issue 2 above)
    map.lowCircles = {{0.0f, 0.0f, 1.594f}};

    // Every sensor, only if nothing above: the match loaders, a 4" box on the
    // left and right walls at each end
    for (float sx : {1.0f, -1.0f}) {
        for (float sy : {1.0f, -1.0f}) {
            map.universalLines.push_back({{70.5f * sx, 56.75f * sy}, {66.5f * sx, 56.75f * sy}});
            map.universalLines.push_back({{66.5f * sx, 56.75f * sy}, {66.5f * sx, 60.75f * sy}});
            map.universalLines.push_back({{66.5f * sx, 60.75f * sy}, {70.5f * sx, 60.75f * sy}});
        }
    }
    return map;
}
}  // namespace detail

// What the distance sensors can see inside the walls, for MCL. A beam is
// matched against the field objects first, then the match loaders, then the
// walls.
inline const FBLIB::MclTracking::FieldMap fieldMap = detail::makeFieldMap();

// Route starts. The right one is the left one mirrored across the diagonal
// x = y (the alliance's two sides of the field).
inline const FBLIB::Pose leftStart{57.0f, 6.75f, FBLIB::vexToStdRad(90.0f)};
inline const FBLIB::Pose rightStart{6.75f, 57.0f, FBLIB::vexToStdRad(0.0f)};

// MCL ignores sensor beams that cross these lines, so on each side of the
// field its readings only come from the walls near the route. The right set
// is the left one mirrored the same way as the starts. Pass a set to
// startLocalization(); it must outlive the route.
inline const std::vector<FBLIB::MclTracking::LineObstacle> leftAutonObstacles = {
    {{-72.0f, 72.0f}, {30.0f, -30.0f}},
    {{30.0f, 30.0f}, {-72.0f, -72.0f}},
    {{30.0f, -30.0f}, {30.0f, -72.0f}},
    {{30.0f, 30.0f}, {30.0f, 72.0f}},
    {{-72.0f, 72.0f}, {30.0f, 72.0f}},
    {{-72.0f, 72.0f}, {-72.0f, -72.0f}},
    {{-72.0f, -72.0f}, {30.0f, -72.0f}},
};
inline const std::vector<FBLIB::MclTracking::LineObstacle> rightAutonObstacles = {
    {{-72.0f, -72.0f}, {30.0f, 30.0f}},
    {{30.0f, 30.0f}, {72.0f, 30.0f}},
    {{-72.0f, 30.0f}, {-30.0f, 30.0f}},
    {{-30.0f, 30.0f}, {72.0f, -72.0f}},
    {{-72.0f, 30.0f}, {-72.0f, -72.0f}},
    {{-72.0f, -72.0f}, {72.0f, -72.0f}},
    {{72.0f, 30.0f}, {72.0f, -72.0f}},
};
inline const std::vector<FBLIB::MclTracking::LineObstacle> soloAWPObstacles = {
    {{-72.0f, 72.0f}, {-72.0f, -72.0f}},
    {{-72.0f, -72.0f}, {72.0f, -72.0f}},
    {{72.0f, -72.0f}, {-72.0f, 72.0f}},
    {{-72.0f, 72.0f}, {-23.5f, 72.0f}},
    {{-23.5f, 72.0f}, {-23.5f, 23.5f}},
};

// Goal bases and match loaders block wall readings for RCL resets:
// {x, y, radius}, 1.5" past their flat sides
struct BaseCircle {
    float x, y, radius;
};
inline const std::vector<BaseCircle> rclBlockers = {
    {0.0f, 0.0f, 4.0f},   {-47.0f, 23.5f, 4.0f}, {-23.5f, 47.0f, 4.0f},   // neutral bases
    {47.0f, -23.5f, 4.0f}, {23.5f, -47.0f, 4.0f},
    {23.5f, 47.0f, 4.0f},  {47.0f, 23.5f, 4.0f},                          // alliance bases
    {-23.5f, -47.0f, 4.0f}, {-47.0f, -23.5f, 4.0f},
    {68.5f, 58.75f, 3.5f}, {-68.5f, 58.75f, 3.5f},                       // match loaders
    {-68.5f, -58.75f, 3.5f}, {68.5f, -58.75f, 3.5f},
};

}  // namespace robot
