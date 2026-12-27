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
#include <string>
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
    // The side sensors' x was measured on the robot (12/26); it was 0.289449 here.
    .sensorMounts = {{
        {2.754921f, 6.500079f, 0.0f},                   // FRONT
        {-5.374094f, -4.756890f, FBLIB::PI},            // BACK
        {-4.5f, 6.759719f, FBLIB::HALF_PI},             // LEFT
        {-4.5f, -6.759720f, -FBLIB::HALF_PI},           // RIGHT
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
    // How hard the robot may go round a bend, in/s² sideways. Its six omni
    // wheels start to slide outwards somewhere from 13 to 32, by how well
    // their rollers grip, which only the robot can tell. No limit here: the
    // template's routes keep LemLib's times, which leave none for slowing
    // down. A new route gives its own motions one ({.maxLateralAccel = 15}),
    // or sets the robot's with chassis.setMaxLateralAccel().
    .maxLateralAccel = 0.0f,
};

inline FBLIB::Chassis chassis(drivetrain, odomSensors, chassisConfig);

// ----------------------------------------------------------------------------
// Season field data (2026-27)
// ----------------------------------------------------------------------------

// MCL writes a log of every update to the SD card, when one is in: a new
// numbered file each time the program starts localizing (mcl_log<N>.1239e,
// the format and the numbering of 1239E's logs; see FBLib/Tracking/MclLog.hpp)
constexpr bool LOG_MCL = true;

// The field's elements, declared once for MCL and RCL alike
// (FBLib/Tracking/Field_Obstacles.hpp). Those that come and go are in groups:
// an alliance base is only seen once something is scored on it, and a pin or
// cup is taken off the field. Routines change them with autons.hpp's
// setAllianceBaseScored() and setPinTaken(); each change reaches MCL, RCL and
// the vexsim simulator's field, whose elements (sim/field.yaml) are named as
// the groups are here.
constexpr int ALLIANCE_BASE_GROUP = 0;  // + 0-3: (-47, -23.5), (-23.5, -47), (47, 23.5), (23.5, 47)
constexpr int ALLIANCE_BASES = 4;
constexpr int PIN_GROUP = 4;            // + 0-11, see makeFieldLayout() below
constexpr int PINS = 12;

namespace detail {
using Layout = FBLIB::FieldObstacles::Layout;
using SeenBy = FBLIB::FieldSeenBy;

/// A square goal base, 5" across
inline void addBase(Layout& field, float cx, float cy, int group = -1) {
    field.addRect(cx, cy, 5.0f, 5.0f, {.group = group});
}

/// A pin or cup: a 4" cross
inline void addPin(Layout& field, float cx, float cy, int group) {
    field.addLine({cx - 2.0f, cy}, {cx + 2.0f, cy}, {.group = group});
    field.addLine({cx, cy - 2.0f}, {cx, cy + 2.0f}, {.group = group});
}

/// The pins and cups standing against a wall: an 11" x 4.6" box open to the
/// wall, `along0`-`along1` along it. onX: the left or right wall (`side`
/// -1 or +1); otherwise the bottom or top one.
inline void addWallPins(Layout& field, float along0, float along1, bool onX, float side) {
    const float wall = 72.0f * side, inner = 67.4f * side;
    auto pt = [&](float along, float across) {
        return onX ? FBLIB::Pose{across, along} : FBLIB::Pose{along, across};
    };
    field.addPolyline({pt(along0, wall), pt(along0, inner), pt(along1, inner), pt(along1, wall)}, false);
}

inline Layout makeFieldLayout() {
    Layout field;
    // Every sensor sees every element (SeenBy::All, the default; no sensor is
    // in chassisConfig's highSensors)

    // Neutral bases: always there
    addBase(field, -47.0f, 23.5f);
    addBase(field, -23.5f, 47.0f);
    addBase(field, 47.0f, -23.5f);
    addBase(field, 23.5f, -47.0f);
    // Alliance bases: only once scored. 1239E finds no sensor sees one
    // without a pin on it, though the sensor heights in chassisConfig don't
    // obviously say so (https://github.com/jiazegao/FBLib/issues/2). Its MCL
    // logs of 11/29 agree with it. Its calibration runs of 12/26 only do up
    // close: from over 20" away, 80 of 187 readings were of a base.
    const float allianceBases[ALLIANCE_BASES][2] = {
        {-47.0f, -23.5f}, {-23.5f, -47.0f}, {47.0f, 23.5f}, {23.5f, 47.0f},
    };
    for (int i = 0; i < ALLIANCE_BASES; i++) {
        field.defineGroup(ALLIANCE_BASE_GROUP + i, "scored alliance base " + std::to_string(i), false);
        addBase(field, allianceBases[i][0], allianceBases[i][1], ALLIANCE_BASE_GROUP + i);
    }
    // Pins and cups against the walls, 18-29" each side of each centre line
    for (float side : {1.0f, -1.0f}) {
        for (bool onX : {false, true}) {
            addWallPins(field, -29.0f, -18.0f, onX, side);
            addWallPins(field, 18.0f, 29.0f, onX, side);
        }
    }
    // Pins and cups on the field, until taken (PIN_GROUP + index)
    const float pins[PINS][2] = {
        {-47.5f, 47.5f}, {-23.5f, 23.5f}, {47.5f, 47.5f}, {23.5f, 23.5f},      // 0-3
        {-47.5f, -47.5f}, {-23.5f, -23.5f}, {47.5f, -47.5f}, {23.5f, -23.5f},  // 4-7
        {0.0f, 23.5f}, {0.0f, -23.5f}, {23.5f, 0.0f}, {-23.5f, 0.0f},          // 8-11
    };
    for (int i = 0; i < PINS; i++) {
        field.defineGroup(PIN_GROUP + i, "pin or cup " + std::to_string(i));
        addPin(field, pins[i][0], pins[i][1], PIN_GROUP + i);
    }
    // The centre base: only its post. 1239E's map leaves the low part out
    // (also to double-check: issue 2 above)
    field.addCircle(0.0f, 0.0f, 1.594f);

    // For RCL alone (MCL's map is the above): the whole of every goal base,
    // scored or not. MCL's map has no sensor see an alliance base before
    // something is scored on it, or the centre base's low part; the sensor
    // heights in chassisConfig don't obviously agree (issue 2), and the
    // simulated field (sim/field.yaml) has the side and back sensors see the
    // centre's. MCL can afford the doubt; RCL, which would take a base for the
    // wall, can't.
    // (1239E's RCL keeps clear of every base, scored or not, too.)
    for (int i = 0; i < ALLIANCE_BASES; i++) {
        field.addRect(allianceBases[i][0], allianceBases[i][1], 5.0f, 5.0f, {.inMclMap = false});
    }
    field.addRect(0.0f, 0.0f, 5.611f, 5.611f, {.inMclMap = false});

    // Seen only where nothing above is hit first: the match loaders, a 4" box
    // on the left and right walls at each end
    for (float sx : {1.0f, -1.0f}) {
        for (float sy : {1.0f, -1.0f}) {
            field.addPolyline({{70.5f * sx, 56.75f * sy},
                               {66.5f * sx, 56.75f * sy},
                               {66.5f * sx, 60.75f * sy},
                               {70.5f * sx, 60.75f * sy}},
                              false, {.seenBy = SeenBy::Universal});
        }
    }
    return field;
}
}  // namespace detail

// What the distance sensors can see inside the walls. MCL matches a beam
// against the field objects first, then the match loaders, then the walls.
// RCL ignores a reading whose beam passes within 1.5" of a visible element,
// or of a goal base, on its way to the wall (FieldObstacles::Config::rclMargin).
// initLocalization() attaches it to the chassis.
inline FBLIB::FieldObstacles fieldObstacles{detail::makeFieldLayout()};

// Route starts. The right one is the left one mirrored across the diagonal
// x = y (the alliance's two sides of the field).
inline const FBLIB::Pose leftStart{57.0f, 6.75f, FBLIB::vexToStdRad(90.0f)};
inline const FBLIB::Pose rightStart{6.75f, 57.0f, FBLIB::vexToStdRad(0.0f)};

// MCL and RCL ignore sensor beams that cross these lines (the exclusion
// zones of FieldObstacles::setExclusions), so on each side of the field their
// readings only come from the walls near the route. The right set is the
// left one mirrored the same way as the starts. Pass a set to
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

}  // namespace robot
