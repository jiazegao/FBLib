#pragma once

// 1239E's six-bar robot on FBLib: ported from 1239E_2026-27, six-bar branch (6e8f735, 12/7/26; the
// routes as of 686fe20, 12/8, and the sensors' places as of a145d46, 12/26).
// LemLib's chassis, the six-bar's own MclTracking/RclTracking and its ScaledIMU are FBLib's here;
// see "Six-bar branch" in README.md for every change made for that.

#include "FBLib/FB_API.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp" // IWYU pragma: keep
#include "pros/distance.hpp" // IWYU pragma: keep
#include "pros/imu.hpp" // IWYU pragma: keep
#include "pros/misc.hpp" // IWYU pragma: keep
#include "pros/motor_group.hpp" // IWYU pragma: keep
#include "pros/motors.hpp"   // IWYU pragma: keep
#include "pros/optical.hpp"     // IWYU pragma: keep
#include "pros/rotation.hpp" // IWYU pragma: keep
#include <array>
#include <cmath>
#include <fstream>
#include <numbers>
#include <vector>

#include "custom/Tracking_Util.hpp"

// The six-bar's MCL/RCL types, now FBLib's
using Pose = FBLIB::Pose;                                  // x, y (inches), theta (radians, 0 = +X, CCW)
using Line_ = FBLIB::MclTracking::LineObstacle;            // {p1, p2}, optionally a field group
using Circle = FBLIB::MclTracking::CircleObstacle;         // {x, y, radius}, optionally a field group
using Circle_Obstacle = FBLIB::RclTracking::CircleObstacle; // RCL obstacle: {x, y, radius}

// (FBLib's ScaledIMU replaces the ScaledIMU class that was defined here: the same scaling of
// get_rotation() and get_heading())

const int tempPort = 21;

// Alliance Color
enum class alliance_color { RED, BLUE, NONE };
inline alliance_color allianceColor = alliance_color::BLUE;

// Controller
inline pros::Controller controller(pros::E_CONTROLLER_MASTER);
inline pros::Controller partner_controller(pros::E_CONTROLLER_PARTNER);

// Motors
inline pros::MotorGroup leftMotors({-15, -14, -13}, pros::MotorGearset::blue);
inline pros::MotorGroup rightMotors({8, 7, 10}, pros::MotorGearset::blue);
inline pros::MotorGroup liftMotors({-19, 20}, pros::MotorGearset::blue);  // 19 first: always plugged in, used for position/velocity. 20 = skills only
inline pros::Motor liftMotor19(-19, pros::MotorGearset::blue);
inline pros::Motor liftMotor20(20, pros::MotorGearset::blue);
inline pros::Motor frontIntakeMotor(17, pros::MotorGearset::blue);
inline pros::Motor clawGrippersMotor(18, pros::MotorGearset::green);
inline pros::Motor clawIntakeMotor(-16, pros::MotorGearset::green);
// LemLib's PID(1.2, 0.0, 0.5). FBLib's derivative is per second, LemLib's per update (the lift task's
// 20 ms): kD 0.5 x 0.02. derivativeFilter 1 = no smoothing, as in LemLib.
inline FBLIB::PID liftPID(1.2, 0.0, 0.5 * 0.02, {.derivativeFilter = 1.0f});

// Pneumatics
inline pros::adi::Pneumatics wedge('A', false);  // single-acting, starts retracted

inline FBLIB::Drivetrain drivetrain(&leftMotors,
                              &rightMotors,
                              11.413500,
                              2.75,
                              450,
                              2
);

// IMU
inline FBLIB::ScaledIMU imu(6, 360.0, 354.343); // Adjust actual_reading based on your IMU's behavior

// Odometry
inline pros::Rotation vertRotation(-9);
inline FBLIB::TrackingWheel vertPod(vertRotation, 2.75, 0);

inline FBLIB::OdomSensors sensors{
    .vertWheelCollection = {&vertPod},
    .horizWheelCollection = {},
    .imuCollection = {&imu},
    .drivetrain = &drivetrain,  // only used without a vertical tracking wheel, as LemLib does
};

// Lateral PID controller, in LemLib's units: kP, kI, kD, the derivative per 10 ms update.
// (LemLib's anti windup, small/large error ranges and timeouts and slew were all 0, unused:
// FBLib ends a motion by its ExitConditions.)
inline constexpr FBLIB::PIDGains lateral_controller{
    10.0, // proportional gain (kP)
    0, // integral gain (kI)
    20.0, // derivative gain (kD)
};

// Angular PID controller, in LemLib's units: errors in degrees, the derivative per 10 ms update
inline constexpr FBLIB::PIDGains angular_controller{
    3.0, // proportional gain (kP)
    0, // integral gain (kI)
    19.5, // derivative gain (kD)
};

// FBLib's PIDs take the integral and derivative per second, and turn errors in radians
constexpr FBLIB::PIDGains lemlibLateralToFBLib(FBLIB::PIDGains g) {
    return {g.kP, g.kI / 0.01f, g.kD * 0.01f};
}
constexpr FBLIB::PIDGains lemlibAngularToFBLib(FBLIB::PIDGains g) {
    return {g.kP * FBLIB::RAD_TO_DEG, g.kI / 0.01f * FBLIB::RAD_TO_DEG, g.kD * 0.01f * FBLIB::RAD_TO_DEG};
}

// Distance
enum DISTSENSORS {FRONT, BACK, LEFT, RIGHT, BACK_LEFT, BACK_RIGHT};
// No distance sensors mounted right now -> all on tempPort. Real ports in comments.
inline bool distanceSensorsEnabled = true;  // set true once distance sensors are mounted
inline pros::Distance front_dist(2);
inline pros::Distance back_dist(21);
inline pros::Distance left_dist(3);
inline pros::Distance right_dist(5);
inline pros::Distance back_left_dist(4);
inline pros::Distance back_right_dist(11);

inline std::array<pros::Distance*, 6> DISTANCE_COLLECTION = {&front_dist, &back_dist, &left_dist, &right_dist, &back_left_dist, &back_right_dist};

// Rcl setup
/*front (these places: the six-bar branch at a145d46, 12/26/26)
2.754921 forward, 6.510890 left, 5.327048 high

left
4.256890 back, 6.757952 left, 5.525000 high

backLeft
5.833577 back, 6.104867 left, 5.525000 high, 45deg angle facing back left corner

back
5.374094 back, 4.243109 right, 5.525003 high

backRight
5.833577 back, 6.104868 right, 5.525000 high, 45deg angle facing back right corner

right
4.256890 back, 6.757952 right, 5.525000 high
*/
// FBLib's MCL and RCL share one list of sensor mounts (the six-bar listed them twice: these were
// MclTracking.hpp's sensor_mounts, and the RclSensor objects here said the same with a 15 deg angle
// tolerance, rclConfig.angleTolerance below)

// Chassis: the old ControllerSettings, ExpoDriveCurves and the MclMain/RclMain settings, in FBLib's
// ChassisConfig
inline FBLIB::ChassisConfig chassisConfig = {
    .lateralGains = lemlibLateralToFBLib(lateral_controller),
    .angularGains = lemlibAngularToFBLib(angular_controller),

    // Throttle curve (FBLib's DriveCurve uses ExpoDriveCurve's formula)
    .throttleCurve = {
        .deadband = 15,    // deadband
        .minOutput = 20,    // minOutput
        .curve = 1.05   // curve
    },
    // Steer curve
    .steerCurve = {
        .deadband = 10,    // deadband
        .minOutput = 30,    // minOutput
        .curve = 1.3    // curve
    },

    .distanceSensors = {&front_dist, &back_dist, &left_dist, &right_dist, &back_left_dist, &back_right_dist, nullptr, nullptr},
    .sensorMounts = {{
        // x (fwd/back), y (left/right), theta (angle sensor is pointing)
        // Front, Back, Left, Right, Back Left, Back Right
        {2.754921f, 6.510890f, 0.0},
        {-5.374094f, -4.243109f, std::numbers::pi},
        {-4.256890f, 6.757952f, std::numbers::pi/2},
        {-4.256890f, -6.757952f, std::numbers::pi*3/2},
        {-5.833577f, 6.104867f, std::numbers::pi*3/4},
        {-5.833577f, -6.104868f, std::numbers::pi*5/4}
    }},

    // Started by each route (startMcl()), as MclMain.startTracking() was; RCL only does one-off resets
    .useMclTracking = false,
    .useRclTracking = false,
    // MclMain: the six-bar MclTracking.hpp's constants. Those not listed are FBLib's defaults, which
    // are the same values (FBLib's MCL was ported from it).
    .mclConfig = {
        .particleCount = 2048,               // PARTICLE_COUNT
        .resampleThreshold = 1024,           // PARTICLE_COUNT * 0.5
        .criticalResampleThreshold = 512,    // PARTICLE_COUNT * 0.25
        .nearCuts = {{
            {200, 24},   // FRONT: under 200 mm from an object smaller than 25 (the lift)
            {200, 400},  // BACK: under 200 mm (the claw)
        }},
        .highSensors = 0,  // every sensor sees the same field objects (see makeFieldMap())
    },
    // RclMain(&chassis, 1, false, 0.5, 4.0, 200.0, 6.0, 50): 1 Hz, no autoSync, minDelta 0.5,
    // maxDelta 4, maxSyncPerSec 6 (if RCL tracking is ever started); the RclSensors' 15 deg tolerance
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

// Chassis
inline FBLIB::Chassis chassis(drivetrain, // drivetrain settings
                        sensors, // odometry sensors
                        chassisConfig // PID, drive curve and tracking settings
);

// MCL and RCL are FBLib's, owned by the chassis: chassis.mcl() and chassis.rcl() take the place of
// MclMain and RclMain (util_funcs.hpp has the six-bar's calls on them)

enum MCL_Log_Format {DISABLED, SDCARD, SCREEN};
inline MCL_Log_Format mclLogType = SDCARD;
inline std::ofstream* mclLog = nullptr;
inline Timer mclLogTimer(100000000.0f);

// RCL obstacles (FBLib: added to chassis.rcl() by initLocalization())
inline Circle_Obstacle neutral_base1{0.0, 0.0, 4.0};
inline Circle_Obstacle neutral_base2{-47.0, 23.5, 4.0};
inline Circle_Obstacle neutral_base3{-23.5, 47.0, 4.0};
inline Circle_Obstacle neutral_base4{47.0, -23.5, 4.0};
inline Circle_Obstacle neutral_base5{23.5, -47.0, 4.0};

inline Circle_Obstacle alliance_base1{23.5, 47.0, 4.0};
inline Circle_Obstacle alliance_base2{47.0, 23.5, 4.0};
inline Circle_Obstacle alliance_base3{-23.5, -47.0, 4.0};
inline Circle_Obstacle alliance_base4{-47.0, -23.5, 4.0};

// Match loaders: 4" boxes on the left and right walls, same as match_loaders below.
// Radius leaves the same 1.5" margin past the flat sides as the base circles.
inline Circle_Obstacle match_loader1{68.5, 58.75, 3.5};    // top right
inline Circle_Obstacle match_loader2{-68.5, 58.75, 3.5};   // top left
inline Circle_Obstacle match_loader3{-68.5, -58.75, 3.5};  // bottom left
inline Circle_Obstacle match_loader4{68.5, -58.75, 3.5};   // bottom right

// (the six-bar's obstacles registered themselves when constructed; FBLib's RCL is given this list)
inline const std::array<const Circle_Obstacle*, 13> RCL_OBSTACLES = {
    &neutral_base1, &neutral_base2, &neutral_base3, &neutral_base4, &neutral_base5,
    &alliance_base1, &alliance_base2, &alliance_base3, &alliance_base4,
    &match_loader1, &match_loader2, &match_loader3, &match_loader4
};

inline std::vector<Line_> leftAutonObstacles = {
    {{-72.0, 72.0}, {30.0, -30.0}},
    {{30.0, 30.0}, {-72.0, -72.0}},
    {{30.0, -30.0}, {30.0, -72.0}},
    {{30.0, 30.0}, {30.0, 72.0}},
    {{-72.0, 72.0}, {30.0, 72.0}},
    {{-72.0, 72.0}, {-72.0, -72.0}},
    {{-72.0, -72.0}, {30.0, -72.0}}
};

inline std::vector<Line_> rightAutonObstacles = {
    {{-72.0, -72.0}, {30.0, 30.0}},
    {{30.0, 30.0}, {72.0, 30.0}},
    {{-72.0, 30.0}, {-30.0, 30.0}},
    {{-30.0, 30.0}, {72.0, -72.0}},
    {{-72.0, 30.0}, {-72.0, -72.0}},
    {{-72.0, -72.0}, {72.0, -72.0}},
    {{72.0, 30.0}, {72.0, -72.0}}
};

inline std::vector<Line_> soloAWPObstacles = {
    {{-72.0f, 72.0f}, {-72.0f, -72.0f}},
    {{-72.0f, -72.0f}, {72.0f, -72.0f}},
    {{72.0f, -72.0f}, {-72.0f, 72.0f}},
    {{-72.0f, 72.0f}, {-23.5f, 72.0f}},
    {{-23.5f, 72.0f}, {-23.5f, 23.5f}}
};


// Disable Line
// inline Line_Obstacle disableLine(-72.0, 72.0, 72.0, -72.0);

// ----------------------------------------------------------------------------
// MCL field map: the six-bar MclTracking.hpp's field elements, unchanged. FBLib's MCL is given them
// as a FieldMap (makeFieldMap(), set by initLocalization()); the walls (+-70.2") are built into it.
// ----------------------------------------------------------------------------

// Elements that come and go are FBLib field groups (MclTracking::setFieldGroup): the alliance bases
// only block the beams once scored (setAllianceBaseScored), pins and cups until taken
// (setPinAndCupDisability)
constexpr int ALLIANCE_BASE_GROUP = 0;  // + 0-3, in alliance_bases' order
constexpr int PIN_GROUP = 4;            // + 0-11, in pins_and_cups' order

// Field Elements
inline constexpr Line_ match_loaders[12] = {
    // Top Right
    {{70.5, 56.75}, {66.5, 56.75}},
    {{66.5, 56.75}, {66.5, 60.75}},
    {{66.5, 60.75}, {70.5, 60.75}},
    // Top Left
    {{-70.5, 56.75}, {-66.5, 56.75}},
    {{-66.5, 56.75}, {-66.5, 60.75}},
    {{-66.5, 60.75}, {-70.5, 60.75}},
    // Bottom Left
    {{-70.5, -56.75}, {-66.5, -56.75}},
    {{-66.5, -56.75}, {-66.5, -60.75}},
    {{-66.5, -60.75}, {-70.5, -60.75}},
    // Bottom Right
    {{70.5, -56.75}, {66.5, -56.75}},
    {{66.5, -56.75}, {66.5, -60.75}},
    {{66.5, -60.75}, {70.5, -60.75}}
};

// Cups and pins next to walls
inline constexpr Line_ cups_and_pins_next_to_walls[24] = {
    // Top Left
    {{-29.0f, 72.0f}, {-29.0f, 67.4f}},
    {{-29.0f, 67.4f}, {-18.0f, 67.4f}},
    {{-18.0f, 67.4f}, {-18.0f, 72.0f}},
    // Top Right
    {{29.0f, 72.0f}, {29.0f, 67.4f}},
    {{29.0f, 67.4f}, {18.0f, 67.4f}},
    {{18.0f, 67.4f}, {18.0f, 72.0f}},
    // Bottom Left
    {{-29.0f, -72.0f}, {-29.0f, -67.4f}},
    {{-29.0f, -67.4f}, {-18.0f, -67.4f}},
    {{-18.0f, -67.4f}, {-18.0f, -72.0f}},
    // Bottom Right
    {{29.0f, -72.0f}, {29.0f, -67.4f}},
    {{29.0f, -67.4f}, {18.0f, -67.4f}},
    {{18.0f, -67.4f}, {18.0f, -72.0f}},
    // Left Up
    {{-72.0f, 29.0f}, {-67.4f, 29.0f}},
    {{-67.4f, 29.0f}, {-67.4f, 18.0f}},
    {{-67.4f, 18.0f}, {-72.0f, 18.0f}},
    // Left Down
    {{-72.0f, -29.0f}, {-67.4f, -29.0f}},
    {{-67.4f, -29.0f}, {-67.4f, -18.0f}},
    {{-67.4f, -18.0f}, {-72.0f, -18.0f}},
    // Right Up
    {{72.0f, 29.0f}, {67.4f, 29.0f}},
    {{67.4f, 29.0f}, {67.4f, 18.0f}},
    {{67.4f, 18.0f}, {72.0f, 18.0f}},
    // Right Down
    {{72.0f, -29.0f}, {67.4f, -29.0f}},
    {{67.4f, -29.0f}, {67.4f, -18.0f}},
    {{67.4f, -18.0f}, {72.0f, -18.0f}}
};

// > 5 inch is high
inline constexpr Circle high_center_base = {0.0, 0.0, 1.5937075};
inline constexpr Line_ low_center_base[4] = {
    {{2.8056165, 2.8056165},{2.8056165, -2.8056165}},
    {{2.8056165, -2.8056165},{-2.8056165, -2.8056165}},
    {{-2.8056165, -2.8056165},{-2.8056165, 2.8056165}},
    {{-2.8056165, 2.8056165},{2.8056165, 2.8056165}}
};

// <= 5.8 inch is visible
inline constexpr Line_ neutral_bases[16] = {
    // LEFTMOST
    {{-44.5, 26.0},{-44.5, 21.0}},
    {{-44.5, 21.0},{-49.5, 21.0}},
    {{-49.5, 21.0},{-49.5, 26.0}},
    {{-49.5, 26.0},{-44.5, 26.0}},
    // UPMOST
    {{-21.0, 49.5},{-21.0, 44.5}},
    {{-21.0, 44.5},{-26.0, 44.5}},
    {{-26.0, 44.5},{-26.0, 49.5}},
    {{-26.0, 49.5},{-21.0, 49.5}},
    // RIGHTMOST
    {{44.5, -26.0},{44.5, -21.0}},
    {{44.5, -21.0},{49.5, -21.0}},
    {{49.5, -21.0},{49.5, -26.0}},
    {{49.5, -26.0},{44.5, -26.0}},
    // DOWNMOST
    {{21.0, -49.5},{21.0, -44.5}},
    {{21.0, -44.5},{26.0, -44.5}},
    {{26.0, -44.5},{26.0, -49.5}},
    {{26.0, -49.5},{21.0, -49.5}}
};

// <= 3.25 inch is visible
inline constexpr Line_ alliance_bases[16] = {
    // LEFTMOST
    {{-44.5, -26.0},{-44.5, -21.0}},
    {{-44.5, -21.0},{-49.5, -21.0}},
    {{-49.5, -21.0},{-49.5, -26.0}},
    {{-49.5, -26.0},{-44.5, -26.0}},
    // DOWNMOST
    {{-21.0, -49.5},{-21.0, -44.5}},
    {{-21.0, -44.5},{-26.0, -44.5}},
    {{-26.0, -44.5},{-26.0, -49.5}},
    {{-26.0, -49.5},{-21.0, -49.5}},
    // RIGHTMOST
    {{44.5, 26.0},{44.5, 21.0}},
    {{44.5, 21.0},{49.5, 21.0}},
    {{49.5, 21.0},{49.5, 26.0}},
    {{49.5, 26.0},{44.5, 26.0}},
    // UPMOST
    {{21.0, 49.5},{21.0, 44.5}},
    {{21.0, 44.5},{26.0, 44.5}},
    {{26.0, 44.5},{26.0, 49.5}},
    {{26.0, 49.5},{21.0, 49.5}}
};

inline constexpr Line_ pins_and_cups[24] = {
    // Top Left
    {{-49.5, 47.5}, {-45.5, 47.5}},
    {{-47.5, 49.5}, {-47.5, 45.5}},
    {{-25.5, 23.5}, {-21.5, 23.5}},
    {{-23.5, 25.5}, {-23.5, 21.5}},
    // Top Right
    {{49.5, 47.5}, {45.5, 47.5}},
    {{47.5, 49.5}, {47.5, 45.5}},
    {{25.5, 23.5}, {21.5, 23.5}},
    {{23.5, 25.5}, {23.5, 21.5}},
    // Bottom Left
    {{-49.5, -47.5}, {-45.5, -47.5}},
    {{-47.5, -49.5}, {-47.5, -45.5}},
    {{-25.5, -23.5}, {-21.5, -23.5}},
    {{-23.5, -25.5}, {-23.5, -21.5}},
    // Bottom Right
    {{49.5, -47.5}, {45.5, -47.5}},
    {{47.5, -49.5}, {47.5, -45.5}},
    {{25.5, -23.5}, {21.5, -23.5}},
    {{23.5, -25.5}, {23.5, -21.5}},
    // Middle
    {{-2.0, 23.5}, {2.0, 23.5}},
    {{0.0, 25.5}, {0.0, 21.5}},
    {{-2.0, -23.5}, {2.0, -23.5}},
    {{0.0, -25.5}, {0.0, -21.5}},
    {{21.5, 0.0}, {25.5, 0.0}},
    {{23.5, -2.0}, {23.5, 2.0}},
    {{-21.5, 0.0}, {-25.5, 0.0}},
    {{-23.5, -2.0}, {-23.5, 2.0}}
};

// The six-bar's per-sensor visibility (low_center_base_visible all false, neutral_base_visible and
// alliance_base_visible_if_scored all true) is the same for every sensor, so every sensor gets one
// set of objects. As in get_intersection_full(): a reading ends at the first object in the beam;
// only if there is none, at a match loader; only if there is none either, at a wall.
inline FBLIB::MclTracking::FieldMap makeFieldMap() {
    FBLIB::MclTracking::FieldMap map;
    // Objects (FBLib's first tier: highSensors = 0, so the low lists are every sensor's)
    map.lowCircles.push_back(high_center_base);  // the center base: its high post only
    for (const Line_& l : neutral_bases) map.lowLines.push_back(l);
    for (int i = 0; i < 16; i++) {  // only once scored
        Line_ l = alliance_bases[i];
        l.group = ALLIANCE_BASE_GROUP + i / 4;
        map.lowLines.push_back(l);
    }
    for (const Line_& l : cups_and_pins_next_to_walls) map.lowLines.push_back(l);
    for (int i = 0; i < 24; i++) {  // until taken
        Line_ l = pins_and_cups[i];
        l.group = PIN_GROUP + i / 2;
        map.lowLines.push_back(l);
    }
    // The match loaders (FBLib's second tier: only if no object is in the beam)
    for (const Line_& l : match_loaders) map.universalLines.push_back(l);
    return map;
}
inline const FBLIB::MclTracking::FieldMap fieldMap = makeFieldMap();
