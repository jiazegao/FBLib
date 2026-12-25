#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <queue>
#include <utility>
#include <vector>

#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/motor_group.hpp"
#include "pros/rtos.hpp"

#include "FBLib/Movement_Control/Motion.hpp"
#include "FBLib/Movement_Control/MoveToPoint.hpp"
#include "FBLib/Movement_Control/TurnToPoint.hpp"
#include "FBLib/Movement_Control/Arc.hpp"
#include "FBLib/Movement_Control/Boomerang.hpp"
#include "FBLib/Movement_Control/RAMSETE.hpp"
#include "FBLib/Movement_Control/PurePursuit.hpp"
#include "FBLib/Movement_Control/Planned.hpp"
#include "FBLib/Movement_Control/Velocity_Profiles.hpp"
#include "FBLib/Tracking/MCL_Tracking.hpp"
#include "FBLib/Tracking/Odom_Tracking.hpp"
#include "FBLib/Tracking/RCL_Tracking.hpp"
#include "FBLib/Util/pid.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// Drivetrain — hardware abstraction for the drive base
// ============================================================================

class Drivetrain {
public:
    Drivetrain(pros::MotorGroup* leftMotors, pros::MotorGroup* rightMotors,
               float trackWidth, float wheelDiameter, float rpm = 450.0f,
               float horizontalDrift = 2.0f);

    pros::MotorGroup* leftMotors{nullptr};
    pros::MotorGroup* rightMotors{nullptr};
    float trackWidth;         // inches, distance between left and right wheels
    float wheelDiameter;      // inches
    float rpm;                // wheel RPM at full voltage (after external gearing)
    float horizontalDrift;    // LemLib's drift factor: no effect. How fast a bend is taken
                              // is ChassisConfig::maxLateralAccel's

    // Set motor voltages (-127 to 127)
    void setLeftVoltage(float voltage);
    void setRightVoltage(float voltage);
    void setVoltage(float left, float right);

    // Stop using the brake mode (setBrakeMode). A voltage command never
    // applies it: PROS documents that move_voltage() "will not respect brake
    // modes", so 0 V leaves a HOLD drive free to roll.
    void brake();
    void brakeLeft();
    void brakeRight();

    // Brake modes (applied to every motor in both groups)
    void setBrakeMode(pros::motor_brake_mode_e mode);

    // Wheel rotation (degrees) averaged over every connected drive motor.
    // Each motor's encoder is converted on its own, so a drive can mix
    // motors: a 5.5 W motor always turns at 200 rpm and an 11 W one at its
    // cartridge's rpm, each geared to `rpm` at the wheel (e.g. 600 → 450 is
    // 0.75 wheel turns per motor turn, 200 → 450 is 2.25).
    float averageWheelDeg() const;

    // Rated power of the drive motors: 11 W each, 5.5 W for the 5.5 W ones.
    // R11 of the 2026-27 game manual caps a drivetrain at 55 W.
    float motorWatts() const;

    // Top linear speed at full voltage, inches/second (rpm/60 · π · diameter).
    float maxSpeedInPerSec() const;

    // How fast each side's wheels go, inches/second forwards, from the drive
    // motors' own speeds: their mean, each converted by its own gearing as in
    // averageWheelDeg(). NaN when none of a side's motors answers.
    float leftWheelSpeed() const;
    float rightWheelSpeed() const;
};

// ============================================================================
// DriveCurve — joystick input curve for driver control
// ============================================================================

// Same formula and parameters as LemLib's ExpoDriveCurve.
struct DriveCurve {
    float deadband{15.0f};      // ignore inputs at or below this
    float minOutput{20.0f};     // output just past the deadband
    float curve{1.0f};          // 1.0 = linear; above 1, gentler near the centre
                                // (1.05 already halves the output at half stick)

    float apply(float input) const;
};

// ============================================================================
// ExitConditions — when a motion that isn't chained has finished
// ============================================================================
//
// "Stopped" means slower than stopSpeed AND stopTurnSpeed, measured as the
// travel over speedWindowMs, never from a single 10 ms tick (one encoder
// count per tick is already a few inches per second). A motion ends:
//   Settled  within its tolerance and stopped for settleMs;
//   Stopped  within nearFactor x its tolerance, stopped and no longer getting
//            closer for nearMs (it came to rest short; its error says how far).
// Chained motions (minSpeed > 0 or earlyExitRange > 0) skip these and end as
// soon as they reach or pass the target, or come that near it. Timeouts, the stall exit
// (ChassisConfig::stallTimeoutMs) and cancelMotion() end any motion.
// ============================================================================

struct ExitConditions {
    float settleMs{60.0f};         // in tolerance and stopped this long: Settled
    float nearFactor{3.0f};        // "near" = within this many tolerances
    float nearMs{200.0f};          // near, stopped and not closing in this long: Stopped.
                                   // Raise it if kI needs time to push the last inch.
    float stopSpeed{8.0f};         // inches/second
    float stopTurnSpeed{13.0f};    // degrees/second
    float speedWindowMs{30.0f};    // speeds are travel over this window (10-600 ms)
};

// ============================================================================
// ChassisConfig — all configuration needed to construct a Chassis
// ============================================================================

struct ChassisConfig {
    // ========================================================================
    // PID gains — defaults derived for a typical 6-motor blue (450 RPM) drive
    // with 3.25" wheels. Error/output units (see PID::update):
    //   Lateral:  error inches,  derivative per-second, output ±127
    //   Angular:  error RADIANS, derivative per-second, output ±127
    //
    // Lateral kP=10 → output saturates beyond 12.7" error (proportional
    // braking over the final foot). kD=0.3 → ~-18 damping at a 60 in/s
    // approach. Angular kP=100 → saturates beyond ~73° error while a 10°
    // trim still gets ~17 output (enough to move against friction);
    // kD=5 ≈ LemLib's default angular damping converted to rad/sec units.
    //
    // Tune on your robot: raise kP until the motion overshoots/oscillates,
    // then raise kD until the overshoot disappears. Tune angular first
    // (moveToPoint uses both). A motion only settles once the robot is at
    // rest inside its tolerance, so kP must also push the last degrees
    // against friction: if turns end Stopped a few degrees off, raise it.
    // Leave kI=0 unless a steady-state error persists — then start kI at
    // ~kP/10 with an integral zone (PIDOptions) of a few inches or degrees.
    // ========================================================================
    PIDGains lateralGains{10.0f, 0.0f, 0.3f};
    PIDGains angularGains{100.0f, 0.0f, 5.0f};

    // Integral zone and limit, sign-flip reset, derivative smoothing
    // (PIDOptions). Zones and limits use the same units as the errors.
    PIDOptions lateralOptions;
    PIDOptions angularOptions;

    // Deprecated, kept for one release: a windup range is
    // PIDOptions::integralLimit and a flip reset PIDOptions::signFlipReset.
    // Applied on top of the options above.
    float lateralWindupRange{0.0f};
    bool lateralFlipReset{false};
    float angularWindupRange{0.0f};
    bool angularFlipReset{false};

    // Drive curves (driver control)
    DriveCurve throttleCurve;
    DriveCurve steerCurve;

    // Distance sensors for MCL/RCL tracking
    // Size controlled by MAX_DISTANCE_SENSORS in Util.hpp
    std::array<pros::Distance*, MAX_DISTANCE_SENSORS> distanceSensors{};

    // Sensor mount offsets (robot-frame: x=forward, y=left, theta=pointing angle)
    // Index corresponds to distanceSensors index. Leave zero for unused sensors.
    std::array<Pose, MAX_DISTANCE_SENSORS> sensorMounts{};

    // Per-sensor distance corrections, used by MCL and RCL (see
    // SensorCalibration; the default is no correction)
    std::array<SensorCalibration, MAX_DISTANCE_SENSORS> sensorCalibration{};

    // Tracking
    bool useMclTracking{false};
    bool useRclTracking{false};
    MclTracking::Config mclConfig;
    RclTracking::Config rclConfig;

    // When a motion has settled (see ExitConditions)
    ExitConditions exits;

    // End a motion whose remaining wheel travel has not shrunk for this long
    // (robot pinned, or stuck far from its target). Without it a motion with
    // no timeout can block the autonomous routine forever. 0 disables it.
    float stallTimeoutMs{1000.0f};

    // How hard the robot may go round a bend, in/s² sideways (speed² x
    // curvature): what its wheels hold it with. The motions that curve slow
    // down for a bend by it, unless one is given a maxLateralAccel of its own.
    // It depends on the wheels. Sliding outwards starts somewhere from 10 to
    // 30 on omni wheels alone, and from about 70 with a pair of traction
    // wheels in the middle. 0 = no limit: a robot that slides then ends beside
    // its target, and odometry without a sideways tracking wheel doesn't know.
    // The planned motions, which can't plan without one, take 20 for 0.
    float maxLateralAccel{0.0f};

    // How the drive answers voltage, for the planned motions (movePlanned...)
    DriveModel driveModel{};

    // How fast a motion's forward command may grow, in motor units a second
    // (600 reaches full power in a fifth of a second; LemLib's slew, which is
    // per 10 ms, times 100): for a robot whose wheels spin or that tips back
    // as it sets off. It may fall as fast as the motion says. 0 = no limit.
    // For moveDistance, moveToPoint, moveArc and moveBoomerang, each with a
    // slew of its own; the paths and the planned motions have a maxAccel.
    float slew{0.0f};
};

// ============================================================================
// Chassis — top-level robot abstraction
// ============================================================================
//
// Coordinates the drivetrain, localization and motions. The motion math
// lives in Movement_Control/ (one Motion subclass per movement type); Chassis
// only builds the Motion, queues it, runs it on its motion task every 10 ms,
// applies the output to the motors (or to the dry-run simulation) and ends it
// once it has settled (ExitConditions), or on timeout, stall or cancellation.
//
// Example:
//   Drivetrain dt(&leftMotors, &rightMotors, 10.4f, 3.25f);
//   OdomSensors sensors = { ... };
//   Chassis chassis(dt, sensors, config);
//   chassis.calibrate();
//   chassis.setPose({0, 0, 0});
//   MotionResult r = chassis.moveToPoint(24, 0, 2000);  // blocking, 2s timeout
//   chassis.moveToPoint(48, 24, 0, {}, true);           // async, no timeout
// ============================================================================

class Chassis {
public:
    // ========================================================================
    // Construction
    // ========================================================================

    /// In the vexsim simulator, a run's settings take the place of `config`'s
    /// values (see Simulator.hpp); on the robot it is used as it is.
    Chassis(Drivetrain& drivetrain, const OdomSensors& sensors,
            const ChassisConfig& config = {});

    ~Chassis();

    // ========================================================================
    // Calibration & Pose
    // ========================================================================

    /// Calibrate IMU (robot must be stationary for ~2 seconds)
    void calibrate();

    /// Set the robot's field pose
    void setPose(const Pose& pose);

    /// Set position only (heading unchanged)
    void setPosition(float x, float y);

    /// Set heading only (position unchanged)
    /// @param thetaDeg  heading in VEX degrees (0–360, clockwise positive)
    void setHeading(float thetaDeg);

    /// Get the current estimated pose (the simulated pose while previewing)
    Pose getPose() const;

    // ========================================================================
    // Driver Control
    // ========================================================================

    /// Tank drive: left and right joystick values (-127 to 127)
    void tank(float left, float right);

    /// Arcade drive: throttle and steer (-127 to 127)
    void arcade(float throttle, float steer);

    /// Curvature drive: like arcade but with better turn handling
    void curvature(float throttle, float steer);

    // ========================================================================
    // Autonomous Movement (blocking by default, async overload available)
    // ========================================================================
    //
    // All heading values are in VEX degrees (0–360, clockwise positive).
    // timeout in milliseconds — 0 = no timeout.
    // A blocking call returns how the motion went; an async call returns at
    // once with exit == MotionExit::Pending (see lastResult()).
    // ========================================================================

    /// Drive a specific distance forward/backward
    MotionResult moveDistance(float target, float timeout = 0, const MoveDistanceParams& params = {}, bool async = false);

    /// Drive to a field coordinate
    MotionResult moveToPoint(float x, float y, float timeout = 0, const MoveToPointParams& params = {}, bool async = false);

    /// Turn to an absolute heading (VEX degrees, 0–360 clockwise)
    MotionResult turnToHeading(float thetaDeg, float timeout = 0, const TurntoHeadingParams& params = {}, bool async = false);

    /// Turn to face a field coordinate
    MotionResult turnToPoint(float x, float y, float timeout = 0, const TurnToPointParams& params = {}, bool async = false);

    /// Drive an arc to a target point with a given radius
    /// (positive = counter-clockwise, negative = clockwise), to end facing
    /// the way the arc does there
    MotionResult moveArc(float x, float y, float radius, float timeout = 0, const ArcParams& params = {}, bool async = false);

    /// Boomerang: curved approach to a pose
    /// @param thetaDeg  final heading in VEX degrees (0–360, clockwise positive)
    MotionResult moveBoomerang(float x, float y, float thetaDeg, float timeout = 0, const BoomerangParams& params = {}, bool async = false);

    /// Follow a path of poses using RAMSETE
    MotionResult moveRAMSETE(const std::vector<Pose>& path, float timeout = 0, const RAMSETEParams& params = {}, bool async = false);

    /// Drive through `points` (their x and y) along a smooth path, using
    /// RAMSETE. The path is made when the motion starts, from where the robot
    /// is then and the way it faces (pathThrough(), RAMSETE.hpp): after a
    /// motion that left it an inch off, it starts where the robot is, and
    /// there is no list of poses to keep in step with the motions before it.
    ///   chassis.moveThrough({{40, 29}, {38, 38}}, 2500, {.bBar = 4});
    ///   chassis.moveThrough({{24, 60}, {48, 48}}, 3000, {}, {.endHeading = 180});
    MotionResult moveThrough(const std::vector<Pose>& points, float timeout = 0, const RAMSETEParams& params = {},
                             const PathParams& path = {}, bool async = false);

    /// Swing turn using one side of the drive
    /// @param thetaDeg  target heading in VEX degrees (0–360, clockwise positive)
    MotionResult swingToHeading(float thetaDeg, SwingSide side, float timeout = 0, const SwingParams& params = {}, bool async = false);

    /// Swing turn using one side of the drive, until the robot faces a field
    /// coordinate (from where the swing takes it; offset 180 = its back to it)
    MotionResult swingToPoint(float x, float y, SwingSide side, float timeout = 0, const TurnToPointParams& params = {}, bool async = false);

    /// Drive through `points` (their x and y) along a smooth path with pure
    /// pursuit: the robot steers at a point of the path a little ahead of it.
    /// Simple, with one number to tune (lookahead), and it cuts corners.
    MotionResult movePurePursuit(const std::vector<Pose>& points, float timeout = 0, const PurePursuitParams& params = {},
                                 const PathParams& path = {}, bool async = false);

    // Planned motions (Planned.hpp): the whole motion is planned as it starts,
    // where the robot is to be and how fast at each moment, within what its
    // motors and its wheels' grip allow, and a regulator holds the robot to
    // the plan. They take speeds in inches/second, and ChassisConfig's
    // driveModel and maxLateralAccel say what the robot can do.

    /// Along a smooth path through `points` (their x and y)
    MotionResult movePlanned(const std::vector<Pose>& points, float timeout = 0, const PlanParams& params = {},
                             const PathParams& path = {}, bool async = false);

    /// An arc of `radius` inches from where the robot is, turning it
    /// `degrees` (clockwise positive)
    MotionResult movePlannedArc(float radius, float degrees, float timeout = 0, const PlanParams& params = {}, bool async = false);

    /// Straight ahead (negative = back), along the heading it starts with
    MotionResult movePlannedDistance(float target, float timeout = 0, const PlanParams& params = {}, bool async = false);

    /// Come to rest on a point close by: put right what a motion before left
    MotionResult settleAt(float x, float y, float timeout = 0, const SettleParams& params = {}, bool async = false);

    /// Run any Motion (e.g. your own subclass) with the same queueing,
    /// exits, timeout, stall and cancellation handling as the built-in movements.
    MotionResult runMotion(std::unique_ptr<Motion> motion, float timeout = 0, bool async = false);

    // ========================================================================
    // Motion Status
    // ========================================================================

    /// True when no movement is queued or running. Movements simulated by a
    /// preview in another task don't count; inside a previewing task only its
    /// own simulated movements count.
    bool isSettled() const;

    /// Cancel the current async movement
    void cancelMotion();

    /// Block until isSettled()
    void waitUntilSettled();

    /// Wait until the robot has driven at least `dist` inches from here,
    /// measured along its way, bends included (returns early if the motion
    /// ends first)
    void waitUntilDist(float dist);

    /// Wait until the robot has turned at least `degrees` from here, either
    /// way (returns early if the motion ends first)
    void waitUntilTurned(float degrees);

    /// How the most recently finished motion went (exit == Pending if none
    /// has finished yet). Inside a previewing task: its simulated motions.
    MotionResult lastResult() const;

    /// The last (up to) 16 finished motions, oldest first; same split as
    /// lastResult(). Print them after a run to see where a routine loses time
    /// or accuracy.
    std::vector<MotionResult> recentResults() const;

    /// The id of the motion issued most recently, by any task, previews
    /// included (0: none yet). Ids count up in the order motions are issued
    /// (MotionResult::id), so the ids after one reading and up to the next
    /// are the motions issued in between: what one part of a routine started.
    std::uint32_t lastMotionId() const;

    // ========================================================================
    // Finishing autonomous off the field perimeter
    // ========================================================================
    // The autonomous win point needs both robots off the field perimeter
    // when autonomous ends (SC8 in the 2026-27 manual, v2.2).

    /// Start the autonomous clock: call first thing in autonomous(). Also
    /// disarms a finishOffWallAt() left from a previous run.
    void startAutonClock();

    /// Milliseconds since startAutonClock() (0 before it)
    uint32_t autonElapsedMs() const;

    /// Drive straight away from the nearest wall until the robot's centre is
    /// `distance` inches farther from it: forward or backward, whichever
    /// leaves it (in a corner, both walls), with more travel when the robot
    /// meets the wall at an angle. Uses odometry. Can't help a robot lying
    /// along a wall: it can only drive along it.
    MotionResult backOffFromWall(float distance = 2.0f, float timeout = 1000.0f);

    /// For a route that may run long: at `atMs` on the autonomous clock, if
    /// the robot's centre is within `onlyWithin` inches of a wall (so it may
    /// be touching it), refuse new motions for `refuseMs` (until autonomous
    /// is surely over), stop the running one, and backOffFromWall(distance).
    /// Farther from the walls it does nothing. Arm it after startAutonClock();
    /// finishing earlier is still the route's own job.
    void finishOffWallAt(uint32_t atMs, float distance = 2.0f, float onlyWithin = 10.0f,
                         uint32_t refuseMs = 3000);
    void disarmFinish();

    // ========================================================================
    // Tracking Access (advanced use)
    // ========================================================================

    OdomTracking& odom();
    RclTracking& rcl();
    MclTracking& mcl();

    /// Start/stop all tracking systems
    void startTracking();
    void stopTracking();

    /// Correct one coordinate from distance sensor `slot`, pointed square at
    /// a wall: X from an east/west wall, Y from a north/south one (e.g. at
    /// the start of a route). Averages its readings over `averageMs`
    /// (blocking; keep the robot still), or with 0 uses its current reading.
    /// Sets the pose with setPosition(), so MCL and RCL follow. Returns the
    /// axis and its new value, or CoordType::INVALID (changing nothing)
    /// without a usable reading. Does nothing in a preview.
    std::pair<CoordType, float> resetFromSensor(int slot, uint32_t averageMs = 0);

    // ========================================================================
    // Tuning
    // ========================================================================

    /// New gains take effect from the next motion that starts.
    void setLateralGains(const PIDGains& gains);
    void setAngularGains(const PIDGains& gains);
    /// Likewise for the exit conditions.
    void setExitConditions(const ExitConditions& exits);
    ExitConditions exitConditions() const;
    /// Likewise for how hard the robot may go round a bend (ChassisConfig).
    void setMaxLateralAccel(float inchesPerSec2);
    float maxLateralAccel() const;
    void setThrottleCurve(const DriveCurve& curve);
    void setSteerCurve(const DriveCurve& curve);

    /// Set brake mode for all drive motors
    void setBrakeMode(pros::motor_brake_mode_e mode);

    /// Set/replace distance sensors for MCL/RCL tracking
    void setDistanceSensors(const std::array<pros::Distance*, MAX_DISTANCE_SENSORS>& sensors);

    // ========================================================================
    // Dry-run mode (for Auton Selector path preview)
    // ========================================================================
    //
    // Dry-run is scoped to the task that enables it: movement commands issued
    // from THAT task are simulated and recorded instead of driving the motors,
    // and setPose()/getPose() act on the simulated pose. Every other task
    // (autonomous, driver control) keeps controlling the real robot.

    /// Enable dry-run mode for the calling task (FBLIB::wait() then skips
    /// its pauses in that task)
    void setDryRun(bool enabled);
    /// True when the calling task is in dry-run mode
    bool isDryRun() const;

    /// Get the recorded path from the last dry run
    /// (read it after the previewed motions have finished)
    const std::vector<Pose>& dryRunPath() const;

    /// Reset the dry-run path recording
    void resetDryRunPath();

private:
    /// The public constructor's work, with the config as it will be used
    struct Configured {};
    Chassis(Drivetrain& drivetrain, const OdomSensors& sensors, const ChassisConfig& config, Configured);

    // ========================================================================
    // Motion task
    // ========================================================================

    struct MotionRequest {
        uint32_t seq{0};             // sequence id for blocking-completion wait
        uint32_t generation{0};      // cancelMotion() generation it was issued in
        bool dryRun{false};          // simulate instead of driving the motors
        float timeout{0};            // milliseconds, 0 = no timeout
        std::unique_ptr<Motion> motion;
    };

    /// Queue a motion for the motion task. When async is false, blocks until
    /// THIS motion completes. All motions run on the one motion task, so the
    /// motors, PIDs and dry-run simulation are only touched by one thread.
    MotionResult enqueueMotion(std::unique_ptr<Motion> motion, float timeout, bool async,
                               bool evenIfRefusing = false);
    /// backOffFromWall()'s motion, from the current pose
    std::unique_ptr<Motion> backOffMotion(float distance);
    /// The robot centre's distance to the nearest wall (by odometry)
    float wallClearance() const;
    void runFinishTask();
    void runMotionTask();
    MotionResult executeMotion(MotionRequest& req);
    /// A real motion is waiting to run next (and hasn't been cancelled)
    bool nextMotionQueued();
    /// Keep a side of the drive still, held whatever its brake mode, until
    /// releaseSides() gives its motors their own modes back
    void holdSide(bool left);
    void releaseSides();
    void ensureMotionTask();

    /// The last RESULT_LOG_SIZE results, by id (one log for the real robot,
    /// one for previews). Guarded by mResultsMutex.
    static constexpr std::uint32_t RESULT_LOG_SIZE = 16;
    struct ResultLog {
        std::array<MotionResult, RESULT_LOG_SIZE> entries{};
        std::uint32_t count{0};  // results ever added
        void add(const MotionResult& result);
        const MotionResult* find(std::uint32_t id) const;
    };
    void recordResult(const MotionResult& result, bool dryRun);

    /// Background odometry task body — the SOLE caller of mOdom.update().
    /// Runs at 100 Hz for the lifetime of the Chassis so the pose is always
    /// fresh (during driver control, autonomous, and between motions alike).
    void runOdomTask();

    /// Wait for a self-exiting task to finish, then delete it. Falls back to
    /// remove() after timeoutMs. Never hard-kills a task that might still be
    /// inside a critical section unless the timeout expires.
    static void joinTask(pros::Task*& task, uint32_t timeoutMs);

    // ========================================================================
    // Dry-run helpers
    // ========================================================================

    /// True when the calling task enabled dry-run mode.
    bool previewing() const;
    Pose simulatedPose() const;
    /// Integrate drive commands into the simulated pose (ideal tank drive).
    void stepSimulation(float left, float right, float dt);
    /// How far the robot has driven and turned so far (inches; radians,
    /// counter-clockwise positive), the simulated one while previewing
    float travelled() const;
    float turned() const;

    // ========================================================================
    // Members
    // ========================================================================

    Drivetrain& mDrivetrain;
    ChassisConfig mConfig;

    // Tracking
    OdomTracking mOdom;
    RclTracking mRcl;
    MclTracking mMcl;

    // PID controllers — used only by the motion task. Gains set by the user
    // are staged here and applied when the next motion starts.
    PID mLateralPID;
    PID mAngularPID;
    mutable pros::Mutex mGainsMutex;   // also guards mExits
    PIDGains mLateralGains;
    PIDGains mAngularGains;
    ExitConditions mExits;
    float mMaxLateralAccel{0.0f};
    SlideEstimate mSlides;             // (these two are the motion task's alone)
    float mAhead{0.0f};                // MotionContext::ahead, kept from motion to motion

    // The brake modes of the motors of a side that is held (holdSide())
    pros::Mutex mHoldMutex;
    std::vector<pros::MotorBrake> mHeldLeft;
    std::vector<pros::MotorBrake> mHeldRight;

    // Results of finished motions
    mutable pros::Mutex mResultsMutex;
    ResultLog mResults;          // real robot
    ResultLog mDryRunResults;    // previews

    // Motion state
    std::atomic<bool> mTaskShouldStop{false};
    std::atomic<uint32_t> mCancelGeneration{0};  // bumped by cancelMotion()
    std::atomic<uint32_t> mMotionSeqCounter{0};  // last seq assigned at enqueue
    std::atomic<uint32_t> mCompletedSeq{0};      // last seq the task finished
    std::atomic<int> mPendingRealMotions{0};     // queued or running, not simulated
    std::atomic<uint32_t> mLastDryRunSeq{0};     // seq of the newest simulated motion
    std::queue<MotionRequest> mMotionQueue;
    pros::Mutex mQueueMutex;
    pros::Task* mMotionTask{nullptr};

    // Background odometry task — sole caller of mOdom.update()
    std::atomic<bool> mOdomTaskShouldStop{false};
    pros::Task* mOdomTask{nullptr};

    // The autonomous clock and finishOffWallAt()
    std::atomic<uint32_t> mAutonStartMs{0};
    std::atomic<bool> mAutonClockStarted{false};
    std::atomic<uint32_t> mRefuseUntilMs{0};    // motions issued before then are refused (0: none)
    std::atomic<bool> mFinishArmed{false};
    std::atomic<uint32_t> mFinishAtMs{0};
    std::atomic<float> mFinishDistance{2.0f};
    std::atomic<float> mFinishOnlyWithin{10.0f};
    std::atomic<uint32_t> mFinishRefuseMs{3000};
    std::atomic<bool> mFinishTaskShouldStop{false};
    pros::Task* mFinishTask{nullptr};

    // Drive curves
    DriveCurve mThrottleCurve;
    DriveCurve mSteerCurve;

    // Dry-run mode
    std::atomic<pros::task_t> mDryRunTask{nullptr};  // task previewing, or nullptr
    mutable pros::Mutex mDryRunMutex;                // guards the rest
    std::vector<Pose> mDryRunPath;
    Pose mDryRunPose;  // synthetic pose for dry-run simulation
    float mDryRunLeft{0.0f};       // its wheels' speeds, inches/second
    float mDryRunRight{0.0f};
    float mDryRunTravelled{0.0f};  // inches driven, and radians turned
    float mDryRunTurned{0.0f};
};

}  // namespace FBLIB
