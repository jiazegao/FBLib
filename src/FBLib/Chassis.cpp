#include "FBLib/Chassis.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>

#include "FBLib/Auton_Selector/Routines.hpp"
#include "FBLib/Simulator.hpp"
#include "pros/motors.hpp"

namespace FBLIB {

// ============================================================================
// Drivetrain
// ============================================================================

Drivetrain::Drivetrain(pros::MotorGroup* leftMotors, pros::MotorGroup* rightMotors,
                       float trackWidth, float wheelDiameter, float rpm,
                       float horizontalDrift)
    : leftMotors(leftMotors),
      rightMotors(rightMotors),
      trackWidth(trackWidth),
      wheelDiameter(wheelDiameter),
      rpm(rpm),
      horizontalDrift(horizontalDrift) {
    // Odometry's motor-encoder fallback assumes positions are in DEGREES.
    // Enforce it — a user who set rotations/counts elsewhere would silently
    // corrupt distance measurements by a factor of 360.
    if (leftMotors != nullptr) {
        leftMotors->set_encoder_units_all(pros::E_MOTOR_ENCODER_DEGREES);
    }
    if (rightMotors != nullptr) {
        rightMotors->set_encoder_units_all(pros::E_MOTOR_ENCODER_DEGREES);
    }
}

void Drivetrain::setLeftVoltage(float voltage) {
    if (leftMotors != nullptr) {
        leftMotors->move_voltage(static_cast<int32_t>(voltage * 94.488f));  // mV * 127 → 12000mV
    }
}

void Drivetrain::setRightVoltage(float voltage) {
    if (rightMotors != nullptr) {
        rightMotors->move_voltage(static_cast<int32_t>(voltage * 94.488f));
    }
}

void Drivetrain::setVoltage(float left, float right) {
    setLeftVoltage(left);
    setRightVoltage(right);
}

void Drivetrain::brake() {
    brakeLeft();
    brakeRight();
}

void Drivetrain::brakeLeft() {
    if (leftMotors != nullptr) leftMotors->brake();
}

void Drivetrain::brakeRight() {
    if (rightMotors != nullptr) rightMotors->brake();
}

void Drivetrain::setBrakeMode(pros::motor_brake_mode_e mode) {
    // set_brake_mode() on a MotorGroup only changes ONE motor (index 0);
    // the _all variant is needed to reach every motor in the group.
    if (leftMotors != nullptr) leftMotors->set_brake_mode_all(mode);
    if (rightMotors != nullptr) rightMotors->set_brake_mode_all(mode);
}

namespace {

/// A motor's top speed (rpm): 5.5 W motors are fixed at 200, 11 W ones run at
/// their cartridge's. 0 if the motor isn't answering (unplugged, booting).
float motorRpm(pros::MotorType type, pros::MotorGears gears) {
    if (type == pros::MotorType::exp) return 200.0f;
    if (type != pros::MotorType::v5) return 0.0f;
    switch (gears) {
        case pros::MotorGears::red:   return 100.0f;
        case pros::MotorGears::green: return 200.0f;
        case pros::MotorGears::blue:  return 600.0f;
        default:                      return 0.0f;
    }
}

}  // namespace

float Drivetrain::averageWheelDeg() const {
    // A disconnected motor reports PROS_ERR (INT32_MAX ≈ 2.1e9 "degrees").
    // One bad reading would catapult the average — and odometry with it —
    // thousands of miles. Skip error readings; average the healthy motors.
    double sum = 0.0;
    int count = 0;
    for (pros::MotorGroup* side : {leftMotors, rightMotors}) {
        if (side == nullptr) continue;
        const std::vector<double> positions = side->get_position_all();
        const std::vector<pros::MotorType> types = side->get_type_all();
        const std::vector<pros::MotorGears> gears = side->get_gearing_all();
        for (std::size_t i = 0; i < positions.size() && i < types.size() && i < gears.size(); i++) {
            const double pos = positions[i];
            if (!std::isfinite(pos) || std::fabs(pos) >= 2147483647.0) continue;
            const float free = motorRpm(types[i], gears[i]);
            if (free <= 0.0f) continue;
            sum += pos * rpm / free;  // motor degrees → wheel degrees
            count++;
        }
    }
    return (count > 0) ? static_cast<float>(sum / count) : 0.0f;
}

namespace {

/// A side's wheel speed from its motors' (inches/second): their mean, those
/// that don't answer left out
float sideWheelSpeed(const pros::MotorGroup* side, float rpm, float wheelDiameter) {
    if (side == nullptr) return std::numeric_limits<float>::quiet_NaN();
    double sum = 0.0;
    int count = 0;
    // One motor at a time: this runs every tick, and the calls for all of them make a vector each
    for (std::uint8_t i = 0; i < static_cast<std::uint8_t>(std::max<int>(side->size(), 0)); i++) {
        const double speed = side->get_actual_velocity(i);
        const float free = motorRpm(side->get_type(i), side->get_gearing(i));
        if (free <= 0.0f || !std::isfinite(speed)) continue;  // (PROS_ERR_F is an infinity)
        sum += speed * rpm / free;
        count++;
    }
    if (count == 0) return std::numeric_limits<float>::quiet_NaN();
    return static_cast<float>(sum / count / 60.0) * PI * wheelDiameter;
}

}  // namespace

float Drivetrain::leftWheelSpeed() const {
    return sideWheelSpeed(leftMotors, rpm, wheelDiameter);
}

float Drivetrain::rightWheelSpeed() const {
    return sideWheelSpeed(rightMotors, rpm, wheelDiameter);
}

float Drivetrain::motorWatts() const {
    float watts = 0.0f;
    for (pros::MotorGroup* side : {leftMotors, rightMotors}) {
        if (side == nullptr) continue;
        for (pros::MotorType type : side->get_type_all()) {
            watts += (type == pros::MotorType::exp) ? 5.5f : 11.0f;
        }
    }
    return watts;
}

float Drivetrain::maxSpeedInPerSec() const {
    return rpm / 60.0f * wheelDiameter * PI;
}

// ============================================================================
// DriveCurve
// ============================================================================

float DriveCurve::apply(float input) const {
    // LemLib's ExpoDriveCurve, term for term, so curve values tuned in a
    // LemLib project feel the same here (https://www.desmos.com/calculator/umicbymbnl).
    if (std::fabs(input) <= deadband) return 0.0f;
    const float sign = (input > 0.0f) ? 1.0f : -1.0f;
    const float gain = (curve > 0.0f) ? curve : 1.0f;
    const float g = std::fabs(input) - deadband;      // input past the deadband
    const float g127 = 127.0f - deadband;             // ...at full stick
    if (g127 <= 0.0f) return sign * 127.0f;
    const float i = std::pow(gain, g - 127.0f) * g;
    const float i127 = std::pow(gain, g127 - 127.0f) * g127;
    return sign * ((127.0f - minOutput) * i / i127 + minOutput);
}

// ============================================================================
// Chassis
// ============================================================================

namespace {
constexpr uint32_t MOTION_PERIOD_MS = 10;
constexpr float MOTION_PERIOD_S = MOTION_PERIOD_MS / 1000.0f;
constexpr int DRYRUN_MAX_ITERS = 60000;       // 10 simulated minutes per motion
constexpr float STALL_PROGRESS_EPS = 0.05f;   // inches of wheel travel that count as progress

/// The robot's recent poses, so speeds are measured as travel over a time
/// window. A single 10 ms tick is too coarse: one encoder count per tick is
/// already a few inches per second on a typical drive.
class PoseWindow {
public:
    void add(float timeMs, const Pose& pose) {
        mTimes[mNext] = timeMs;
        mPoses[mNext] = pose;
        mNext = (mNext + 1) % SIZE;
        if (mCount < SIZE) mCount++;
    }

    /// Speeds over the most recent span of at least windowMs; false until
    /// that much history exists.
    /// The turning is signed: radians/second, counter-clockwise positive.
    bool speeds(float windowMs, float& linearInPerSec, float& turnRadPerSec) const {
        const int newest = (mNext + SIZE - 1) % SIZE;
        for (int back = 1; back < mCount; back++) {
            const int i = (newest + SIZE - back) % SIZE;
            const float spanMs = mTimes[newest] - mTimes[i];
            if (spanMs >= windowMs) {
                const float seconds = spanMs / 1000.0f;
                linearInPerSec = distance(mPoses[i].x, mPoses[i].y, mPoses[newest].x, mPoses[newest].y) / seconds;
                turnRadPerSec = angleDiffRad(mPoses[i].theta, mPoses[newest].theta) / seconds;
                return true;
            }
        }
        return false;
    }

    static constexpr float MAX_WINDOW_MS = 600.0f;  // what SIZE ticks of history cover

private:
    static constexpr int SIZE = 64;
    std::array<float, SIZE> mTimes{};
    std::array<Pose, SIZE> mPoses{};
    int mNext{0};
    int mCount{0};
};
}  // namespace

namespace {
/// Fold the deprecated windup-range / flip-reset settings into PIDOptions.
PIDOptions withLegacyOptions(PIDOptions options, float windupRange, bool flipReset) {
    if (windupRange > 0.0f && options.integralLimit <= 0.0f) options.integralLimit = windupRange;
    if (flipReset) options.signFlipReset = true;
    return options;
}
}  // namespace

Chassis::Chassis(Drivetrain& drivetrain, const OdomSensors& sensors, const ChassisConfig& config)
    : Chassis(drivetrain, sensors, simulator::configured(config), Configured{}) {}

Chassis::Chassis(Drivetrain& drivetrain, const OdomSensors& sensors,
                 const ChassisConfig& config, Configured)
    : mDrivetrain(drivetrain),
      mConfig(config),
      mOdom(sensors),
      mRcl(mOdom, config.rclConfig),
      mMcl(mOdom, config.distanceSensors, Pose{}, config.mclConfig),
      mLateralPID(config.lateralGains,
                  withLegacyOptions(config.lateralOptions, config.lateralWindupRange, config.lateralFlipReset)),
      mAngularPID(config.angularGains,
                  withLegacyOptions(config.angularOptions, config.angularWindupRange, config.angularFlipReset)),
      mLateralGains(config.lateralGains),
      mAngularGains(config.angularGains),
      mExits(config.exits),
      mMaxLateralAccel(config.maxLateralAccel),
      mThrottleCurve(config.throttleCurve),
      mSteerCurve(config.steerCurve)
{
    // Apply user-configured sensor mount offsets (robot-specific)
    mMcl.setSensorMounts(config.sensorMounts);
    mMcl.setSensorCalibration(config.sensorCalibration);

    // Auto-configure RCL sensors from config arrays.
    // Null distance sensor entries are automatically disabled.
    mRcl.configureSensors(config.distanceSensors, config.sensorMounts);
    mRcl.setSensorCalibration(config.sensorCalibration);

    // Start the persistent motion task (created once, reused for all motions)
    ensureMotionTask();

    // Start the background odometry task — the SOLE caller of mOdom.update().
    // Centralizing updates in one task avoids racing odometry state and lets
    // MCL consume accumulated deltas without losing any ticks. It also keeps
    // the pose fresh during driver control, when no motion is running.
    mOdomTaskShouldStop = false;
    mOdomTask = new pros::Task([this]() { runOdomTask(); }, "FBLib odometry");
}

void Chassis::joinTask(pros::Task*& task, uint32_t timeoutMs) {
    if (task == nullptr) return;
    // Wait for the task to exit on its own (it self-deletes when its function
    // returns). Hard-killing via remove() is a last resort — removing a task
    // that holds the odometry mutex would deadlock every other consumer.
    uint32_t start = pros::millis();
    while (pros::millis() - start < timeoutMs) {
        uint32_t state = task->get_state();
        if (state == pros::E_TASK_STATE_DELETED ||
            state == pros::E_TASK_STATE_INVALID) break;
        pros::delay(5);
    }
    uint32_t state = task->get_state();
    if (state != pros::E_TASK_STATE_DELETED &&
        state != pros::E_TASK_STATE_INVALID) {
        task->remove();
    }
    delete task;
    task = nullptr;
}

Chassis::~Chassis() {
    // Stop the motion task: end any running motion and wake it from notify_take
    mTaskShouldStop = true;
    mCancelGeneration++;
    if (mMotionTask != nullptr) {
        mMotionTask->notify();
    }
    joinTask(mMotionTask, 200);

    // Stop the odometry task
    mOdomTaskShouldStop = true;
    joinTask(mOdomTask, 200);

    mFinishTaskShouldStop = true;
    joinTask(mFinishTask, 200);

    detail::noteDryRun(this, nullptr);
}

void Chassis::runOdomTask() {
    while (!mOdomTaskShouldStop) {
        mOdom.update();
        simulator::reportPose(mOdom.getPose());  // (nothing on the robot)
        pros::delay(10);
    }
}

// ========================================================================
// Calibration & Pose
// ========================================================================

void Chassis::calibrate() {
    mOdom.calibrate();
    // Re-centre MCL/RCL on the re-zeroed pose.
    Pose pose = mOdom.getPose();
    mMcl.setPose(pose);
    mRcl.setRclPose(pose);
}

void Chassis::setPose(const Pose& pose) {
    // Previewing: only re-baseline the SIMULATION. Auton functions call
    // setPose() at their start, and touching real odometry/MCL/RCL here would
    // teleport the robot's actual localization every time a preview runs.
    if (previewing()) {
        std::lock_guard<pros::Mutex> lock(mDryRunMutex);
        mDryRunPose = pose;
        mDryRunPath.clear();
        mDryRunPath.push_back(pose);
        return;
    }
    mOdom.setPose(pose);
    // Propagate to MCL so particles are reinitialized around the new pose,
    // and keep the RCL estimate synchronized.
    Pose applied = mOdom.getPose();
    mMcl.setPose(applied);
    mRcl.setRclPose(applied);
}

void Chassis::setPosition(float x, float y) {
    if (previewing()) {
        std::lock_guard<pros::Mutex> lock(mDryRunMutex);
        mDryRunPose.x = x;
        mDryRunPose.y = y;
        mDryRunPath.push_back(mDryRunPose);
        return;
    }
    mOdom.setPosition(x, y);
    Pose applied = mOdom.getPose();
    mMcl.setPose(applied);
    mRcl.setRclPose(applied);
}

void Chassis::setHeading(float thetaDeg) {
    if (previewing()) {
        std::lock_guard<pros::Mutex> lock(mDryRunMutex);
        mDryRunPose.theta = vexToStdRad(thetaDeg);
        mDryRunPath.push_back(mDryRunPose);
        return;
    }
    mOdom.setHeading(vexToStdRad(thetaDeg));
    Pose applied = mOdom.getPose();
    mMcl.setPose(applied);
    mRcl.setRclPose(applied);
}

Pose Chassis::getPose() const {
    return previewing() ? simulatedPose() : mOdom.getPose();
}

// ========================================================================
// Driver Control
// ========================================================================
//
// Driver input is ignored while a real motion is queued or running (so an
// async macro isn't fought by the sticks) and from a previewing task.

void Chassis::tank(float left, float right) {
    if (previewing() || mPendingRealMotions.load() > 0) return;
    float l = mThrottleCurve.apply(left);
    float r = mThrottleCurve.apply(right);
    mDrivetrain.setVoltage(l, r);
}

void Chassis::arcade(float throttle, float steer) {
    if (previewing() || mPendingRealMotions.load() > 0) return;
    float t = mThrottleCurve.apply(throttle);
    float s = mSteerCurve.apply(steer);

    float left  = t + s;
    float right = t - s;

    // Normalize to [-127, 127]
    float maxVal = std::max(std::fabs(left), std::fabs(right));
    if (maxVal > 127.0f) {
        left  = left  * 127.0f / maxVal;
        right = right * 127.0f / maxVal;
    }

    mDrivetrain.setVoltage(left, right);
}

void Chassis::curvature(float throttle, float steer) {
    // Curvature drive: inside wheel slows proportionally during turns
    if (previewing() || mPendingRealMotions.load() > 0) return;
    float t = mThrottleCurve.apply(throttle);
    float s = mSteerCurve.apply(steer);

    float left, right;
    if (std::fabs(t) < 5.0f) {
        // Stationary turn
        left = s;
        right = -s;
    } else {
        // Moving turn: reduce inside wheel speed
        float turnScale = std::fabs(s) / 127.0f;
        if (s > 0) {
            // Turning right: slow down right side
            left = t;
            right = t * (1.0f - turnScale * 0.7f);
        } else {
            // Turning left: slow down left side
            left = t * (1.0f - turnScale * 0.7f);
            right = t;
        }
    }

    float maxVal = std::max(std::fabs(left), std::fabs(right));
    if (maxVal > 127.0f) {
        left  = left  * 127.0f / maxVal;
        right = right * 127.0f / maxVal;
    }

    mDrivetrain.setVoltage(left, right);
}

// ========================================================================
// Movement Commands (public API) — build the Motion, hand it to the queue
// ========================================================================

MotionResult Chassis::moveDistance(float target, float timeout, const MoveDistanceParams& params, bool async) {
    return enqueueMotion(std::make_unique<MoveDistanceMotion>(target, params), timeout, async);
}

MotionResult Chassis::moveToPoint(float x, float y, float timeout, const MoveToPointParams& params, bool async) {
    return enqueueMotion(std::make_unique<MoveToPointMotion>(x, y, params), timeout, async);
}

MotionResult Chassis::turnToHeading(float thetaDeg, float timeout, const TurntoHeadingParams& params, bool async) {
    return enqueueMotion(std::make_unique<TurnToHeadingMotion>(vexToStdRad(thetaDeg), params), timeout, async);
}

MotionResult Chassis::turnToPoint(float x, float y, float timeout, const TurnToPointParams& params, bool async) {
    return enqueueMotion(std::make_unique<TurnToPointMotion>(x, y, params), timeout, async);
}

MotionResult Chassis::moveArc(float x, float y, float radius, float timeout, const ArcParams& params, bool async) {
    return enqueueMotion(std::make_unique<ArcMotion>(x, y, radius, params), timeout, async);
}

MotionResult Chassis::moveBoomerang(float x, float y, float thetaDeg, float timeout, const BoomerangParams& params, bool async) {
    return enqueueMotion(std::make_unique<BoomerangMotion>(x, y, vexToStdRad(thetaDeg), params), timeout, async);
}

MotionResult Chassis::moveRAMSETE(const std::vector<Pose>& path, float timeout, const RAMSETEParams& params, bool async) {
    return enqueueMotion(std::make_unique<RamseteMotion>(path, params), timeout, async);
}

MotionResult Chassis::moveThrough(const std::vector<Pose>& points, float timeout, const RAMSETEParams& params,
                                  const PathParams& path, bool async) {
    return enqueueMotion(std::make_unique<RamseteMotion>(points, path, params), timeout, async);
}

MotionResult Chassis::swingToHeading(float thetaDeg, SwingSide side, float timeout, const SwingParams& params, bool async) {
    return enqueueMotion(std::make_unique<SwingMotion>(vexToStdRad(thetaDeg), side, params), timeout, async);
}

MotionResult Chassis::swingToPoint(float x, float y, SwingSide side, float timeout, const TurnToPointParams& params, bool async) {
    return enqueueMotion(std::make_unique<SwingToPointMotion>(x, y, side, params), timeout, async);
}

MotionResult Chassis::movePurePursuit(const std::vector<Pose>& points, float timeout, const PurePursuitParams& params,
                                      const PathParams& path, bool async) {
    return enqueueMotion(std::make_unique<PurePursuitMotion>(points, path, params), timeout, async);
}

MotionResult Chassis::movePlanned(const std::vector<Pose>& points, float timeout, const PlanParams& params,
                                  const PathParams& path, bool async) {
    return enqueueMotion(PlannedMotion::through(points, path, params), timeout, async);
}

MotionResult Chassis::movePlannedArc(float radius, float degrees, float timeout, const PlanParams& params, bool async) {
    return enqueueMotion(PlannedMotion::arc(radius, degrees, params), timeout, async);
}

MotionResult Chassis::movePlannedDistance(float target, float timeout, const PlanParams& params, bool async) {
    return enqueueMotion(PlannedMotion::straight(target, params), timeout, async);
}

MotionResult Chassis::settleAt(float x, float y, float timeout, const SettleParams& params, bool async) {
    return enqueueMotion(PlannedMotion::settle(x, y, params), timeout, async);
}

MotionResult Chassis::runMotion(std::unique_ptr<Motion> motion, float timeout, bool async) {
    return enqueueMotion(std::move(motion), timeout, async);
}

// ========================================================================
// Motion queue and execution
// ========================================================================

MotionResult Chassis::enqueueMotion(std::unique_ptr<Motion> motion, float timeout, bool async,
                                    bool evenIfRefusing) {
    MotionResult result;  // Pending
    if (!motion) {
        result.exit = MotionExit::Cancelled;  // nothing to run
        return result;
    }
    ensureMotionTask();

    const bool simulate = previewing();
    const uint32_t generation = mCancelGeneration.load();
    // finishOffWallAt() fired: the route is out of time. (Checked after
    // reading the generation: the finish sets the refusal before it cancels,
    // so a call that read the new generation also sees the refusal, and one
    // that read the old one is skipped as cancelled.)
    const uint32_t refuseUntil = mRefuseUntilMs.load();
    if (!simulate && !evenIfRefusing && refuseUntil != 0 &&
        static_cast<int32_t>(refuseUntil - pros::millis()) > 0) {
        result.exit = MotionExit::Cancelled;
        return result;
    }
    uint32_t seq;

    // Serialize enqueues: wait until no motion is queued so we keep the
    // "at most one pending" invariant and callers get sequential ordering.
    mQueueMutex.lock();
    while (!mMotionQueue.empty()) {
        mQueueMutex.unlock();
        if (mCancelGeneration.load() != generation) {  // cancelled while waiting
            result.exit = MotionExit::Cancelled;
            return result;
        }
        pros::delay(5);
        mQueueMutex.lock();
    }
    MotionRequest req;
    req.seq = seq = ++mMotionSeqCounter;
    req.generation = generation;
    req.dryRun = simulate;
    req.timeout = timeout;
    req.motion = std::move(motion);
    if (simulate) mLastDryRunSeq = seq;
    else mPendingRealMotions++;
    mMotionQueue.push(std::move(req));
    mQueueMutex.unlock();
    mMotionTask->notify();

    result.id = seq;
    if (async) return result;

    // Block until the motion task finishes THIS motion (by sequence id).
    // Every request is either executed or skipped (cancelled), so the
    // completion counter always reaches it, and its result is recorded first.
    while (static_cast<int32_t>(mCompletedSeq.load() - seq) < 0) {
        pros::delay(simulate ? 1 : 5);
    }
    std::lock_guard<pros::Mutex> lock(mResultsMutex);
    const MotionResult* found = (simulate ? mDryRunResults : mResults).find(seq);
    if (found != nullptr) return *found;
    result.exit = MotionExit::Finished;  // 16 newer motions finished first: details gone
    return result;
}

void Chassis::runMotionTask() {
    while (!mTaskShouldStop) {
        // Block until work arrives (FreeRTOS task notification)
        pros::Task::notify_take(true, TIMEOUT_MAX);
        if (mTaskShouldStop) break;

        // Drain all queued motions. This task is the SOLE executor of motions,
        // so nothing else touches the PIDs, the motors during a motion, or the
        // simulation.
        while (!mTaskShouldStop) {
            MotionRequest req;
            {
                std::lock_guard<pros::Mutex> lock(mQueueMutex);
                if (mMotionQueue.empty()) break;
                req = std::move(mMotionQueue.front());
                mMotionQueue.pop();
            }

            // A request from before the last cancelMotion() is skipped, but its
            // sequence id is still published so a blocking caller is released.
            MotionResult result;
            result.id = req.seq;
            result.exit = MotionExit::Cancelled;
            if (req.generation == mCancelGeneration.load()) {
                result = executeMotion(req);
            }
            recordResult(result, req.dryRun);
            if (!req.dryRun) mPendingRealMotions--;
            mCompletedSeq.store(req.seq);
        }
    }
}

MotionResult Chassis::executeMotion(MotionRequest& req) {
    const bool simulate = req.dryRun;

    // Start every motion with clean controllers and the latest settings.
    ExitConditions exits;
    float maxLateralAccel;
    {
        std::lock_guard<pros::Mutex> lock(mGainsMutex);
        mLateralPID.setGains(mLateralGains);
        mAngularPID.setGains(mAngularGains);
        exits = mExits;
        maxLateralAccel = mMaxLateralAccel;
    }
    mLateralPID.reset();
    mAngularPID.reset();
    const float windowMs = clamp(exits.speedWindowMs, 10.0f, PoseWindow::MAX_WINDOW_MS);

    MotionContext ctx{mLateralPID, mAngularPID, mDrivetrain.trackWidth, mDrivetrain.maxSpeedInPerSec(),
                      exits.nearFactor};
    ctx.maxLateralAccel = maxLateralAccel;
    ctx.slew = mConfig.slew;
    ctx.drive = mConfig.driveModel;
    ctx.preview = simulate;
    ctx.slides = simulate ? nullptr : &mSlides;
    auto measureWheels = [&] {
        if (simulate) {
            std::lock_guard<pros::Mutex> lock(mDryRunMutex);
            ctx.leftSpeed = mDryRunLeft;
            ctx.rightSpeed = mDryRunRight;
        } else {
            ctx.leftSpeed = mDrivetrain.leftWheelSpeed();
            ctx.rightSpeed = mDrivetrain.rightWheelSpeed();
        }
    };
    measureWheels();  // (a motion that takes over from a chained one starts at speed)
    const Pose from = simulate ? simulatedPose() : mOdom.getPose();
    TurningPoint turnsAbout;
    if (!simulate) {
        ctx.ahead = mAhead;
        turnsAbout.start(from, mAhead);
    }
    req.motion->start(from, ctx);
    if (!simulate) simulator::motionStarted(req.seq, req.motion->goal());  // (nothing on the robot)

    MotionResult result;
    result.id = req.seq;
    result.exit = MotionExit::Cancelled;  // unless something below ends it first

    const uint32_t startMs = pros::millis();
    uint32_t lastTickMs = startMs;
    float elapsedMs = 0.0f;           // real time, or simulated time when previewing
    float bestRemaining = std::numeric_limits<float>::infinity();
    float lastProgressMs = 0.0f;
    float settledSinceMs = -1.0f;     // in tolerance and stopped since (< 0: not)
    float nearSinceMs = -1.0f;        // near, stopped and not closing in since
    float nearBest = std::numeric_limits<float>::infinity();
    PoseWindow window;

    // Previews run FAST-FORWARDED: simulated time advances one period per
    // iteration without sleeping, so a 15 s auton previews in milliseconds
    // instead of freezing the caller (e.g. an LVGL callback). The iteration
    // cap guarantees termination even if a simulated motion never settles.
    for (int iteration = 0; req.generation == mCancelGeneration.load() && !mTaskShouldStop; iteration++) {
        float dt = MOTION_PERIOD_S;
        if (!simulate && iteration > 0) {
            uint32_t now = pros::millis();
            dt = (now - lastTickMs) / 1000.0f;
            lastTickMs = now;
            elapsedMs = static_cast<float>(now - startMs);
        }

        // Odometry freshness comes from the background odometry task.
        Pose pose = simulate ? simulatedPose() : mOdom.getPose();
        window.add(elapsedMs, pose);
        ctx.speed = 0.0f;
        ctx.turnRate = 0.0f;
        const bool measured = window.speeds(windowMs, ctx.speed, ctx.turnRate);
        const float speed = ctx.speed;
        const float turnSpeed = std::fabs(radToDeg(ctx.turnRate));
        const bool stopped = measured && speed < exits.stopSpeed && turnSpeed < exits.stopTurnSpeed;
        ctx.atRest = stopped;
        if (req.timeout > 0) ctx.timeLeft = std::max(req.timeout - elapsedMs, 0.0f) / 1000.0f;
        if (iteration > 0) measureWheels();
        if (!simulate) {
            turnsAbout.update(pose, dt);
            ctx.ahead = mAhead = turnsAbout.ahead();
        }
        MotionOutput out = req.motion->update(pose, dt, ctx);
        if (!std::isfinite(out.left) || !std::isfinite(out.right)) {
            // A target (or a gain) that isn't a number: nothing to drive with, and no end to it
            out.left = out.right = 0.0f;
            out.done = true;
            out.exit = MotionExit::Stalled;
        }
        if (out.restartProgress) {
            // A new phase: progress counts from here, not against the old phase's best
            bestRemaining = std::numeric_limits<float>::infinity();
            lastProgressMs = elapsedMs;
            nearSinceMs = -1.0f;
            nearBest = std::numeric_limits<float>::infinity();
        } else if (out.underway) {  // (it only gets the time)
            lastProgressMs = elapsedMs;
            nearSinceMs = -1.0f;
        }

        if (simulate) {
            stepSimulation(out.brakeLeft ? 0.0f : out.left, out.brakeRight ? 0.0f : out.right, MOTION_PERIOD_S);
        } else {
            if (std::isfinite(out.planX) && std::isfinite(out.planY)) {
                simulator::reportPlan(elapsedMs / 1000.0f, out.planX, out.planY);  // (nothing on the robot)
            }
            if (out.brakeLeft) {
                holdSide(true);
            } else {
                mDrivetrain.setLeftVoltage(out.left);
            }
            if (out.brakeRight) {
                holdSide(false);
            } else {
                mDrivetrain.setRightVoltage(out.right);
            }
        }

        result.distanceError = out.distanceError;
        result.headingError = out.headingError;
        result.durationMs = elapsedMs;
        result.exitSpeed = speed;
        result.exitTurnSpeed = turnSpeed;

        if (out.done) {
            result.exit = out.exit;
            break;
        }

        // Settle exits (see ExitConditions). Chained motions end themselves
        // through out.done before they get here.
        if (stopped && out.proximity == Proximity::InTolerance) {
            if (settledSinceMs < 0.0f) settledSinceMs = elapsedMs;
            if (elapsedMs - settledSinceMs >= exits.settleMs) {
                result.exit = MotionExit::Settled;
                break;
            }
        } else {
            settledSinceMs = -1.0f;
        }
        if (stopped && out.proximity != Proximity::Far) {
            const bool closing = out.remaining >= 0.0f && out.remaining < nearBest - STALL_PROGRESS_EPS;
            if (nearSinceMs < 0.0f || closing) {
                nearSinceMs = elapsedMs;
                nearBest = out.remaining >= 0.0f ? out.remaining : std::numeric_limits<float>::infinity();
            }
            // At least settleMs: in tolerance, the settle timer decides; this
            // one only covers a robot hovering at the edge of its tolerance.
            if (elapsedMs - nearSinceMs >= std::max(exits.nearMs, exits.settleMs)) {
                result.exit = out.proximity == Proximity::InTolerance ? MotionExit::Settled : MotionExit::Stopped;
                break;
            }
        } else {
            nearSinceMs = -1.0f;
            nearBest = std::numeric_limits<float>::infinity();
        }

        if (req.timeout > 0 && elapsedMs >= req.timeout) {
            result.exit = MotionExit::Timeout;
            break;
        }

        // Stall exit: remaining travel hasn't improved for stallTimeoutMs.
        // Motions that don't report progress (remaining < 0) are exempt.
        if (out.remaining >= 0.0f) {
            if (out.remaining < bestRemaining - STALL_PROGRESS_EPS) {
                bestRemaining = out.remaining;
                lastProgressMs = elapsedMs;
            }
            if (mConfig.stallTimeoutMs > 0.0f && elapsedMs - lastProgressMs > mConfig.stallTimeoutMs) {
                result.exit = MotionExit::Stalled;
                break;
            }
        }

        if (simulate) {
            elapsedMs += MOTION_PERIOD_MS;
            if (iteration + 1 >= DRYRUN_MAX_ITERS) {
                result.exit = MotionExit::Timeout;
                break;
            }
            if ((iteration & 31) == 31) pros::delay(1);  // yield CPU periodically
        } else {
            pros::delay(MOTION_PERIOD_MS);
        }
    }

    const bool handsOver = result.exit == MotionExit::Passed || result.exit == MotionExit::EarlyExit;
    if (simulate) {
        if (!handsOver) {  // at rest where it ended
            std::lock_guard<pros::Mutex> lock(mDryRunMutex);
            mDryRunLeft = 0.0f;
            mDryRunRight = 0.0f;
        }
    } else {
        simulator::motionEnded(result);  // (nothing on the robot)
        releaseSides();
        if (!handsOver) {
            // Hold where it ended, using the brake mode (0 V would ignore it)
            mDrivetrain.brake();
        } else if (!nextMotionQueued()) {
            // Chained, but nothing follows (yet): coast rather than lock the
            // wheels at speed
            mDrivetrain.setVoltage(0, 0);
        }
        // Chained into a queued motion: keep the last command until its first
        // tick, so the drive never sees a 0 V gap
    }
    mLateralPID.reset();
    mAngularPID.reset();
    return result;
}

void Chassis::holdSide(bool left) {
    const pros::MotorGroup* side = left ? mDrivetrain.leftMotors : mDrivetrain.rightMotors;
    if (side == nullptr) return;
    {
        std::lock_guard<pros::Mutex> lock(mHoldMutex);
        std::vector<pros::MotorBrake>& modes = left ? mHeldLeft : mHeldRight;
        if (modes.empty()) {
            modes = side->get_brake_mode_all();
            side->set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
        }
    }
    side->brake();
}

void Chassis::releaseSides() {
    std::lock_guard<pros::Mutex> lock(mHoldMutex);
    for (const bool left : {true, false}) {
        const pros::MotorGroup* side = left ? mDrivetrain.leftMotors : mDrivetrain.rightMotors;
        std::vector<pros::MotorBrake>& modes = left ? mHeldLeft : mHeldRight;
        for (std::size_t i = 0; side != nullptr && i < modes.size(); i++) {
            // (a motor that didn't answer has none to go back to)
            if (modes[i] != pros::MotorBrake::invalid) side->set_brake_mode(modes[i], static_cast<std::uint8_t>(i));
        }
        modes.clear();
    }
}

bool Chassis::nextMotionQueued() {
    std::lock_guard<pros::Mutex> lock(mQueueMutex);
    if (mMotionQueue.empty()) return false;
    const MotionRequest& next = mMotionQueue.front();
    return !next.dryRun && next.generation == mCancelGeneration.load();
}

void Chassis::ResultLog::add(const MotionResult& result) {
    entries[count % RESULT_LOG_SIZE] = result;
    count++;
}

const MotionResult* Chassis::ResultLog::find(std::uint32_t id) const {
    const std::uint32_t n = std::min(count, RESULT_LOG_SIZE);
    for (std::uint32_t back = 1; back <= n; back++) {
        const MotionResult& entry = entries[(count - back) % RESULT_LOG_SIZE];
        if (entry.id == id) return &entry;
    }
    return nullptr;
}

void Chassis::recordResult(const MotionResult& result, bool dryRun) {
    std::lock_guard<pros::Mutex> lock(mResultsMutex);
    (dryRun ? mDryRunResults : mResults).add(result);
}

void Chassis::ensureMotionTask() {
    if (mMotionTask == nullptr) {
        mTaskShouldStop = false;
        mMotionTask = new pros::Task([this]() { runMotionTask(); }, "FBLib motion");
    }
}

// ========================================================================
// Motion Status
// ========================================================================

bool Chassis::isSettled() const {
    // A previewing task waits for the simulated motions it issued (motions run
    // in order, so the newest one finishing means all of them have). Using the
    // sequence id also covers a motion that is queued but not yet running.
    if (previewing()) {
        return static_cast<int32_t>(mCompletedSeq.load() - mLastDryRunSeq.load()) >= 0;
    }
    // Everyone else sees only the real robot: a preview running in another
    // task must not look like the drive is busy.
    return mPendingRealMotions.load() == 0;
}

void Chassis::cancelMotion() {
    // Everything issued before this point belongs to the old generation: the
    // running motion stops at its next tick and queued ones are skipped.
    // (A generation counter instead of a cancel flag: a flag that has to be
    // reset again races with the task picking up the next motion.)
    const uint32_t issued = mMotionSeqCounter.load();
    mCancelGeneration++;
    if (mMotionTask != nullptr) {
        mMotionTask->notify();
    }
    while (static_cast<int32_t>(mCompletedSeq.load() - issued) < 0) {
        pros::delay(5);
    }

    // Safety: ensure the drive is stopped (defense in depth)
    if (!previewing()) mDrivetrain.brake();
}

void Chassis::waitUntilSettled() {
    while (!isSettled()) {
        pros::delay(previewing() ? 1 : 10);
    }
}

std::uint32_t Chassis::lastMotionId() const {
    return mMotionSeqCounter.load();
}

MotionResult Chassis::lastResult() const {
    const bool simulate = previewing();
    std::lock_guard<pros::Mutex> lock(mResultsMutex);
    const ResultLog& log = simulate ? mDryRunResults : mResults;
    if (log.count == 0) return MotionResult{};
    return log.entries[(log.count - 1) % RESULT_LOG_SIZE];
}

std::vector<MotionResult> Chassis::recentResults() const {
    const bool simulate = previewing();
    std::lock_guard<pros::Mutex> lock(mResultsMutex);
    const ResultLog& log = simulate ? mDryRunResults : mResults;
    std::vector<MotionResult> out;
    const std::uint32_t n = std::min(log.count, RESULT_LOG_SIZE);
    for (std::uint32_t i = log.count - n; i < log.count; i++) {
        out.push_back(log.entries[i % RESULT_LOG_SIZE]);
    }
    return out;
}

// ========================================================================
// Finishing autonomous off the field perimeter
// ========================================================================

void Chassis::startAutonClock() {
    mFinishArmed = false;
    mRefuseUntilMs = 0;
    mAutonStartMs = pros::millis();
    mAutonClockStarted = true;
}

uint32_t Chassis::autonElapsedMs() const {
    return mAutonClockStarted ? pros::millis() - mAutonStartMs.load() : 0;
}

std::unique_ptr<Motion> Chassis::backOffMotion(float distance) {
    const Pose p = previewing() ? simulatedPose() : mOdom.getPose();
    const float c = std::cos(p.theta);
    const float s = std::sin(p.theta);
    // Each wall's clearance from the robot's centre and its inward normal
    struct Wall {
        float clearance, nx, ny;
    };
    const float half = Field::FIELD_HALF_WALL;
    const Wall walls[4] = {{half - p.x, -1.0f, 0.0f}, {p.x + half, 1.0f, 0.0f},
                           {half - p.y, 0.0f, -1.0f}, {p.y + half, 0.0f, 1.0f}};
    const Wall* nearest = &walls[0];
    for (const Wall& w : walls) {
        if (w.clearance < nearest->clearance) nearest = &w;
    }
    // Forward or backward: whichever moves away from the walls near it (one,
    // or two in a corner)
    float away = 0.0f;
    for (const Wall& w : walls) {
        if (w.clearance < nearest->clearance + 6.0f) away += c * w.nx + s * w.ny;
    }
    // At an angle to the wall, the centre gains only cos(angle) of the travel
    const float square = std::fabs(c * nearest->nx + s * nearest->ny);
    MoveDistanceParams params;
    params.forwards = away >= 0.0f;
    params.targetTolerance = 0.5f;
    return std::make_unique<MoveDistanceMotion>(std::fabs(distance) / std::max(square, 0.5f), params);
}

MotionResult Chassis::backOffFromWall(float distance, float timeout) {
    return enqueueMotion(backOffMotion(distance), timeout, false);
}

float Chassis::wallClearance() const {
    const Pose p = mOdom.getPose();
    const float half = Field::FIELD_HALF_WALL;
    return std::min({half - p.x, p.x + half, half - p.y, p.y + half});
}

void Chassis::finishOffWallAt(uint32_t atMs, float distance, float onlyWithin, uint32_t refuseMs) {
    if (previewing()) return;  // a preview only simulates the route
    mFinishAtMs = atMs;
    mFinishDistance = distance;
    mFinishOnlyWithin = onlyWithin;
    mFinishRefuseMs = std::max<uint32_t>(refuseMs, 1);
    mFinishArmed = true;
    if (mFinishTask == nullptr) {
        mFinishTaskShouldStop = false;
        mFinishTask = new pros::Task([this]() { runFinishTask(); }, "FBLib finish");
    }
}

void Chassis::disarmFinish() {
    mFinishArmed = false;
}

void Chassis::runFinishTask() {
    while (!mFinishTaskShouldStop) {
        if (mFinishArmed && mAutonClockStarted && autonElapsedMs() >= mFinishAtMs.load()) {
            mFinishArmed = false;
            if (wallClearance() < mFinishOnlyWithin.load()) {  // it may be touching a wall
                // Refuse the route's motions first, then stop the running one
                // (see enqueueMotion), then back off past both
                mRefuseUntilMs = std::max<uint32_t>(pros::millis() + mFinishRefuseMs.load(), 1);
                cancelMotion();
                enqueueMotion(backOffMotion(mFinishDistance.load()), 1000.0f, false, true);
            }
        }
        pros::delay(5);
    }
}

float Chassis::travelled() const {
    if (!previewing()) return mOdom.travelled();
    std::lock_guard<pros::Mutex> lock(mDryRunMutex);
    return mDryRunTravelled;
}

float Chassis::turned() const {
    if (!previewing()) return mOdom.turned();
    std::lock_guard<pros::Mutex> lock(mDryRunMutex);
    return mDryRunTurned;
}

// Both wait for the simulated robot while previewing, and stop waiting when
// the motion ends: it may finish (or time out) short of what was asked. The
// distance is the wheels' own, so neither a bend nor a correction by MCL or
// RCL, which moves the pose and not the robot, upsets it.

void Chassis::waitUntilDist(float dist) {
    const float start = travelled();
    const bool simulate = previewing();
    while (!isSettled() && travelled() - start < dist) {
        pros::delay(simulate ? 1 : 10);
    }
}

void Chassis::waitUntilTurned(float degrees) {
    const float start = turned();
    const bool simulate = previewing();
    while (!isSettled() && std::fabs(radToDeg(turned() - start)) < degrees) {
        pros::delay(simulate ? 1 : 10);
    }
}

// ========================================================================
// Tracking Access
// ========================================================================

OdomTracking& Chassis::odom() { return mOdom; }
RclTracking& Chassis::rcl()  { return mRcl; }
MclTracking& Chassis::mcl()  { return mMcl; }

void Chassis::startTracking() {
    if (mConfig.useRclTracking) mRcl.startTracking();
    if (mConfig.useMclTracking) mMcl.startTracking();
}

void Chassis::stopTracking() {
    mRcl.stopTracking();
    mMcl.stopTracking();
}

std::pair<CoordType, float> Chassis::resetFromSensor(int slot, uint32_t averageMs) {
    if (previewing()) return {CoordType::INVALID, 0.0f};  // real sensors, simulated pose
    const auto [axis, value] = mRcl.getBotCoordFromSensor(slot, mOdom.getPose(), averageMs);
    if (axis == CoordType::INVALID) return {axis, value};
    const Pose pose = mOdom.getPose();
    if (axis == CoordType::X) {
        setPosition(value, pose.y);
    } else {
        setPosition(pose.x, value);
    }
    return {axis, value};
}

// ========================================================================
// Tuning
// ========================================================================

void Chassis::setLateralGains(const PIDGains& gains) {
    std::lock_guard<pros::Mutex> lock(mGainsMutex);
    mLateralGains = gains;
}

void Chassis::setAngularGains(const PIDGains& gains) {
    std::lock_guard<pros::Mutex> lock(mGainsMutex);
    mAngularGains = gains;
}

void Chassis::setExitConditions(const ExitConditions& exits) {
    std::lock_guard<pros::Mutex> lock(mGainsMutex);
    mExits = exits;
}

void Chassis::setMaxLateralAccel(float inchesPerSec2) {
    std::lock_guard<pros::Mutex> lock(mGainsMutex);
    mMaxLateralAccel = inchesPerSec2;
}

float Chassis::maxLateralAccel() const {
    std::lock_guard<pros::Mutex> lock(mGainsMutex);
    return mMaxLateralAccel;
}

ExitConditions Chassis::exitConditions() const {
    std::lock_guard<pros::Mutex> lock(mGainsMutex);
    return mExits;
}

void Chassis::setThrottleCurve(const DriveCurve& curve) {
    mThrottleCurve = curve;
}

void Chassis::setSteerCurve(const DriveCurve& curve) {
    mSteerCurve = curve;
}

void Chassis::setBrakeMode(pros::motor_brake_mode_e mode) {
    std::lock_guard<pros::Mutex> lock(mHoldMutex);
    // A side held for a swing stays held, and has this mode once it's over
    for (std::vector<pros::MotorBrake>* held : {&mHeldLeft, &mHeldRight}) {
        for (pros::MotorBrake& kept : *held) kept = static_cast<pros::MotorBrake>(mode);
    }
    if (mHeldLeft.empty() && mHeldRight.empty()) {
        mDrivetrain.setBrakeMode(mode);
        return;
    }
    if (mHeldLeft.empty() && mDrivetrain.leftMotors != nullptr) mDrivetrain.leftMotors->set_brake_mode_all(mode);
    if (mHeldRight.empty() && mDrivetrain.rightMotors != nullptr) mDrivetrain.rightMotors->set_brake_mode_all(mode);
}

void Chassis::setDistanceSensors(const std::array<pros::Distance*, MAX_DISTANCE_SENSORS>& sensors) {
    mConfig.distanceSensors = sensors;
    mMcl.setDistanceSensors(sensors);
    mRcl.configureSensors(sensors, mConfig.sensorMounts);
}

// ========================================================================
// Dry-run mode
// ========================================================================

bool Chassis::previewing() const {
    pros::task_t task = mDryRunTask.load();
    return task != nullptr && task == pros::c::task_get_current();
}

Pose Chassis::simulatedPose() const {
    std::lock_guard<pros::Mutex> lock(mDryRunMutex);
    return mDryRunPose;
}

void Chassis::stepSimulation(float left, float right, float dt) {
    // Ideal tank drive: v = (vL + vR) / 2, omega = (vR - vL) / trackWidth.
    float vmax = mDrivetrain.maxSpeedInPerSec();
    float vLeft = clamp(left, -127.0f, 127.0f) / 127.0f * vmax;
    float vRight = clamp(right, -127.0f, 127.0f) / 127.0f * vmax;
    float v = 0.5f * (vLeft + vRight);
    float omega = (mDrivetrain.trackWidth > 0.0f) ? (vRight - vLeft) / mDrivetrain.trackWidth : 0.0f;

    std::lock_guard<pros::Mutex> lock(mDryRunMutex);
    float midHeading = mDryRunPose.theta + 0.5f * omega * dt;
    mDryRunPose.x += v * std::cos(midHeading) * dt;
    mDryRunPose.y += v * std::sin(midHeading) * dt;
    mDryRunPose.theta = wrapRad(mDryRunPose.theta + omega * dt);
    mDryRunLeft = vLeft;
    mDryRunRight = vRight;
    mDryRunTravelled += std::fabs(v) * dt;
    mDryRunTurned += omega * dt;
    mDryRunPath.push_back(mDryRunPose);
}

void Chassis::setDryRun(bool enabled) {
    if (enabled) {
        Pose start = mOdom.getPose();
        {
            std::lock_guard<pros::Mutex> lock(mDryRunMutex);
            // Start from the real pose; the previewed auton's own setPose()
            // (if any) re-baselines it.
            mDryRunPose = start;
            mDryRunLeft = 0.0f;
            mDryRunRight = 0.0f;
            mDryRunPath.clear();
            mDryRunPath.push_back(start);
        }
        mDryRunTask = pros::c::task_get_current();
    } else {
        mDryRunTask = nullptr;
    }
    detail::noteDryRun(this, mDryRunTask.load());  // for FBLIB::wait() (Routines.hpp)
}

bool Chassis::isDryRun() const {
    return previewing();
}

const std::vector<Pose>& Chassis::dryRunPath() const {
    return mDryRunPath;
}

void Chassis::resetDryRunPath() {
    std::lock_guard<pros::Mutex> lock(mDryRunMutex);
    mDryRunPath.clear();
}

}  // namespace FBLIB
