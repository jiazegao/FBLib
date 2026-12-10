#include "custom/util_funcs.hpp"

#include "custom/configs.hpp"
#include "custom/auton_selector.hpp"
#include <cmath>
#include <memory>
#include <numbers>
#include <queue>
#include <string>

#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/rtos.h"
#include "custom/lift_control.hpp"

// ---------------------------------------------------------------------------
// FBLib port: LemLib's schedule for the routes' motions
// ---------------------------------------------------------------------------
// The routes were tuned on LemLib with every exit range 0: a motion ran for its whole timeout (unless
// minSpeed let it end on passing its target), and a motion call first waited for the running motion
// to end; an async call then returned 10 ms after starting its motion, a blocking one when its motion
// ended. FBLib ends a motion once it has settled, and an async call queues behind the running motion
// and returns at once. These run FBLib's motions on LemLib's schedule: each gets its whole timeout
// (the robot holds still if it settles early), so the lift and claw stay in step with the drive as
// tuned. In a selector preview they hand the simulated motions straight to FBLib, which runs them in
// order.
namespace {
uint32_t motionSlotEnd = 0;  // when the last motion's time is up (pros::millis())
bool motionChained = false;  // it ends early, on reaching or passing its target

// Wait for the last motion's time to be up (a chained one's: until it ends), and with untilEnded
// for FBLib to have ended it too
void waitForMotion(bool untilEnded) {
    while (true) {
        const bool ended = chassis.isSettled();
        const bool timeUp = static_cast<int32_t>(motionSlotEnd - pros::millis()) <= 0;
        if ((timeUp || (motionChained && ended)) && (ended || !untilEnded)) return;
        pros::delay(5);
    }
}

template <class StartMotion>
void lemlibMotion(int timeout, bool chained, bool async, StartMotion start) {
    if (chassis.isDryRun()) {
        start(async);
        return;
    }
    waitForMotion(false);
    motionSlotEnd = pros::millis() + timeout;
    motionChained = chained;
    start(true);
    if (async) pros::delay(10);
    else waitForMotion(true);
}

// LemLib's moveToPoint stops steering within 7.5" of its target and only drives along its heading:
// the routes' second, short approaches onto a goal rely on that. FBLib's turns in place there until
// it is aimed, and this close to the point the bearing can be anywhere. So a move that starts within
// 7.5" (FBLIB::MOTION_CLOSE_RANGE) is FBLib's moveDistance() by the distance along the heading, as
// LemLib drove it; one that starts farther away is FBLib's moveToPoint().
class LemlibMoveToPoint : public FBLIB::Motion {
public:
    LemlibMoveToPoint(float x, float y, const FBLIB::MoveToPointParams& params) : mX(x), mY(y), mParams(params) {}

    void start(const Pose& pose, const FBLIB::MotionContext& ctx) override {
        const float dx = mX - pose.x;
        const float dy = mY - pose.y;
        const float dist = std::hypot(dx, dy);
        if (dist < FBLIB::MOTION_CLOSE_RANGE) {
            const float along = dist * std::cos(FBLIB::angleDiffRad(pose.theta, std::atan2(dy, dx)));
            mMotion = std::make_unique<FBLIB::MoveDistanceMotion>(along, FBLIB::MoveDistanceParams{
                .maxSpeed = mParams.maxSpeed,
                .minSpeed = mParams.minSpeed,
                .targetTolerance = mParams.targetTolerance,
                .earlyExitRange = mParams.earlyExitRange,
            });
        } else {
            mMotion = std::make_unique<FBLIB::MoveToPointMotion>(mX, mY, mParams);
        }
        mMotion->start(pose, ctx);
    }

    FBLIB::MotionOutput update(const Pose& pose, float dt, const FBLIB::MotionContext& ctx) override {
        return mMotion->update(pose, dt, ctx);
    }

    // What it aims for, for the motion reports (the vexsim simulator's, and FBLib's logs): the
    // motion it chose once started (moveDistance's end along the heading, or moveToPoint's
    // point), else the point
    FBLIB::MotionGoal goal() const override {
        if (mMotion) return mMotion->goal();
        FBLIB::MotionGoal goal;
        goal.name = "moveToPoint";
        goal.x = mX;
        goal.y = mY;
        return goal;
    }

private:
    float mX, mY;
    FBLIB::MoveToPointParams mParams;
    std::unique_ptr<FBLIB::Motion> mMotion;
};
}  // namespace

void moveToPoint(float x, float y, int timeout, FBLIB::MoveToPointParams params, bool async) {
    if (params.minSpeed <= 0) params.earlyExitRange = 0;  // LemLib ignores it without a minimum speed
    lemlibMotion(timeout, params.minSpeed > 0, async, [&](bool a) {
        chassis.runMotion(std::make_unique<LemlibMoveToPoint>(x, y, params), timeout, a);
    });
}
void turnToPoint(float x, float y, int timeout, FBLIB::TurnToPointParams params, bool async) {
    lemlibMotion(timeout, params.minSpeed > 0, async,
                 [&](bool a) { chassis.turnToPoint(x, y, timeout, params, a); });
}
void turnToHeading(float theta, int timeout, FBLIB::TurntoHeadingParams params, bool async) {
    lemlibMotion(timeout, params.minSpeed > 0, async,
                 [&](bool a) { chassis.turnToHeading(theta, timeout, params, a); });
}

void wait(int ms) {
    if (!chassis.isDryRun()) pros::delay(ms);
}
void drive(int left, int right) {
    if (!chassis.isDryRun()) drivetrain.setVoltage(left, right);
}

// Auton functions
// FBLib port: FBLib's moveDistance() measures `inches` from where the robot is when the motion starts;
// LemLib's moveToPoint() went to the point that far ahead of where it was when called (and, under
// 7.5", drove it along the heading just the same)
void moveForward(float inches, int timeout, float maxSpeed, float minSpeed, bool async) {
    lemlibMotion(timeout, minSpeed > 0, async,
                 [&](bool a) { chassis.moveDistance(inches, timeout, {.maxSpeed=maxSpeed, .minSpeed=minSpeed}, a); });
}
void moveBackward(float inches, int timeout, float maxSpeed, float minSpeed,  bool async) {
    lemlibMotion(timeout, minSpeed > 0, async,
                 [&](bool a) { chassis.moveDistance(inches, timeout, {.forwards=false, .maxSpeed=maxSpeed, .minSpeed=minSpeed}, a); });
}
void jiggle(int repeats, int time, float forward, float backward) {
    for (int i = 0; i < repeats; i++) {
        moveForward(forward, time/repeats*3/4, 80, 50, false);
        moveForward(-backward, time/repeats/4, 31, 30, false);
    }
}
void shake(int repeats, int time) {
    float orig_theta = FBLIB::stdRadToVexDeg(chassis.getPose().theta);
    for (int i = 0; i < repeats; i++) {
        turnToHeading(orig_theta + 15, time/repeats/5, {}, false);
        turnToHeading(orig_theta - 15, time/repeats/5, {}, false);
        turnToHeading(orig_theta, time/repeats/5, {}, false);
        moveForward(-4, time/repeats/5, 80, 40, false);
        moveForward(4, time/repeats/5, 80, 40, false);
    }
}

// Tank drive
void updateTankDrive() { chassis.tank(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y), controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y)); }

// Display
void initBrainDisplay() {
    if (brainDisplayTask == nullptr) {
        brainDisplayTask = new pros::Task ([]() {
            while (true) {
                if (brainDisplayFunc != nullptr) brainDisplayFunc();
                pros::delay(brainDisplayDelay);
            }
        });
    }
};
void initControllerDisplay() {
    if (controllerDisplayTask == nullptr) {
        controllerDisplayTask = new pros::Task ([]() {
            while (true) {
                if (controllerDisplayFunc != nullptr) controllerDisplayFunc();
                pros::delay(controllerDisplayDelay);
            }
        });
    }
};

void stopBrainDisplay() {
    brainDisplayFunc = nullptr;
}
void stopControllerDisplay() {
    controllerDisplayFunc = nullptr;
}

// (FBLib's Pose.theta is in radians: headings are shown in VEX degrees, as LemLib's were)
void startControllerCoordDisplay() {
    controllerDisplayFunc = [](){
        controller.clear();
        pros::delay(50);
        controller.print(0, 0, "X: %f", chassis.getPose().x);
        pros::delay(50);
        controller.print(1, 0, "Y: %f", chassis.getPose().y);
        pros::delay(50);
        controller.print(2, 0, "Heading: %f", FBLIB::stdRadToVexDeg(chassis.getPose().theta));
    };
};
void startControllerAutonSelectorDisplay() {
    controllerDisplayFunc = [](){
        controller.clear();
        pros::delay(50);
        controller.print(0, 0, "Color: %s", allianceColor == alliance_color::RED ? "RED" : "BLUE");
        pros::delay(50);
        controller.print(1, 0, "Type: %s", AutonCollection[autonCount].Name);
        pros::delay(50);
        controller.print(2, 0, "Skills: %s", runningSkills ? "YES" : "NO");
    };
};

void startBrainCoordDisplay() {
    brainDisplayFunc = [](){
        pros::lcd::print(0, "X: %f", chassis.getPose().x);
        pros::lcd::print(1, "Y: %f", chassis.getPose().y);
        pros::lcd::print(2, "Heading: %f", FBLIB::stdRadToVexDeg(chassis.getPose().theta));
    };
};

void startBrainFBDisplay() {
    static lv_obj_t* image = lv_image_create(lv_screen_active());
    lv_obj_align(image, LV_ALIGN_CENTER, 0, 0);
    lv_image_set_src(image, &FB_Logo);
};

// Test Functions
void startControllerRCLInfoDisplay() {
    controllerDisplayFunc = [](){
        controller.clear();
        pros::delay(50);
        controller.print(0, 0, "X: %.1f, %.1f", chassis.getPose().x, chassis.rcl().latestEstimate().x);
        pros::delay(50);
        controller.print(1, 0, "Y: %.1f, %.1f", chassis.getPose().y, chassis.rcl().latestEstimate().y);
        pros::delay(50);
        controller.print(2, 0, "Heading: %.1f, %.1f", FBLIB::stdRadToVexDeg(chassis.getPose().theta), FBLIB::stdRadToVexDeg(chassis.rcl().latestEstimate().theta));
    };
};


// Mcl Benchmark with Heading Conversion for LCD
inline Pose rawMcl = {0,0,0};
inline Timer MclT(15);
inline float MclRate = 0.0;
inline float MclComputeTime = 0.0;

static pros::Task* mclTask = nullptr;
static pros::Task* displayTask = nullptr;

void startMclBenchmark(float x, float y, float theta, float autoReset) {
    if (!distanceSensorsEnabled) return;  // no distance sensors mounted

    if (mclTask != nullptr) return;

    // Initial Sync (FBLib's setPose and resetFromSensor also re-seed MCL there)
    chassis.setPose({x, y, FBLIB::vexToStdRad(theta)});
    if (autoReset) {
        chassis.resetFromSensor(LEFT);
        chassis.resetFromSensor(RIGHT);
        //chassis.resetFromSensor(BACK);
    }
    Pose odomLast = chassis.getPose();
    chassis.mcl().setPose(odomLast);

    stopBrainDisplay();
    stopControllerDisplay();

    mclTask = new pros::Task([](){
        while (true) {
            MclT.reset();
            rawMcl = chassis.mcl().update();
            // Sync On Demand
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
                chassis.mcl().syncToOdometry();
            }
            MclComputeTime = MclT.elapsed();
            MclRate = 1000.0 / MclComputeTime;
            pros::delay(10);
        }
    });

    displayTask = new pros::Task([](){
        while (true) {
            Pose odomLast = chassis.getPose();
            Pose RclPose = chassis.rcl().latestEstimate();
            // Display Stats
            float mclTheta = 90.0 - (rawMcl.theta * 180.0 / M_PI);
            pros::lcd::print(0, "Mcl Rate: %.1f Hz, %.4f ms", MclRate, MclComputeTime);
            pros::lcd::print(1, "MclPos: X:%.1f Y:%.1f T:%.1f", rawMcl.x, rawMcl.y, mclTheta);
            pros::lcd::print(2, "OdomPos: X:%.1f Y:%.1f T:%.1f", odomLast.x, odomLast.y, FBLIB::stdRadToVexDeg(odomLast.theta));
            pros::lcd::print(3, "RclPos: X:%.1f Y:%.1f T:%.1f", RclPose.x, RclPose.y, FBLIB::stdRadToVexDeg(RclPose.theta));
            //pros::lcd::print(4, "B: %d mm L: %d mm R:%d mm", back_dist.get(), left_dist.get(), right_dist.get());
            //pros::lcd::print(5, "Confs: B:%d L:%d R:%d", back_dist.get_confidence(), left_dist.get_confidence(), right_dist.get_confidence());
            pros::delay(60);
        }
    });
}

void startMcl(float x, float y, float vexTheta, bool resetFront, bool resetLeft, bool resetBack, bool resetRight) {
    // Reset Chassis and RCL (FBLib's setPose moves the RCL estimate with it)
    chassis.setPose({x, y, FBLIB::vexToStdRad(vexTheta)});

    if (chassis.isDryRun()) return;  // a selector preview only simulates the route
    if (!distanceSensorsEnabled) return;  // no distance sensors: odom only

    // In the vexsim simulator a run can leave out the wall resets or MCL (the setting `tracking`), to
    // see what each is worth; on the robot both run
    const std::string tracking = trackingMode();
    if (tracking.find("rcl") == std::string::npos) resetFront = resetLeft = resetBack = resetRight = false;

    // Perform RCL Resets
    if (resetFront) chassis.resetFromSensor(FRONT);
    if (resetLeft) chassis.resetFromSensor(LEFT);
    if (resetBack) chassis.resetFromSensor(BACK);
    if (resetRight) chassis.resetFromSensor(RIGHT);

    // Reset MCL
	chassis.mcl().setPose(chassis.getPose());

    // Start MCL Tracking
    if (tracking.find("mcl") != std::string::npos) chassis.mcl().startTracking();
}

void initLocalization() {
    // The field map (configs.hpp)
    chassis.mcl().setFieldMap(fieldMap);
    // Nothing is scored on the alliance bases yet (FBLib's field groups start present)
    for (int i = 0; i < 4; i++) chassis.mcl().setFieldGroup(ALLIANCE_BASE_GROUP + i, false);
    // The RCL obstacles (configs.hpp)
    for (const Circle_Obstacle* o : RCL_OBSTACLES) chassis.rcl().addCircleObstacle(o->x, o->y, o->radius);
}

void setMclObstacles(std::vector<Line_>* newLineObstaclesPtr, std::vector<Circle>* newCirleObstaclesPtr) {
    if (chassis.isDryRun()) return;
    chassis.mcl().setObstacles(newLineObstaclesPtr, newCirleObstaclesPtr);
}
void setPinAndCupDisability(int index, bool disabled) {
    if (chassis.isDryRun()) return;
    chassis.mcl().setFieldGroup(PIN_GROUP + index, !disabled);
    // In the vexsim simulator the field's pin or cup leaves with the robot, as MCL's map says (the
    // simulated mechanisms pick nothing up); nothing on the robot
    FBLIB::simulator::setElement("pin or cup " + std::to_string(index), !disabled);
}
void setAllianceBaseScored(int index, bool scored) {
    if (chassis.isDryRun()) return;
    chassis.mcl().setFieldGroup(ALLIANCE_BASE_GROUP + index, scored);
    FBLIB::simulator::setElement("scored alliance base " + std::to_string(index), scored);  // (as above)
}

std::string trackingMode() {
    return FBLIB::simulator::choice("tracking", {"rcl+mcl", "rcl", "mcl", "odom"}, "rcl+mcl");
}
std::string replayLocalization() {
    return FBLIB::simulator::choice("localize", {"off", "on", "left", "right"}, "off");
}
std::string driverBrakeMode() {
    return FBLIB::simulator::choice("brake", {"coast", "hold", "brake"}, "coast");
}
void stopMclSyncing() {
    if (chassis.isDryRun()) return;
    chassis.mcl().setSyncing(false);
}
void startMclSyncing() {
    if (chassis.isDryRun()) return;
    chassis.mcl().setSyncing(true);
}

// --- MCL log ---
// The six-bar's MclTracking wrote this log (and the SCREEN timing) from inside each of its updates.
// FBLib's MclTracking keeps no log, so a task watches for each FBLib MCL update and writes the same
// lines from what FBLib's filter reports. The SD-card format is the six-bar's: per update
//   6 sensor lines   mm, sensor x, sensor y, ray angle (std rad), confidence, object size (0-400),
//                    object velocity (m/s), status
//                    status: 0 used, 1 disabled, 2 out of range (or a near cut), 3 low confidence,
//                    4 obstacle, 5 wall-angle gate
//   1 particle line  x, y
//   time line        seconds on mclLogTimer
//   pose line        MCL x, y, theta (std rad)
//   stats line       std x, std y, chassis x, y, theta (VEX degrees), chassis speed x, y (in/s),
//                    theta (deg/s), d_vert, d_horiz (in), d_theta (rad), vertical wheel, horizontal
//                    wheel (cumulative wheel degrees), IMU heading (std rad), ESS, resampled (0/1),
//                    collapsed (0/1), particles that passed the gates, sync proportion in effect,
//                    disabled pins/cups (bit mask), scored alliance bases (bit mask), set_pose()
//                    count, marker, compute time this update (ms)
// FBLib doesn't report its particles, the odometry step it applied, its re-seed count or one update's
// compute time: the particle line, d_vert/d_horiz/d_theta, the set_pose() count and the compute time
// are nan. ESS is nan after a collapse, as before. The mm are the reading MCL used, after the sensor's
// calibration (none by default), copied between two updates (FBLib hands them out without its lock);
// the sensor x, y and ray come from the estimate after the update (the six-bar's from the one before),
// and confidence, object size and velocity are read when the line is written. The chassis heading is
// continuous, as LemLib's was, and the chassis speed is the change since the previous line.
namespace {
enum class LogType { PARTICLE, POSE, SENSOR, STATS };

constexpr int LOG_MAX_VALUES = 24;
struct LogData {
    LogType type;
    int n = 0;                 // number of values in v
    float v[LOG_MAX_VALUES];   // payload; for POSE: time, x, y, theta
};

void write_values(std::ostream& out, const float* v, int n) {
    for (int k = 0; k < n; k++) {
        if (k) out << ',';
        out << v[k];
    }
    out << '\n';
}

std::queue<LogData> log_queue;
pros::Mutex log_mutex;
pros::Task* asyncLogTask = nullptr;
pros::Task* mclLogWatcher = nullptr;
constexpr float MIN_PAUSE = 15.0f;

// The six-bar's status codes
float statusCode(FBLIB::MclTracking::SensorStatus status) {
    using S = FBLIB::MclTracking::SensorStatus;
    switch (status) {
        case S::Used: return 0;
        case S::Disabled: return 1;
        case S::None: return 1;  // no sensor in the slot
        case S::OutOfRange: return 2;
        case S::NearCut: return 2;  // the six-bar counted its near cuts as out of range
        case S::LowConfidence: return 3;
        case S::Obstacle: return 4;
        case S::WallAngle: return 5;
    }
    return NAN;
}

void startAsyncLogger() {
    if (asyncLogTask == nullptr) {
        asyncLogTask = new pros::Task([]() {
            while (true) {
                std::queue<LogData> local_queue;

                // Lock once, swap the contents, and unlock immediately
                log_mutex.take();
                if (!log_queue.empty()) {
                    std::swap(log_queue, local_queue);
                }
                log_mutex.give();

                if (!local_queue.empty()) {
                    // Process the entire batch completely outside the lock
                    while (!local_queue.empty()) {
                        LogData data = local_queue.front();
                        local_queue.pop();

                        if (data.type == LogType::POSE) {
                            *mclLog << data.v[0] << "\n";            // time line
                            write_values(*mclLog, data.v + 1, 3);    // pose line
                        } else {
                            write_values(*mclLog, data.v, data.n);   // sensor, particle and stats lines
                        }
                    }
                } else {
                    // Sleep to prevent CPU hogging when queue is empty
                    pros::delay(MIN_PAUSE);
                }
            }
        });
    }
}

// One update's lines, from FBLib's MCL
void logMclUpdate(const FBLIB::MclTracking::Stats& stats, bool resampled, bool collapsed) {
    static Pose lastChassis = chassis.getPose();
    static float lastTime = mclLogTimer.elapsed(TimeUnit::SECOND);
    static float chassisHeading = FBLIB::stdRadToVexDeg(lastChassis.theta);  // continuous, as LemLib's was

    FBLIB::MclTracking& mcl = chassis.mcl();
    const Pose rawMcl = mcl.getRawEstimate();
    const std::array<float, FBLIB::MclTracking::SENSOR_COUNT> readings = mcl.sensorReadings();
    const auto status = mcl.sensorStatus();
    const auto [std_dev_x, std_dev_y] = mcl.spread();
    const Pose chassis_pose = chassis.getPose();
    const float time = mclLogTimer.elapsed(TimeUnit::SECOND);

    LogData sLog[6];
    const float c = std::cos(rawMcl.theta), s = std::sin(rawMcl.theta);
    for (int i = 0; i < 6; i++) {
        const Pose& mount = chassisConfig.sensorMounts[i];
        sLog[i].type = LogType::SENSOR;
        sLog[i].n = 8;
        sLog[i].v[0] = std::round(readings[i] * FBLIB::INCH_TO_MM);
        sLog[i].v[1] = rawMcl.x + (mount.x * c - mount.y * s);
        sLog[i].v[2] = rawMcl.y + (mount.x * s + mount.y * c);
        sLog[i].v[3] = rawMcl.theta + mount.theta;
        sLog[i].v[4] = DISTANCE_COLLECTION[i]->get_confidence();
        sLog[i].v[5] = DISTANCE_COLLECTION[i]->get_object_size();
        sLog[i].v[6] = DISTANCE_COLLECTION[i]->get_object_velocity();
        sLog[i].v[7] = statusCode(status[i]);
    }

    LogData partLog;
    partLog.type = LogType::PARTICLE;
    partLog.n = 2;
    partLog.v[0] = NAN;
    partLog.v[1] = NAN;

    // Time + MCL pose
    LogData pLog;
    pLog.type = LogType::POSE;
    pLog.n = 4;
    pLog.v[0] = time;
    pLog.v[1] = rawMcl.x;
    pLog.v[2] = rawMcl.y;
    pLog.v[3] = rawMcl.theta;

    const float dt = time - lastTime;
    const float dHeading = -FBLIB::radToDeg(FBLIB::angleDiffRad(lastChassis.theta, chassis_pose.theta));  // VEX: clockwise
    chassisHeading += dHeading;
    int pin_mask = 0;
    for (int k = 0; k < 12; k++) if (!mcl.fieldGroupPresent(PIN_GROUP + k)) pin_mask |= 1 << k;
    int base_mask = 0;
    for (int k = 0; k < 4; k++) if (mcl.fieldGroupPresent(ALLIANCE_BASE_GROUP + k)) base_mask |= 1 << k;

    const float stats_line[] = {
        std_dev_x, std_dev_y,
        chassis_pose.x, chassis_pose.y, chassisHeading,
        dt > 0 ? (chassis_pose.x - lastChassis.x) / dt : 0.0f,
        dt > 0 ? (chassis_pose.y - lastChassis.y) / dt : 0.0f,
        dt > 0 ? dHeading / dt : 0.0f,
        NAN, NAN, NAN,
        static_cast<float>(vertRotation.get_position()) * 0.01f, 0.0f, chassis_pose.theta,
        collapsed ? NAN : stats.nEff, (float)resampled, (float)collapsed, (float)stats.validParticles,
        stats.syncProp, (float)pin_mask, (float)base_mask,
        NAN, 0.0f, NAN
    };
    static_assert(sizeof(stats_line) / sizeof(stats_line[0]) <= LOG_MAX_VALUES, "too many stats values for LogData");
    LogData stLog;
    stLog.type = LogType::STATS;
    stLog.n = sizeof(stats_line) / sizeof(stats_line[0]);
    for (int k = 0; k < stLog.n; k++) stLog.v[k] = stats_line[k];

    lastChassis = chassis_pose;
    lastTime = time;

    // Log to Queue (Zero Blocking)
    log_mutex.take();
    for (int i = 0; i < 6; i++) log_queue.push(sLog[i]);
    log_queue.push(partLog);
    log_queue.push(pLog);
    log_queue.push(stLog);
    log_mutex.give();
}

// Once per FBLib MCL update: the SD-card lines, or (SCREEN) its compute time on the brain
void startMclLogger() {
    if (mclLogWatcher != nullptr) return;
    mclLogWatcher = new pros::Task([]() {
        uint32_t lastUpdates = 0, lastResamples = 0, lastCollapses = 0;
        while (true) {
            const FBLIB::MclTracking::Stats stats = chassis.mcl().stats();
            if (stats.updates != lastUpdates) {
                if (mclLogType == SDCARD) {
                    logMclUpdate(stats, stats.resamples != lastResamples, stats.collapses != lastCollapses);
                }
                else if (mclLogType == SCREEN) {
                    pros::lcd::print(5, "MCL Calculation Time: %f", stats.computeMedianMs);
                }
                lastUpdates = stats.updates;
                lastResamples = stats.resamples;
                lastCollapses = stats.collapses;
            }
            pros::delay(5);
        }
    });
}
}  // namespace

void initLog() {
    if (mclLogType == SDCARD) {
        // Retrive file count
        int fileCount = 0;
        std::ifstream dataFileR("/usd/DATA.1239e");
        // If file exist, read from it
        if (dataFileR.is_open()) {
            dataFileR >> fileCount;
            dataFileR.close();
        }
        // (Default is 1)
        fileCount++;

        std::string mclFileName = "/usd/mcl_log" + std::to_string(fileCount) + ".1239e";
        mclLog = new std::ofstream(mclFileName);

        std::ofstream dataFileW("/usd/DATA.1239e");
        dataFileW << fileCount;
        dataFileW.close();

        mclLogTimer.hardReset(10000000000);

        // If SD card is absent, rumble controller
        if (!mclLog->is_open()) {
            controller.rumble("-.-.");
            mclLogType = DISABLED;
        }
        else {
            mclLog->precision(8);
            startAsyncLogger();
        }
    }
    // FBLib port: the six-bar's MCL logged from inside its updates; FBLib's is watched by a task
    if (mclLogType != DISABLED) startMclLogger();
}

// PID Tuner, in LemLib's units as before (lateral_controller and angular_controller in configs.hpp,
// and in /usd/PIDValues.1239e). FBLib's chassis takes them converted, from its next motion.
static FBLIB::PIDGains lateralPID = lateral_controller;
static FBLIB::PIDGains angularPID = angular_controller;

void savePIDValues() {
    std::ofstream PID_Write("/usd/PIDValues.1239e");
    if (PID_Write.is_open()) PID_Write << lateralPID.kP << " " << lateralPID.kI << " " << lateralPID.kD << " " << angularPID.kP << " " << angularPID.kI << " " << angularPID.kD;
    PID_Write.close();
}

// PID Tuner
void runPIDTuner() {

    float forwardAmount = 20.0;
    float turnAmount = 90.0;
    bool managingLateral = true;

    // Retrive file count
    std::ifstream dataFileR("/usd/PIDValues.1239e");
    // If file exist, read from it
    if (dataFileR.is_open()) {
        dataFileR >> lateralPID.kP >> lateralPID.kI >> lateralPID.kD >> angularPID.kP >> angularPID.kI >> angularPID.kD;
        dataFileR.close();
    }

    while (true) {
        chassis.setLateralGains(lemlibLateralToFBLib(lateralPID));
        chassis.setAngularGains(lemlibAngularToFBLib(angularPID));

        // General Display
        pros::lcd::print(0, "Currently Managing: %s", managingLateral ? "LATERAL" : "ANGULAR");
        pros::lcd::print(2, "Lateral P: %.2f, I: %.2f, D: %.2f", lateralPID.kP, lateralPID.kI, lateralPID.kD);
        pros::lcd::print(3, "Angular P: %.2f, I: %.2f, D: %.2f", angularPID.kP, angularPID.kI, angularPID.kD);
        pros::lcd::print(4, "Forward Amount: %.2f in.", forwardAmount);
        pros::lcd::print(5, "Turn Amount: %.2f deg", turnAmount);
        pros::lcd::print(7, "Ready.");

        // Lateral Movement & PID Adjustment
        if (managingLateral) {
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
                forwardAmount += 2.0;
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
                forwardAmount -= 2.0;
            }
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
                lateralPID.kP += 0.1;
            }
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
                lateralPID.kP -= 0.1;
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
                lateralPID.kI += 0.05;
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
                lateralPID.kI -= 0.05;
            }
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
                lateralPID.kD += 0.1;
            }
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
                lateralPID.kD -= 0.1;
            }
        }
        // Angular PID Adjustment
        else {
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
                turnAmount += 5.0;
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
                turnAmount -= 5.0;
            }
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
                angularPID.kP += 0.1;
            }
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
                angularPID.kP -= 0.1;
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
                angularPID.kI += 0.05;
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
                angularPID.kI -= 0.05;
            }
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
                angularPID.kD += 0.1;
            }
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
                angularPID.kD -= 0.1;
            }
        }

        // Resets & Toggles
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
            pros::lcd::print(7, "Resetting...");
            chassis.turnToPoint(0, 0, 1000, {}, false);
            chassis.moveToPoint(0, 0, 2500, {}, false);
            chassis.turnToHeading(0, 1000, {}, false);
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            managingLateral = !managingLateral;
        }

        // Movements
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) {
            pros::lcd::print(7, "Moving to point...");
            chassis.setLateralGains(lemlibLateralToFBLib(lateralPID));
            moveForward(forwardAmount, 3000, 127, 1, false);
            savePIDValues();
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
            pros::lcd::print(7, "Turning to heading...");
            chassis.setAngularGains(lemlibAngularToFBLib(angularPID));
            auto p = chassis.getPose();
            chassis.turnToHeading(FBLIB::stdRadToVexDeg(p.theta)+turnAmount, 3000, {}, false);
            savePIDValues();
        }

        pros::delay(50);
    }
}

void partnerControllerVibrate() {

    static bool vibrated60 = false;
    static bool vibrated30 = false;
    static bool vibrated20 = false;

    double matchTime = 105 - (static_cast<double>(pros::millis()) / 1000);

    if (matchTime <= 60 && !vibrated60) {
        partner_controller.rumble(".");
        vibrated60 = true;
    }

    if (matchTime <= 30 && !vibrated30) {
        partner_controller.rumble(". .");
        vibrated30 = true;
    }

    if (matchTime <= 20 && !vibrated20) {
        partner_controller.rumble(". . .");
        vibrated20 = true;
    }
}
