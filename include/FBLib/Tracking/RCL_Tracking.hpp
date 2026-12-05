#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <utility>
#include <vector>

#include "pros/distance.hpp"
#include "pros/rtos.hpp"

#include "FBLib/Tracking/Odom_Tracking.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// RclTracking — wall-distance localization with V5 distance sensors
// ============================================================================
//
// A distance sensor pointed square at a field wall measures one coordinate of
// the robot: X from an east/west wall, Y from a north/south one. RCL keeps an
// estimate of the robot's position from such fixes:
//
//   estimate = last fix + the odometry's motion since that fix
//
// Each update() takes a new fix per axis from the mean of the sensors that
// measure it. Only readings within maxDelta of the estimate count (a robot
// in the beam, a misread), and a fix that would move the estimate less than
// minDelta is skipped (sensor noise). With autoSync, the odometry is pulled
// toward the estimate at up to maxSyncPerSec.
//
// A reading is only used when the sensor points within angleTolerance of
// square to a wall, reads at most 2000 mm (with confidenceThreshold beyond
// 200 mm), and no obstacle (e.g. a goal base) lies between it and the wall.
//
// For a one-off correction at a known spot, such as the start of a route, use
// Chassis::resetFromSensor(), which also re-centres MCL on the result.
// ============================================================================

/// Which coordinate a single sensor constrains.
/// A sensor pointed at an east/west wall determines X; a sensor pointed at a
/// north/south wall determines Y.  A single distance sensor cannot determine
/// both coordinates — the unconstrained coordinate must come from another
/// sensor or from odometry.
enum class CoordType { X, Y, INVALID };

class RclTracking {
public:
    // ========================================================================
    // RclSensor — a single distance sensor with known mount pose
    // ========================================================================

    struct RclSensor {
        pros::Distance* sensor{nullptr};
        Pose mountOffset;          // robot-frame offset (x=forward, y=left, theta=pointing angle)
        bool enabled{true};

        // Computed world-space values (updated each cycle)
        float worldX{0.0f}, worldY{0.0f};
        float rayCos{0.0f}, raySin{0.0f};
        float worldHeading{0.0f};  // world-frame ray direction (radians)
        int readingMm{0};
        float readingInch{0.0f};
        int confidence{0};
        bool valid{false};         // usable reading of a wall, at the last update
    };

    // ========================================================================
    // Obstacle types (can block a sensor's view of field walls)
    // ========================================================================

    struct LineObstacle {
        float x1, y1, x2, y2;
        float lifetimeMs = 0.0f;  // 0 = permanent, >0 = temporary
    };

    struct CircleObstacle {
        float x, y, radius;
        float lifetimeMs = 0.0f;
    };

    // ========================================================================
    // Configuration
    // ========================================================================

    struct Config {
        int sensorCount = MAX_DISTANCE_SENSORS;  // informational: configured sensors (all slots are scanned)
        float updatePeriodMs = 40.0f;      // background task interval
        float angleTolerance = 10.0f;      // degrees — sensor ray must be within this
                                           //   of a wall axis (0°, 90°, 180°, 270°)
        int confidenceThreshold = 60;      // min V5 sensor confidence (0-63) for
                                           //   readings beyond 200 mm
        bool autoSync = true;              // pull the odometry toward the estimate
        float maxSyncPerSec = 3.0f;        // inches per second autoSync may move it
        float minDelta = 0.5f;             // inches: a fix moving the estimate less
                                           //   than this is skipped (noise)
        float maxDelta = 4.0f;             // inches: readings further than this from
                                           //   the estimate are ignored
    };

    // ========================================================================
    // Constructor / Destructor
    // ========================================================================

    RclTracking(OdomTracking& odom, const Config& config);
    ~RclTracking();

    // ========================================================================
    // Sensor management
    // ========================================================================

    /// Add/replace a sensor at the given index
    void setSensor(int index, pros::Distance* sensor, const Pose& mountOffset);

    /// Configure all sensors from parallel arrays (distance sensors + mount offsets).
    /// Non-null distance entries are enabled with the corresponding mount offset;
    /// null entries are disabled. sensorCount is set to the count of
    /// non-null entries (minimum 1, maximum MAX_DISTANCE_SENSORS).
    /// Per-sensor distance corrections (see SensorCalibration)
    void setSensorCalibration(const std::array<SensorCalibration, MAX_DISTANCE_SENSORS>& calibration);

    void configureSensors(const std::array<pros::Distance*, MAX_DISTANCE_SENSORS>& sensors,
                          const std::array<Pose, MAX_DISTANCE_SENSORS>& mounts);

    /// Enable/disable a specific sensor
    void enableSensor(int index);
    void disableSensor(int index);
    void disableSensorFor(int index, float durationMs);

    // ========================================================================
    // Obstacle management
    // ========================================================================

    /// Add an obstacle that can block sensor lines-of-sight
    void addLineObstacle(float x1, float y1, float x2, float y2, float lifetimeMs = 0.0f);
    void addCircleObstacle(float x, float y, float radius, float lifetimeMs = 0.0f);
    void clearObstacles();

    // ========================================================================
    // Core RCL operations
    // ========================================================================

    /// One update: read the sensors, take a fix (see the class comment) and,
    /// with autoSync, one sync step. The tracking task calls this every
    /// updatePeriodMs.
    void update();

    /// Update world-space positions of all sensors based on current robot pose
    void updateSensorPoses(const Pose& robotPose);

    /// Validate a sensor reading (range, confidence, obstacle intersection)
    bool isValidReading(int index) const;

    /// Compute robot coordinate from a single sensor intersecting a field wall.
    /// A sensor pointed at an east/west wall returns X; at a north/south wall
    /// returns Y.  A single distance sensor can only constrain one dimension.
    /// Returns {CoordType, coordinate} — CoordType::INVALID if no valid intersection.
    /// Uses the poses from the last updateSensorPoses().
    std::pair<CoordType, float> getBotCoordFromSensor(int index) const;

    /// The same with the sensor placed by `robotPose`, from its readings
    /// averaged over `averageMs` (blocking; keep the robot still) or, with 0,
    /// its current reading. Changes no estimate.
    std::pair<CoordType, float> getBotCoordFromSensor(int index, const Pose& robotPose, uint32_t averageMs = 0);

    /// Derive robot position from all valid sensors.
    /// X and Y are independently averaged from sensors that constrain each axis.
    /// When no sensor constrains an axis, the odometry value is used.
    /// Returns {pose, numSensorsUsed}
    std::pair<Pose, int> computePose() const;

    // ========================================================================
    // Lifecycle
    // ========================================================================

    /// Start background localization task
    void startTracking();

    /// Stop background task
    void stopTracking();

    /// Check if running
    bool isTracking() const;

    // ========================================================================
    // Accumulation: one fix from readings averaged over a window
    // ========================================================================

    /// Start a window: while it lasts, the tracking task only collects
    /// readings (with tracking stopped, use accumulateFor()).
    void startAccumulating();

    /// End the window and take one fix from each sensor's average (the usual
    /// checks, minDelta and maxDelta apply). With `applyToOdometry` the
    /// odometry then jumps to the estimate. Returns how many sensors the fix
    /// used (0: no fix).
    int stopAccumulating(bool applyToOdometry = true);

    /// startAccumulating(), collect readings for `ms` (in this task when
    /// tracking is stopped), stopAccumulating(). Blocks; keep the robot still.
    int accumulateFor(uint32_t ms, bool applyToOdometry = true);

    bool isAccumulating() const { return mAccumulating.load(); }

    // ========================================================================
    // Sync
    // ========================================================================

    /// One sync step: move the odometry toward the estimate by at most
    /// maxSyncPerSec x updatePeriodMs.
    void syncUpdate();

    void setMaxSyncPerSec(float inchesPerSec);

    /// Directly set pose from the best available sensor reading (for initialization)
    bool updateBotPoseFromBestSensor();

    /// Make `pose` the latest fix (called by Chassis::setPose and friends, so
    /// the estimate follows the pose you set)
    void setRclPose(const Pose& pose);

    // ========================================================================
    // Accessors
    // ========================================================================

    /// Live sensor state, written by the tracking task (advanced/debug use).
    const std::array<RclSensor, MAX_DISTANCE_SENSORS>& sensors() const { return mSensors; }
    /// The estimate: the latest fix plus the odometry's motion since
    Pose latestEstimate() const;
    /// Sensors the latest fix used
    int activeSensorCount() const { return mActiveSensorCount.load(); }

private:
    // ========================================================================
    // Unlocked implementations (caller holds mMutex)
    // ========================================================================

    void updateSensorPosesUnlocked(const Pose& robotPose);
    void placeSensorUnlocked(int index, const Pose& robotPose);
    /// Range and confidence: what a reading alone can tell
    bool readingUsable(int mm, int confidence) const;
    /// Pointing square at a wall with no obstacle in between
    bool viewClearUnlocked(int index) const;
    bool isValidReadingUnlocked(int index) const;
    std::pair<CoordType, float> coordUnlocked(int index, float readingInch) const;
    std::pair<CoordType, float> botCoordUnlocked(int index) const;
    std::pair<Pose, int> computePoseUnlocked() const;
    Pose estimateUnlocked(const Pose& odomPose) const;
    /// Take a fix from these readings (inches, < 0 = none); returns the
    /// number of sensors used
    int fixUnlocked(const std::array<float, MAX_DISTANCE_SENSORS>& readingsInch);
    void sampleUnlocked();
    void tickTimersUnlocked();
    void syncUnlocked();

    // ========================================================================
    // Ray intersection helper
    // ========================================================================

    // Note: field wall geometry is defined in Util.hpp (Field::FIELD_HALF_WALL).
    // getBotCoordFromSensor() determines which wall the ray hits and derives
    // the constrained coordinate (X from east/west walls, Y from north/south).

    /// Line-line intersection: ray from (rx,ry) with direction (cos,sin) × line segment
    /// Returns distance along ray, or maxRange if no intersection
    float intersectLineSegment(float rx, float ry, float rCos, float rSin,
                                float x1, float y1, float x2, float y2,
                                float maxRange) const;

    /// The wall a ray meets first: {1 = north (+Y), 2 = east (+X),
    /// 3 = south, 4 = west, or -1 for none; distance along the ray}
    static std::pair<int, float> wallHit(float x, float y, float rayCos, float raySin);

    // ========================================================================
    // Background task
    // ========================================================================

    static void taskLoop(void* param);
    void run();

    // ========================================================================
    // Members
    // ========================================================================

    Config mConfig;
    OdomTracking& mOdom;
    std::array<RclSensor, MAX_DISTANCE_SENSORS> mSensors;
    std::array<SensorCalibration, MAX_DISTANCE_SENSORS> mCalibration{};
    std::vector<LineObstacle> mLineObstacles;
    std::vector<CircleObstacle> mCircleObstacles;

    // The estimate is mFix + (odometry - mOdomAtFix), per axis
    Pose mFix;
    Pose mOdomAtFix;
    std::array<Pose, MAX_DISTANCE_SENSORS> mPlacedFrom{};  // the robot pose each sensor was last placed by
    std::atomic<int> mActiveSensorCount{0};

    // Accumulation window
    std::atomic<bool> mAccumulating{false};
    std::array<double, MAX_DISTANCE_SENSORS> mSumMm{};
    std::array<int, MAX_DISTANCE_SENSORS> mSamples{};

    // Timed disable support
    std::array<float, MAX_DISTANCE_SENSORS> mDisableTimers{};

    // Guards sensors, obstacles and the estimate: user tasks add/clear
    // obstacles and reconfigure sensors while the tracking task iterates them
    // (a vector reallocated mid-iteration is a use-after-free).
    // Lock order: this mutex, then OdomTracking's.
    mutable pros::Mutex mMutex;

    // mRunning is atomic: written by stopTracking() (caller task), read by
    // the loop in run() (worker task) — a cross-task flag.
    pros::Task* mTask{nullptr};
    std::atomic<bool> mRunning{false};
};

}  // namespace FBLIB
