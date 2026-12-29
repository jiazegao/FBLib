#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "pros/distance.hpp"
#include "pros/rtos.hpp"

#include "FBLib/Tracking/MclLog.hpp"
#include "FBLib/Tracking/Odom_Tracking.hpp"
#include "FBLib/Util/FastTrig.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// MclTracking — Monte Carlo Localization via particle filter
// ============================================================================
//
// Up to 2048 particles, each a possible (x, y) for the robot. The heading is
// odometry's (the IMU's): distance sensors can't improve on it. Each update:
//   1. predict: move every particle by the odometry since the last update,
//      plus noise;
//   2. weigh: compare each distance sensor's reading with what it would read
//      from each particle (a ray cast against the field map) and multiply
//      the particle's weight by how well they agree;
//   3. resample once the weight has gathered on a few particles;
//   4. pull odometry toward the particles' weighted mean (autoSync).
//
// Ported from team 1239E's 2026-27 MclTracking (six-bar branch, 12/4/26),
// tuned against 38 SD-card logs of their robot: readings are compared from
// where the robot was when they were taken (sensorLagMs); a reading the map
// can't explain costs a particle a bounded factor (faultTolerance), except
// one longer than the wall it should have hit; particles off the field or
// far from odometry are discarded; beams meeting a wall at a steep angle are
// ignored; and each beam is only tested against the map pieces it can reach.
//
// Typical usage:
//   MclTracking mcl(odom, distanceSensors, startPose, config);
//   mcl.startTracking();  // background task, every 25-35 ms
//   Pose est = mcl.getEstimate().first;
// ============================================================================

class MclTracking {
public:
    static constexpr int SENSOR_COUNT = MAX_DISTANCE_SENSORS;
    static constexpr int PARTICLE_MAX = 2048;
    static constexpr int NOISE_POOL_SIZE = 2048;  // a power of two, at least PARTICLE_MAX
    static constexpr int NOISE_MASK = NOISE_POOL_SIZE - 1;
    static constexpr int GAUSSIAN_LUT_SIZE = 2048; // over 0-4 sigma
    static constexpr int TIMING_WINDOW = 128;      // updates the timing stats cover

    // ========================================================================
    // Configuration
    // ========================================================================

    /// A reading this close from something this small is the robot itself
    /// (a claw or lift in front of the sensor), not the field
    struct NearCut {
        int belowMm{0};          // readings under this (mm)...
        int maxObjectSize{400};  // ...from an object no bigger than this (the
                                 //   sensor's 0-400 size estimate) are ignored
    };

    struct Config {
        // — Particles —
        int particleCount = 1024;            // at most PARTICLE_MAX
        int resampleThreshold = 512;         // N_eff below this resamples, once the robot has
                                             //   moved minResampleMove and is slower than
                                             //   maxResampleSpeed (not while turning on the spot)
        int criticalResampleThreshold = 256; // N_eff below this resamples regardless
        float minResampleMove = 5.0f;        // inches since the last resample
        float maxResampleSpeed = 40.0f;      // inches/second
        float resampleJitter = 0.75f;        // inches (standard deviation) added to each
                                             //   resampled particle; also setPose()'s spread
        std::uint32_t seed = 0;              // for the filter's random numbers. 0: a new one each
                                             //   time, from the hardware (in the simulator, from
                                             //   the run's seed, so a run repeats exactly); any
                                             //   other number gives the same numbers every time
        float collapseSpread = 4.0f;         // inches: when no particle explains anything
                                             //   (every weight ~0), re-seed around odometry
        float particleBound = 65.2f;         // the robot's centre can't be nearer a wall than
                                             //   the field half-width minus this: particles past
                                             //   it (on either axis) are discarded
        float maxDistFromOdom = 14.0f;       // particles farther than this from odometry are
                                             //   discarded, so MCL can't drag odometry further
                                             //   (0: no limit)

        // — Motion noise —
        // Each update, a particle moves by odometry's travel times (1 + noise
        // x variance), plus random sideways steps without a sideways sensor.
        float trackingWheelVariance = 0.03f; // tracking wheels
        float imeVariance = 0.05f;           // drive motor encoders (more slip)
        float horizDependentVarianceProp = 0.05f;  // no sideways wheel: x forward travel
        float horizConstantNoise = 0.10f;    // no sideways wheel: inches per update
        float missedSlideNoise = 2.0f;       // inches per update, on each axis without a tracking
                                             //   wheel, while a reading is longer than the wall it
                                             //   should have met: the robot has slid (shoved, or
                                             //   out of a bend) where odometry can't see it, and
                                             //   the particles have to find it again (0: off)

        // — Sensor model —
        float maxSensorRange = 100.0f;       // inches cast along each beam
        int maxReadingMm = 2000;             // longer readings are ignored: the sensor returns some
                                             //   out to ~2600 mm, unreliably (9999: nothing in range)
        float minSensorRange = 10.0f;        // mm: shorter readings are invalid
        int confidenceThreshold = 20;        // readings over 200 mm need this confidence (0-63);
                                             //   1239E's below 20 were a median 23" short
        float nearSigma = 0.787f;            // inches: a reading's sigma at or under 200 mm
        float farSigmaFraction = 0.05f;      // over 200 mm: this fraction of the reading, x 32 /
                                             //   confidence
        float sensorCountScaling = 0.5f;     // sigmas x sqrt(readings used x this), so more
                                             //   readings don't make the filter overconfident
        float faultTolerance = 0.20f;        // added to each reading's likelihood (0-1): a reading
                                             //   nothing on the map explains (a robot in the beam)
                                             //   costs a particle a bounded factor, not everything
        float longReadingTolerance = 0.05f;  // the same for a reading more than longReadingThreshold
                                             //   longer than the wall a particle expects: a beam
                                             //   can't pass through the wall, so that is stronger
                                             //   evidence against the particle
        float longReadingThreshold = 1.0f;   // inches
        float maxWallAngle = 50.0f;          // degrees off square: readings off a wall at a steeper
                                             //   angle are ignored (1239E's read 3" short at 50-60°)
        float sensorLagMs = 20.0f;           // readings are compared from where the robot was this
                                             //   long before. 1239E measured them 20-25 ms behind a
                                             //   wheel read; odometry trails such a read by a few
                                             //   ms, but 20-25 still worked best in the simulator
        std::array<NearCut, SENSOR_COUNT> nearCuts{};  // per sensor slot
        uint8_t highSensors = 0;             // bit i: slot i is mounted high (see FieldMap)

        // — Syncing odometry to the estimate —
        bool autoSync = true;
        float syncPropDriving = 0.35f;       // fraction of the gap closed per update while driving
        float syncPropIdle = 0.173f;         // and while stopped
        float drivingSpeed = 1.0f;           // inches/second: faster counts as driving

        // — The background task —
        float periodDrivingMs = 25.0f;       // update period while driving
        float periodIdleMs = 35.0f;          // and while stopped
        float minPauseMs = 15.0f;            // the task always sleeps at least this long between
                                             //   updates, even after one that overran, so it never
                                             //   takes the CPU from odometry and the motions
    };

    // ========================================================================
    // Field geometry (used for ray casting)
    // ========================================================================

    /// A segment or circle of the field. `group` >= 0 ties it to
    /// setFieldGroup(): it counts only while its group is present.
    struct LineObstacle {
        Pose p1, p2;
        int group{-1};
    };

    struct CircleObstacle {
        float x, y, radius;
        int group{-1};
    };

    static constexpr int MAX_FIELD_GROUPS = 64;

    /// The season's field elements. Each reading is expected to end at the
    /// first hit, searching outward in tiers:
    ///   1. elements at the sensor's height: sensors in Config::highSensors
    ///      see highLines/highCircles, the others lowLines/lowCircles
    ///      (e.g. low goal bases pass under high-mounted sensors);
    ///   2. only if nothing there: universalLines/universalCircles, which
    ///      every sensor sees (e.g. match loaders);
    ///   3. only if nothing there either: the walls (built in).
    /// Within a tier the nearest hit counts, but an earlier tier's hit beats
    /// a later tier's even if farther, so give the earlier tiers elements
    /// that are always nearer to the robot, such as goal bases in the middle
    /// of the field before loaders against the walls.
    struct FieldMap {
        std::vector<LineObstacle> highLines;
        std::vector<CircleObstacle> highCircles;
        std::vector<LineObstacle> lowLines;
        std::vector<CircleObstacle> lowCircles;
        std::vector<LineObstacle> universalLines;
        std::vector<CircleObstacle> universalCircles;
    };

    /// One place the robot may be (its heading is odometry's), and how likely
    struct Particle {
        float x{0.0f};
        float y{0.0f};
        float weight{1.0f};
    };

    /// Why a sensor's reading was or wasn't used in the last update
    enum class SensorStatus : uint8_t {
        None,           // no sensor in this slot
        Used,
        Disabled,       // disableSensor() / disableSensorFor()
        OutOfRange,     // nothing in range (or beyond maxReadingMm), or under minSensorRange
        NearCut,        // Config::nearCuts: the robot itself
        LowConfidence,  // over 200 mm with confidence under confidenceThreshold
        Obstacle,       // the beam crosses a disabling obstacle (setObstacles)
        WallAngle       // the beam meets the wall more than maxWallAngle off square
    };

    /// How the filter is doing, and what it costs. Time it on the Brain:
    /// 1239E's 2048-particle filter took 3.3-6.5 ms an update there at the
    /// median and up to 20 ms, roughly 20-30x a desktop PC.
    struct Stats {
        std::uint32_t updates{0};
        float computeMedianMs{0.0f};  // update() time over the last TIMING_WINDOW updates
        float computeP95Ms{0.0f};
        float computeMaxMs{0.0f};
        float periodMedianMs{0.0f};   // between the starts of consecutive updates
        float periodMaxMs{0.0f};
        float nEff{0.0f};             // effective particles after the last update
        int validParticles{0};        // particles that passed the bound and odometry gates
        int sensorsUsed{0};
        std::uint32_t resamples{0};
        std::uint32_t collapses{0};   // re-seeds around odometry (no particle explained anything)
        float syncProp{0.0f};         // what the last sync used (0: not syncing)
    };

    // ========================================================================
    // Construction
    // ========================================================================

    MclTracking(OdomTracking& odom,
                std::array<pros::Distance*, SENSOR_COUNT> distanceSensors,
                const Pose& startPose,
                const Config& config);

    ~MclTracking();

    // ========================================================================
    // Lifecycle
    // ========================================================================

    /// Start the background tracking task ("FBLib MCL"). In a project with
    /// vexsim's logger (vexsim_log.hpp, `vexsim logger add`) it tells the
    /// logger how long each update took, for vexsim's test of a Brain's speed
    void startTracking();

    /// Stop the background tracking task
    void stopTracking();

    /// Check if tracking task is running
    bool isTracking() const;

    // ========================================================================
    // Core MCL operations (update() runs them all; separately for testing)
    // ========================================================================

    /// Move the particles by the odometry accumulated since the last call
    void predict();

    /// Weigh the particles by the distance sensors' readings
    void updateWeights();

    /// Systematic low-variance resampling
    void resample();

    /// Weighted mean of the particles (heading: odometry's) and the effective
    /// number of particles, N_eff. The position is where the robot was as the
    /// last update began; Chassis::getPose() has what it drove since
    std::pair<Pose, float> getEstimate() const;

    /// Run one full iteration: predict, weigh, resample if needed, sync.
    /// Returns the new estimate. (The vexsim simulator draws the particles.)
    Pose update();

    // ========================================================================
    // Pose management
    // ========================================================================

    /// Re-seed the particles around a pose: a normal spread of `spread`
    /// inches (negative: Config::resampleJitter)
    void setPose(const Pose& pose, float spread = -1.0f);

    /// Scatter the particles over the whole field (deliberate relocalization;
    /// the field's symmetry makes this ambiguous)
    void uniformReset();

    /// Pull odometry's position toward the estimate (as autoSync does).
    /// Heading is left alone: the IMU is authoritative.
    void syncToOdometry();

    /// Turn syncing to odometry off (e.g. while pushing against another
    /// robot) and back on. The filter keeps running either way.
    void setSyncing(bool syncing);
    bool isSyncing() const;

    // ========================================================================
    // Sensors (slots 0-7)
    // ========================================================================

    void setDistanceSensors(const std::array<pros::Distance*, SENSOR_COUNT>& sensors);

    /// Sensor mount offsets (robot frame: x forward, y left, theta = where it
    /// points, CCW from forward)
    void setSensorMounts(const std::array<Pose, SENSOR_COUNT>& mounts);

    /// Per-sensor distance corrections (see SensorCalibration)
    void setSensorCalibration(const std::array<SensorCalibration, SENSOR_COUNT>& calibration);

    void enableSensor(int index);
    void disableSensor(int index);
    /// Ignore a sensor for a while (milliseconds, by the clock: the time MCL
    /// is stopped counts too)
    void disableSensorFor(int index, float durationMs);

    // ========================================================================
    // The field
    // ========================================================================

    /// Set the season's field elements (see FieldMap)
    void setFieldMap(const FieldMap& map);

    /// Elements tagged with this group (0-63) count only while it is present:
    /// e.g. a goal base that only blocks the beams once something is scored
    /// on it, or a pin that is removed from the field. All are present at
    /// first.
    void setFieldGroup(int group, bool present);
    bool fieldGroupPresent(int group) const;

    /// Disabling obstacles: a sensor whose beam (up to maxSensorRange)
    /// crosses one is ignored for that update, e.g. to keep the sensors off
    /// the far side of the field. The vectors must outlive the tracking. The
    /// vexsim simulator draws them on its field (Simulator.hpp).
    void setObstacles(const std::vector<LineObstacle>* lineObstacles = nullptr,
                      const std::vector<CircleObstacle>* circleObstacles = nullptr);

    /// What sensor `slot` should read with the robot at `pose`: the distance
    /// to the first field element or wall in its beam (maxSensorRange if
    /// nothing is in range), and whether that is a wall. Useful for checking
    /// a field map against real readings.
    std::pair<float, bool> expectedReading(const Pose& pose, int slot) const;

    /// Tracking wheel drift compensation (inches per second)
    void setDrift(float verticalDrift, float horizontalDrift);

    // ========================================================================
    // Logging
    // ========================================================================

    /// What a log holds besides the updates themselves
    struct LogOptions {
        int particles = 1;       // particles logged each update (1239E's logs: 1), evenly
                                 //   spaced through the set; up to MclLogUpdate::MAX_PARTICLES
        // The log's two bit masks, as 1239E's logs have them: the pins and
        // cups taken off the field, and the alliance bases scored on
        int absentGroup = -1;    // "pins off": bit k is set while field group
        int absentCount = 0;     //   absentGroup + k is absent (up to 24 bits)
        int presentGroup = -1;   // "bases scored": bit k is set while field group
        int presentCount = 0;    //   presentGroup + k is present
        float wheelDiameter = 2.75f;  // inches: the travel is logged as a tracking wheel's degrees
    };

    /// Log every update to a file, in the format of team 1239E's MCL logs
    /// (MclLog.hpp), which their visualizer and the vexsim simulator read.
    /// "/usd/..." is the SD card; MclLog::nextPath() gives the next numbered
    /// name there. False if the file can't be opened (no card). The MCL task
    /// only queues each update: a task of the log's own does the writing.
    bool startLog(const std::string& path, const LogOptions& options);
    bool startLog(const std::string& path);
    void stopLog();
    bool isLogging() const { return mLog.isOpen(); }
    /// The file being written; empty when not logging
    std::string logPath() const;

    /// A number of your choosing, in every update's stats from now on: to
    /// find a moment of the routine in the log
    void setLogMarker(int marker) { mLogMarker = marker; }

    // ========================================================================
    // Accessors
    // ========================================================================

    /// The configuration it was made with (it never changes)
    const Config& config() const { return mConfig; }

    /// The raw estimate (before syncing)
    Pose getRawEstimate() const;

    /// Standard deviation of the particles' X and Y positions (inches): how
    /// spread out the filter's belief is.
    std::pair<float, float> spread() const;

    /// The last update's readings (inches, calibrated), index 0-7
    const std::array<float, SENSOR_COUNT>& sensorReadings() const { return mSensorReadingsInch; }

    /// Whether each sensor's reading was used in the last update
    const std::array<bool, SENSOR_COUNT>& validSensors() const { return mValidSensors; }

    /// Why each sensor's reading was or wasn't used in the last update. The
    /// vexsim simulator is told after each update (Simulator.hpp).
    std::array<SensorStatus, SENSOR_COUNT> sensorStatus() const;

    Stats stats() const;

private:
    friend struct MclTestAccess;  // tests/test_mcl.cpp checks the culled ray casts against the full map

    // ========================================================================
    // Internal types
    // ========================================================================

    struct Trig {
        float cosVal, sinVal;
    };

    struct RayHit {
        float distance;  // maxSensorRange if nothing is in range
        bool wall;
    };

    /// One beam direction's share of the map this update: only the pieces a
    /// beam from anywhere among the particles could reach
    struct Candidates {
        std::vector<const LineObstacle*> lines;      // tier 1 (the sensor's height)
        std::vector<const CircleObstacle*> circles;
        std::vector<const LineObstacle*> universalLines;  // tier 2
        std::vector<const CircleObstacle*> universalCircles;
        std::vector<const LineObstacle*> walls;      // tier 3
    };

    /// Where the beams start and point this update (shared by all particles:
    /// they share the heading)
    struct Beam {
        float offsetX, offsetY;  // from a particle's position to the sensor, field frame
        float cosVal, sinVal;    // direction
    };

    // ========================================================================
    // Ray casting
    // ========================================================================

    float intersectLine(float rayX, float rayY, const LineObstacle& wall,
                        float maxRange, float rayCos, float raySin) const;
    float intersectCircle(float rayX, float rayY, const CircleObstacle& circle,
                          float maxRange, float dx, float dy) const;
    bool present(int group) const;
    /// First hit along a beam, by FieldMap's tiers, over the whole map
    RayHit castRay(float rayX, float rayY, float rayCos, float raySin, bool highSensor) const;
    /// The same over one sensor's candidates
    RayHit castRayCulled(float rayX, float rayY, const Beam& beam, const Candidates& c) const;
    /// Fill `c` with the map pieces a beam in direction `beam` starting in
    /// the box [x0, x1] x [y0, y1] could hit
    void buildCandidates(Candidates& c, const Beam& beam, bool highSensor,
                         float x0, float x1, float y0, float y1) const;

    void buildGaussianLUT();
    float likelihood(float z) const;  // exp(-z²/2) from the LUT, 0 past 4 sigma

    // ========================================================================
    // Noise generation
    // ========================================================================

    float nextNoise();
    /// Point nextNoise() at the given particle's draws for this step
    void seekNoise(int particle);
    void regenerateNoise();

    // ========================================================================
    // Unlocked implementations (caller holds mMutex)
    // ========================================================================

    void initParticlesAround(const Pose& pose, float spread);
    void scatterParticles();
    void predictUnlocked(float dtMs);
    void updateWeightsUnlocked(float dtMs);
    /// missedSlideNoise: spread the particles on the axes no tracking wheel measures
    void spreadUnseenUnlocked();
    void resampleUnlocked();
    std::pair<Pose, float> estimateUnlocked() const;
    /// Normalize the weights; false (after re-seeding) if they collapsed
    bool normalizeUnlocked(float& nEff);
    void syncUnlocked();
    std::pair<float, float> spreadUnlocked() const;
    /// Finish this update's entry in the log and queue it
    void logUpdateUnlocked(float dtMs, bool resampled, bool collapsed, float nEff, std::uint64_t startUs);
    void recordTiming(std::uint32_t computeUs, std::uint32_t periodUs);

    void run();

    // ========================================================================
    // Member variables
    // ========================================================================

    Config mConfig;
    OdomTracking& mOdom;
    std::array<pros::Distance*, SENSOR_COUNT> mDistanceSensors;
    std::array<SensorCalibration, SENSOR_COUNT> mCalibration{};

    // Sensor state (the last update)
    std::array<bool, SENSOR_COUNT> mValidSensors{};
    std::array<SensorStatus, SENSOR_COUNT> mSensorStatus{};
    std::array<int, SENSOR_COUNT> mSensorReadingsMm{};
    std::array<float, SENSOR_COUNT> mSensorReadingsInch{};
    std::array<int, SENSOR_COUNT> mSensorConfs{};
    std::array<bool, SENSOR_COUNT> mDisabledSensors{};
    std::array<std::uint64_t, SENSOR_COUNT> mDisabledUntilUs{};  // by pros::micros() (0: not timed)

    // The field
    FieldMap mFieldMap;
    std::uint64_t mAbsentGroups{0};
    const std::vector<LineObstacle>* mLineObstacles{nullptr};
    const std::vector<CircleObstacle>* mCircleObstacles{nullptr};

    // Particles (double-buffered for resampling)
    std::array<Particle, PARTICLE_MAX> mParticlesA;
    std::array<Particle, PARTICLE_MAX> mParticlesB;
    std::array<Particle, PARTICLE_MAX>* mParticles{&mParticlesA};
    std::array<Particle, PARTICLE_MAX>* mNewParticles{&mParticlesB};
    std::array<Candidates, SENSOR_COUNT> mCandidates;

    alignas(64) float mGaussianLUT[GAUSSIAN_LUT_SIZE + 1]{};

    // Sensor mounts (robot frame)
    std::array<Pose, SENSOR_COUNT> mSensorMounts{};

    // Noise pool
    alignas(64) std::array<float, NOISE_POOL_SIZE> mNoisePool{};
    int mNoiseBase{0};  // where this predict()/resample() starts reading
    int mNoiseIdx{0};
    int mRegenIdx{0};
    std::mt19937 mGen;
    std::normal_distribution<float> mDist;

    // Drift compensation (inches per second)
    float mVertDriftPerSec{0.0f};
    float mHorizDriftPerSec{0.0f};

    // The last motion step, for the sensor lag (field frame)
    float mStepX{0.0f}, mStepY{0.0f}, mStepTheta{0.0f};
    float mStepVert{0.0f}, mStepHoriz{0.0f};  // the same step in the robot's frame (left +)
    float mLatestSpeed{0.0f};  // inches/second

    // Estimate and filter state
    Pose mLastResamplePose{};
    Pose mRawEstimate{};
    Pose mOdomThen{};  // odometry's pose at the moment mRawEstimate is of (as the last
                       // update began), with what syncing has moved it since
    float mLastNEff{0.0f};
    int mValidParticles{0};
    int mSensorsUsed{0};
    bool mSyncing{true};
    float mLastSyncProp{0.0f};
    std::uint32_t mUpdates{0};
    std::uint32_t mResamples{0};
    std::uint32_t mCollapses{0};

    // Timing (pros::micros)
    std::uint64_t mLastUpdateStartUs{0};
    std::array<std::uint32_t, TIMING_WINDOW> mComputeUs{};
    std::array<std::uint32_t, TIMING_WINDOW> mPeriodUs{};
    int mTimingCount{0};
    int mPeriodCount{0};

    // The log (startLog): the update being put together, and what it counts
    LogOptions mLogOptions;
    MclLogUpdate mLogUpdate;
    float mLogVertIn{0.0f}, mLogHorizIn{0.0f};  // travel since the log began
    std::uint32_t mSetPoseCount{0};
    std::atomic<int> mLogMarker{0};

    // Guards everything above: the MCL task and user tasks (setPose, sensor
    // and obstacle changes) touch it concurrently. Lock order: this mutex,
    // then OdomTracking's.
    mutable pros::Mutex mMutex;

    // Its queue has a lock of its own; opened and closed under mMutex
    MclLog mLog;

    // Background task. mRunning is written by stopTracking() (caller task)
    // and read by run() (worker task).
    pros::Task* mTask{nullptr};
    std::atomic<bool> mRunning{false};
};

}  // namespace FBLIB
