#include "FBLib/Tracking/RCL_Tracking.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>

namespace FBLIB {

// ============================================================================
// Ray-line intersection
// ============================================================================

float RclTracking::intersectLineSegment(float rx, float ry,
                                         float rCos, float rSin,
                                         float x1, float y1,
                                         float x2, float y2,
                                         float maxRange) const {
    float xMin = std::min(x1, x2);
    float xMax = std::max(x1, x2);
    float yMin = std::min(y1, y2);
    float yMax = std::max(y1, y2);

    if ((rCos > 0.0f && rx > xMax) || (rCos < 0.0f && rx < xMin) ||
        (rSin > 0.0f && ry > yMax) || (rSin < 0.0f && ry < yMin)) {
        return maxRange;
    }

    float x3 = rx, y3 = ry;
    float x4 = rx + rCos * maxRange;
    float y4 = ry + rSin * maxRange;

    float den = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
    if (std::fabs(den) < 1e-6f) return maxRange;

    float t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / den;
    float u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / den;

    if (t >= 0.0f && t <= 1.0f && u >= 0.0f && u <= 1.0f) {
        return u * maxRange;
    }
    return maxRange;
}

// ============================================================================
// Constructor / Destructor
// ============================================================================

RclTracking::RclTracking(OdomTracking& odom, const Config& config)
    : mConfig(config), mOdom(odom) {}

RclTracking::~RclTracking() {
    stopTracking();
}

// ============================================================================
// Sensor management
// ============================================================================

void RclTracking::setSensor(int index, pros::Distance* sensor, const Pose& mountOffset) {
    if (index < 0 || index >= MAX_DISTANCE_SENSORS) return;
    std::lock_guard<pros::Mutex> lock(mMutex);
    mSensors[index].sensor = sensor;
    mSensors[index].mountOffset = mountOffset;
    mSensors[index].enabled = true;
}

void RclTracking::setSensorCalibration(const std::array<SensorCalibration, MAX_DISTANCE_SENSORS>& calibration) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mCalibration = calibration;
}

void RclTracking::configureSensors(const std::array<pros::Distance*, MAX_DISTANCE_SENSORS>& sensors,
                                     const std::array<Pose, MAX_DISTANCE_SENSORS>& mounts) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    int activeCount = 0;
    for (int i = 0; i < MAX_DISTANCE_SENSORS; i++) {
        if (sensors[i] != nullptr) {
            mSensors[i].sensor       = sensors[i];
            mSensors[i].mountOffset  = mounts[i];
            mSensors[i].enabled      = true;
            mDisableTimers[i]        = 0.0f;
            activeCount++;
        } else {
            mSensors[i].sensor       = nullptr;
            mSensors[i].mountOffset  = {};
            mSensors[i].enabled      = false;
            mDisableTimers[i]        = 0.0f;
        }
    }
    // Informational only — every slot is scanned (null/disabled ones are
    // skipped), so sensors don't have to sit in the first `count` slots.
    mConfig.sensorCount = activeCount;
}

void RclTracking::enableSensor(int index) {
    if (index < 0 || index >= MAX_DISTANCE_SENSORS) return;
    std::lock_guard<pros::Mutex> lock(mMutex);
    mSensors[index].enabled = true;
}

void RclTracking::disableSensor(int index) {
    if (index < 0 || index >= MAX_DISTANCE_SENSORS) return;
    std::lock_guard<pros::Mutex> lock(mMutex);
    mSensors[index].enabled = false;
}

void RclTracking::disableSensorFor(int index, float durationMs) {
    if (index < 0 || index >= MAX_DISTANCE_SENSORS) return;
    std::lock_guard<pros::Mutex> lock(mMutex);
    mSensors[index].enabled = false;
    mDisableTimers[index] = durationMs;
}

// ============================================================================
// Obstacle management
// ============================================================================

void RclTracking::addLineObstacle(float x1, float y1, float x2, float y2, float lifetimeMs) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mLineObstacles.push_back({x1, y1, x2, y2, lifetimeMs});
}

void RclTracking::addCircleObstacle(float x, float y, float radius, float lifetimeMs) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mCircleObstacles.push_back({x, y, radius, lifetimeMs});
}

void RclTracking::clearObstacles() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mLineObstacles.clear();
    mCircleObstacles.clear();
}

// ============================================================================
// Geometry
// ============================================================================

namespace {
constexpr int MAX_RANGE_MM = 2000;    // the V5 sensor's range; beyond it reports 9999
constexpr int RATED_BEYOND_MM = 200;  // it only rates (confidence) readings beyond this
constexpr uint32_t SAMPLE_MS = 10;    // how often accumulation collects readings
}  // namespace

std::pair<int, float> RclTracking::wallHit(float x, float y, float rayCos, float raySin) {
    const float w = Field::FIELD_HALF_WALL;
    float best = 1e9f;
    int wall = -1;
    if (std::fabs(rayCos) > 1e-6f) {
        const float east = (w - x) / rayCos;
        if (east > 0.0f && east < best) { best = east; wall = 2; }
        const float west = (-w - x) / rayCos;
        if (west > 0.0f && west < best) { best = west; wall = 4; }
    }
    if (std::fabs(raySin) > 1e-6f) {
        const float north = (w - y) / raySin;
        if (north > 0.0f && north < best) { best = north; wall = 1; }
        const float south = (-w - y) / raySin;
        if (south > 0.0f && south < best) { best = south; wall = 3; }
    }
    return {wall, best};
}

// ============================================================================
// updateSensorPoses()
// ============================================================================

void RclTracking::updateSensorPoses(const Pose& robotPose) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    updateSensorPosesUnlocked(robotPose);
}

void RclTracking::updateSensorPosesUnlocked(const Pose& robotPose) {
    for (int i = 0; i < MAX_DISTANCE_SENSORS; i++) {
        auto& s = mSensors[i];
        if (!s.enabled || s.sensor == nullptr) {
            s.valid = false;
            continue;
        }
        placeSensorUnlocked(i, robotPose);
        s.readingMm = s.sensor->get();
        s.readingInch = mCalibration[i].apply(s.readingMm * MM_TO_INCH);
        s.confidence = s.sensor->get_confidence();
    }
}

void RclTracking::placeSensorUnlocked(int index, const Pose& robotPose) {
    auto& s = mSensors[index];
    // Rotate the mount offset into the field frame
    const float rCos = std::cos(robotPose.theta);
    const float rSin = std::sin(robotPose.theta);
    s.worldX = robotPose.x + (s.mountOffset.x * rCos - s.mountOffset.y * rSin);
    s.worldY = robotPose.y + (s.mountOffset.x * rSin + s.mountOffset.y * rCos);
    s.worldHeading = robotPose.theta + s.mountOffset.theta;
    s.rayCos = std::cos(s.worldHeading);
    s.raySin = std::sin(s.worldHeading);
    mPlacedFrom[index] = robotPose;
}

// ============================================================================
// isValidReading()
// ============================================================================

bool RclTracking::isValidReading(int index) const {
    if (index < 0 || index >= MAX_DISTANCE_SENSORS) return false;
    std::lock_guard<pros::Mutex> lock(mMutex);
    return isValidReadingUnlocked(index);
}

bool RclTracking::readingUsable(int mm, int confidence) const {
    // 9999 = nothing in range; PROS_ERR = unplugged. The sensor only rates
    // (gives a confidence for) readings beyond 200 mm.
    if (mm < 1 || mm > MAX_RANGE_MM) return false;
    return mm <= RATED_BEYOND_MM || confidence >= mConfig.confidenceThreshold;
}

bool RclTracking::viewClearUnlocked(int index) const {
    const auto& s = mSensors[index];

    // The ray must be near-square to a wall (within angleTolerance of 0°, 90°,
    // 180° or 270°): further off, a small heading error becomes a large
    // distance error.
    float angleTolRad = degToRad(mConfig.angleTolerance);
    float angleMod = std::fmod(std::fabs(s.worldHeading), HALF_PI);
    if (angleMod > angleTolRad && angleMod < HALF_PI - angleTolRad) {
        return false;
    }

    const auto [wall, wallDist] = wallHit(s.worldX, s.worldY, s.rayCos, s.raySin);
    if (wall < 0) return false;

    // No known obstacle between the sensor and the wall. If there is one,
    // the reading is the obstacle, something unknown in front of it, or the
    // wall seen past an obstacle that isn't where it was said to be: none of
    // them a reading to trust.
    for (const auto& obs : mLineObstacles) {
        float dist = intersectLineSegment(s.worldX, s.worldY, s.rayCos, s.raySin,
                                          obs.x1, obs.y1, obs.x2, obs.y2, wallDist);
        if (dist < wallDist) return false;
    }
    for (const auto& obs : mCircleObstacles) {
        float fx = s.worldX - obs.x;
        float fy = s.worldY - obs.y;
        float b = fx * s.rayCos + fy * s.raySin;
        float c = fx * fx + fy * fy - obs.radius * obs.radius;
        float disc = b * b - c;
        if (disc < 0.0f) continue;
        float root = std::sqrt(disc);
        // The ray is inside the circle from -b - root to -b + root
        if (-b + root >= 0.0f && -b - root <= wallDist) return false;
    }
    return true;
}

bool RclTracking::isValidReadingUnlocked(int index) const {
    const auto& s = mSensors[index];
    if (!s.enabled || s.sensor == nullptr) return false;
    return readingUsable(s.readingMm, s.confidence) && viewClearUnlocked(index);
}

// ============================================================================
// getBotCoordFromSensor()
// ============================================================================

std::pair<CoordType, float> RclTracking::getBotCoordFromSensor(int index) const {
    if (index < 0 || index >= MAX_DISTANCE_SENSORS) return {CoordType::INVALID, 0.0f};
    std::lock_guard<pros::Mutex> lock(mMutex);
    return botCoordUnlocked(index);
}

std::pair<CoordType, float> RclTracking::getBotCoordFromSensor(int index, const Pose& robotPose,
                                                               uint32_t averageMs) {
    if (index < 0 || index >= MAX_DISTANCE_SENSORS) return {CoordType::INVALID, 0.0f};
    double sumMm = 0.0;
    int samples = 0;
    const uint32_t start = pros::millis();
    while (true) {
        {
            std::lock_guard<pros::Mutex> lock(mMutex);
            const auto& s = mSensors[index];
            if (!s.enabled || s.sensor == nullptr) return {CoordType::INVALID, 0.0f};
            const int mm = s.sensor->get();
            if (readingUsable(mm, s.sensor->get_confidence())) {
                sumMm += mm;
                samples++;
            }
        }
        if (pros::millis() - start >= averageMs) break;
        pros::delay(SAMPLE_MS);
    }
    if (samples == 0) return {CoordType::INVALID, 0.0f};

    std::lock_guard<pros::Mutex> lock(mMutex);
    placeSensorUnlocked(index, robotPose);
    if (!viewClearUnlocked(index)) return {CoordType::INVALID, 0.0f};
    return coordUnlocked(index, mCalibration[index].apply(static_cast<float>(sumMm / samples) * MM_TO_INCH));
}

std::pair<CoordType, float> RclTracking::botCoordUnlocked(int index) const {
    if (!isValidReadingUnlocked(index)) return {CoordType::INVALID, 0.0f};
    return coordUnlocked(index, mSensors[index].readingInch);
}

std::pair<CoordType, float> RclTracking::coordUnlocked(int index, float reading) const {
    // ========================================================================
    // Derive robot coordinate from a single sensor intersecting a field wall.
    //
    // A distance sensor pointed at a wall determines ONE spatial dimension:
    //   • east/west wall → X coordinate
    //   • north/south wall → Y coordinate
    //
    // The unconstrained coordinate is NOT returned — it must come from
    // another sensor or from odometry.  This is physically necessary:
    // a single ray-to-wall distance cannot constrain the axis parallel
    // to the wall.
    //
    // Where the sensor must be for that reading (wall - ray * reading), less
    // its offset from the robot's centre (from the pose it was placed by).
    // ========================================================================
    const auto& s = mSensors[index];
    const Pose& from = mPlacedFrom[index];
    const float w = Field::FIELD_HALF_WALL;
    switch (wallHit(s.worldX, s.worldY, s.rayCos, s.raySin).first) {
        case 1: return {CoordType::Y, w - s.raySin * reading - (s.worldY - from.y)};   // north
        case 2: return {CoordType::X, w - s.rayCos * reading - (s.worldX - from.x)};   // east
        case 3: return {CoordType::Y, -w - s.raySin * reading - (s.worldY - from.y)};  // south
        case 4: return {CoordType::X, -w - s.rayCos * reading - (s.worldX - from.x)};  // west
        default: return {CoordType::INVALID, 0.0f};
    }
}

// ============================================================================
// computePose()
// ============================================================================

std::pair<Pose, int> RclTracking::computePose() const {
    std::lock_guard<pros::Mutex> lock(mMutex);
    return computePoseUnlocked();
}

std::pair<Pose, int> RclTracking::computePoseUnlocked() const {
    // Independently average X and Y coordinates from different sensors.
    // A sensor pointed at an east/west wall constrains X; a sensor pointed
    // at a north/south wall constrains Y.  The two axes are independent —
    // a sensor that determines X says nothing about Y (and vice versa).
    float sumX = 0.0f, sumY = 0.0f;
    int xCount = 0, yCount = 0;

    for (int i = 0; i < MAX_DISTANCE_SENSORS; i++) {
        auto [type, coord] = botCoordUnlocked(i);
        if (type == CoordType::X) {
            sumX += coord;
            xCount++;
        } else if (type == CoordType::Y) {
            sumY += coord;
            yCount++;
        }
    }

    // When no sensor constrains an axis, fall back to odometry
    Pose odomPose = mOdom.getPose();
    float estX = (xCount > 0) ? sumX / static_cast<float>(xCount) : odomPose.x;
    float estY = (yCount > 0) ? sumY / static_cast<float>(yCount) : odomPose.y;
    int usedCount = xCount + yCount;

    return {
        {estX, estY, odomPose.theta},
        usedCount
    };
}

// ============================================================================
// update(): read the sensors and take a fix
// ============================================================================

Pose RclTracking::estimateUnlocked(const Pose& odomPose) const {
    return {mFix.x + (odomPose.x - mOdomAtFix.x), mFix.y + (odomPose.y - mOdomAtFix.y), odomPose.theta};
}

void RclTracking::update() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    tickTimersUnlocked();

    std::array<float, MAX_DISTANCE_SENSORS> readings;
    for (int i = 0; i < MAX_DISTANCE_SENSORS; i++) {
        auto& s = mSensors[i];
        readings[i] = -1.0f;
        if (!s.enabled || s.sensor == nullptr) continue;
        s.readingMm = s.sensor->get();
        s.readingInch = mCalibration[i].apply(s.readingMm * MM_TO_INCH);
        s.confidence = s.sensor->get_confidence();
        if (readingUsable(s.readingMm, s.confidence)) readings[i] = s.readingInch;
    }
    fixUnlocked(readings);

    if (mConfig.autoSync) {
        syncUnlocked();
    }
}

int RclTracking::fixUnlocked(const std::array<float, MAX_DISTANCE_SENSORS>& readingsInch) {
    // The sensors are placed by the estimate, and only readings that agree
    // with it to within maxDelta count: one that doesn't is more likely a
    // robot in the beam or a misread than the estimate being that far off.
    const Pose odomPose = mOdom.getPose();
    const Pose estimate = estimateUnlocked(odomPose);
    float sumX = 0.0f, sumY = 0.0f;
    int xCount = 0, yCount = 0;
    for (int i = 0; i < MAX_DISTANCE_SENSORS; i++) {
        auto& s = mSensors[i];
        s.valid = false;
        if (!s.enabled || s.sensor == nullptr) continue;
        placeSensorUnlocked(i, estimate);
        if (readingsInch[i] < 0.0f || !viewClearUnlocked(i)) continue;
        s.valid = true;
        const auto [type, coord] = coordUnlocked(i, readingsInch[i]);
        if (type == CoordType::X && std::fabs(coord - estimate.x) <= mConfig.maxDelta) {
            sumX += coord;
            xCount++;
        } else if (type == CoordType::Y && std::fabs(coord - estimate.y) <= mConfig.maxDelta) {
            sumY += coord;
            yCount++;
        }
    }

    // A new fix per axis, unless it would move the estimate less than
    // minDelta (that is the sensors' noise, not new information)
    const float w = Field::FIELD_HALF_WALL;
    if (xCount > 0) {
        const float x = sumX / static_cast<float>(xCount);
        if (x > -w && x < w && std::fabs(x - estimate.x) >= mConfig.minDelta) {
            mFix.x = x;
            mOdomAtFix.x = odomPose.x;
        }
    }
    if (yCount > 0) {
        const float y = sumY / static_cast<float>(yCount);
        if (y > -w && y < w && std::fabs(y - estimate.y) >= mConfig.minDelta) {
            mFix.y = y;
            mOdomAtFix.y = odomPose.y;
        }
    }
    mActiveSensorCount = xCount + yCount;
    return xCount + yCount;
}

void RclTracking::tickTimersUnlocked() {
    // Update sensor disable timers
    for (int i = 0; i < MAX_DISTANCE_SENSORS; i++) {
        if (mDisableTimers[i] > 0.0f) {
            mDisableTimers[i] -= mConfig.updatePeriodMs;
            if (mDisableTimers[i] <= 0.0f) {
                mSensors[i].enabled = true;
                mDisableTimers[i] = 0.0f;
            }
        }
    }

    // Decrement temporary obstacle lifetimes and mark expired ones
    // Permanent obstacles (lifetimeMs == 0) are never removed.
    // Temporary obstacles (lifetimeMs > 0) count down each update;
    // when they cross 0 they are set to -1.0f to flag removal.
    for (auto& o : mLineObstacles) {
        if (o.lifetimeMs > 0.0f) {
            o.lifetimeMs -= mConfig.updatePeriodMs;
            if (o.lifetimeMs <= 0.0f) o.lifetimeMs = -1.0f;
        }
    }
    for (auto& o : mCircleObstacles) {
        if (o.lifetimeMs > 0.0f) {
            o.lifetimeMs -= mConfig.updatePeriodMs;
            if (o.lifetimeMs <= 0.0f) o.lifetimeMs = -1.0f;
        }
    }

    // Remove obstacles flagged for deletion
    mLineObstacles.erase(
        std::remove_if(mLineObstacles.begin(), mLineObstacles.end(),
                       [](const LineObstacle& o) { return o.lifetimeMs < 0.0f; }),
        mLineObstacles.end());
    mCircleObstacles.erase(
        std::remove_if(mCircleObstacles.begin(), mCircleObstacles.end(),
                       [](const CircleObstacle& o) { return o.lifetimeMs < 0.0f; }),
        mCircleObstacles.end());
}

// ============================================================================
// Accumulation
// ============================================================================

void RclTracking::sampleUnlocked() {
    for (int i = 0; i < MAX_DISTANCE_SENSORS; i++) {
        const auto& s = mSensors[i];
        if (!s.enabled || s.sensor == nullptr) continue;
        const int mm = s.sensor->get();
        if (!readingUsable(mm, s.sensor->get_confidence())) continue;
        mSumMm[i] += mm;
        mSamples[i]++;
    }
}

void RclTracking::startAccumulating() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mSumMm.fill(0.0);
    mSamples.fill(0);
    mAccumulating = true;
}

int RclTracking::stopAccumulating(bool applyToOdometry) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mAccumulating = false;
    std::array<float, MAX_DISTANCE_SENSORS> readings;
    bool any = false;
    for (int i = 0; i < MAX_DISTANCE_SENSORS; i++) {
        readings[i] = (mSamples[i] > 0) ? mCalibration[i].apply(static_cast<float>(mSumMm[i] / mSamples[i]) * MM_TO_INCH)
                                        : -1.0f;
        any = any || mSamples[i] > 0;
    }
    if (!any) return 0;
    const int used = fixUnlocked(readings);
    if (applyToOdometry && used > 0) {
        // Jump the odometry to the estimate (the fix moves with it)
        const Pose odomPose = mOdom.getPose();
        const Pose estimate = estimateUnlocked(odomPose);
        const float dx = estimate.x - odomPose.x;
        const float dy = estimate.y - odomPose.y;
        mOdom.translate(dx, dy);
        mOdomAtFix.x += dx;
        mOdomAtFix.y += dy;
    }
    return used;
}

int RclTracking::accumulateFor(uint32_t ms, bool applyToOdometry) {
    startAccumulating();
    const uint32_t start = pros::millis();
    while (pros::millis() - start < ms) {
        if (!isTracking()) {  // while it runs, the tracking task collects them
            std::lock_guard<pros::Mutex> lock(mMutex);
            sampleUnlocked();
        }
        pros::delay(SAMPLE_MS);
    }
    return stopAccumulating(applyToOdometry);
}

// ============================================================================
// syncUpdate()
// ============================================================================

void RclTracking::syncUpdate() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    syncUnlocked();
}

void RclTracking::setMaxSyncPerSec(float inchesPerSec) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mConfig.maxSyncPerSec = inchesPerSec;
}

void RclTracking::syncUnlocked() {
    // Move the odometry toward the estimate, at most maxSyncPerSec. The fix's
    // odometry baseline moves with it, so the estimate itself stays put.
    Pose odomPose = mOdom.getPose();
    const Pose estimate = estimateUnlocked(odomPose);
    float dx = estimate.x - odomPose.x;
    float dy = estimate.y - odomPose.y;
    const float dist = std::hypot(dx, dy);
    const float maxStep = mConfig.maxSyncPerSec * mConfig.updatePeriodMs / 1000.0f;
    if (dist < 1e-6f || maxStep <= 0.0f) return;
    if (dist > maxStep) {
        dx *= maxStep / dist;
        dy *= maxStep / dist;
    }

    // Applied as an atomic correction so motion integrated by the odometry
    // task between the read above and this write is not lost.
    mOdom.translate(dx, dy);
    mOdomAtFix.x += dx;
    mOdomAtFix.y += dy;
}

// ============================================================================
// updateBotPoseFromBestSensor()
// ============================================================================

bool RclTracking::updateBotPoseFromBestSensor() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    updateSensorPosesUnlocked(mOdom.getPose());

    int bestIndex = -1;
    float bestDist = 999.0f;

    for (int i = 0; i < MAX_DISTANCE_SENSORS; i++) {
        if (isValidReadingUnlocked(i)) {
            float dist = mSensors[i].readingInch;
            if (dist < bestDist) {
                bestDist = dist;
                bestIndex = i;
            }
        }
    }

    if (bestIndex < 0) return false;

    auto [type, coord] = botCoordUnlocked(bestIndex);
    if (type == CoordType::INVALID) return false;

    // Only update the coordinate that this sensor constrains.
    // The other coordinate stays at the odometry value.
    Pose odomPose = mOdom.getPose();
    if (type == CoordType::X) {
        mOdom.translate(coord - odomPose.x, 0.0f);
    } else {
        mOdom.translate(0.0f, coord - odomPose.y);
    }
    mFix = mOdom.getPose();
    mOdomAtFix = mFix;
    return true;
}

// ============================================================================
// Estimate access
// ============================================================================

void RclTracking::setRclPose(const Pose& pose) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mFix = pose;
    mOdomAtFix = mOdom.getPose();
}

Pose RclTracking::latestEstimate() const {
    std::lock_guard<pros::Mutex> lock(mMutex);
    return estimateUnlocked(mOdom.getPose());
}

// ============================================================================
// Lifecycle
// ============================================================================

void RclTracking::startTracking() {
    if (mTask == nullptr) {
        mRunning = true;
        setRclPose(mOdom.getPose());
        mTask = new pros::Task([this]() { run(); });
    }
}

void RclTracking::stopTracking() {
    mRunning = false;
    if (mTask != nullptr) {
        // Wait for the task to exit on its own (it self-deletes when run()
        // returns). Hard-killing with remove() while the task holds the
        // odometry mutex (inside getPose/setPose) would deadlock every other
        // odometry consumer permanently — only remove() as a last resort.
        uint32_t start = pros::millis();
        while (pros::millis() - start < 200) {
            uint32_t state = mTask->get_state();
            if (state == pros::E_TASK_STATE_DELETED ||
                state == pros::E_TASK_STATE_INVALID) break;
            pros::delay(5);
        }
        uint32_t state = mTask->get_state();
        if (state != pros::E_TASK_STATE_DELETED &&
            state != pros::E_TASK_STATE_INVALID) {
            mTask->remove();
        }
        delete mTask;
        mTask = nullptr;
    }
}

bool RclTracking::isTracking() const {
    return mRunning && mTask != nullptr;
}

void RclTracking::run() {
    while (mRunning) {
        uint32_t startTime = pros::millis();
        if (mAccumulating) {
            // Only collect readings while a window is open (stopAccumulating()
            // takes the fix)
            {
                std::lock_guard<pros::Mutex> lock(mMutex);
                sampleUnlocked();
            }
            pros::delay(SAMPLE_MS);
            continue;
        }
        // Odometry freshness is provided by the Chassis background odometry
        // task (the sole caller of mOdom.update()). Calling update() here too
        // would race on odometry state and consume delta baselines.
        update();
        int32_t elapsed = pros::millis() - startTime;
        int32_t remaining = static_cast<int32_t>(mConfig.updatePeriodMs) - elapsed;
        pros::delay(remaining > 1 ? remaining : 1);
    }
}

}  // namespace FBLIB
