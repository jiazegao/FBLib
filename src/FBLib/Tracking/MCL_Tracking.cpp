#include "FBLib/Tracking/MCL_Tracking.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>

#include "FBLib/Util/FastTrig.hpp"

namespace FBLIB {

namespace {
/// Field perimeter walls (never changes — 140.4" × 140.4" interior). The
/// season's field elements come from setFieldMap().
constexpr MclTracking::LineObstacle kFieldWalls[4] = {
    {{-70.2f, -70.2f}, { 70.2f, -70.2f}},  // bottom
    {{ 70.2f, -70.2f}, { 70.2f,  70.2f}},  // right
    {{ 70.2f,  70.2f}, {-70.2f,  70.2f}},  // top
    {{-70.2f,  70.2f}, {-70.2f, -70.2f}}   // left
};
}  // namespace

// ============================================================================
// Ray-casting helpers
// ============================================================================

float MclTracking::intersectLine(float rayX, float rayY,
                                 const LineObstacle& wall,
                                 float maxRange,
                                 float rayCos, float raySin) const {
    // Quick bound check
    float xMin = std::min(wall.p1.x, wall.p2.x);
    float xMax = std::max(wall.p1.x, wall.p2.x);
    float yMin = std::min(wall.p1.y, wall.p2.y);
    float yMax = std::max(wall.p1.y, wall.p2.y);

    if ((rayCos > 0.0f && rayX > xMax) ||
        (rayCos < 0.0f && rayX < xMin) ||
        (raySin > 0.0f && rayY > yMax) ||
        (raySin < 0.0f && rayY < yMin)) {
        return maxRange;
    }

    float x1 = wall.p1.x, y1 = wall.p1.y;
    float x2 = wall.p2.x, y2 = wall.p2.y;
    float x3 = rayX,       y3 = rayY;
    float x4 = rayX + rayCos * maxRange;
    float y4 = rayY + raySin * maxRange;

    float den = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
    if (std::fabs(den) < 1e-6f) return maxRange;

    float t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / den;
    float u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / den;

    if (t >= 0.0f && t <= 1.0f && u >= 0.0f && u <= 1.0f) {
        return u * maxRange;
    }
    return maxRange;
}

float MclTracking::intersectCircle(float rayX, float rayY,
                                    const CircleObstacle& circle,
                                    float maxRange,
                                    float dx, float dy) const {
    // Bound check
    float xDiff = rayX - circle.x;
    float yDiff = rayY - circle.y;
    float cTemp = maxRange + circle.radius;
    if (xDiff * xDiff + yDiff * yDiff > cTemp * cTemp) {
        return maxRange;
    }

    float fx = rayX - circle.x;
    float fy = rayY - circle.y;
    float b = 2.0f * (fx * dx + fy * dy);
    float cVal = (fx * fx + fy * fy) - (circle.radius * circle.radius);
    float discriminant = b * b - 4.0f * cVal;

    if (discriminant < 0.0f) return maxRange;
    discriminant = std::sqrt(discriminant);

    float t1 = (-b - discriminant) * 0.5f;
    float t2 = (-b + discriminant) * 0.5f;

    if (t1 >= 0.0f && t1 <= maxRange) return t1;
    if (t2 >= 0.0f && t2 <= maxRange) return t2;
    return maxRange;
}

MclTracking::RayHit MclTracking::castRay(float rayX, float rayY, float rayCos, float raySin,
                                         bool highSensor) const {
    const float range = mConfig.maxSensorRange;
    float dist = range;

    // 1) Elements at this sensor's height
    const auto& lines = highSensor ? mFieldMap.highLines : mFieldMap.lowLines;
    const auto& circles = highSensor ? mFieldMap.highCircles : mFieldMap.lowCircles;
    for (const auto& line : lines) {
        dist = std::min(dist, intersectLine(rayX, rayY, line, range, rayCos, raySin));
    }
    for (const auto& circle : circles) {
        dist = std::min(dist, intersectCircle(rayX, rayY, circle, range, rayCos, raySin));
    }
    if (dist < range) return {dist, false};

    // 2) Elements every sensor sees
    for (const auto& line : mFieldMap.universalLines) {
        dist = std::min(dist, intersectLine(rayX, rayY, line, range, rayCos, raySin));
    }
    for (const auto& circle : mFieldMap.universalCircles) {
        dist = std::min(dist, intersectCircle(rayX, rayY, circle, range, rayCos, raySin));
    }
    if (dist < range) return {dist, false};

    // 3) The walls. A beam leaves the field through one wall, so the first
    //    one hit is the answer.
    for (const auto& wall : kFieldWalls) {
        const float d = intersectLine(rayX, rayY, wall, range, rayCos, raySin);
        if (d < range) return {d, true};
    }
    return {range, false};
}

// ============================================================================
// Noise generation
// ============================================================================

// Each predict() and resample() starts reading the pool at a new random
// place (mNoiseBase), so a particle's noise is fresh every update. From the
// same place every time, each particle would get the same draws again: a
// steady drift instead of noise. Particle i reads NOISE_RUN draws from its
// own place; NOISE_RUN * NOISE_STEP is odd and the pool size a power of two,
// so no two particles get the same draws for the same purpose (with an even
// run, particles i and i + NOISE_POOL_SIZE / 2 would move as one).
namespace {
constexpr int NOISE_STEP = 123;  // pool entries between consecutive draws
constexpr int NOISE_RUN = 7;     // odd, and at least the draws a particle takes per step
}  // namespace
static_assert(((NOISE_RUN * NOISE_STEP) & 1) == 1, "particles would share noise draws");
static_assert((MclTracking::NOISE_POOL_SIZE & MclTracking::NOISE_MASK) == 0, "the pool size must be a power of two");
static_assert(MclTracking::NOISE_POOL_SIZE >= MclTracking::PARTICLE_MAX, "particles would share noise draws");

float MclTracking::nextNoise() {
    mNoiseIdx = (mNoiseIdx + NOISE_STEP) & NOISE_MASK;
    return mNoisePool[mNoiseIdx];
}

void MclTracking::seekNoise(int particle) {
    mNoiseIdx = (mNoiseBase + particle * (NOISE_RUN * NOISE_STEP)) & NOISE_MASK;
}

void MclTracking::regenerateNoise() {
    mNoisePool[mRegenIdx] = mDist(mGen);
    mRegenIdx = (mRegenIdx + 1) & NOISE_MASK;
}

// ============================================================================
// Gaussian LUT
// ============================================================================

void MclTracking::buildGaussianLUT() {
    for (int i = 0; i < GAUSSIAN_LUT_SIZE; i++) {
        float x = (static_cast<float>(i) / GAUSSIAN_LUT_SIZE) * 4.0f;  // 0..4 sigmas
        mGaussianLUT[i] = std::exp(-(x * x) / 2.0f);
    }
}

// ============================================================================
// Constructor / Destructor
// ============================================================================

MclTracking::MclTracking(OdomTracking& odom,
                         std::array<pros::Distance*, SENSOR_COUNT> distanceSensors,
                         const Pose& startPose,
                         const Config& config)
    : mConfig(config),
      mOdom(odom),
      mDistanceSensors(distanceSensors),
      mGen(std::random_device{}()),
      mDist(0.0f, 1.0f) {
    
    // Check particle count valitity
    if (mConfig.particleCount > PARTICLE_MAX) {
        mConfig.particleCount = PARTICLE_MAX;
    }

    // Sensor mounts default to zero — call setSensorMounts() after
    // construction with your robot's measured sensor positions.
    mSensorMounts.fill({});
    for (int i = 0; i < SENSOR_COUNT; i++) {
        mMountTrigs[i] = {1.0f, 0.0f};  // cos(0)=1, sin(0)=0
    }

    // Pre-generate noise pool
    for (int i = 0; i < NOISE_POOL_SIZE; i++) {
        mNoisePool[i] = mDist(mGen);
    }

    // Build Gaussian LUT
    buildGaussianLUT();

    // Initialize particles around start pose
    setPose(startPose);
}

MclTracking::~MclTracking() {
    stopTracking();
}

// ============================================================================
// Lifecycle
// ============================================================================

void MclTracking::startTracking() {
    if (mTask == nullptr) {
        mRunning = true;
        mTask = new pros::Task([this]() { run(); });
    }
}

void MclTracking::stopTracking() {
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

bool MclTracking::isTracking() const {
    return mRunning && mTask != nullptr;
}

void MclTracking::run() {
    while (mRunning) {
        uint32_t startTime = pros::millis();
        // Odometry freshness is provided by the Chassis background odometry
        // task (the sole caller of mOdom.update()). Calling update() here too
        // would race on odometry state and consume delta baselines.
        update();

        // Maintain consistent update rate
        int32_t elapsed = pros::millis() - startTime;
        int32_t remaining = static_cast<int32_t>(mConfig.updatePeriodMs) - elapsed;
        if (remaining > 2) {
            pros::delay(remaining);
        } else {
            pros::delay(2);  // Minimum delay to yield
        }
    }
}

// ============================================================================
// Pose management
// ============================================================================

void MclTracking::setPose(const Pose& pose) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    initParticlesAround(pose);
}

void MclTracking::uniformReset() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    scatterParticles();
}

void MclTracking::initParticlesAround(const Pose& pose) {
    // Discard motion accumulated before this reposition — it predates the
    // new particle distribution and would otherwise be applied to freshly
    // initialized particles on the next predict().
    mOdom.consumeDelta();

    std::normal_distribution<float> xDist(pose.x, mConfig.distResampleVariance);
    std::normal_distribution<float> yDist(pose.y, mConfig.distResampleVariance);
    std::normal_distribution<float> tDist(pose.theta, mConfig.thetaResampleVariance);

    auto& particles = *mParticles;
    for (auto& p : particles) {
        p.pose = {xDist(mGen), yDist(mGen), tDist(mGen)};
        p.weight = 1.0f;
    }

    mRawEstimate = pose;
    mLastResamplePose = pose;
    mLatestSpeed = 0.0f;
}

void MclTracking::scatterParticles() {
    std::uniform_real_distribution<float> xDist(-Field::FIELD_HALF_WALL, Field::FIELD_HALF_WALL);
    std::uniform_real_distribution<float> yDist(-Field::FIELD_HALF_WALL, Field::FIELD_HALF_WALL);
    std::normal_distribution<float> tDist(0.0f, PI);

    auto& particles = *mParticles;
    for (auto& p : particles) {
        p.pose = {xDist(mGen), yDist(mGen), tDist(mGen)};
        p.weight = 1.0f;
    }

    mRawEstimate = Pose{};
    mLastResamplePose = Pose{};
    mLatestSpeed = 0.0f;
}

// ============================================================================
// predict() — motion update (propagate particles using odometry)
// ============================================================================

void MclTracking::predict() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    predictUnlocked();
}

void MclTracking::predictUnlocked() {
    // ========================================================================
    // Motion update using decomposed odometry delta with per-sensor-type noise.
    //
    // dVert and dHoriz are independent sensor measurements from OdomTracking.
    // Three sensor sources → three configurable noise levels:
    //
    //   Vertical axis (always measured):
    //     Tracking wheel → trackingWheelVariance (low, direct ground contact)
    //     Motor encoders → imeVariance             (higher, wheel slip/backlash)
    //
    //   Horizontal axis:
    //     Tracking wheel → trackingWheelVariance   (low, direct measurement)
    //     No sensor      → random walk:
    //         horizDependentVarianceProp * |dVert| (lateral slip ∝ forward travel)
    //         + horizConstantNoise                (baseline per update)
    //
    // The decomposed delta from odometry preserves per-axis noise independence
    // because dVert and dHoriz are physically distinct sensor channels, not
    // trigonometrically decomposed from a fused global (X,Y) pose.
    // ========================================================================

    // consumeDelta() returns motion ACCUMULATED since our previous predict()
    // and resets the accumulator (thread-safe). getLastDelta() must not be
    // used here: it holds only the most recent 10ms odometry tick, so any
    // ticks that ran between MCL iterations (odometry updates at 10ms, MCL
    // at 25ms) would be silently lost and particles would fall behind.
    OdomDelta delta = mOdom.consumeDelta();

    // Particle headings are clamped around the odometry heading: the IMU
    // measures rotation, and the odometry pose holds it in the FIELD frame
    // (the raw IMU heading only matches the field until setPose/setHeading).
    float fieldHeadingRad = mOdom.getPose().theta;
    float dThetaRad = delta.dTheta;

    // Update raw estimate heading
    mRawEstimate.theta += dThetaRad;
    mRawEstimate.theta = wrapRad(mRawEstimate.theta);

    // Arc approximation scale factor (sin(x)/x for small x → 1)
    float halfDThetaRad = dThetaRad * 0.5f;
    float moveScale;
    if (std::fabs(dThetaRad) < 1e-6f) {
        moveScale = 1.0f;
    } else {
        moveScale = std::sin(halfDThetaRad) / halfDThetaRad;
    }

    // Apply per-axis drift compensation.
    // Drift is stored per-update (setDrift divides by updates/sec).
    float dVertPure  = delta.dVert  + mVertDrift;
    float dHorizPure = delta.dHoriz + mHorizDrift;

    // Speed estimate (inches/sec) for resampling gating
    mLatestSpeed = std::hypot(dVertPure, dHorizPure) * (1000.0f / mConfig.updatePeriodMs);

    // Combined drift variance for particle jitter
    float driftVariance = std::hypot(mVertDrift, mHorizDrift) * 0.5f;

    // ========================================================================
    // Per-sensor-type noise model.
    //
    // Three sensor sources → three noise levels:
    //   Tracking wheel: low noise (direct ground contact, minimal slip)
    //   IME (motor encoder): higher noise (wheel slip, gear backlash)
    //   None: pure random walk (no measurement — lateral axis only)
    //
    // The vertical axis always has SOME sensor (tracking wheel or IME).
    // The horizontal axis may have a tracking wheel or nothing at all
    // (tank drives cannot measure lateral movement from motor encoders).
    // ========================================================================

    bool hasVertWheel  = mOdom.hasVerticalTrackingWheel();
    bool hasHorizWheel = mOdom.hasHorizontalTracking();

    // Select vertical noise: tracking wheel → low, IME → higher
    float vertVariance = hasVertWheel ? mConfig.trackingWheelVariance : mConfig.imeVariance;

    mNoiseBase = static_cast<int>(mGen() & NOISE_MASK);
    auto& particles = *mParticles;
    for (int i = 0; i < mConfig.particleCount; i++) {
        auto& p = particles[i];
        seekNoise(i);

        // — Vertical axis (always measured: tracking wheel or IME) —
        float vertNoise = 1.0f + nextNoise() * vertVariance;
        float forwardDist = dVertPure * vertNoise + nextNoise() * driftVariance;

        // — Horizontal axis —
        float localHoriz;
        if (hasHorizWheel) {
            // Dedicated horizontal tracking wheel: low-noise measurement.
            // Noise scales with measured lateral distance.
            float horizNoise = 1.0f + nextNoise() * mConfig.trackingWheelVariance;
            float strafeDist = dHorizPure * horizNoise + nextNoise() * driftVariance;
            localHoriz = strafeDist * moveScale;
        } else {
            // No horizontal sensor: pure random walk with two components:
            //   1. Movement-coupled: lateral slip ∝ forward travel (goes through
            //      the arc approximation — it's tied to physical motion).
            //   2. Constant: baseline uncertainty per update (independent of
            //      movement geometry, does NOT go through arc approximation).
            float movementNoise = nextNoise() * driftVariance
                                + nextNoise() * mConfig.horizDependentVarianceProp * std::fabs(dVertPure);
            localHoriz = movementNoise * moveScale
                       + nextNoise() * mConfig.horizConstantNoise;
        }

        float localVert = forwardDist * moveScale;

        // Update particle theta with IMU noise
        p.pose.theta += halfDThetaRad + nextNoise() * mConfig.imuVariance;

        float pCos = FastTrig::cos(p.pose.theta);
        float pSin = FastTrig::sin(p.pose.theta);

        // Transform local-frame motion to global frame using the
        // particle's own heading (each particle has a different heading,
        // so each transforms the same local delta differently).
        // Local frame matches OdomTracking: vertical = forward, horizontal = LEFT.
        p.pose.x += localVert * pCos - localHoriz * pSin;
        p.pose.y += localVert * pSin + localHoriz * pCos;

        // Add second half of rotation and clamp to the odometry heading.
        // Particles cannot deviate arbitrarily far from it — the IMU is the
        // ground-truth for orientation.
        // Use angular-distance clamping instead of raw linear clamp —
        // linear clamp breaks near the ±π wrap boundary where a particle's
        // angle may be on the opposite side of the boundary from the IMU.
        {
            float rawTheta = p.pose.theta + halfDThetaRad;
            float diff = angleDiffRad(fieldHeadingRad, rawTheta);
            float clampedDiff = clamp(diff, -mConfig.maxThetaDeviation, mConfig.maxThetaDeviation);
            p.pose.theta = wrapRad(fieldHeadingRad + clampedDiff);
        }
    }
}

// ============================================================================
// updateWeights() — sensor update
// ============================================================================

void MclTracking::updateWeights() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    updateWeightsUnlocked();
}

void MclTracking::updateWeightsUnlocked() {
    float activeSensors = 0.0f;

    // Current robot trig (from raw estimate)
    float currCos = FastTrig::cos(mRawEstimate.theta);
    float currSin = FastTrig::sin(mRawEstimate.theta);

    for (int i = 0; i < SENSOR_COUNT; i++) {
        // Null check — skip unused sensor slots
        if (mDistanceSensors[i] == nullptr) {
            mValidSensors[i] = false;
            continue;
        }

        // Read sensor
        mSensorReadingsMm[i] = mDistanceSensors[i]->get();
        mSensorReadingsInch[i] = mSensorReadingsMm[i] * MM_TO_INCH;
        mSensorConfs[i] = mDistanceSensors[i]->get_confidence();
        mValidSensors[i] = true;

        // Compute world-space sensor position from raw estimate
        float sx = mRawEstimate.x + (mSensorMounts[i].x * currCos - mSensorMounts[i].y * currSin);
        float sy = mRawEstimate.y + (mSensorMounts[i].x * currSin + mSensorMounts[i].y * currCos);

        // Sensor ray direction
        float sCos = currCos * mMountTrigs[i].cosVal - currSin * mMountTrigs[i].sinVal;
        float sSin = currSin * mMountTrigs[i].cosVal + currCos * mMountTrigs[i].sinVal;

        // Validation checks
        if (mDisabledSensors[i]) { mValidSensors[i] = false; continue; }
        if (mSensorReadingsMm[i] > 9000) { mValidSensors[i] = false; continue; }
        if (mSensorReadingsMm[i] < mConfig.minSensorRange) { mValidSensors[i] = false; continue; }
        // Confidence threshold for longer readings
        if (mSensorReadingsMm[i] > 200 && mSensorConfs[i] < mConfig.confidenceThreshold) {
            mValidSensors[i] = false; continue;
        }

        // Disabling obstacles: any one in the beam disqualifies the reading
        if (mLineObstacles != nullptr) {
            for (const auto& line : *mLineObstacles) {
                if (intersectLine(sx, sy, line, mConfig.maxSensorRange, sCos, sSin) < mConfig.maxSensorRange) {
                    mValidSensors[i] = false;
                    break;
                }
            }
        }
        if (!mValidSensors[i]) continue;

        if (mCircleObstacles != nullptr) {
            for (const auto& circle : *mCircleObstacles) {
                if (intersectCircle(sx, sy, circle, mConfig.maxSensorRange, sCos, sSin) < mConfig.maxSensorRange) {
                    mValidSensors[i] = false;
                    break;
                }
            }
        }
        if (!mValidSensors[i]) continue;

        activeSensors += 1.0f;
    }

    // Compute per-sensor sigma (measurement noise estimate)
    float invSigmas[SENSOR_COUNT];      // reading ends at a field element
    float wallInvSigmas[SENSOR_COUNT];  // reading ends at a wall
    float sensorCountMult = (activeSensors > 0.0f) ? std::sqrt(activeSensors * mConfig.sensorCountScaling) : 1.0f;

    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (!mValidSensors[i]) continue;

        // Base sigma: close readings have fixed noise, far readings have proportional noise
        float sigma = (mSensorReadingsMm[i] <= 200)
            ? 0.787f   // ~20mm for close readings
            : mSensorReadingsInch[i] * 0.05f;  // 5% of reading for far readings

        // Confidence scaling for far readings
        if (mSensorReadingsMm[i] > 200) {
            float safeConf = std::max(static_cast<float>(mSensorConfs[i]), 1.0f);
            sigma *= 32.0f / safeConf;
        }

        sigma *= sensorCountMult;
        invSigmas[i] = 1.0f / sigma;

        // A beam meeting a wall at a glancing angle reads less reliably. The
        // walls are axis-aligned, so the angle off square follows from the
        // heading; it says nothing about how the beam meets a field element.
        float angleOffset = std::fmod(std::fabs(mRawEstimate.theta + mSensorMounts[i].theta), HALF_PI);
        if (angleOffset > QUARTER_PI) {
            angleOffset = HALF_PI - angleOffset;
        }
        wallInvSigmas[i] = invSigmas[i] / (1.0f + angleOffset * (2.0f / PI) * mConfig.wallAngleSigmaGain);
    }

    // Weight particles
    auto& particles = *mParticles;
    for (int i = 0; i < mConfig.particleCount; i++) {
        float totalWeight = 1.0f;
        auto& p = particles[i];

        // Instant disqualification if outside field bounds
        if (std::fabs(p.pose.x) > Field::FIELD_HALF_WALL ||
            std::fabs(p.pose.y) > Field::FIELD_HALF_WALL) {
            p.weight = 1e-35f;
            continue;
        }

        float pCos = FastTrig::cos(p.pose.theta);
        float pSin = FastTrig::sin(p.pose.theta);

        for (int j = 0; j < SENSOR_COUNT; j++) {
            if (!mValidSensors[j]) continue;

            // Sensor ray from particle position.
            // Rotate the sensor mount offset by the PARTICLE's heading
            // (each particle has a different orientation).
            float sCos = pCos * mMountTrigs[j].cosVal - pSin * mMountTrigs[j].sinVal;
            float sSin = pSin * mMountTrigs[j].cosVal + pCos * mMountTrigs[j].sinVal;

            float sx = p.pose.x + (mSensorMounts[j].x * pCos - mSensorMounts[j].y * pSin);
            float sy = p.pose.y + (mSensorMounts[j].x * pSin + mSensorMounts[j].y * pCos);

            // What this particle expects the sensor to read. With nothing in
            // range it expects maxSensorRange, which a valid reading is far
            // from, so the particle gets the fault-tolerance weight below.
            const RayHit hit = castRay(sx, sy, sCos, sSin, ((mConfig.highSensors >> j) & 1u) != 0);

            // Compare expected vs actual distance using Gaussian LUT
            float z = std::fabs(mSensorReadingsInch[j] - hit.distance) *
                      (hit.wall ? wallInvSigmas[j] : invSigmas[j]);
            int lutIdx = static_cast<int>(z * 256.0f);

            if (lutIdx < GAUSSIAN_LUT_SIZE) {
                totalWeight *= mGaussianLUT[lutIdx];
            } else {
                totalWeight *= mGaussianLUT[GAUSSIAN_LUT_SIZE - 1] * mConfig.faultTolerance;
            }
        }
        p.weight = totalWeight;
    }

    // Normalize so the best particle has weight 1. Products of several small
    // per-sensor likelihoods otherwise underflow float precision, and the
    // squared weights in the N_eff estimate reach zero first. If NO particle
    // explains the readings (sensors blocked by a robot, bad data), keep the
    // particles as they are rather than acting on noise.
    float maxWeight = 0.0f;
    for (int i = 0; i < mConfig.particleCount; i++) {
        maxWeight = std::max(maxWeight, particles[i].weight);
    }
    if (maxWeight > 1e-30f) {
        float inv = 1.0f / maxWeight;
        for (int i = 0; i < mConfig.particleCount; i++) particles[i].weight *= inv;
    } else {
        for (int i = 0; i < mConfig.particleCount; i++) particles[i].weight = 1.0f;
    }
}

// ============================================================================
// resample() — systematic low-variance resampling
// ============================================================================

void MclTracking::resample() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    resampleUnlocked();
}

void MclTracking::resampleUnlocked() {
    auto& particles = *mParticles;
    auto& newParticles = *mNewParticles;

    // Calculate total weight
    float totalWeight = 0.0f;
    for (int i = 0; i < mConfig.particleCount; i++) {
        totalWeight += particles[i].weight;
    }

    // Degenerate weights carry no information. Scattering the particles over
    // the whole field here would drag odometry (via sync) toward mid-field;
    // keep the current cloud and give every particle equal weight instead.
    // (uniformReset() stays available for deliberate relocalization.)
    if (totalWeight < 1e-20f) {
        for (int i = 0; i < mConfig.particleCount; i++) particles[i].weight = 1.0f;
        return;
    }

    float step = totalWeight / static_cast<float>(mConfig.particleCount);

    // Random start in [0, step)
    std::uniform_real_distribution<float> starter(0.0f, step);
    float currPos = starter(mGen);

    float cumWeight = particles[0].weight;
    int index = 0;
    mNoiseBase = static_cast<int>(mGen() & NOISE_MASK);

    for (int m = 0; m < mConfig.particleCount; m++) {
        // Walk to target position
        while (index < mConfig.particleCount - 1 && currPos > cumWeight) {
            index++;
            cumWeight += particles[index].weight;
        }

        // Select and jitter
        Particle selected = particles[index];
        seekNoise(m);
        selected.pose.x     += nextNoise() * mConfig.distResampleVariance;
        selected.pose.y     += nextNoise() * mConfig.distResampleVariance;
        selected.pose.theta  = wrapRad(selected.pose.theta +
                                       nextNoise() * mConfig.thetaResampleVariance);
        selected.weight = 1.0f;

        newParticles[m] = selected;
        currPos += step;
    }

    // Swap buffers
    std::swap(mParticles, mNewParticles);
}

// ============================================================================
// getEstimate() — weighted average of particles
// ============================================================================

std::pair<Pose, float> MclTracking::getEstimate() const {
    std::lock_guard<pros::Mutex> lock(mMutex);
    return estimateUnlocked();
}

std::pair<Pose, float> MclTracking::estimateUnlocked() const {
    float xSum = 0.0f, ySum = 0.0f;
    float sinSum = 0.0f, cosSum = 0.0f;
    float totalWeight = 0.0f;
    float weightSqrSum = 0.0f;

    const auto& particles = *mParticles;
    for (int i = 0; i < mConfig.particleCount; i++) {
        const auto& p = particles[i];
        xSum += p.pose.x * p.weight;
        ySum += p.pose.y * p.weight;
        sinSum += FastTrig::sin(p.pose.theta) * p.weight;
        cosSum += FastTrig::cos(p.pose.theta) * p.weight;
        totalWeight += p.weight;
        weightSqrSum += p.weight * p.weight;
    }

    if (totalWeight < 1e-20f) {
        return {mRawEstimate, 0.0f};
    }

    Pose estimate = {
        xSum / totalWeight,
        ySum / totalWeight,
        std::atan2(sinSum, cosSum)
    };

    // N_eff = (sum of weights)^2 / sum of (weights^2)
    float nEff = totalWeight * totalWeight / weightSqrSum;

    return {estimate, nEff};
}

// ============================================================================
// update() — one full MCL iteration
// ============================================================================

Pose MclTracking::update() {
    std::lock_guard<pros::Mutex> lock(mMutex);

    // Update sensor disable timers
    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (mDisableTimers[i] > 0.0f) {
            mDisableTimers[i] -= mConfig.updatePeriodMs;
            mDisabledSensors[i] = (mDisableTimers[i] > 0.0f);
        }
    }

    // predict() consumes the decomposed delta accumulated by the odometry
    // task. It is purely physical (raw sensor deltas) — syncToOdometry()
    // position corrections cannot contaminate it because it is computed from
    // sensor differences, not from pose differences.
    predictUnlocked();
    updateWeightsUnlocked();

    auto estimate = estimateUnlocked();

    // Resample only when N_eff is too low AND robot has moved enough
    float distSinceResample = distanceToPoint(mLastResamplePose, estimate.first.x, estimate.first.y);

    bool shouldResample = false;
    if (estimate.second < mConfig.resampleThreshold * 0.5f) {
        shouldResample = true;
    } else if (estimate.second < mConfig.resampleThreshold &&
               distSinceResample > 5.0f &&
               mLatestSpeed < 100.0f) {
        shouldResample = true;
    }

    if (shouldResample) {
        resampleUnlocked();
        mLastResamplePose = estimate.first;
    }

    mRawEstimate = estimate.first;

    // Sync to odometry (corrects mOdom's position). The motion delta used in
    // predict() is raw sensor differences, unaffected by pose corrections, so
    // the next iteration stays free of sync artifacts.
    if (mConfig.autoSync) {
        syncUnlocked();
    }

    // Regenerate noise pool entries
    static constexpr int REGEN_COUNT = 3;
    for (int i = 0; i < REGEN_COUNT; i++) {
        regenerateNoise();
    }

    return estimate.first;
}

// ============================================================================
// syncToOdometry() — smooth interpolation of MCL into odometry
// ============================================================================

void MclTracking::syncToOdometry() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    syncUnlocked();
}

void MclTracking::syncUnlocked() {
    Pose odomPose = mOdom.getPose();

    // Lerp position, applied as an atomic correction so odometry motion
    // integrated between the read above and the write is not lost.
    float dx = mConfig.distSyncProp * (mRawEstimate.x - odomPose.x);
    float dy = mConfig.distSyncProp * (mRawEstimate.y - odomPose.y);
    mOdom.translate(dx, dy);

    // Heading is not synced: particles are clamped around the odometry
    // heading, so pulling that heading toward the particles would feed back
    // on itself. The IMU stays authoritative for orientation
    // (Config::thetaSyncProp is therefore unused).
}

// ============================================================================
// Sensor enable/disable
// ============================================================================

void MclTracking::setDistanceSensors(const std::array<pros::Distance*, SENSOR_COUNT>& sensors) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mDistanceSensors = sensors;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        mDisabledSensors[i] = (sensors[i] == nullptr);
        mDisableTimers[i] = 0.0f;
    }
}

void MclTracking::setSensorMounts(const std::array<Pose, SENSOR_COUNT>& mounts) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mSensorMounts = mounts;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        mMountTrigs[i] = {std::cos(mSensorMounts[i].theta),
                          std::sin(mSensorMounts[i].theta)};
    }
}

void MclTracking::enableSensor(int index) {
    if (index < 0 || index >= SENSOR_COUNT) return;
    std::lock_guard<pros::Mutex> lock(mMutex);
    mDisabledSensors[index] = false;
    mDisableTimers[index] = 0.0f;
}

void MclTracking::disableSensor(int index) {
    if (index < 0 || index >= SENSOR_COUNT) return;
    std::lock_guard<pros::Mutex> lock(mMutex);
    mDisabledSensors[index] = true;
    mDisableTimers[index] = 1e20f;
}

void MclTracking::disableSensorFor(int index, float durationMs) {
    if (index < 0 || index >= SENSOR_COUNT) return;
    std::lock_guard<pros::Mutex> lock(mMutex);
    mDisabledSensors[index] = true;
    mDisableTimers[index] = durationMs;
}

// ============================================================================
// Obstacle and drift management
// ============================================================================

void MclTracking::setFieldMap(const FieldMap& map) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mFieldMap = map;
}

std::pair<float, bool> MclTracking::expectedReading(const Pose& pose, int slot) const {
    if (slot < 0 || slot >= SENSOR_COUNT) return {mConfig.maxSensorRange, false};
    std::lock_guard<pros::Mutex> lock(mMutex);
    const Pose& mount = mSensorMounts[slot];
    const float c = std::cos(pose.theta);
    const float s = std::sin(pose.theta);
    const float beam = pose.theta + mount.theta;
    const RayHit hit = castRay(pose.x + mount.x * c - mount.y * s, pose.y + mount.x * s + mount.y * c,
                               std::cos(beam), std::sin(beam), ((mConfig.highSensors >> slot) & 1u) != 0);
    return {hit.distance, hit.wall};
}

void MclTracking::setObstacles(const std::vector<LineObstacle>* lineObstacles,
                                const std::vector<CircleObstacle>* circleObstacles) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mLineObstacles = lineObstacles;
    mCircleObstacles = circleObstacles;
}

void MclTracking::setDrift(float verticalDrift, float horizontalDrift) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    // Convert per-second drift to per-update drift
    float updatesPerSec = 1000.0f / mConfig.updatePeriodMs;
    mVertDrift = verticalDrift / updatesPerSec;
    mHorizDrift = horizontalDrift / updatesPerSec;
}

// ============================================================================
// Accessors
// ============================================================================

std::pair<float, float> MclTracking::spread() const {
    std::lock_guard<pros::Mutex> lock(mMutex);
    const auto& particles = *mParticles;
    const int n = mConfig.particleCount;
    double sumX = 0.0, sumY = 0.0;
    for (int i = 0; i < n; i++) {
        sumX += particles[i].pose.x;
        sumY += particles[i].pose.y;
    }
    const double meanX = sumX / n;
    const double meanY = sumY / n;
    double varX = 0.0, varY = 0.0;
    for (int i = 0; i < n; i++) {
        varX += (particles[i].pose.x - meanX) * (particles[i].pose.x - meanX);
        varY += (particles[i].pose.y - meanY) * (particles[i].pose.y - meanY);
    }
    return {static_cast<float>(std::sqrt(varX / n)), static_cast<float>(std::sqrt(varY / n))};
}

Pose MclTracking::getRawEstimate() const {
    std::lock_guard<pros::Mutex> lock(mMutex);
    return mRawEstimate;
}

}  // namespace FBLIB
