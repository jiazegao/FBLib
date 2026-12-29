#include "FBLib/Tracking/MCL_Tracking.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <mutex>

#include "FBLib/Simulator.hpp"
#include "FBLib/Util/FastTrig.hpp"

// vexsim's logger, where the project has it (`vexsim logger add`), is told how
// long each update takes: a log from the robot then says it to vexsim's test of
// a Brain's speed. Without it, there's nothing to compile.
#if __has_include("vexsim_log.hpp")
#define FBLIB_TELLS_LOGGER 1
#include "vexsim_log.hpp"

namespace {
/// What run()'s call finds where the logger is from before it took the time.
/// (Where it isn't, the logger's own, which takes a double, fits better.)
struct OlderLogger {
    OlderLogger(double) {}
};
[[maybe_unused]] void localization_update_us(OlderLogger) {}
}  // namespace
#endif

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

/// Slack (inches) when culling, so float rounding never drops a real hit
constexpr float CULL_MARGIN = 0.01f;

/// The weight of a particle that can't be the robot (off the field, or too
/// far from odometry)
constexpr float IMPOSSIBLE_WEIGHT = 1e-35f;

/// The V5 distance sensor only rates readings beyond this
constexpr int RATED_MM = 200;

/// A reading this many sigmas (of an inch at least) longer than the wall the
/// estimate puts in its beam says that the robot isn't where the estimate is
constexpr float SLID_SIGMAS = 3.0f;
}  // namespace

// ============================================================================
// Ray casting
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

    float b = 2.0f * (xDiff * dx + yDiff * dy);
    float cVal = (xDiff * xDiff + yDiff * yDiff) - (circle.radius * circle.radius);
    float discriminant = b * b - 4.0f * cVal;

    if (discriminant < 0.0f) return maxRange;
    discriminant = std::sqrt(discriminant);

    float t1 = (-b - discriminant) * 0.5f;
    float t2 = (-b + discriminant) * 0.5f;

    if (t1 >= 0.0f && t1 <= maxRange) return t1;
    if (t2 >= 0.0f && t2 <= maxRange) return t2;
    return maxRange;
}

bool MclTracking::present(int group) const {
    return group < 0 || group >= MAX_FIELD_GROUPS || ((mAbsentGroups >> group) & 1u) == 0;
}

MclTracking::RayHit MclTracking::castRay(float rayX, float rayY, float rayCos, float raySin,
                                         bool highSensor) const {
    const float range = mConfig.maxSensorRange;
    float dist = range;

    // 1) Elements at this sensor's height
    const auto& lines = highSensor ? mFieldMap.highLines : mFieldMap.lowLines;
    const auto& circles = highSensor ? mFieldMap.highCircles : mFieldMap.lowCircles;
    for (const auto& line : lines) {
        if (present(line.group)) dist = std::min(dist, intersectLine(rayX, rayY, line, range, rayCos, raySin));
    }
    for (const auto& circle : circles) {
        if (present(circle.group)) dist = std::min(dist, intersectCircle(rayX, rayY, circle, range, rayCos, raySin));
    }
    if (dist < range) return {dist, false};

    // 2) Elements every sensor sees
    for (const auto& line : mFieldMap.universalLines) {
        if (present(line.group)) dist = std::min(dist, intersectLine(rayX, rayY, line, range, rayCos, raySin));
    }
    for (const auto& circle : mFieldMap.universalCircles) {
        if (present(circle.group)) dist = std::min(dist, intersectCircle(rayX, rayY, circle, range, rayCos, raySin));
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

MclTracking::RayHit MclTracking::castRayCulled(float rayX, float rayY, const Beam& beam,
                                               const Candidates& c) const {
    const float range = mConfig.maxSensorRange;
    float dist = range;
    for (const LineObstacle* line : c.lines) {
        dist = std::min(dist, intersectLine(rayX, rayY, *line, range, beam.cosVal, beam.sinVal));
    }
    for (const CircleObstacle* circle : c.circles) {
        dist = std::min(dist, intersectCircle(rayX, rayY, *circle, range, beam.cosVal, beam.sinVal));
    }
    if (dist < range) return {dist, false};
    for (const LineObstacle* line : c.universalLines) {
        dist = std::min(dist, intersectLine(rayX, rayY, *line, range, beam.cosVal, beam.sinVal));
    }
    for (const CircleObstacle* circle : c.universalCircles) {
        dist = std::min(dist, intersectCircle(rayX, rayY, *circle, range, beam.cosVal, beam.sinVal));
    }
    if (dist < range) return {dist, false};
    for (const LineObstacle* wall : c.walls) {
        const float d = intersectLine(rayX, rayY, *wall, range, beam.cosVal, beam.sinVal);
        if (d < range) return {d, true};
    }
    return {range, false};
}

// Ray coordinates: for a beam pointing along (cos, sin), describe a point
// (x, y) by u = x cos + y sin (how far along the beam's direction) and
// v = -x sin + y cos (how far to its side). A beam starting at (u0, v0) only
// visits points with v = v0 and u0 <= u <= u0 + maxSensorRange, so a beam
// starting anywhere in the box of ray origins can only hit pieces of the map
// that overlap that box's v range and lie ahead of it within range. The
// culled cast returns exactly what castRay() would for every such origin.
void MclTracking::buildCandidates(Candidates& c, const Beam& beam, bool highSensor,
                                  float x0, float x1, float y0, float y1) const {
    float uMin = std::numeric_limits<float>::infinity(), uMax = -uMin;
    float vMin = uMin, vMax = -uMin;
    for (float x : {x0, x1}) {
        for (float y : {y0, y1}) {
            const float u = beam.cosVal * x + beam.sinVal * y;
            const float v = -beam.sinVal * x + beam.cosVal * y;
            uMin = std::min(uMin, u);
            uMax = std::max(uMax, u);
            vMin = std::min(vMin, v);
            vMax = std::max(vMax, v);
        }
    }
    const float reach = uMax + mConfig.maxSensorRange;
    auto lineIn = [&](const LineObstacle& seg) {
        const float u1 = beam.cosVal * seg.p1.x + beam.sinVal * seg.p1.y;
        const float u2 = beam.cosVal * seg.p2.x + beam.sinVal * seg.p2.y;
        const float v1 = -beam.sinVal * seg.p1.x + beam.cosVal * seg.p1.y;
        const float v2 = -beam.sinVal * seg.p2.x + beam.cosVal * seg.p2.y;
        if (std::max(v1, v2) < vMin - CULL_MARGIN || std::min(v1, v2) > vMax + CULL_MARGIN) return false;
        return std::max(u1, u2) >= uMin - CULL_MARGIN && std::min(u1, u2) <= reach + CULL_MARGIN;
    };
    auto circleIn = [&](const CircleObstacle& circle) {
        const float u = beam.cosVal * circle.x + beam.sinVal * circle.y;
        const float v = -beam.sinVal * circle.x + beam.cosVal * circle.y;
        const float r = circle.radius + CULL_MARGIN;
        return v + r >= vMin && v - r <= vMax && u + r >= uMin && u - r <= reach;
    };

    c.lines.clear();
    c.circles.clear();
    c.universalLines.clear();
    c.universalCircles.clear();
    c.walls.clear();
    for (const auto& line : highSensor ? mFieldMap.highLines : mFieldMap.lowLines) {
        if (present(line.group) && lineIn(line)) c.lines.push_back(&line);
    }
    for (const auto& circle : highSensor ? mFieldMap.highCircles : mFieldMap.lowCircles) {
        if (present(circle.group) && circleIn(circle)) c.circles.push_back(&circle);
    }
    for (const auto& line : mFieldMap.universalLines) {
        if (present(line.group) && lineIn(line)) c.universalLines.push_back(&line);
    }
    for (const auto& circle : mFieldMap.universalCircles) {
        if (present(circle.group) && circleIn(circle)) c.universalCircles.push_back(&circle);
    }
    for (const auto& wall : kFieldWalls) {
        if (lineIn(wall)) c.walls.push_back(&wall);
    }
}

// ============================================================================
// Gaussian LUT
// ============================================================================

void MclTracking::buildGaussianLUT() {
    for (int i = 0; i <= GAUSSIAN_LUT_SIZE; i++) {
        const float x = (static_cast<float>(i) / GAUSSIAN_LUT_SIZE) * 4.0f;  // 0..4 sigmas
        mGaussianLUT[i] = std::exp(-(x * x) / 2.0f);
    }
}

float MclTracking::likelihood(float z) const {
    const float idx = z * (GAUSSIAN_LUT_SIZE / 4.0f);
    if (!(idx < static_cast<float>(GAUSSIAN_LUT_SIZE))) return 0.0f;  // past 4 sigma (or NaN)
    const int i = static_cast<int>(idx);
    const float frac = idx - static_cast<float>(i);
    return mGaussianLUT[i] + (mGaussianLUT[i + 1] - mGaussianLUT[i]) * frac;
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
// run, particles i and i + NOISE_POOL_SIZE / 2 would move as one; 1239E's
// six-bar code takes 6 draws a particle and has that pairing). The pool
// holds each value next to its negative (as 1239E's does), so its mean is
// exactly 0; a particle's own draws are 123 apart and never such a pair.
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
    const float v = mDist(mGen);
    mNoisePool[mRegenIdx] = v;
    mNoisePool[(mRegenIdx + 1) & NOISE_MASK] = -v;
    mRegenIdx = (mRegenIdx + 2) & NOISE_MASK;
}

// ============================================================================
// Constructor / Destructor
// ============================================================================

namespace {
/// The seed for a filter's random numbers: its config's, else the simulated
/// run's, else one from the hardware
std::uint32_t seedFor(const MclTracking::Config& config) {
    if (config.seed != 0) return config.seed;
    const std::uint32_t run = simulator::seed();
    return run != 0 ? run : static_cast<std::uint32_t>(std::random_device{}());
}
}  // namespace

MclTracking::MclTracking(OdomTracking& odom,
                         std::array<pros::Distance*, SENSOR_COUNT> distanceSensors,
                         const Pose& startPose,
                         const Config& config)
    : mConfig(config),
      mOdom(odom),
      mDistanceSensors(distanceSensors),
      mGen(seedFor(config)),
      mDist(0.0f, 1.0f) {
    mConfig.particleCount = std::clamp(mConfig.particleCount, 1, PARTICLE_MAX);

    // Sensor mounts default to zero — call setSensorMounts() after
    // construction with your robot's measured sensor positions.
    mSensorMounts.fill({});
    mSensorStatus.fill(SensorStatus::None);

    for (int i = 0; i < NOISE_POOL_SIZE / 2; i++) regenerateNoise();
    buildGaussianLUT();

    setPose(startPose);
}

MclTracking::~MclTracking() {
    stopTracking();
}

// ============================================================================
// Lifecycle
// ============================================================================

void MclTracking::startTracking() {
    // A simulated run can leave MCL off (the setting mcl), to compare a route
    // with and without it
    if (!simulator::flag("mcl", true)) {
        std::printf("FBLib: MCL is off for this run (the setting mcl)\n");
        return;
    }
    if (mTask == nullptr) {
        {
            std::lock_guard<pros::Mutex> lock(mMutex);
            mLastUpdateStartUs = 0;  // the first update isn't a period
        }
        mRunning = true;
        mTask = new pros::Task([this]() { run(); }, "FBLib MCL");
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
        // The vexsim simulator's readout of the sensors no longer says how
        // MCL uses them (nothing on the robot)
        simulator::clearSensorUse();
        simulator::drawParticles(*mParticles, 0, {});  // (none: they go from its field)
    }
}

bool MclTracking::isTracking() const {
    return mRunning && mTask != nullptr;
}

void MclTracking::run() {
    while (mRunning) {
        const uint32_t startMs = pros::millis();
        // Odometry freshness is provided by the Chassis background odometry
        // task (the sole caller of mOdom.update()). Calling update() here too
        // would race on odometry state and consume delta baselines.
#ifdef FBLIB_TELLS_LOGGER
        const std::uint64_t begunUs = pros::micros();
        update();
        {
            // (Here, not in update(), whose lock what the logger logs may wait
            // for while it holds its own)
            using namespace vexsim_log;
            localization_update_us(static_cast<double>(pros::micros() - begunUs));
        }
#else
        update();
#endif

        // Faster while driving; and never less than minPauseMs of sleep, so an
        // update that overran doesn't run straight into the next one
        float period;
        {
            std::lock_guard<pros::Mutex> lock(mMutex);
            period = (mLatestSpeed > mConfig.drivingSpeed) ? mConfig.periodDrivingMs : mConfig.periodIdleMs;
        }
        const float elapsed = static_cast<float>(pros::millis() - startMs);
        pros::delay(static_cast<uint32_t>(std::lround(std::max(mConfig.minPauseMs, period - elapsed))));
    }
}

// ============================================================================
// Pose management
// ============================================================================

void MclTracking::setPose(const Pose& pose, float spread) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    // Discard motion accumulated before this reposition — it predates the
    // new particle distribution and would otherwise be applied to freshly
    // initialized particles on the next predict().
    mOdom.consumeDelta();
    initParticlesAround(pose, spread < 0.0f ? mConfig.resampleJitter : spread);
    mSetPoseCount++;
}

void MclTracking::uniformReset() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    scatterParticles();
}

void MclTracking::initParticlesAround(const Pose& pose, float spread) {
    std::normal_distribution<float> xDist(pose.x, std::max(spread, 1e-6f));
    std::normal_distribution<float> yDist(pose.y, std::max(spread, 1e-6f));
    auto& particles = *mParticles;
    for (auto& p : particles) {
        p = {xDist(mGen), yDist(mGen), 1.0f};
    }
    mRawEstimate = pose;
    mOdomThen = pose;
    mLastResamplePose = pose;
    mLatestSpeed = 0.0f;
    mStepX = mStepY = mStepTheta = 0.0f;
}

void MclTracking::scatterParticles() {
    std::uniform_real_distribution<float> dist(-mConfig.particleBound, mConfig.particleBound);
    auto& particles = *mParticles;
    for (auto& p : particles) {
        p = {dist(mGen), dist(mGen), 1.0f};
    }
    mOdomThen = mOdom.getPose();
    mRawEstimate = {0.0f, 0.0f, mOdomThen.theta};
    mLastResamplePose = mRawEstimate;
    mLatestSpeed = 0.0f;
    mStepX = mStepY = mStepTheta = 0.0f;
}

// ============================================================================
// predict() — motion update
// ============================================================================

void MclTracking::predict() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    predictUnlocked(mConfig.periodIdleMs);
}

void MclTracking::predictUnlocked(float dtMs) {
    // Motion since the previous predict(), from odometry's per-axis deltas:
    // dVert and dHoriz are separate sensors, so each gets its own noise.
    //   Vertical: tracking wheel → trackingWheelVariance, motor encoders →
    //     imeVariance (wheel slip, backlash).
    //   Horizontal: tracking wheel → trackingWheelVariance; none → a random
    //     walk, horizDependentVarianceProp × |dVert| + horizConstantNoise.
    // consumeDelta() returns everything since the last call, however many
    // 10 ms odometry ticks that covers.
    const OdomDelta delta = mOdom.consumeDelta(mOdomThen);

    // Every particle has odometry's heading (the IMU's): move them all along
    // the heading at the middle of the step
    const float heading = mOdomThen.theta;
    const float dTheta = delta.dTheta;
    const float mid = heading - 0.5f * dTheta;
    const float half = 0.5f * dTheta;
    const float moveScale = (std::fabs(dTheta) < 1e-6f) ? 1.0f : std::sin(half) / half;  // arc approximation
    const float c = std::cos(mid);
    const float s = std::sin(mid);

    const float dtSec = std::max(dtMs, 1.0f) / 1000.0f;
    const float dVertPure = delta.dVert + mVertDriftPerSec * dtSec;
    const float dHorizPure = delta.dHoriz + mHorizDriftPerSec * dtSec;
    mLatestSpeed = std::hypot(dVertPure, dHorizPure) / dtSec;
    const float driftVariance = std::hypot(mVertDriftPerSec, mHorizDriftPerSec) * dtSec * 0.5f;

    // The step itself (field frame), for the sensor lag
    mStepX = (dVertPure * c - dHorizPure * s) * moveScale;
    mStepY = (dVertPure * s + dHorizPure * c) * moveScale;
    mStepTheta = dTheta;
    mStepVert = dVertPure;
    mStepHoriz = dHorizPure;
    mRawEstimate.theta = heading;

    const bool hasHorizWheel = mOdom.hasHorizontalTracking();
    const float vertVariance = mOdom.hasVerticalTrackingWheel() ? mConfig.trackingWheelVariance : mConfig.imeVariance;

    mNoiseBase = static_cast<int>(mGen() & NOISE_MASK);
    auto& particles = *mParticles;
    for (int i = 0; i < mConfig.particleCount; i++) {
        auto& p = particles[i];
        seekNoise(i);

        // Vertical axis (always measured: tracking wheel or motor encoders)
        const float forwardDist = dVertPure * (1.0f + nextNoise() * vertVariance) + nextNoise() * driftVariance;

        // Horizontal axis (left +)
        float localHoriz;
        if (hasHorizWheel) {
            const float strafeDist = dHorizPure * (1.0f + nextNoise() * mConfig.trackingWheelVariance) +
                                     nextNoise() * driftVariance;
            localHoriz = strafeDist * moveScale;
        } else {
            // No sideways sensor: slip that grows with forward travel (part of
            // the motion, so through the arc approximation), plus a constant
            // random walk each update (not part of it)
            const float movementNoise = nextNoise() * driftVariance +
                                        nextNoise() * mConfig.horizDependentVarianceProp * std::fabs(dVertPure);
            localHoriz = movementNoise * moveScale + nextNoise() * mConfig.horizConstantNoise;
        }
        const float localVert = forwardDist * moveScale;

        p.x += localVert * c - localHoriz * s;
        p.y += localVert * s + localHoriz * c;
    }
}

// A robot that is shoved, or slides out of a bend, moves where odometry has no
// wheel to see it. The particles' own noise keeps up with a slow slide (some
// 40 in/s). A faster one leaves them all behind: then no particle explains the
// readings better than another, and the estimate stays wrong for good, a foot or
// two off. A reading longer than the wall it should have met gives that away: a
// beam can't pass through a wall, where a short one may be a robot in the way
// (spreading for those too, MCL lost its place more often than it found it).
void MclTracking::spreadUnseenUnlocked() {
    const float side = mOdom.hasHorizontalTracking() ? 0.0f : mConfig.missedSlideNoise;
    const float ahead = mOdom.hasVerticalTrackingWheel() ? 0.0f : mConfig.missedSlideNoise;
    if (side <= 0.0f && ahead <= 0.0f) return;
    const float c = std::cos(mRawEstimate.theta);
    const float s = std::sin(mRawEstimate.theta);
    mNoiseBase = static_cast<int>(mGen() & NOISE_MASK);
    auto& particles = *mParticles;
    for (int i = 0; i < mConfig.particleCount; i++) {
        seekNoise(i);
        const float vert = nextNoise() * ahead;
        const float horiz = nextNoise() * side;
        particles[i].x += vert * c - horiz * s;
        particles[i].y += vert * s + horiz * c;
    }
}

// ============================================================================
// updateWeights() — sensor update
// ============================================================================

void MclTracking::updateWeights() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    updateWeightsUnlocked(mConfig.periodIdleMs);
}

void MclTracking::updateWeightsUnlocked(float dtMs) {
    // — Where the beams were when the readings were taken —
    // A reading is sensorLagMs old by the time it's used. Assuming the robot
    // moved steadily through the last step, it was that fraction of the step
    // back (extrapolated, up to two steps, if the step was shorter).
    const float lagFrac = clamp(mConfig.sensorLagMs / std::max(dtMs, 1.0f), 0.0f, 2.0f);
    const float lagHeading = mRawEstimate.theta - mStepTheta * lagFrac;
    const float lagX = mStepX * lagFrac;
    const float lagY = mStepY * lagFrac;
    const float lc = std::cos(lagHeading);
    const float ls = std::sin(lagHeading);
    // The estimate moved by this step, for the per-sensor checks
    const float estX = mRawEstimate.x + mStepX;
    const float estY = mRawEstimate.y + mStepY;
    const float cosMaxWallAngle = std::cos(degToRad(mConfig.maxWallAngle));

    const bool logging = mLog.isOpen();
    mLogUpdate.sensorCount = 0;
    const float logCos = std::cos(mRawEstimate.theta);
    const float logSin = std::sin(mRawEstimate.theta);

    // A reading's sigma, on its own (sensorCountScaling comes on top)
    auto sigmaOf = [this](int i) {
        if (mSensorReadingsMm[i] <= RATED_MM) return mConfig.nearSigma;
        return mSensorReadingsInch[i] * mConfig.farSigmaFraction * 32.0f /
               std::max(static_cast<float>(mSensorConfs[i]), 1.0f);
    };

    Beam beams[SENSOR_COUNT];
    int used[SENSOR_COUNT];
    int usedCount = 0;
    bool slid = false;  // a reading is longer than the wall it should have met
    for (int i = 0; i < SENSOR_COUNT; i++) {
        mValidSensors[i] = false;
        pros::Distance* sensor = mDistanceSensors[i];
        if (sensor == nullptr) {
            mSensorStatus[i] = SensorStatus::None;
            continue;
        }

        const int mm = sensor->get();
        const int conf = sensor->get_confidence();
        mSensorReadingsMm[i] = mm;
        mSensorConfs[i] = conf;
        mSensorReadingsInch[i] = mCalibration[i].apply(static_cast<float>(mm) * MM_TO_INCH);

        const Pose& mount = mSensorMounts[i];
        Beam& beam = beams[i];
        beam.offsetX = mount.x * lc - mount.y * ls - lagX;
        beam.offsetY = mount.x * ls + mount.y * lc - lagY;
        beam.cosVal = std::cos(lagHeading + mount.theta);
        beam.sinVal = std::sin(lagHeading + mount.theta);

        SensorStatus status = SensorStatus::Used;
        if (mDisabledSensors[i]) {
            status = SensorStatus::Disabled;
        } else if (mm > mConfig.maxReadingMm || static_cast<float>(mm) < mConfig.minSensorRange) {
            status = SensorStatus::OutOfRange;
        } else if (mm < mConfig.nearCuts[i].belowMm && sensor->get_object_size() <= mConfig.nearCuts[i].maxObjectSize) {
            status = SensorStatus::NearCut;
        } else if (mm > RATED_MM && conf < mConfig.confidenceThreshold) {
            status = SensorStatus::LowConfidence;
        } else {
            const float ox = estX + beam.offsetX;
            const float oy = estY + beam.offsetY;
            const float range = mConfig.maxSensorRange;
            if (mLineObstacles != nullptr) {
                for (const auto& line : *mLineObstacles) {
                    if (intersectLine(ox, oy, line, range, beam.cosVal, beam.sinVal) < range) {
                        status = SensorStatus::Obstacle;
                        break;
                    }
                }
            }
            if (status == SensorStatus::Used && mCircleObstacles != nullptr) {
                for (const auto& circle : *mCircleObstacles) {
                    if (intersectCircle(ox, oy, circle, range, beam.cosVal, beam.sinVal) < range) {
                        status = SensorStatus::Obstacle;
                        break;
                    }
                }
            }
            if (status == SensorStatus::Used) {
                // A beam meeting a wall at a steep angle reads short (1239E:
                // 3.3" at 50-60° off square, 13.7" beyond). The walls are
                // axis-aligned: which one it hits says which axis is square.
                const RayHit hit = castRay(ox, oy, beam.cosVal, beam.sinVal, ((mConfig.highSensors >> i) & 1u) != 0);
                if (hit.wall) {
                    const float hx = ox + beam.cosVal * hit.distance;
                    const float hy = oy + beam.sinVal * hit.distance;
                    const bool sideWall = std::fabs(std::fabs(hx) - Field::FIELD_HALF_WALL) <
                                          std::fabs(std::fabs(hy) - Field::FIELD_HALF_WALL);
                    const float cosOffSquare = std::fabs(sideWall ? beam.cosVal : beam.sinVal);
                    if (cosOffSquare < cosMaxWallAngle) {
                        status = SensorStatus::WallAngle;
                    } else if (mSensorReadingsInch[i] - hit.distance > SLID_SIGMAS * std::max(sigmaOf(i), 1.0f)) {
                        slid = true;
                    }
                }
            }
        }
        mSensorStatus[i] = status;
        if (status == SensorStatus::Used) {
            mValidSensors[i] = true;
            used[usedCount++] = i;
        }
        if (logging && mLogUpdate.sensorCount < MclLogUpdate::MAX_SENSORS) {
            // As 1239E's logs have a sensor: where the estimate before this
            // update puts it, at this update's heading (MclLog.hpp)
            static constexpr float CODES[] = {2, 0, 1, 2, 2, 3, 4, 5};  // SensorStatus, as theirs
            MclLogUpdate::Sensor& line = mLogUpdate.sensors[mLogUpdate.sensorCount++];
            line.mm = static_cast<float>(mm);
            line.x = mRawEstimate.x + mount.x * logCos - mount.y * logSin;
            line.y = mRawEstimate.y + mount.x * logSin + mount.y * logCos;
            line.angle = mRawEstimate.theta + mount.theta;
            line.confidence = static_cast<float>(conf);
            line.size = static_cast<float>(sensor->get_object_size());
            line.velocity = static_cast<float>(sensor->get_object_velocity());
            line.status = CODES[static_cast<int>(status)];
        }
    }
    mSensorsUsed = usedCount;
    if (slid) spreadUnseenUnlocked();

    // — Each reading's sigma —
    float invSigmas[SENSOR_COUNT] = {};
    const float countMult = (usedCount > 0) ? std::sqrt(static_cast<float>(usedCount) * mConfig.sensorCountScaling) : 1.0f;
    for (int k = 0; k < usedCount; k++) {
        const int i = used[k];
        invSigmas[i] = 1.0f / std::max(sigmaOf(i) * countMult, 1e-3f);
    }

    // — Which particles can be the robot, and the box around them —
    auto& particles = *mParticles;
    const int n = mConfig.particleCount;
    const Pose& odom = mOdomThen;
    const float bound = mConfig.particleBound;
    const float maxD2 = mConfig.maxDistFromOdom * mConfig.maxDistFromOdom;
    auto possible = [&](const Particle& p) {
        const float dx = p.x - odom.x;
        const float dy = p.y - odom.y;
        return std::fabs(p.x) <= bound && std::fabs(p.y) <= bound &&
               (mConfig.maxDistFromOdom <= 0.0f || dx * dx + dy * dy <= maxD2);
    };
    float bx0 = std::numeric_limits<float>::infinity(), bx1 = -bx0, by0 = bx0, by1 = -bx0;
    int valid = 0;
    for (int i = 0; i < n; i++) {
        auto& p = particles[i];
        if (!possible(p)) {
            p.weight = IMPOSSIBLE_WEIGHT;
            continue;
        }
        valid++;
        bx0 = std::min(bx0, p.x);
        bx1 = std::max(bx1, p.x);
        by0 = std::min(by0, p.y);
        by1 = std::max(by1, p.y);
    }
    mValidParticles = valid;
    if (valid == 0 || usedCount == 0) return;

    // — Per sensor, only the map pieces its beams can reach this update —
    for (int k = 0; k < usedCount; k++) {
        const int i = used[k];
        const Beam& beam = beams[i];
        buildCandidates(mCandidates[i], beam, ((mConfig.highSensors >> i) & 1u) != 0, bx0 + beam.offsetX,
                        bx1 + beam.offsetX, by0 + beam.offsetY, by1 + beam.offsetY);
    }

    // — Weigh: multiply each particle's weight by every reading's likelihood —
    // Likelihood: a Gaussian in (reading - expected) / sigma, plus
    // faultTolerance, so a reading nothing on the map explains (a robot in
    // the beam) costs a bounded factor; but a reading longer than the wall a
    // particle expects by more than longReadingThreshold gets only
    // longReadingTolerance (scaled so a perfect match weighs the same).
    const float longScale = (1.0f + mConfig.faultTolerance) / (1.0f + mConfig.longReadingTolerance);
    for (int i = 0; i < n; i++) {
        auto& p = particles[i];
        if (!possible(p)) continue;  // weighted IMPOSSIBLE_WEIGHT above
        float w = p.weight;
        for (int k = 0; k < usedCount; k++) {
            const int j = used[k];
            const Beam& beam = beams[j];
            const RayHit hit = castRayCulled(p.x + beam.offsetX, p.y + beam.offsetY, beam, mCandidates[j]);
            const float diff = mSensorReadingsInch[j] - hit.distance;
            const float gauss = likelihood(std::fabs(diff) * invSigmas[j]);
            w *= (hit.wall && diff > mConfig.longReadingThreshold)
                     ? (gauss + mConfig.longReadingTolerance) * longScale
                     : gauss + mConfig.faultTolerance;
        }
        p.weight = w;
    }
}

bool MclTracking::normalizeUnlocked(float& nEff) {
    auto& particles = *mParticles;
    const int n = mConfig.particleCount;
    double total = 0.0;
    for (int i = 0; i < n; i++) total += particles[i].weight;

    // Nothing explains the readings, or every particle is off the field or
    // too far from odometry: start again around odometry (the next predict()
    // adds what the robot has driven since the update began)
    if (total < 1e-20) {
        mCollapses++;
        initParticlesAround(mOdomThen, mConfig.collapseSpread);
        nEff = 0.0f;
        return false;
    }

    const double inv = 1.0 / total;
    double sqrSum = 0.0;
    for (int i = 0; i < n; i++) {
        particles[i].weight = static_cast<float>(particles[i].weight * inv);
        sqrSum += static_cast<double>(particles[i].weight) * particles[i].weight;
    }
    nEff = (sqrSum > 0.0) ? static_cast<float>(1.0 / sqrSum) : 0.0f;
    return true;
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
    const int n = mConfig.particleCount;

    float totalWeight = 0.0f;
    for (int i = 0; i < n; i++) totalWeight += particles[i].weight;
    if (!(totalWeight > 0.0f)) return;

    const float step = totalWeight / static_cast<float>(n);
    std::uniform_real_distribution<float> starter(0.0f, step);
    float currPos = starter(mGen);
    float cumWeight = particles[0].weight;
    int index = 0;
    mNoiseBase = static_cast<int>(mGen() & NOISE_MASK);

    for (int m = 0; m < n; m++) {
        while (index < n - 1 && currPos > cumWeight) {
            index++;
            cumWeight += particles[index].weight;
        }
        Particle selected = particles[index];
        seekNoise(m);
        selected.x += nextNoise() * mConfig.resampleJitter;
        selected.y += nextNoise() * mConfig.resampleJitter;
        selected.weight = 1.0f / static_cast<float>(n);
        newParticles[m] = selected;
        currPos += step;
    }
    std::swap(mParticles, mNewParticles);
}

// ============================================================================
// getEstimate() — weighted average of particles
// ============================================================================

std::pair<Pose, float> MclTracking::getEstimate() const {
    std::lock_guard<pros::Mutex> lock(mMutex);
    auto estimate = estimateUnlocked();
    estimate.first.theta = mOdom.getPose().theta;
    return estimate;
}

std::pair<Pose, float> MclTracking::estimateUnlocked() const {
    double xSum = 0.0, ySum = 0.0, total = 0.0, sqrSum = 0.0;
    const auto& particles = *mParticles;
    for (int i = 0; i < mConfig.particleCount; i++) {
        const auto& p = particles[i];
        xSum += static_cast<double>(p.x) * p.weight;
        ySum += static_cast<double>(p.y) * p.weight;
        total += p.weight;
        sqrSum += static_cast<double>(p.weight) * p.weight;
    }
    if (total < 1e-20 || sqrSum <= 0.0) return {mRawEstimate, 0.0f};
    return {{static_cast<float>(xSum / total), static_cast<float>(ySum / total), mRawEstimate.theta},
            static_cast<float>(total * total / sqrSum)};
}

// ============================================================================
// update() — one full MCL iteration
// ============================================================================

Pose MclTracking::update() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    const std::uint64_t startUs = pros::micros();
    float dtMs = mConfig.periodIdleMs;
    std::uint32_t periodUs = 0;
    if (mLastUpdateStartUs != 0) {
        periodUs = static_cast<std::uint32_t>(startUs - mLastUpdateStartUs);
        dtMs = static_cast<float>(periodUs) / 1000.0f;
    }
    mLastUpdateStartUs = startUs;

    // disableSensorFor() runs out by the clock
    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (mDisabledUntilUs[i] != 0 && startUs >= mDisabledUntilUs[i]) {
            mDisabledSensors[i] = false;
            mDisabledUntilUs[i] = 0;
        }
    }

    predictUnlocked(dtMs);
    updateWeightsUnlocked(dtMs);
    // Which readings this update used, and why not the others, for the vexsim
    // simulator to show (nothing on the robot)
    simulator::reportSensorUse(mDistanceSensors, mSensorStatus);

    float nEff = 0.0f;
    mLastSyncProp = 0.0f;
    bool resampled = false;
    const bool held = normalizeUnlocked(nEff);
    if (held) {
        const Pose estimate = estimateUnlocked().first;
        // Resample when the weight has gathered on few particles: always below
        // the critical threshold, otherwise only after moving a little and not
        // too fast (turning on the spot would resample on the same readings)
        const float moved = distanceToPoint(mLastResamplePose, estimate.x, estimate.y);
        if (nEff < static_cast<float>(mConfig.criticalResampleThreshold) ||
            (nEff < static_cast<float>(mConfig.resampleThreshold) && moved > mConfig.minResampleMove &&
             mLatestSpeed < mConfig.maxResampleSpeed)) {
            resampleUnlocked();
            mLastResamplePose = estimate;
            mResamples++;
            resampled = true;
        }
        mRawEstimate = {estimate.x, estimate.y, mRawEstimate.theta};
        if (mConfig.autoSync) syncUnlocked();
    }
    mLastNEff = nEff;
    simulator::drawParticles(*mParticles, mConfig.particleCount, mRawEstimate);  // (nothing on the robot)
    if (mLog.isOpen()) logUpdateUnlocked(dtMs, resampled, !held, nEff, startUs);

    static constexpr int REGEN_COUNT = 3;  // pairs of fresh noise values
    for (int i = 0; i < REGEN_COUNT; i++) regenerateNoise();

    mUpdates++;
    recordTiming(static_cast<std::uint32_t>(pros::micros() - startUs), periodUs);
    return mRawEstimate;
}

void MclTracking::recordTiming(std::uint32_t computeUs, std::uint32_t periodUs) {
    mComputeUs[mTimingCount % TIMING_WINDOW] = computeUs;
    mTimingCount++;
    if (periodUs > 0) {
        mPeriodUs[mPeriodCount % TIMING_WINDOW] = periodUs;
        mPeriodCount++;
    }
}

// ============================================================================
// Logging
// ============================================================================

bool MclTracking::startLog(const std::string& path) {
    return startLog(path, LogOptions{});
}

bool MclTracking::startLog(const std::string& path, const LogOptions& options) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mLogOptions = options;
    mLogOptions.particles = std::clamp(options.particles, 0, MclLogUpdate::MAX_PARTICLES);
    mLogVertIn = 0.0f;
    mLogHorizIn = 0.0f;
    mLogUpdate = MclLogUpdate{};
    return mLog.open(path);
}

void MclTracking::stopLog() {
    // (not under mMutex: closing waits for the log's task, and an update in
    // progress may still queue its entry, which close() writes)
    mLog.close();
}

std::string MclTracking::logPath() const {
    return mLog.isOpen() ? mLog.path() : std::string();
}

void MclTracking::logUpdateUnlocked(float dtMs, bool resampled, bool collapsed, float nEff, std::uint64_t startUs) {
    MclLogUpdate& u = mLogUpdate;
    const auto& particles = *mParticles;
    const int n = mConfig.particleCount;
    u.particleCount = std::min(mLogOptions.particles, n);
    for (int k = 0; k < u.particleCount; k++) {
        const Particle& p = particles[static_cast<std::size_t>(k) * n / u.particleCount];
        u.particles[k][0] = p.x;
        u.particles[k][1] = p.y;
    }
    u.time = mLog.elapsedSeconds();
    u.x = mRawEstimate.x;
    u.y = mRawEstimate.y;
    u.theta = mRawEstimate.theta;

    const float dtSec = std::max(dtMs, 1.0f) / 1000.0f;
    const Pose odom = mOdom.getPose();  // after this update's sync, now (as the entry's time is)
    const auto [stdX, stdY] = spreadUnlocked();
    const float degPerInch = 360.0f / (PI * std::max(mLogOptions.wheelDiameter, 0.1f));
    mLogVertIn += mStepVert;
    mLogHorizIn += mStepHoriz;
    auto mask = [this](int first, int count, bool whenPresent) {
        std::uint32_t bits = 0;
        if (first < 0) return bits;
        for (int k = 0; k < std::min(count, 24); k++) {
            if (present(first + k) == whenPresent) bits |= 1u << k;
        }
        return bits;
    };

    float* s = u.stats;
    s[MclLogUpdate::STD_X] = stdX;
    s[MclLogUpdate::STD_Y] = stdY;
    s[MclLogUpdate::CHASSIS_X] = odom.x;
    s[MclLogUpdate::CHASSIS_Y] = odom.y;
    s[MclLogUpdate::CHASSIS_THETA] = stdRadToVexDeg(odom.theta);
    s[MclLogUpdate::SPEED_X] = mStepX / dtSec;
    s[MclLogUpdate::SPEED_Y] = mStepY / dtSec;
    s[MclLogUpdate::SPEED_THETA] = radToDeg(mStepTheta) / dtSec;
    s[MclLogUpdate::D_VERT] = mStepVert;
    s[MclLogUpdate::D_HORIZ] = -mStepHoriz;  // to the right, as 1239E's
    s[MclLogUpdate::D_THETA] = mStepTheta;
    s[MclLogUpdate::VERTICAL_DEG] = mLogVertIn * degPerInch;
    s[MclLogUpdate::HORIZONTAL_DEG] = -mLogHorizIn * degPerInch;
    s[MclLogUpdate::IMU_THETA] = mRawEstimate.theta;
    s[MclLogUpdate::ESS] = collapsed ? std::numeric_limits<float>::quiet_NaN() : nEff;
    s[MclLogUpdate::RESAMPLED] = resampled ? 1.0f : 0.0f;
    s[MclLogUpdate::COLLAPSED] = collapsed ? 1.0f : 0.0f;
    s[MclLogUpdate::VALID_PARTICLES] = static_cast<float>(mValidParticles);
    s[MclLogUpdate::SYNC] = mLastSyncProp;
    s[MclLogUpdate::PINS_OFF] = static_cast<float>(mask(mLogOptions.absentGroup, mLogOptions.absentCount, false));
    s[MclLogUpdate::BASES_SCORED] =
        static_cast<float>(mask(mLogOptions.presentGroup, mLogOptions.presentCount, true));
    s[MclLogUpdate::SET_POSE_COUNT] = static_cast<float>(mSetPoseCount);
    s[MclLogUpdate::MARKER] = static_cast<float>(mLogMarker.load());
    s[MclLogUpdate::COMPUTE_MS] = static_cast<float>(pros::micros() - startUs) / 1000.0f;
    mLog.add(u);
}

// ============================================================================
// Syncing odometry
// ============================================================================

void MclTracking::syncToOdometry() {
    std::lock_guard<pros::Mutex> lock(mMutex);
    const bool syncing = mSyncing;
    mSyncing = true;
    syncUnlocked();
    mSyncing = syncing;
}

void MclTracking::syncUnlocked() {
    if (!mSyncing) return;
    // Close a fraction of the gap: more while driving, when odometry's own
    // error grows fastest
    const float prop = (mLatestSpeed > mConfig.drivingSpeed) ? mConfig.syncPropDriving : mConfig.syncPropIdle;
    // The estimate is of where the robot was as the update began, so the gap is
    // to odometry's pose then (mOdomThen). An update takes a Brain 10-25 ms:
    // against odometry's pose now, what the robot drove meanwhile would count as
    // an error, and part of it be taken back out at every update.
    const float dx = prop * (mRawEstimate.x - mOdomThen.x);
    const float dy = prop * (mRawEstimate.y - mOdomThen.y);
    // Applied as one atomic correction, so the motion since is not lost.
    // Heading is not synced: the IMU stays authoritative for orientation.
    mOdom.translate(dx, dy);
    mOdomThen.x += dx;
    mOdomThen.y += dy;
    mLastSyncProp = prop;
}

void MclTracking::setSyncing(bool syncing) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mSyncing = syncing;
}

bool MclTracking::isSyncing() const {
    std::lock_guard<pros::Mutex> lock(mMutex);
    return mSyncing;
}

// ============================================================================
// Sensors
// ============================================================================

void MclTracking::setDistanceSensors(const std::array<pros::Distance*, SENSOR_COUNT>& sensors) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mDistanceSensors = sensors;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        mDisabledSensors[i] = (sensors[i] == nullptr);
        mDisabledUntilUs[i] = 0;
    }
}

void MclTracking::setSensorMounts(const std::array<Pose, SENSOR_COUNT>& mounts) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mSensorMounts = mounts;
}

void MclTracking::setSensorCalibration(const std::array<SensorCalibration, SENSOR_COUNT>& calibration) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mCalibration = calibration;
}

void MclTracking::enableSensor(int index) {
    if (index < 0 || index >= SENSOR_COUNT) return;
    std::lock_guard<pros::Mutex> lock(mMutex);
    mDisabledSensors[index] = false;
    mDisabledUntilUs[index] = 0;
}

void MclTracking::disableSensor(int index) {
    if (index < 0 || index >= SENSOR_COUNT) return;
    std::lock_guard<pros::Mutex> lock(mMutex);
    mDisabledSensors[index] = true;
    mDisabledUntilUs[index] = 0;  // (until it's enabled)
}

void MclTracking::disableSensorFor(int index, float durationMs) {
    if (index < 0 || index >= SENSOR_COUNT) return;
    std::lock_guard<pros::Mutex> lock(mMutex);
    mDisabledSensors[index] = true;
    mDisabledUntilUs[index] = pros::micros() + static_cast<std::uint64_t>(std::max(durationMs, 0.0f) * 1000.0f);
}

// ============================================================================
// The field
// ============================================================================

void MclTracking::setFieldMap(const FieldMap& map) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mFieldMap = map;
}

void MclTracking::setFieldGroup(int group, bool isPresent) {
    if (group < 0 || group >= MAX_FIELD_GROUPS) return;
    std::lock_guard<pros::Mutex> lock(mMutex);
    const std::uint64_t bit = std::uint64_t{1} << group;
    mAbsentGroups = isPresent ? (mAbsentGroups & ~bit) : (mAbsentGroups | bit);
}

bool MclTracking::fieldGroupPresent(int group) const {
    std::lock_guard<pros::Mutex> lock(mMutex);
    return present(group);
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
    // Drawn on the vexsim simulator's field, in place of the last ones
    // (nothing on the robot)
    simulator::drawObstacles(lineObstacles, circleObstacles);
}

void MclTracking::setDrift(float verticalDrift, float horizontalDrift) {
    std::lock_guard<pros::Mutex> lock(mMutex);
    mVertDriftPerSec = verticalDrift;
    mHorizDriftPerSec = horizontalDrift;
}

// ============================================================================
// Accessors
// ============================================================================

std::pair<float, float> MclTracking::spread() const {
    std::lock_guard<pros::Mutex> lock(mMutex);
    return spreadUnlocked();
}

std::pair<float, float> MclTracking::spreadUnlocked() const {
    const auto& particles = *mParticles;
    const int n = mConfig.particleCount;
    double sumX = 0.0, sumY = 0.0;
    for (int i = 0; i < n; i++) {
        sumX += particles[i].x;
        sumY += particles[i].y;
    }
    const double meanX = sumX / n;
    const double meanY = sumY / n;
    double varX = 0.0, varY = 0.0;
    for (int i = 0; i < n; i++) {
        varX += (particles[i].x - meanX) * (particles[i].x - meanX);
        varY += (particles[i].y - meanY) * (particles[i].y - meanY);
    }
    return {static_cast<float>(std::sqrt(varX / n)), static_cast<float>(std::sqrt(varY / n))};
}

Pose MclTracking::getRawEstimate() const {
    std::lock_guard<pros::Mutex> lock(mMutex);
    return mRawEstimate;
}

std::array<MclTracking::SensorStatus, MclTracking::SENSOR_COUNT> MclTracking::sensorStatus() const {
    std::lock_guard<pros::Mutex> lock(mMutex);
    return mSensorStatus;
}

MclTracking::Stats MclTracking::stats() const {
    std::lock_guard<pros::Mutex> lock(mMutex);
    Stats s;
    s.updates = mUpdates;
    s.nEff = mLastNEff;
    s.validParticles = mValidParticles;
    s.sensorsUsed = mSensorsUsed;
    s.resamples = mResamples;
    s.collapses = mCollapses;
    s.syncProp = mLastSyncProp;

    auto summarize = [](const std::array<std::uint32_t, TIMING_WINDOW>& ring, int count, float& median, float* p95,
                        float& max) {
        const int n = std::min(count, TIMING_WINDOW);
        if (n == 0) return;
        std::array<std::uint32_t, TIMING_WINDOW> v{};
        std::copy(ring.begin(), ring.begin() + n, v.begin());
        std::sort(v.begin(), v.begin() + n);
        median = static_cast<float>(v[n / 2]) / 1000.0f;
        if (p95 != nullptr) *p95 = static_cast<float>(v[(n - 1) * 95 / 100]) / 1000.0f;
        max = static_cast<float>(v[n - 1]) / 1000.0f;
    };
    summarize(mComputeUs, mTimingCount, s.computeMedianMs, &s.computeP95Ms, s.computeMaxMs);
    summarize(mPeriodUs, mPeriodCount, s.periodMedianMs, nullptr, s.periodMaxMs);
    return s;
}

}  // namespace FBLIB
