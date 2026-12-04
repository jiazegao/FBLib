#include "sim/drive_world.hpp"

#include <algorithm>
#include <cmath>

#include "fakepros.hpp"

namespace sim {
namespace {

constexpr double PI = 3.14159265358979323846;

double sgn(int port) { return port < 0 ? -1.0 : 1.0; }

/// Target wheel speed (in/s) for one side from its motors' commands, and the
/// side's average voltage.
double targetSpeed(const std::vector<int>& ports, const DriveSpec& spec, double freeSpeed, double& voltsOut) {
    double volts = 0.0;
    double velocityRpm = 0.0;
    int voltageMotors = 0;
    int velocityMotors = 0;
    for (int p : ports) {
        const auto& m = fakepros::motor(p);
        if (m.mode == fakepros::MotorMode::Voltage) {
            volts += sgn(p) * m.voltageMv / 1000.0;
            voltageMotors++;
        } else if (m.mode == fakepros::MotorMode::Velocity) {
            velocityRpm += sgn(p) * m.velocityRpm;
            velocityMotors++;
        }
        // Brake mode: no drive, so the lag brings the side to rest
    }
    if (velocityMotors > 0 && voltageMotors == 0) {
        voltsOut = 0.0;
        const double wheelRpm = velocityRpm / velocityMotors * spec.wheelRpm / spec.cartridgeRpm;
        return wheelRpm / 60.0 * PI * spec.wheelDiameter;
    }
    volts = ports.empty() ? 0.0 : volts / static_cast<double>(ports.size());
    voltsOut = volts;
    const double magnitude = std::fabs(volts) - spec.staticVolts;
    if (magnitude <= 0.0) return 0.0;
    return (volts > 0 ? 1.0 : -1.0) * magnitude / (12.0 - spec.staticVolts) * freeSpeed;
}

}  // namespace

DriveWorld::DriveWorld(const DriveSpec& spec, const FBLIB::Pose& start)
    : mSpec(spec), mX(start.x), mY(start.y), mTheta(start.theta), mRng(spec.seed) {
    fakepros::resetDevices();
    {
        std::lock_guard<std::mutex> g(fakepros::deviceMutex());
        const int gearset = spec.cartridgeRpm >= 500 ? 2 : (spec.cartridgeRpm >= 150 ? 1 : 0);
        for (int p : spec.leftPorts) fakepros::motor(p).gearset = gearset;
        for (int p : spec.rightPorts) fakepros::motor(p).gearset = gearset;
    }
    {
        std::lock_guard<std::mutex> lock(mMutex);
        readDistanceSensors();
    }
    fakepros::setWorldStep([this](double dt) { step(dt); });
}

DriveWorld::~DriveWorld() { fakepros::setWorldStep(nullptr); }

double DriveWorld::freeSpeed() const { return mSpec.wheelRpm / 60.0 * PI * mSpec.wheelDiameter; }

void DriveWorld::step(double dt) {
    const double vFree = freeSpeed();
    double targetL, targetR, voltsL, voltsR;
    {
        std::lock_guard<std::mutex> g(fakepros::deviceMutex());
        targetL = targetSpeed(mSpec.leftPorts, mSpec, vFree, voltsL);
        targetR = targetSpeed(mSpec.rightPorts, mSpec, vFree, voltsR);
    }

    std::lock_guard<std::mutex> lock(mMutex);
    mVoltsL = voltsL;
    mVoltsR = voltsR;
    const double blend = 1.0 - std::exp(-dt / mSpec.timeConstant);
    mVL += (targetL - mVL) * blend;
    mVR += (targetR - mVR) * blend;
    if (targetL == 0.0 && std::fabs(mVL) < 0.05) mVL = 0.0;
    if (targetR == 0.0 && std::fabs(mVR) < 0.05) mVR = 0.0;

    const double v = 0.5 * (mVL + mVR);
    const double omega = (mVR - mVL) / mSpec.trackWidth;
    const double mid = mTheta + 0.5 * omega * dt;
    mX += v * std::cos(mid) * dt;
    mY += v * std::sin(mid) * dt;
    mTheta += omega * dt;
    mThetaTotal += omega * dt;
    mSL += mVL * dt;
    mSR += mVR * dt;
    mSVert += (v + mSpec.vertOffset * omega) * dt;
    mSHoriz += (mSpec.horizOffset * omega) * dt;
    if (mSpec.walls) keepInsideWalls(dt);

    mSinceDistanceMs += dt * 1000.0;
    if (!mSpec.distanceSensors.empty() &&
        mSinceDistanceMs + 1e-9 >= static_cast<double>(mSpec.distancePeriodMs)) {
        mSinceDistanceMs = 0.0;
        readDistanceSensors();
    }

    mSinceSampleMs += dt * 1000.0;
    if (mSinceSampleMs + 1e-9 >= static_cast<double>(mSpec.sensorPeriodMs)) {
        mSinceSampleMs = 0.0;
        // Lock order: kernel, world, devices (nothing takes them the other way)
        const double motorDegPerInch = 360.0 / (PI * mSpec.wheelDiameter) * (mSpec.cartridgeRpm / mSpec.wheelRpm);
        const double tick = mSpec.cartridgeRpm >= 500 ? 1.2 : (mSpec.cartridgeRpm >= 150 ? 0.4 : 0.2);
        auto quantize = [&](double deg) {
            return mSpec.quantizeEncoders ? std::round(deg / tick) * tick : deg;
        };
        std::lock_guard<std::mutex> g(fakepros::deviceMutex());
        for (int p : mSpec.leftPorts) {
            auto& m = fakepros::motor(p);
            m.rawPositionDeg = sgn(p) * quantize(mSL * motorDegPerInch);
            m.actualRpm = sgn(p) * mVL * motorDegPerInch / 6.0;
        }
        for (int p : mSpec.rightPorts) {
            auto& m = fakepros::motor(p);
            m.rawPositionDeg = sgn(p) * quantize(mSR * motorDegPerInch);
            m.actualRpm = sgn(p) * mVR * motorDegPerInch / 6.0;
        }
        fakepros::imu(mSpec.imuPort).rawRotationDeg = -mThetaTotal * 180.0 / PI * mSpec.imuScale;
        if (mSpec.vertPort != 0) {
            fakepros::rotation(mSpec.vertPort).rawCentideg =
                sgn(mSpec.vertPort) * mSVert / (PI * mSpec.vertDiameter) * 36000.0;
        }
        if (mSpec.horizPort != 0) {
            fakepros::rotation(mSpec.horizPort).rawCentideg =
                sgn(mSpec.horizPort) * mSHoriz / (PI * mSpec.horizDiameter) * 36000.0;
        }
    }
}

FBLIB::Pose DriveWorld::pose() const {
    std::lock_guard<std::mutex> lock(mMutex);
    return {static_cast<float>(mX), static_cast<float>(mY), FBLIB::wrapRad(static_cast<float>(mTheta))};
}

double DriveWorld::speed() const {
    std::lock_guard<std::mutex> lock(mMutex);
    return 0.5 * (mVL + mVR);
}

double DriveWorld::turnRate() const {
    std::lock_guard<std::mutex> lock(mMutex);
    return (mVR - mVL) / mSpec.trackWidth;
}

double DriveWorld::leftVolts() const {
    std::lock_guard<std::mutex> lock(mMutex);
    return mVoltsL;
}

double DriveWorld::rightVolts() const {
    std::lock_guard<std::mutex> lock(mMutex);
    return mVoltsR;
}

void DriveWorld::shove(double dx, double dy, double dTheta) {
    std::lock_guard<std::mutex> lock(mMutex);
    mX += dx;
    mY += dy;
    mTheta += dTheta;
    mThetaTotal += dTheta;
}

// The wall pushes the footprint back inside. The drive wheels stall instead
// of spinning on: whatever forward travel the wall took back, they (and the
// tracking wheels) did not turn either.
void DriveWorld::keepInsideWalls(double dt) {
    const double c = std::cos(mTheta);
    const double s = std::sin(mTheta);
    const double reachX = std::fabs(c) * mSpec.halfLength + std::fabs(s) * mSpec.halfWidth;
    const double reachY = std::fabs(s) * mSpec.halfLength + std::fabs(c) * mSpec.halfWidth;
    const double w = mSpec.fieldHalf;
    double px = 0.0;
    double py = 0.0;
    if (mX + reachX > w) px = w - (mX + reachX);
    if (mX - reachX < -w) px = -w - (mX - reachX);
    if (mY + reachY > w) py = w - (mY + reachY);
    if (mY - reachY < -w) py = -w - (mY - reachY);
    if (px == 0.0 && py == 0.0) return;
    mX += px;
    mY += py;
    const double forward = px * c + py * s;
    mSL += forward;
    mSR += forward;
    mVL += forward / dt;
    mVR += forward / dt;
    mSVert += forward;
    mSHoriz += -px * s + py * c;  // a horizontal tracking wheel rolls with the sideways push
}

void DriveWorld::setField(const FBLIB::MclTracking::FieldMap& map) {
    auto segments = [](const std::vector<FBLIB::MclTracking::LineObstacle>& lines) {
        std::vector<Segment> out;
        for (const auto& l : lines) out.push_back({l.p1.x, l.p1.y, l.p2.x, l.p2.y});
        return out;
    };
    auto discs = [](const std::vector<FBLIB::MclTracking::CircleObstacle>& circles) {
        std::vector<Disc> out;
        for (const auto& c : circles) out.push_back({c.x, c.y, c.radius});
        return out;
    };
    std::lock_guard<std::mutex> lock(mMutex);
    mHighSegments = segments(map.highLines);
    mLowSegments = segments(map.lowLines);
    mSegments = segments(map.universalLines);
    mHighDiscs = discs(map.highCircles);
    mLowDiscs = discs(map.lowCircles);
    mDiscs = discs(map.universalCircles);
    readDistanceSensors();
}

void DriveWorld::setObjects(const std::vector<Disc>& objects) {
    std::lock_guard<std::mutex> lock(mMutex);
    mObjects = objects;
    readDistanceSensors();
}

double DriveWorld::castRay(double x, double y, double c, double s, bool high) const {
    const double w = mSpec.fieldHalf;
    double best = 1e9;
    if (c > 1e-12) best = std::min(best, (w - x) / c);
    if (c < -1e-12) best = std::min(best, (-w - x) / c);
    if (s > 1e-12) best = std::min(best, (w - y) / s);
    if (s < -1e-12) best = std::min(best, (-w - y) / s);

    auto segments = [&](const std::vector<Segment>& list) {
        for (const Segment& g : list) {
            const double ex = g.x2 - g.x1;
            const double ey = g.y2 - g.y1;
            const double den = c * ey - s * ex;
            if (std::fabs(den) < 1e-12) continue;
            const double dx = g.x1 - x;
            const double dy = g.y1 - y;
            const double t = (dx * ey - dy * ex) / den;
            const double u = (dx * s - dy * c) / den;
            if (t > 0.0 && u >= 0.0 && u <= 1.0) best = std::min(best, t);
        }
    };
    auto discs = [&](const std::vector<Disc>& list) {
        for (const Disc& d : list) {
            const double fx = x - d.x;
            const double fy = y - d.y;
            const double b = fx * c + fy * s;
            const double k = fx * fx + fy * fy - d.r * d.r;
            if (k <= 0.0) {  // the sensor is inside it
                best = 0.0;
                continue;
            }
            const double disc = b * b - k;
            if (disc < 0.0) continue;
            const double t = -b - std::sqrt(disc);
            if (t > 0.0) best = std::min(best, t);
        }
    };
    segments(high ? mHighSegments : mLowSegments);
    segments(mSegments);
    discs(high ? mHighDiscs : mLowDiscs);
    discs(mDiscs);
    discs(mObjects);
    return best;
}

void DriveWorld::readDistanceSensors() {
    if (mSpec.distanceSensors.empty()) return;
    const double c = std::cos(mTheta);
    const double s = std::sin(mTheta);
    std::vector<std::pair<std::int32_t, std::int32_t>> readings;  // mm, confidence
    for (const DistanceSensorSpec& d : mSpec.distanceSensors) {
        const double x = mX + d.x * c - d.y * s;
        const double y = mY + d.x * s + d.y * c;
        const double angle = mTheta + d.theta;
        double mm = castRay(x, y, std::cos(angle), std::sin(angle), d.high) * 25.4;
        if (mm > 2000.0) {
            readings.push_back({9999, 0});
            continue;
        }
        mm += std::max(3.0, mSpec.distanceNoise * mm) * mNoise(mRng);
        const auto reported = static_cast<std::int32_t>(std::lround(std::max(0.0, mm)));
        readings.push_back({reported, reported > 200 ? 63 : 10});
    }
    std::lock_guard<std::mutex> g(fakepros::deviceMutex());
    for (std::size_t i = 0; i < readings.size(); i++) {
        auto& sensor = fakepros::distance(mSpec.distanceSensors[i].port);
        sensor.mm = readings[i].first;
        sensor.confidence = readings[i].second;
    }
}

}  // namespace sim
