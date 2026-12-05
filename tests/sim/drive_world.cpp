#include "sim/drive_world.hpp"

#include <algorithm>
#include <cmath>

#include "fakepros.hpp"

namespace sim {
namespace {

constexpr double PI = 3.14159265358979323846;

double sgn(int port) { return port < 0 ? -1.0 : 1.0; }

/// Target wheel speed (in/s) for one side from its motors' commands, the
/// side's average voltage, and how fast its speed follows (time constant, s).
double targetSpeed(const std::vector<int>& ports, const DriveSpec& spec, double freeSpeed, double& voltsOut,
                   double& tauOut) {
    double volts = 0.0;
    double velocityRpm = 0.0;
    int voltageMotors = 0;
    int velocityMotors = 0;
    tauOut = spec.timeConstant;
    for (int p : ports) {
        const auto& m = fakepros::motor(p);
        bool braking = m.mode == fakepros::MotorMode::Brake;
        if (m.mode == fakepros::MotorMode::Voltage) {
            volts += sgn(p) * m.voltageMv / 1000.0;
            voltageMotors++;
            braking = spec.zeroVoltsBrakes && m.voltageMv == 0.0;
        } else if (m.mode == fakepros::MotorMode::Velocity) {
            velocityRpm += sgn(p) * m.velocityRpm;
            velocityMotors++;
        }
        // A braking motor drives nothing; its brake mode decides how fast
        // the side stops (COAST: like 0 V)
        if (braking && m.brakeMode == 1) tauOut = std::min(tauOut, spec.brakeTimeConstant);
        if (braking && m.brakeMode == 2) tauOut = std::min(tauOut, spec.holdTimeConstant);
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

bool isSmallMotor(const DriveSpec& spec, int port) {
    return std::find(spec.smallMotorPorts.begin(), spec.smallMotorPorts.end(), port) != spec.smallMotorPorts.end();
}

}  // namespace

DriveWorld::DriveWorld(const DriveSpec& spec, const FBLIB::Pose& start)
    : mSpec(spec), mX(start.x), mY(start.y), mTheta(start.theta), mRng(spec.seed) {
    fakepros::resetDevices();
    {
        std::lock_guard<std::mutex> g(fakepros::deviceMutex());
        const int gearset = spec.cartridgeRpm >= 500 ? 2 : (spec.cartridgeRpm >= 150 ? 1 : 0);
        for (const auto* ports : {&spec.leftPorts, &spec.rightPorts}) {
            for (int p : *ports) {
                auto& m = fakepros::motor(p);
                m.gearset = isSmallMotor(spec, p) ? 1 : gearset;  // 5.5 W: 200 rpm
                m.type = isSmallMotor(spec, p) ? 1 : 0;
            }
        }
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
    double targetL, targetR, voltsL, voltsR, tauL, tauR;
    {
        std::lock_guard<std::mutex> g(fakepros::deviceMutex());
        targetL = targetSpeed(mSpec.leftPorts, mSpec, vFree, voltsL, tauL);
        targetR = targetSpeed(mSpec.rightPorts, mSpec, vFree, voltsR, tauR);
    }

    std::lock_guard<std::mutex> lock(mMutex);
    mVoltsL = voltsL;
    mVoltsR = voltsR;
    mVL += (targetL - mVL) * (1.0 - std::exp(-dt / tauL));
    mVR += (targetR - mVR) * (1.0 - std::exp(-dt / tauR));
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
        // Each motor turns at its own rpm for the same wheel speed (a 5.5 W
        // motor is a 200 rpm one), and counts its own ticks (300 per rev at
        // 600 rpm, 900 at 200 rpm)
        auto encode = [&](int p, double travel, double speed) {
            const double motorRpm = isSmallMotor(mSpec, p) ? 200.0 : mSpec.cartridgeRpm;
            const double degPerInch = 360.0 / (PI * mSpec.wheelDiameter) * (motorRpm / mSpec.wheelRpm);
            const double tick = motorRpm >= 500 ? 1.2 : (motorRpm >= 150 ? 0.4 : 0.2);
            const double deg = travel * degPerInch;
            auto& m = fakepros::motor(p);
            m.rawPositionDeg = sgn(p) * (mSpec.quantizeEncoders ? std::round(deg / tick) * tick : deg);
            m.actualRpm = sgn(p) * speed * degPerInch / 6.0;
        };
        std::lock_guard<std::mutex> g(fakepros::deviceMutex());
        for (int p : mSpec.leftPorts) encode(p, mSL, mVL);
        for (int p : mSpec.rightPorts) encode(p, mSR, mVR);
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
