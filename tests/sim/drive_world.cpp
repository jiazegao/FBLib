#include "sim/drive_world.hpp"

#include <algorithm>
#include <cmath>

#include "fakepros.hpp"

namespace sim {
namespace {

constexpr double PI = 3.14159265358979323846;

double sgn(int port) { return port < 0 ? -1.0 : 1.0; }

/// Target wheel speed (in/s) for one side from its motors' commands and what
/// its wheels' scrub does to them (`scrub`, volts), the side's average voltage,
/// and how fast its speed follows (time constant, s).
double targetSpeed(const std::vector<int>& ports, const DriveSpec& spec, double freeSpeed, double scrub,
                   double& voltsOut, double& tauOut) {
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
    if (voltageMotors > 0) volts += scrub;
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
    // (against the way it turns, all of it but in the gentlest of turns)
    const double scrub = mSpec.scrubVolts * std::tanh((mVR - mVL) / mSpec.trackWidth / 0.15);
    {
        std::lock_guard<std::mutex> g(fakepros::deviceMutex());
        targetL = targetSpeed(mSpec.leftPorts, mSpec, vFree, scrub, voltsL, tauL);
        targetR = targetSpeed(mSpec.rightPorts, mSpec, vFree, -scrub, voltsR, tauR);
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
    mTime += dt;
    mSL += mVL * dt;
    mSR += mVR * dt;
    mSVert += (v + mSpec.vertOffset * omega) * dt;
    mSHoriz += (mSpec.horizOffset * omega) * dt;
    if (mSpec.walls) keepInsideWalls(dt);
    mHistory.push_back({mTime, mX, mY, mTheta});
    if (mHistory.size() > 2 && mHistory[1].t < mTime - 0.25) mHistory.erase(mHistory.begin());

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
        for (const auto& l : lines) out.push_back({l.p1.x, l.p1.y, l.p2.x, l.p2.y, l.group});
        return out;
    };
    auto discs = [](const std::vector<FBLIB::MclTracking::CircleObstacle>& circles) {
        std::vector<Disc> out;
        for (const auto& c : circles) out.push_back({c.x, c.y, c.radius, c.group});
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

void DriveWorld::setFieldGroup(int group, bool isPresent) {
    if (group < 0 || group >= 64) return;
    std::lock_guard<std::mutex> lock(mMutex);
    const std::uint64_t bit = std::uint64_t{1} << group;
    mAbsentGroups = isPresent ? (mAbsentGroups & ~bit) : (mAbsentGroups | bit);
    readDistanceSensors();
}

bool DriveWorld::present(int group) const {
    return group < 0 || group >= 64 || ((mAbsentGroups >> group) & 1u) == 0;
}

void DriveWorld::setObjects(const std::vector<Disc>& objects) {
    std::lock_guard<std::mutex> lock(mMutex);
    mObjects = objects;
    readDistanceSensors();
}

double DriveWorld::castRay(double x, double y, double c, double s, bool high, double* wallCos) const {
    const double w = mSpec.fieldHalf;
    double best = 1e9;
    double cosOffSquare = 1.0;
    auto wall = [&](double t, double cosNormal) {
        if (t < best) {
            best = t;
            cosOffSquare = std::fabs(cosNormal);
        }
    };
    if (c > 1e-12) wall((w - x) / c, c);
    if (c < -1e-12) wall((-w - x) / c, c);
    if (s > 1e-12) wall((w - y) / s, s);
    if (s < -1e-12) wall((-w - y) / s, s);
    const double wallDist = best;

    auto segments = [&](const std::vector<Segment>& list) {
        for (const Segment& g : list) {
            if (!present(g.group)) continue;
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
            if (!present(d.group)) continue;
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
    if (wallCos != nullptr) *wallCos = (best < wallDist) ? 1.0 : cosOffSquare;
    return best;
}

void DriveWorld::poseAgo(double ago, double& x, double& y, double& theta) const {
    x = mX;
    y = mY;
    theta = mTheta;
    const double t = mTime - ago;
    if (ago <= 0.0 || mHistory.empty() || t >= mHistory.back().t) return;
    if (t <= mHistory.front().t) {
        x = mHistory.front().x;
        y = mHistory.front().y;
        theta = mHistory.front().theta;
        return;
    }
    for (std::size_t i = mHistory.size() - 1; i > 0; i--) {
        const PastPose& a = mHistory[i - 1];
        const PastPose& b = mHistory[i];
        if (a.t <= t) {
            const double f = (b.t > a.t) ? (t - a.t) / (b.t - a.t) : 1.0;
            x = a.x + (b.x - a.x) * f;
            y = a.y + (b.y - a.y) * f;
            theta = a.theta + (b.theta - a.theta) * f;
            return;
        }
    }
}

void DriveWorld::readDistanceSensors() {
    if (mSpec.distanceSensors.empty()) return;
    // The readings describe where the robot was distanceLatencyMs ago
    double px, py, ptheta;
    poseAgo(mSpec.distanceLatencyMs / 1000.0, px, py, ptheta);
    const double c = std::cos(ptheta);
    const double s = std::sin(ptheta);
    struct Reading {
        std::int32_t mm, confidence;
    };
    std::vector<Reading> readings;
    for (const DistanceSensorSpec& d : mSpec.distanceSensors) {
        const double x = px + d.x * c - d.y * s;
        const double y = py + d.x * s + d.y * c;
        const double angle = ptheta + d.theta;
        double wallCos = 1.0;
        double inches = castRay(x, y, std::cos(angle), std::sin(angle), d.high, &wallCos);
        std::int32_t confidence = 63;
        if (mSpec.steepWallsReadShort && wallCos < 1.0) {
            // 1239E's logs: fine to 40° off square, a median 3.3" short at
            // 50-60° and 13.7" beyond, with low confidence
            const double offDeg = std::acos(std::clamp(wallCos, 0.0, 1.0)) * 180.0 / PI;
            double shortBy = 0.0;
            if (offDeg > 65.0) {
                shortBy = 13.7;
            } else if (offDeg > 55.0) {
                shortBy = 3.3 + (13.7 - 3.3) * (offDeg - 55.0) / 10.0;
            } else if (offDeg > 40.0) {
                shortBy = 3.3 * (offDeg - 40.0) / 15.0;
            }
            if (offDeg > 55.0) confidence = 15;
            inches = std::max(inches - shortBy, 0.5);
        }
        double mm = (inches * d.scale + d.offset) * 25.4;
        if (mm > 2000.0) {
            readings.push_back({9999, 0});
            continue;
        }
        mm += std::max(3.0, mSpec.distanceNoise * mm) * mNoise(mRng);
        const auto reported = static_cast<std::int32_t>(std::lround(std::max(0.0, mm)));
        readings.push_back({reported, reported > 200 ? confidence : 10});
    }
    std::lock_guard<std::mutex> g(fakepros::deviceMutex());
    for (std::size_t i = 0; i < readings.size(); i++) {
        auto& sensor = fakepros::distance(mSpec.distanceSensors[i].port);
        sensor.mm = readings[i].mm;
        sensor.confidence = readings[i].confidence;
        sensor.objectSize = readings[i].mm == 9999 ? 0 : 200;
    }
}

}  // namespace sim
