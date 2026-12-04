#include "sim/drive_world.hpp"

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
    : mSpec(spec), mX(start.x), mY(start.y), mTheta(start.theta) {
    fakepros::resetDevices();
    {
        std::lock_guard<std::mutex> g(fakepros::deviceMutex());
        const int gearset = spec.cartridgeRpm >= 500 ? 2 : (spec.cartridgeRpm >= 150 ? 1 : 0);
        for (int p : spec.leftPorts) fakepros::motor(p).gearset = gearset;
        for (int p : spec.rightPorts) fakepros::motor(p).gearset = gearset;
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

}  // namespace sim
