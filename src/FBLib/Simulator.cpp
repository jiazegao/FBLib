#include "FBLib/Simulator.hpp"

#include "FBLib/Chassis.hpp"

#ifdef VEXSIM
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "vexsim/sim.hpp"
#endif

// The only file that knows whether this build is the simulator's: every other
// part of the library calls these functions as they are.

namespace FBLIB {
namespace simulator {

#ifdef VEXSIM

namespace {

/// The setting `name` as the run gives it: a benchmark controller's option,
/// else the environment variable FBLIB_<NAME>
bool lookup(const char* name, std::string& value) {
    const vexsim::Task& task = vexsim::benchmark_task();
    const auto option = task.options.find(name);
    if (option != task.options.end()) {
        value = option->second;
        return true;
    }
    std::string variable = "FBLIB_";
    for (const char* c = name; *c != '\0'; c++) {
        variable += static_cast<char>(std::toupper(static_cast<unsigned char>(*c)));
    }
    const char* found = std::getenv(variable.c_str());
    if (found == nullptr) return false;
    value = found;
    return true;
}

void gains(PIDGains& g, const char* kp, const char* ki, const char* kd) {
    g.kP = number(kp, g.kP);
    g.kI = number(ki, g.kI);
    g.kD = number(kd, g.kD);
}

/// Standard-math radians as vexsim has headings: degrees clockwise from +Y
double vexDegrees(float thetaRad) {
    return std::isfinite(thetaRad) ? static_cast<double>(stdRadToVexDeg(thetaRad)) : std::nan("");
}

}  // namespace

bool active() {
    return true;
}

bool has(const char* name) {
    std::string value;
    return lookup(name, value);
}

float number(const char* name, float fallback) {
    std::string value;
    if (!lookup(name, value)) return fallback;
    char* end = nullptr;
    const float parsed = std::strtof(value.c_str(), &end);
    if (end == value.c_str() || !std::isfinite(parsed)) {
        std::printf("FBLib: the setting %s is \"%s\", which isn't a number: using %g\n", name, value.c_str(),
                    static_cast<double>(fallback));
        return fallback;
    }
    return parsed;
}

bool flag(const char* name, bool fallback) {
    std::string value;
    if (!lookup(name, value)) return fallback;
    for (char& c : value) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (value == "1" || value == "true" || value == "on" || value == "yes") return true;
    if (value == "0" || value == "false" || value == "off" || value == "no") return false;
    std::printf("FBLib: the setting %s is \"%s\", which is neither on nor off: using %s\n", name, value.c_str(),
                fallback ? "on" : "off");
    return fallback;
}

std::string text(const char* name, const std::string& fallback) {
    std::string value;
    return lookup(name, value) ? value : fallback;
}

ChassisConfig configured(const ChassisConfig& given) {
    ChassisConfig c = given;
    gains(c.lateralGains, "lateral_kp", "lateral_ki", "lateral_kd");
    gains(c.angularGains, "angular_kp", "angular_ki", "angular_kd");
    c.lateralOptions.integralZone = number("lateral_integral_zone", c.lateralOptions.integralZone);
    c.lateralOptions.integralLimit = number("lateral_integral_limit", c.lateralOptions.integralLimit);
    c.lateralOptions.signFlipReset = flag("lateral_sign_flip_reset", c.lateralOptions.signFlipReset);
    c.lateralOptions.derivativeFilter = number("lateral_derivative_filter", c.lateralOptions.derivativeFilter);
    // (the angular zone in degrees: the PID's own unit is the radian)
    c.angularOptions.integralZone =
        degToRad(number("angular_integral_zone_deg", radToDeg(c.angularOptions.integralZone)));
    c.angularOptions.integralLimit = number("angular_integral_limit", c.angularOptions.integralLimit);
    c.angularOptions.signFlipReset = flag("angular_sign_flip_reset", c.angularOptions.signFlipReset);
    c.angularOptions.derivativeFilter = number("angular_derivative_filter", c.angularOptions.derivativeFilter);

    c.exits.settleMs = number("settle_ms", c.exits.settleMs);
    c.exits.nearFactor = number("near_factor", c.exits.nearFactor);
    c.exits.nearMs = number("near_ms", c.exits.nearMs);
    c.exits.stopSpeed = number("stop_speed", c.exits.stopSpeed);
    c.exits.stopTurnSpeed = number("stop_turn_speed", c.exits.stopTurnSpeed);
    c.exits.speedWindowMs = number("speed_window_ms", c.exits.speedWindowMs);
    c.stallTimeoutMs = number("stall_timeout_ms", c.stallTimeoutMs);

    MclTracking::Config& mcl = c.mclConfig;
    mcl.particleCount = static_cast<int>(number("mcl_particles", static_cast<float>(mcl.particleCount)));
    mcl.resampleThreshold =
        static_cast<int>(number("mcl_resample_threshold", static_cast<float>(mcl.resampleThreshold)));
    mcl.criticalResampleThreshold = static_cast<int>(
        number("mcl_critical_resample_threshold", static_cast<float>(mcl.criticalResampleThreshold)));
    mcl.resampleJitter = number("mcl_resample_jitter", mcl.resampleJitter);
    mcl.maxDistFromOdom = number("mcl_max_dist_from_odom", mcl.maxDistFromOdom);
    mcl.trackingWheelVariance = number("mcl_tracking_wheel_variance", mcl.trackingWheelVariance);
    mcl.imeVariance = number("mcl_ime_variance", mcl.imeVariance);
    mcl.confidenceThreshold =
        static_cast<int>(number("mcl_confidence_threshold", static_cast<float>(mcl.confidenceThreshold)));
    mcl.nearSigma = number("mcl_near_sigma", mcl.nearSigma);
    mcl.farSigmaFraction = number("mcl_far_sigma_fraction", mcl.farSigmaFraction);
    mcl.sensorCountScaling = number("mcl_sensor_count_scaling", mcl.sensorCountScaling);
    mcl.faultTolerance = number("mcl_fault_tolerance", mcl.faultTolerance);
    mcl.longReadingTolerance = number("mcl_long_reading_tolerance", mcl.longReadingTolerance);
    mcl.maxWallAngle = number("mcl_max_wall_angle", mcl.maxWallAngle);
    mcl.sensorLagMs = number("mcl_sensor_lag_ms", mcl.sensorLagMs);
    mcl.syncPropDriving = number("mcl_sync_prop_driving", mcl.syncPropDriving);
    mcl.syncPropIdle = number("mcl_sync_prop_idle", mcl.syncPropIdle);
    mcl.seed = static_cast<std::uint32_t>(number("mcl_seed", static_cast<float>(mcl.seed)));
    return c;
}

std::uint32_t seed() {
    const char* given = std::getenv("VEXSIM_SEED");
    if (given == nullptr) return 0;
    const std::uint32_t mixed = static_cast<std::uint32_t>(std::strtoul(given, nullptr, 10)) + 0x9E3779B9u;
    return mixed == 0 ? 1 : mixed;  // (0 means "none")
}

bool startPose(Pose& pose) {
    // "x,y,theta" as vexsim gives poses to robot code: inches, and degrees clockwise from +Y
    const char* given = std::getenv("VEXSIM_START");
    float x = 0.0f, y = 0.0f, theta = 0.0f;
    if (given == nullptr || std::sscanf(given, "%f,%f,%f", &x, &y, &theta) != 3) return false;
    pose = {x, y, vexToStdRad(theta)};
    return true;
}

void reportPose(const Pose& pose) {
    vexsim::report_pose(pose.x, pose.y, stdRadToVexDeg(pose.theta));
}

void motionStarted(std::uint32_t id, const MotionGoal& goal) {
    vexsim::MotionTarget target;
    target.x = goal.x;  // (a float's NaN stays one)
    target.y = goal.y;
    target.facing = goal.facing;
    // facing a point: how far clockwise of it; else the heading itself, as vexsim has them
    target.theta = goal.facing ? static_cast<double>(-radToDeg(goal.theta)) : vexDegrees(goal.theta);
    target.tolerance_in = goal.tolerance;
    target.tolerance_deg = goal.headingTolerance;
    vexsim::motion_started(static_cast<int>(id), goal.name, target);
}

void motionEnded(const MotionResult& result) {
    vexsim::MotionEnd end = vexsim::MotionEnd::gave_up;  // stopped short, stalled, timeout, cancelled
    if (result.exit == MotionExit::Settled) {
        end = vexsim::MotionEnd::settled;
    } else if (result.reached()) {  // passed, early exit, or a motion that ended itself
        end = vexsim::MotionEnd::passed;
    }
    vexsim::motion_ended(static_cast<int>(result.id), toString(result.exit), end);
}

void setElement(const std::string& name, bool present) {
    vexsim::set_element(name, present);
}

bool runRoute() {
#ifdef VEXSIM_ROUTES
    return vexsim::run_route();
#else
    return false;  // (a vexsim from before it ran a route where the robot's code says)
#endif
}

bool runBenchmark(Chassis& chassis) {
    vexsim::Task& task = vexsim::benchmark_task();
    if (!task) return false;

    // The benchmark's poses are x, y in inches and theta in degrees clockwise from +Y
    chassis.setPose({static_cast<float>(task.start_x), static_cast<float>(task.start_y),
                     vexToStdRad(static_cast<float>(task.start_theta))});
    if (has("hold")) {
        chassis.setBrakeMode(flag("hold", true) ? pros::E_MOTOR_BRAKE_HOLD : pros::E_MOTOR_BRAKE_COAST);
    }
    const float timeout = static_cast<float>(task.timeout_ms);
    const float maxSpeed = number("max_speed", 127.0f);
    const float minSpeed = number("min_speed", 0.0f);
    const float x = static_cast<float>(task.x);
    const float y = static_cast<float>(task.y);
    const float theta = static_cast<float>(task.theta);

    MotionResult result;
    if (task.type == "move_to_point") {
        MoveToPointParams p;
        p.forwards = task.forwards;
        p.maxSpeed = maxSpeed;
        p.minSpeed = minSpeed;
        p.targetTolerance = number("tolerance", p.targetTolerance);
        result = chassis.moveToPoint(x, y, timeout, p);
    } else if (task.type == "move_to_pose") {
        BoomerangParams p;
        p.maxSpeed = maxSpeed;
        p.minSpeed = minSpeed;
        p.targetTolerance = number("tolerance", p.targetTolerance);
        p.headingTolerance = number("heading_tolerance", p.headingTolerance);
        p.lead = number("lead", p.lead);
        p.leadDecay = number("lead_decay", p.leadDecay);
        result = chassis.moveBoomerang(x, y, theta, timeout, p);
    } else if (task.type == "turn_to_heading") {
        TurntoHeadingParams p;
        p.maxSpeed = maxSpeed;
        p.minSpeed = minSpeed;
        p.targetTolerance = number("heading_tolerance", p.targetTolerance);
        result = chassis.turnToHeading(theta, timeout, p);
    } else if (task.type == "drive") {
        MoveDistanceParams p;
        p.maxSpeed = maxSpeed;
        p.minSpeed = minSpeed;
        p.targetTolerance = number("tolerance", p.targetTolerance);
        result = chassis.moveDistance(static_cast<float>(task.distance), timeout, p);
    } else if (task.type == "follow") {
        // The reference path, a point an inch: "x, y, speed" lines. Each
        // pose's theta is the direction of travel there.
        std::vector<Pose> path;
        std::size_t at = 0;
        while (at < task.path.size()) {
            std::size_t next = task.path.find('\n', at);
            if (next == std::string::npos) next = task.path.size();
            float px = 0.0f, py = 0.0f;
            if (std::sscanf(task.path.substr(at, next - at).c_str(), "%f, %f", &px, &py) == 2) {
                path.push_back({px, py, 0.0f});
            }
            at = next + 1;
        }
        for (std::size_t i = 0; i < path.size(); i++) {
            const Pose& from = path[i > 0 ? i - 1 : i];
            const Pose& to = path[i + 1 < path.size() ? i + 1 : i];
            path[i].theta = std::atan2(to.y - from.y, to.x - from.x);
        }
        RAMSETEParams p;
        p.maxSpeed = maxSpeed;
        p.minSpeed = minSpeed;
        p.bBar = number("b_bar", p.bBar);
        p.zeta = number("zeta", p.zeta);
        p.targetTolerance = number("tolerance", p.targetTolerance);
        p.headingTolerance = number("heading_tolerance", p.headingTolerance);
        p.lookaheadDist = number("lookahead", p.lookaheadDist);
        p.maxAccel = number("max_accel", p.maxAccel);
        result = chassis.moveRAMSETE(path, timeout, p);
    } else {
        std::printf("FBLib: no motion for the benchmark's task \"%s\"\n", task.type.c_str());
        return true;
    }
    std::printf("FBLib: %s ended %s, %.2f in and %.1f deg off by its own pose, after %.0f ms\n", task.type.c_str(),
                toString(result.exit), static_cast<double>(result.distanceError),
                static_cast<double>(result.headingError), static_cast<double>(result.durationMs));
    return true;
}

#else  // on the robot: nothing

bool active() {
    return false;
}

bool has(const char*) {
    return false;
}

float number(const char*, float fallback) {
    return fallback;
}

bool flag(const char*, bool fallback) {
    return fallback;
}

std::string text(const char*, const std::string& fallback) {
    return fallback;
}

ChassisConfig configured(const ChassisConfig& config) {
    return config;
}

std::uint32_t seed() {
    return 0;
}

bool startPose(Pose&) {
    return false;
}

void reportPose(const Pose&) {}

void motionStarted(std::uint32_t, const MotionGoal&) {}

void motionEnded(const MotionResult&) {}

void setElement(const std::string&, bool) {}

bool runRoute() {
    return false;
}

bool runBenchmark(Chassis&) {
    return false;
}

#endif

}  // namespace simulator
}  // namespace FBLIB
