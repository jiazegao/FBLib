#include "FBLib/Simulator.hpp"

#include "FBLib/Chassis.hpp"

#ifdef VEXSIM
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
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

/// The environment variable of the setting `name`: FBLIB_ and its name in capitals
std::string variable(const char* name) {
    std::string made = "FBLIB_";
    for (const char* c = name; *c != '\0'; c++) {
        made += static_cast<char>(std::toupper(static_cast<unsigned char>(*c)));
    }
    return made;
}

/// The setting `name` as the run gives it: a benchmark controller's option,
/// else the environment variable FBLIB_<NAME>
bool lookup(const char* name, std::string& value) {
    const vexsim::Task& task = vexsim::benchmark_task();
    const auto option = task.options.find(name);
    if (option != task.options.end()) {
        value = option->second;
        return true;
    }
    const char* found = std::getenv(variable(name).c_str());
    if (found == nullptr) return false;
    value = found;
    return true;
}

/// The heading the settings told next go under (group())
std::string& heading() {
    static std::string name;
    return name;
}

/// Whether vexsim hasn't been told of the setting `name` yet, or was told
/// of it with other choices (the selector's routines, once they are known)
bool untold(const char* name, const std::vector<std::string>& choices) {
    static std::mutex mutex;
    static std::map<std::string, std::vector<std::string>> told;
    std::lock_guard<std::mutex> lock(mutex);
    const auto found = told.find(name);
    if (found != told.end() && (choices.empty() || found->second == choices)) return false;
    told[name] = choices;
    return true;
}

/// Tell vexsim's app of the setting `name`, the first time it is read: its
/// variable, the value the code has for it (the fallback), and the values it
/// can take. A vexsim from before it took them is told nothing.
template <typename Value>
void tell(const char* name, const Value& own, const std::vector<std::string>& choices = {}) {
#ifdef VEXSIM_SETTINGS
    if (!untold(name, choices)) return;
    vexsim::SettingInfo info;
    info.label = name;  // as sim/README.md calls it
    info.group = heading();
    info.choices = choices;
    vexsim::setting(variable(name), own, info);
#else
    (void)name;
    (void)own;
    (void)choices;
#endif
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

/// The drawing layer of MCL's disabling obstacles (one word, as vexsim's
/// layers are named)
constexpr const char* OBSTACLE_LAYER = "mcl_obstacles";

#ifdef VEXSIM_SENSOR_USE
/// What MCL made of a sensor's reading, in vexsim's word for it; null for a
/// slot without a sensor
const char* useWord(MclTracking::SensorStatus status) {
    switch (status) {
        case MclTracking::SensorStatus::Used:
            return "used";
        case MclTracking::SensorStatus::Disabled:
            return "disabled";
        case MclTracking::SensorStatus::OutOfRange:
            return "out_of_range";
        case MclTracking::SensorStatus::NearCut:
            return "near_cut";
        case MclTracking::SensorStatus::LowConfidence:
            return "low_confidence";
        case MclTracking::SensorStatus::Obstacle:
            return "obstacle";
        case MclTracking::SensorStatus::WallAngle:
            return "wall_angle";
        case MclTracking::SensorStatus::None:
            break;
    }
    return nullptr;
}
#endif

}  // namespace

bool active() {
    return true;
}

bool has(const char* name) {
    std::string value;
    return lookup(name, value);
}

float number(const char* name, float fallback) {
    tell(name, fallback);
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
    tell(name, fallback);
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
    tell(name, fallback);
    std::string value;
    return lookup(name, value) ? value : fallback;
}

std::string choice(const char* name, const std::vector<std::string>& choices, const std::string& fallback) {
    tell(name, fallback, choices);
    std::string value;
    return lookup(name, value) ? value : fallback;
}

void group(const char* name) {
    heading() = name != nullptr ? name : "";
}

ChassisConfig configured(const ChassisConfig& given) {
    ChassisConfig c = given;
    // The selector's, told first so that vexsim's form starts with them (the
    // selector reads them, and says which routines there are, once they are
    // registered: AutonSelector::applyRunSelection())
    group("Routine");
    tell("auton", std::string());
    tell("alliance", std::string(), {"red", "blue", "none"});
    tell("skills", false);
    group("Lateral PID");
    gains(c.lateralGains, "lateral_kp", "lateral_ki", "lateral_kd");
    c.lateralOptions.integralZone = number("lateral_integral_zone", c.lateralOptions.integralZone);
    c.lateralOptions.integralLimit = number("lateral_integral_limit", c.lateralOptions.integralLimit);
    c.lateralOptions.signFlipReset = flag("lateral_sign_flip_reset", c.lateralOptions.signFlipReset);
    c.lateralOptions.derivativeFilter = number("lateral_derivative_filter", c.lateralOptions.derivativeFilter);
    group("Angular PID");
    gains(c.angularGains, "angular_kp", "angular_ki", "angular_kd");
    // (the angular zone in degrees: the PID's own unit is the radian)
    c.angularOptions.integralZone =
        degToRad(number("angular_integral_zone_deg", radToDeg(c.angularOptions.integralZone)));
    c.angularOptions.integralLimit = number("angular_integral_limit", c.angularOptions.integralLimit);
    c.angularOptions.signFlipReset = flag("angular_sign_flip_reset", c.angularOptions.signFlipReset);
    c.angularOptions.derivativeFilter = number("angular_derivative_filter", c.angularOptions.derivativeFilter);

    group("Exits");
    c.exits.settleMs = number("settle_ms", c.exits.settleMs);
    c.exits.nearFactor = number("near_factor", c.exits.nearFactor);
    c.exits.nearMs = number("near_ms", c.exits.nearMs);
    c.exits.stopSpeed = number("stop_speed", c.exits.stopSpeed);
    c.exits.stopTurnSpeed = number("stop_turn_speed", c.exits.stopTurnSpeed);
    c.exits.speedWindowMs = number("speed_window_ms", c.exits.speedWindowMs);
    c.stallTimeoutMs = number("stall_timeout_ms", c.stallTimeoutMs);

    group("MCL");
    tell("mcl", true);  // (MclTracking::startTracking() reads it, when a routine starts MCL)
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
    group("");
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

void reportSensorUse(const std::array<pros::Distance*, MclTracking::SENSOR_COUNT>& sensors,
                     const std::array<MclTracking::SensorStatus, MclTracking::SENSOR_COUNT>& status) {
#ifdef VEXSIM_SENSOR_USE
    std::vector<vexsim::SensorUse> uses;
    uses.reserve(sensors.size());
    for (std::size_t i = 0; i < sensors.size(); i++) {
        const char* word = useWord(status[i]);
        if (sensors[i] == nullptr || word == nullptr) continue;  // (no sensor in this slot)
        vexsim::SensorUse& use = uses.emplace_back();
        use.port = sensors[i]->get_port();
        use.use = word;
    }
    vexsim::sensor_use(uses);  // (vexsim passes on only what changed)
#else
    (void)sensors;  // (a vexsim from before it took MCL's use of the sensors)
    (void)status;
#endif
}

void clearSensorUse() {
#ifdef VEXSIM_SENSOR_USE
    vexsim::sensor_use({});
#endif
}

void drawObstacles(const std::vector<MclTracking::LineObstacle>* lines,
                   const std::vector<MclTracking::CircleObstacle>* circles) {
    if (!vexsim::drawing()) return;  // (nobody watches: nothing to work out)
    vexsim::draw_clear(OBSTACLE_LAYER);
    if (lines != nullptr) {
        for (const MclTracking::LineObstacle& line : *lines) {
            vexsim::draw_line(OBSTACLE_LAYER, line.p1.x, line.p1.y, line.p2.x, line.p2.y, vexsim::Color::red);
        }
    }
    if (circles != nullptr) {
        for (const MclTracking::CircleObstacle& circle : *circles) {
            vexsim::draw_circle(OBSTACLE_LAYER, circle.x, circle.y, circle.radius, vexsim::Color::red);
        }
    }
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

std::string choice(const char*, const std::vector<std::string>&, const std::string& fallback) {
    return fallback;
}

void group(const char*) {}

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

void reportSensorUse(const std::array<pros::Distance*, MclTracking::SENSOR_COUNT>&,
                     const std::array<MclTracking::SensorStatus, MclTracking::SENSOR_COUNT>&) {}

void clearSensorUse() {}

void drawObstacles(const std::vector<MclTracking::LineObstacle>*, const std::vector<MclTracking::CircleObstacle>*) {}

bool runRoute() {
    return false;
}

bool runBenchmark(Chassis&) {
    return false;
}

#endif

}  // namespace simulator
}  // namespace FBLIB
