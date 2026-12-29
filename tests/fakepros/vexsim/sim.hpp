#pragma once

// A stand-in for the vexsim simulator's header (vexsim/sim.hpp), for the host
// tests of FBLib's simulator hooks (tests/simulator): the calls FBLib makes,
// kept for a test to read. vexsim's own is at
// https://github.com/jiazegao/vexsim (vexsim/bridge/cpp/include/vexsim/sim.hpp).

#include <array>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <limits>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#define VEXSIM_ROUTES 1      // (as vexsim's own header says it runs routes,
#define VEXSIM_SETTINGS 1    // takes what a program says of its settings,
#define VEXSIM_SENSOR_USE 1  // shows which distance sensors' readings MCL used,
#define VEXSIM_PLAN 1        // and scores a benchmark against the code's own plan)

namespace vexsim {

struct Task {
    std::string type;
    double start_x = 0, start_y = 0, start_theta = 0;
    double x = 0, y = 0, theta = 0;
    bool forwards = true;
    double distance = 0;
    int timeout_ms = 0;
    std::string path;
    std::vector<std::pair<double, double>> waypoints;
    std::map<std::string, std::string> options;

    explicit operator bool() const { return !type.empty(); }
};

struct MotionTarget {
    double x = std::numeric_limits<double>::quiet_NaN();
    double y = std::numeric_limits<double>::quiet_NaN();
    double theta = std::numeric_limits<double>::quiet_NaN();
    bool facing = false;
    double tolerance_in = std::numeric_limits<double>::quiet_NaN();
    double tolerance_deg = std::numeric_limits<double>::quiet_NaN();
};

enum class MotionEnd { settled, passed, gave_up };

struct SensorUse {
    int port;         // the distance sensor's smart port, 1-21
    std::string use;  // "used", or in one word why its reading wasn't
};

enum class Color { violet, blue, orange, aqua, yellow, magenta, green, red, ink, muted };

namespace test {

struct Started {
    int id;
    std::string name;
    MotionTarget target;
};
struct Ended {
    int id;
    std::string result;
    MotionEnd end;
};
/// A setting the code said it reads: its variable, its kind, the code's value
struct Said {
    std::string variable, kind, value, label, group;
    std::vector<std::string> choices;
};

/// What FBLib told the simulator, in order
struct Calls {
    std::mutex mutex;
    int poses = 0;
    double x = 0, y = 0, theta = 0;  // the last pose reported
    std::vector<Started> started;
    std::vector<Ended> ended;
    std::vector<std::array<double, 3>> plan;  // t, x, y of each report of a motion's plan
    std::vector<std::pair<std::string, bool>> elements;
    std::vector<Said> settings;  // (kept for the whole run: each is said once, as the program starts)
    void (*route)() = nullptr;  // the route the run has, if a test gives it one
    int routeRuns = 0;
    std::vector<std::vector<SensorUse>> sensorUse;  // each report of MCL's use of the sensors
    bool drawing = true;             // whether the run shows drawings (a test may say it doesn't)
    std::vector<std::string> drawn;  // each drawing command, as vexsim's protocol has it
};

inline Calls& calls() {
    static Calls made;
    return made;
}

inline void forget() {
    Calls& made = calls();
    std::lock_guard<std::mutex> lock(made.mutex);
    made.poses = 0;
    made.started.clear();
    made.ended.clear();
    made.plan.clear();
    made.elements.clear();
    made.route = nullptr;
    made.routeRuns = 0;
    made.sensorUse.clear();
    made.drawing = true;
    made.drawn.clear();
}

}  // namespace test

/// The benchmark's task: a test fills it in (vexsim reads it from the run)
inline Task& benchmark_task() {
    static Task task;
    return task;
}

inline void report_pose(double x_in, double y_in, double theta_deg) {
    test::Calls& made = test::calls();
    std::lock_guard<std::mutex> lock(made.mutex);
    made.poses++;
    made.x = x_in;
    made.y = y_in;
    made.theta = theta_deg;
}

inline void set_element(const std::string& name, bool present) {
    test::Calls& made = test::calls();
    std::lock_guard<std::mutex> lock(made.mutex);
    made.elements.emplace_back(name, present);
}

inline void motion_started(int id, const std::string& name, const MotionTarget& target = {}) {
    test::Calls& made = test::calls();
    std::lock_guard<std::mutex> lock(made.mutex);
    made.started.push_back({id, name, target});
}

inline void motion_ended(int id, const std::string& result, MotionEnd end = MotionEnd::settled) {
    test::Calls& made = test::calls();
    std::lock_guard<std::mutex> lock(made.mutex);
    made.ended.push_back({id, result, end});
}

/// Where a motion's own plan has the robot, t seconds after it started
inline void report_plan(double t, double x, double y) {
    test::Calls& made = test::calls();
    std::lock_guard<std::mutex> lock(made.mutex);
    made.plan.push_back({t, x, y});
}

/// Which distance sensors' readings MCL used, by port; an empty list clears the report
inline void sensor_use(const std::vector<SensorUse>& sensors) {
    test::Calls& made = test::calls();
    std::lock_guard<std::mutex> lock(made.mutex);
    made.sensorUse.push_back(sensors);
}

/// Whether the run shows what the code draws
inline bool drawing() {
    test::Calls& made = test::calls();
    std::lock_guard<std::mutex> lock(made.mutex);
    return made.drawing;
}

namespace test {
/// A drawing command as vexsim's header words it: "<shape> <layer> <numbers...> <color>"
inline void draw(const std::string& command) {
    Calls& made = calls();
    std::lock_guard<std::mutex> lock(made.mutex);
    if (made.drawing) made.drawn.push_back(command);
}
inline void draw(const char* shape, const std::string& layer, std::initializer_list<double> numbers, Color color) {
    static const char* const colors[] = {"violet", "blue",  "orange", "aqua", "yellow",
                                         "magenta", "green", "red",    "ink",  "muted"};
    std::string command = std::string(shape) + " " + layer;
    char number[32];
    for (const double n : numbers) {
        std::snprintf(number, sizeof number, " %.6g", n);
        command += number;
    }
    draw(command + " " + colors[static_cast<int>(color)]);
}
}  // namespace test

/// Empty a drawing layer, to draw it afresh
inline void draw_clear(const std::string& layer) {
    test::draw("clear " + layer);
}

inline void draw_point(const std::string& layer, double x, double y, Color color = Color::violet, double size_px = 3) {
    test::draw("point", layer, {x, y, size_px}, color);
}

inline void draw_pose(const std::string& layer, double x, double y, double theta_deg, Color color = Color::violet) {
    test::draw("pose", layer, {x, y, 90.0 - theta_deg}, color);
}

inline void draw_line(const std::string& layer, double x1, double y1, double x2, double y2, Color color = Color::violet) {
    test::draw("line", layer, {x1, y1, x2, y2}, color);
}

inline void draw_circle(const std::string& layer, double x, double y, double radius, Color color = Color::violet) {
    test::draw("circle", layer, {x, y, radius}, color);
}

struct SettingInfo {
    std::string label, group, about;
    std::vector<std::string> choices;
};

namespace test {
inline void said(const std::string& variable, const char* kind, const std::string& value, const SettingInfo& info) {
    Calls& made = calls();
    std::lock_guard<std::mutex> lock(made.mutex);
    made.settings.push_back({variable, kind, value, info.label, info.group, info.choices});
}
}  // namespace test

inline void setting(const std::string& variable, float value, const SettingInfo& info = {}) {
    char text[32];
    std::snprintf(text, sizeof text, "%.7g", static_cast<double>(value));
    test::said(variable, "number", text, info);
}
inline void setting(const std::string& variable, bool value, const SettingInfo& info = {}) {
    test::said(variable, "flag", value ? "on" : "off", info);
}
inline void setting(const std::string& variable, const std::string& value, const SettingInfo& info = {}) {
    test::said(variable, info.choices.empty() ? "text" : "choice", value, info);
}

/// The route of the run, run where the robot's code asks: false without one
inline bool run_route() {
    void (*route)() = nullptr;
    {
        test::Calls& made = test::calls();
        std::lock_guard<std::mutex> lock(made.mutex);
        route = made.route;
        if (route != nullptr) made.routeRuns++;
    }
    if (route == nullptr) return false;
    route();
    return true;
}

}  // namespace vexsim
