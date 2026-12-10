#pragma once

// A stand-in for the vexsim simulator's header (vexsim/sim.hpp), for the host
// tests of FBLib's simulator hooks (tests/simulator): the calls FBLib makes,
// kept for a test to read. vexsim's own is at
// https://github.com/jiazegao/vexsim (vexsim/bridge/cpp/include/vexsim/sim.hpp).

#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#define VEXSIM_ROUTES 1    // (as vexsim's own header says it runs routes,
#define VEXSIM_SETTINGS 1  // and takes what a program says of its settings)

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
    std::vector<std::pair<std::string, bool>> elements;
    std::vector<Said> settings;  // (kept for the whole run: each is said once, as the program starts)
    void (*route)() = nullptr;  // the route the run has, if a test gives it one
    int routeRuns = 0;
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
    made.elements.clear();
    made.route = nullptr;
    made.routeRuns = 0;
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
