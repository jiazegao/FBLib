// FBLib in the vexsim simulator (FBLib/Simulator.hpp), built as vexsim builds
// it (-DVEXSIM) against a stand-in for vexsim's header that keeps the calls:
// a run's settings, the pose and each motion reported, the benchmark's task
// run with FBLib's motion for it, MCL's use of its sensors, and its obstacles
// and particles drawn. The rest of the tests build the library as the robot has it, where
// all of this does nothing.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"
#include "vexsim/sim.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;

namespace {

/// An environment variable for the length of a test
struct Setting {
    Setting(const char* name, const char* value) : mName(name) { setenv(name, value, 1); }
    ~Setting() { unsetenv(mName); }
    const char* mName;
};

vexsim::test::Calls& calls() {
    return vexsim::test::calls();
}

/// A report of MCL's use of the sensors, as {port, word}
using Uses = std::vector<std::pair<int, std::string>>;
Uses uses(const std::vector<vexsim::SensorUse>& report) {
    Uses made;
    for (const vexsim::SensorUse& sensor : report) made.emplace_back(sensor.port, sensor.use);
    return made;
}

}  // namespace

// (First: a setting is told to vexsim once, the first time it is read, so this
// has to run before the tests below read any.)
TEST(Simulator_TheSettingsItReadsAreToldToVexsim) {
    // vexsim's app offers a program's settings as a form: FBLib tells it each
    // one it reads, with the value the code has for it (not the run's)
    CHECK(calls().settings.empty());
    ChassisConfig given;
    given.lateralGains = {10.0f, 0.0f, 0.2f};
    given.angularGains.kP = 171.9f;
    given.mclConfig.particleCount = 2048;
    Setting kp("FBLIB_LATERAL_KP", "14");  // what the run gives isn't what is told
    CHECK_EQ(simulator::configured(given).lateralGains.kP, 14.0f);

    const auto said = [](const char* variable) {
        const vexsim::test::Said* found = nullptr;
        for (const vexsim::test::Said& s : calls().settings) {
            if (s.variable == variable) found = &s;  // (the last time it was told)
        }
        return found;
    };
    const auto is = [&](const char* variable, const char* kind, const char* value, const char* label,
                        const char* group) {
        const vexsim::test::Said* s = said(variable);
        return s != nullptr && s->kind == kind && s->value == value && s->label == label && s->group == group;
    };
    // the selector's first, for the form to start with them
    CHECK(calls().settings.size() >= 3 && calls().settings[0].variable == "FBLIB_AUTON");
    CHECK(is("FBLIB_AUTON", "text", "", "auton", "Routine"));
    CHECK(is("FBLIB_ALLIANCE", "choice", "", "alliance", "Routine"));
    CHECK(said("FBLIB_ALLIANCE")->choices == (std::vector<std::string>{"red", "blue", "none"}));
    CHECK(is("FBLIB_SKILLS", "flag", "off", "skills", "Routine"));
    // the config's, each under its part's heading, as the code has them
    CHECK(is("FBLIB_LATERAL_KP", "number", "10", "lateral_kp", "Lateral PID"));
    CHECK(is("FBLIB_LATERAL_KD", "number", "0.2", "lateral_kd", "Lateral PID"));
    CHECK(is("FBLIB_ANGULAR_KP", "number", "171.9", "angular_kp", "Angular PID"));
    CHECK(said("FBLIB_ANGULAR_SIGN_FLIP_RESET") != nullptr && said("FBLIB_ANGULAR_SIGN_FLIP_RESET")->kind == "flag");
    CHECK(said("FBLIB_STALL_TIMEOUT_MS") != nullptr && said("FBLIB_STALL_TIMEOUT_MS")->group == "Exits");
    CHECK(is("FBLIB_MAX_LATERAL_ACCEL", "number", "0", "max_lateral_accel", "Bends and the drive"));
    CHECK(said("FBLIB_DRIVE_KV") != nullptr && said("FBLIB_DRIVE_KV")->group == "Bends and the drive");
    CHECK(is("FBLIB_MCL", "flag", "on", "mcl", "MCL"));
    CHECK(is("FBLIB_MCL_PARTICLES", "number", "2048", "mcl_particles", "MCL"));
    CHECK(said("FBLIB_MCL_SEED") != nullptr);
    const std::size_t count = calls().settings.size();
    CHECK_EQ(count, static_cast<std::size_t>(53));  // the selector's 3, 7 for each PID, 7 exits, 9 on bends and the drive, MCL's 20

    // told once: reading one again tells nothing more
    simulator::configured(given);
    CHECK_EQ(simulator::number("lateral_kp", 99.0f), 14.0f);
    CHECK_EQ(calls().settings.size(), count);
    // the selector says which routines there are once they are registered
    simulator::group("Routine");
    CHECK(simulator::choice("auton", {"Left 5 pin AWP", "Right 5 pin AWP"}).empty());
    CHECK_EQ(calls().settings.size(), count + 1);
    CHECK(is("FBLIB_AUTON", "choice", "", "auton", "Routine"));
    CHECK(said("FBLIB_AUTON")->choices.size() == 2 && said("FBLIB_AUTON")->choices[1] == "Right 5 pin AWP");
    simulator::choice("auton", {"Left 5 pin AWP", "Right 5 pin AWP"});
    CHECK_EQ(calls().settings.size(), count + 1);
    // and a program's own setting is told as the library's are
    simulator::group("");
    CHECK_EQ(simulator::number("intake_speed", 127.0f), 127.0f);
    CHECK(is("FBLIB_INTAKE_SPEED", "number", "127", "intake_speed", ""));
}

TEST(Simulator_SettingsComeFromTheRun) {
    CHECK(simulator::active());
    CHECK(!simulator::has("lateral_kp"));
    CHECK_EQ(simulator::number("lateral_kp", 10.0f), 10.0f);
    CHECK(simulator::flag("mcl", true));
    CHECK(simulator::text("auton", "none") == "none");
    {
        Setting kp("FBLIB_LATERAL_KP", "12.5"), mcl("FBLIB_MCL", "Off"), auton("FBLIB_AUTON", "Left 5 pin AWP");
        Setting bad("FBLIB_ANGULAR_KP", "fast"), odd("FBLIB_SKILLS", "maybe");
        CHECK(simulator::has("lateral_kp"));
        CHECK_EQ(simulator::number("lateral_kp", 10.0f), 12.5f);
        CHECK(!simulator::flag("mcl", true));
        CHECK(simulator::text("auton") == "Left 5 pin AWP");
        CHECK_EQ(simulator::number("angular_kp", 100.0f), 100.0f);  // not a number: the fallback
        CHECK(simulator::flag("skills", true));                     // nor on or off
        // In a benchmark, the controller's options come first, under their own names
        vexsim::benchmark_task().options["lateral_kp"] = "14";
        CHECK_EQ(simulator::number("lateral_kp", 10.0f), 14.0f);
        vexsim::benchmark_task().options.clear();
    }
    CHECK(!simulator::has("lateral_kp"));
}

TEST(Simulator_AConfigTakesTheRunsSettings) {
    ChassisConfig given;
    given.mclConfig.particleCount = 2048;
    const ChassisConfig same = simulator::configured(given);
    CHECK_EQ(same.lateralGains.kP, given.lateralGains.kP);
    CHECK_EQ(same.mclConfig.particleCount, 2048);
    CHECK_EQ(same.exits.nearMs, given.exits.nearMs);

    Setting kp("FBLIB_LATERAL_KP", "14"), kd("FBLIB_ANGULAR_KD", "8");
    Setting zone("FBLIB_ANGULAR_INTEGRAL_ZONE_DEG", "8"), flip("FBLIB_ANGULAR_SIGN_FLIP_RESET", "on");
    Setting near("FBLIB_NEAR_MS", "400"), stall("FBLIB_STALL_TIMEOUT_MS", "0");
    Setting particles("FBLIB_MCL_PARTICLES", "512"), lag("FBLIB_MCL_SENSOR_LAG_MS", "24");
    Setting seed("FBLIB_MCL_SEED", "9");
    const ChassisConfig c = simulator::configured(given);
    CHECK_EQ(c.lateralGains.kP, 14.0f);
    CHECK_EQ(c.lateralGains.kD, given.lateralGains.kD);  // not given: as it was
    CHECK_EQ(c.angularGains.kD, 8.0f);
    CHECK_NEAR(c.angularOptions.integralZone, degToRad(8.0f), 1e-6f);
    CHECK(c.angularOptions.signFlipReset);
    CHECK_EQ(c.exits.nearMs, 400.0f);
    CHECK_EQ(c.stallTimeoutMs, 0.0f);
    CHECK_EQ(c.mclConfig.particleCount, 512);
    CHECK_EQ(c.mclConfig.sensorLagMs, 24.0f);
    CHECK_EQ(c.mclConfig.seed, 9u);

    // A Chassis uses them by itself: its drive stops sooner on the stiffer gain
    RobotOptions o;
    o.config = ChassisConfig{};
    TestRobot stiff(o);
    const MotionResult result = stiff.chassis.moveDistance(24.0f, 3000);
    CHECK(result.exit == MotionExit::Settled || result.exit == MotionExit::Stopped);
    CHECK_LT(stiff.trueDistanceTo(0.0f, 24.0f), 2.0f);
}

TEST(Simulator_ThePoseAndEachMotionAreReported) {
    RobotOptions o;
    o.start = {10.0f, 20.0f, vexToStdRad(90.0f)};  // facing +X: vexsim's theta 90
    TestRobot r(o);
    pros::delay(50);
    {
        std::lock_guard<std::mutex> lock(calls().mutex);
        CHECK_GT(calls().poses, 2);  // every odometry tick
        CHECK_NEAR(calls().x, 10.0, 0.05);
        CHECK_NEAR(calls().y, 20.0, 0.05);
        CHECK_NEAR(calls().theta, 90.0, 0.5);
    }
    vexsim::test::forget();

    const MotionResult drive = r.chassis.moveDistance(12.0f, 3000, {.targetTolerance = 0.75f});
    const MotionResult turn = r.chassis.turnToHeading(0.0f, 3000);
    const MotionResult face = r.chassis.turnToPoint(22.0f, 60.0f, 20, {.offset = 180.0f});  // times out
    const MotionResult chained = r.chassis.moveDistance(6.0f, 3000, {.minSpeed = 40.0f});
    pros::delay(20);

    std::lock_guard<std::mutex> lock(calls().mutex);
    REQUIRE(calls().started.size() == 4 && calls().ended.size() == 4);
    const auto& first = calls().started[0];
    CHECK_EQ(first.id, static_cast<int>(drive.id));
    CHECK(first.name == "moveDistance");
    CHECK_NEAR(first.target.x, 22.0, 0.1);  // 12 in along +X from (10, 20)
    CHECK_NEAR(first.target.y, 20.0, 0.1);
    CHECK(std::isnan(first.target.theta) && !first.target.facing);
    CHECK_NEAR(first.target.tolerance_in, 0.75, 1e-6);
    CHECK(std::isnan(first.target.tolerance_deg));
    CHECK_EQ(calls().ended[0].id, first.id);
    CHECK(calls().ended[0].result == toString(drive.exit));
    CHECK(calls().ended[0].end == vexsim::MotionEnd::settled);

    const auto& second = calls().started[1];  // a heading, as vexsim has them: VEX degrees
    CHECK(second.name == "turnToHeading");
    CHECK(std::isnan(second.target.x));
    CHECK_NEAR(second.target.theta, 0.0, 1e-3);
    CHECK_NEAR(second.target.tolerance_deg, 2.0, 1e-6);
    CHECK(calls().ended[1].result == toString(turn.exit));

    const auto& third = calls().started[2];  // facing a point, 180 degrees clockwise of it
    CHECK(third.name == "turnToPoint");
    CHECK(third.target.facing);
    CHECK_NEAR(third.target.x, 22.0, 1e-4);
    CHECK_NEAR(third.target.y, 60.0, 1e-4);
    CHECK_NEAR(third.target.theta, 180.0, 1e-3);
    CHECK(face.exit == MotionExit::Timeout);
    CHECK(calls().ended[2].result == "timeout");
    CHECK(calls().ended[2].end == vexsim::MotionEnd::gave_up);

    CHECK(chained.exit == MotionExit::Passed);  // a chained motion passes: it doesn't settle
    CHECK(calls().ended[3].end == vexsim::MotionEnd::passed);
}

TEST(Simulator_APreviewReportsNothing) {
    TestRobot r;
    pros::delay(20);
    vexsim::test::forget();
    r.chassis.setDryRun(true);
    r.chassis.moveDistance(24.0f, 2000);
    r.chassis.turnToHeading(90.0f, 2000);
    r.chassis.setDryRun(false);
    std::lock_guard<std::mutex> lock(calls().mutex);
    CHECK(calls().started.empty() && calls().ended.empty());  // only the real robot's motions
}

TEST(Simulator_TheBenchmarksTaskRunsWithFBLibsMotion) {
    vexsim::Task& task = vexsim::benchmark_task();
    {
        TestRobot r(fbtest::withTrackingWheels());
        CHECK(!simulator::runBenchmark(r.chassis));  // not a benchmark: nothing happens
    }
    vexsim::test::forget();

    // Each task starts from the pose the benchmark gives, in vexsim's convention: the robot
    // (at the origin, facing +Y) is at theta 0
    {
        TestRobot r(fbtest::withTrackingWheels());
        task = {};
        task.type = "move_to_point";
        task.x = 0.0, task.y = 20.0;
        task.timeout_ms = 3000;
        task.options["max_speed"] = "90";
        task.options["tolerance"] = "1.5";
        CHECK(simulator::runBenchmark(r.chassis));
        CHECK_LT(r.trueDistanceTo(0.0f, 20.0f), 2.5f);
        std::lock_guard<std::mutex> lock(calls().mutex);
        REQUIRE(calls().started.size() == 1);
        CHECK(calls().started[0].name == "moveToPoint");
        CHECK_NEAR(calls().started[0].target.tolerance_in, 1.5, 1e-6);
    }
    {
        TestRobot r(fbtest::withTrackingWheels());
        task = {};
        task.type = "turn_to_heading";
        task.theta = 90.0;
        task.timeout_ms = 3000;
        CHECK(simulator::runBenchmark(r.chassis));
        CHECK_LT(r.trueHeadingErrorDeg(90.0f), 6.0f);
    }
    {
        TestRobot r(fbtest::withTrackingWheels());
        task = {};
        task.type = "drive";
        task.distance = 18.0;
        task.timeout_ms = 3000;
        CHECK(simulator::runBenchmark(r.chassis));
        CHECK_LT(r.trueDistanceTo(0.0f, 18.0f), 2.5f);
    }
    {
        // A path: "x, y, speed" lines, an inch apart, as vexsim's bench writes them
        TestRobot r(fbtest::withTrackingWheels());
        vexsim::test::forget();
        task = {};
        task.type = "follow";
        task.timeout_ms = 6000;
        for (int i = 0; i <= 30; i++) task.path += "0, " + std::to_string(i) + ", 100\n";
        task.path += "endData\n";
        CHECK(simulator::runBenchmark(r.chassis));
        CHECK_LT(r.trueDistanceTo(0.0f, 30.0f), 3.0f);
        std::lock_guard<std::mutex> lock(calls().mutex);
        REQUIRE(calls().started.size() == 1);
        CHECK(calls().started[0].name == "moveRAMSETE");
        CHECK_NEAR(calls().started[0].target.y, 30.0, 1e-4);
        CHECK_NEAR(calls().started[0].target.theta, 0.0, 1e-3);  // ending facing +Y
    }
    {
        // Somewhere else: (5, -3) facing +X is theta 90, and the pose is set there
        RobotOptions o = fbtest::withTrackingWheels();
        o.start = {5.0f, -3.0f, 0.0f};
        TestRobot r(o);
        task = {};
        task.type = "move_to_pose";
        task.start_x = 5.0, task.start_y = -3.0, task.start_theta = 90.0;
        task.x = 35.0, task.y = 20.0, task.theta = 0.0;
        task.timeout_ms = 5000;
        CHECK(simulator::runBenchmark(r.chassis));
        CHECK_LT(r.trueDistanceTo(35.0f, 20.0f), 4.0f);
        task = {};
        task.type = "juggle";
        CHECK(simulator::runBenchmark(r.chassis));  // a benchmark still, with nothing to do
    }
    task = {};
}

// The setting `motion` runs another of the chassis's motions for the task: its
// target comes from the task, and what a task doesn't say (an arc's radius, a
// swing's side, where to face) from settings of its own
TEST(Simulator_ABenchmarkRunsAnyMotionByItsName) {
    vexsim::Task& task = vexsim::benchmark_task();
    const auto ran = [&](const std::string& motion, vexsim::Task given, const Pose& end, float headingDeg) {
        TestRobot r(fbtest::withTrackingWheels());
        vexsim::test::forget();
        task = std::move(given);
        task.timeout_ms = 5000;
        task.options["motion"] = motion;
        CHECK(simulator::runBenchmark(r.chassis));
        CHECK_LT(r.trueDistanceTo(end.x, end.y), 2.5f);
        CHECK_LT(r.trueHeadingErrorDeg(headingDeg), 7.0f);
        std::lock_guard<std::mutex> lock(calls().mutex);
        return calls().started.size() == 1 ? calls().started[0].name : std::string("not one motion");
    };
    vexsim::Task pose;
    pose.type = "move_to_pose";
    pose.x = 20.0, pose.y = 20.0, pose.theta = 90.0;
    pose.options["radius"] = "-20";  // clockwise, a quarter of a circle
    CHECK(ran("moveArc", pose, {20.0f, 20.0f, 0.0f}, 90.0f) == "moveArc");
    CHECK(ran("moveBoomerang", pose, {20.0f, 20.0f, 0.0f}, 90.0f) == "moveBoomerang");

    vexsim::Task path;
    path.type = "follow";
    path.waypoints = {{0.0, 0.0}, {4.0, 16.0}, {16.0, 24.0}};  // (from where the robot starts)
    path.options["end_heading"] = "90";
    CHECK(ran("moveThrough", path, {16.0f, 24.0f, 0.0f}, 90.0f) == "moveThrough");
    vexsim::Task back = path;
    back.waypoints = {{0.0, 0.0}, {-4.0, -16.0}, {-16.0, -24.0}};
    back.options["backwards"] = "on";
    CHECK(ran("moveThrough", back, {-16.0f, -24.0f, 0.0f}, 90.0f) == "moveThrough");

    // The planned ones tell vexsim their plan as they drive it, a place a tick
    // from the start to the target
    const auto planned = [&](const std::string& motion, const vexsim::Task& given, const Pose& end, float headingDeg) {
        CHECK(ran(motion, given, end, headingDeg) == motion);
        std::lock_guard<std::mutex> lock(calls().mutex);
        const auto& plan = calls().plan;  // (seconds, x and y of each)
        REQUIRE(plan.size() > 50);
        CHECK_NEAR(plan.front()[1], 0.0, 0.5);
        CHECK_NEAR(plan.front()[2], 0.0, 0.5);
        CHECK_NEAR(plan.back()[1], end.x, 0.5);
        CHECK_NEAR(plan.back()[2], end.y, 0.5);
        CHECK_NEAR(plan[50][0] - plan[0][0], 0.5, 0.05);
    };
    planned("movePlanned", path, {16.0f, 24.0f, 0.0f}, 90.0f);
    vexsim::Task arc = pose;
    arc.options["radius"] = "20", arc.options["degrees"] = "90";  // (its own way of saying the arc above)
    planned("movePlannedArc", arc, {20.0f, 20.0f, 0.0f}, 90.0f);
    vexsim::Task line;
    line.type = "drive";
    line.distance = -30.0;
    planned("movePlannedDistance", line, {0.0f, -30.0f, 0.0f}, 0.0f);
    vexsim::Task near;
    near.type = "move_to_point";
    near.x = 2.0, near.y = 2.0;
    near.options["heading"] = "0";
    CHECK(ran("settleAt", near, {2.0f, 2.0f, 0.0f}, 0.0f) == "settleAt");

    vexsim::Task turn;
    turn.type = "turn_to_heading";
    turn.theta = 90.0;
    turn.options["side"] = "right";
    const float across = static_cast<float>(RobotOptions{}.drive.trackWidth);  // a right swing turns about the right wheels
    CHECK(ran("swingToHeading", turn, {across / 2.0f, across / 2.0f, 0.0f}, 90.0f) == "swingToHeading");
    turn.options["face_x"] = "30", turn.options["face_y"] = "0";
    CHECK(ran("turnToPoint", turn, {0.0f, 0.0f, 0.0f}, 90.0f) == "turnToPoint");

    // One that isn't there is said, and nothing moves: a benchmark still
    CHECK(ran("moveSideways", turn, {0.0f, 0.0f, 0.0f}, 0.0f) == "not one motion");
    task = {};
}

TEST(Simulator_TheRunsSeedAndTheFieldsElements) {
    CHECK_EQ(simulator::seed(), 0u);  // a run always has one; here there's none
    {
        Setting seed("VEXSIM_SEED", "0");
        const std::uint32_t zero = simulator::seed();
        CHECK_NE(zero, 0u);  // seed 0 is a seed too
        Setting other("VEXSIM_SEED", "1");
        CHECK_NE(simulator::seed(), zero);
        // MCL takes it when its config has none: the same particles each time
        auto estimate = [] {
            RobotOptions o;
            o.config.mclConfig.resampleJitter = 2.0f;
            TestRobot r(o);
            r.chassis.mcl().setPose({10.0f, 20.0f, 0.0f});
            return r.chassis.mcl().getEstimate().first;
        };
        const Pose a = estimate(), b = estimate();
        CHECK_EQ(a.x, b.x);
        CHECK_EQ(a.y, b.y);
    }
    // where the run put the robot down: x, y and degrees clockwise from +Y
    Pose start{1.0f, 2.0f, 3.0f};
    CHECK(!simulator::startPose(start));
    CHECK_EQ(start.x, 1.0f);  // (left as it was)
    {
        Setting where("VEXSIM_START", "62,6.5,90");
        REQUIRE(simulator::startPose(start));
        CHECK_NEAR(start.x, 62.0f, 1e-4f);
        CHECK_NEAR(start.y, 6.5f, 1e-4f);
        CHECK_NEAR(start.theta, 0.0f, 1e-4f);  // facing +X
        Setting broken("VEXSIM_START", "here");
        CHECK(!simulator::startPose(start));
    }

    vexsim::test::forget();
    simulator::setElement("pin or cup 3", false);
    std::lock_guard<std::mutex> lock(calls().mutex);
    REQUIRE(calls().elements.size() == 1);
    CHECK(calls().elements[0].first == "pin or cup 3" && !calls().elements[0].second);
}

// FieldObstacles names the simulated field's elements by its groups: attaching
// tells vexsim every named group's state, and each change after, once
TEST(Simulator_FieldObstaclesMoveTheSimulatedFieldsElements) {
    TestRobot r;
    FieldObstacles::Layout layout;
    layout.defineGroup(0, "pin or cup 0");
    layout.defineGroup(1, "scored alliance base 1", false);
    layout.defineGroup(2, "");  // no element of its own in the simulator
    FieldObstacles field(layout);
    vexsim::test::forget();
    field.attach(r.chassis);
    {
        std::lock_guard<std::mutex> lock(calls().mutex);
        REQUIRE(calls().elements.size() == 2);
        CHECK(calls().elements[0] == std::make_pair(std::string("pin or cup 0"), true));
        CHECK(calls().elements[1] == std::make_pair(std::string("scored alliance base 1"), false));
    }
    vexsim::test::forget();
    field.setVisible(0, false);
    field.setVisible(0, false);  // no change, nothing to tell
    field.setVisible(2, false);
    field.setVisible(1, true);
    field.resetVisibility();
    field.resetVisibility();  // (as a match starts: every named group told again, changed or not)
    std::lock_guard<std::mutex> lock(calls().mutex);
    REQUIRE(calls().elements.size() == 6);
    CHECK(calls().elements[0] == std::make_pair(std::string("pin or cup 0"), false));
    CHECK(calls().elements[1] == std::make_pair(std::string("scored alliance base 1"), true));
    for (const std::size_t i : {std::size_t{2}, std::size_t{4}}) {
        CHECK(calls().elements[i] == std::make_pair(std::string("pin or cup 0"), true));
        CHECK(calls().elements[i + 1] == std::make_pair(std::string("scored alliance base 1"), false));
    }
}

// A run can leave MCL off (the setting mcl): startTracking() then starts nothing
TEST(Simulator_ARunCanLeaveMclOff) {
    Setting off("FBLIB_MCL", "off");
    RobotOptions o = fbtest::withDistanceSensors();
    TestRobot r(o);
    r.chassis.mcl().startTracking();
    pros::delay(200);
    CHECK_EQ(r.chassis.mcl().stats().updates, 0u);
}

// A run's route (vexsim's autonomous maker) runs where the code asks, in the
// routine's place; a run without one says so at once
TEST(Simulator_ARunsRouteRunsWhereTheCodeAsks) {
    vexsim::test::forget();
    CHECK(!simulator::runRoute());
    static int ran = 0;
    ran = 0;
    {
        std::lock_guard<std::mutex> lock(calls().mutex);
        calls().route = [] { ran++; };
    }
    CHECK(simulator::runRoute());
    CHECK_EQ(ran, 1);
    CHECK_EQ(calls().routeRuns, 1);
    vexsim::test::forget();
    CHECK(!simulator::runRoute());
}

// MCL's use of each distance sensor, as vexsim takes it: each slot that has a
// sensor, by the sensor's port, with vexsim's word for its status
TEST(Simulator_MclsUseOfEachSensorIsInVexsimsWords) {
    using Status = MclTracking::SensorStatus;
    pros::Distance a(3), b(7), c(12), d(21), e(1), f(2), g(4);
    vexsim::test::forget();
    simulator::reportSensorUse({&a, nullptr, &b, &c, &d, &e, &f, &g},
                               {Status::Used, Status::None, Status::Disabled, Status::OutOfRange, Status::NearCut,
                                Status::LowConfidence, Status::Obstacle, Status::WallAngle});
    simulator::clearSensorUse();
    std::lock_guard<std::mutex> lock(calls().mutex);
    REQUIRE(calls().sensorUse.size() == 2);
    CHECK(uses(calls().sensorUse[0]) == (Uses{{3, "used"}, {7, "disabled"}, {12, "out_of_range"}, {21, "near_cut"},
                                              {1, "low_confidence"}, {2, "obstacle"}, {4, "wall_angle"}}));
    CHECK(calls().sensorUse[1].empty());  // (cleared)
}

// Each MCL update tells vexsim which readings it used, and why not the others;
// stopping the tracking clears what it said
TEST(Simulator_MclReportsWhichReadingsEachUpdateUsed) {
    RobotOptions o = fbtest::withDistanceSensors();  // ports 13-17
    o.start = {40.0f, 0.0f, 0.0f};                   // facing the east wall, 110" from the west one
    TestRobot r(o);
    MclTracking& mcl = r.chassis.mcl();
    static const std::vector<MclTracking::LineObstacle> acrossFrontLeft = {{{60.0f, 3.0f}, {60.0f, 9.0f}}};
    mcl.setObstacles(&acrossFrontLeft);
    mcl.disableSensor(fbtest::LEFT);
    mcl.setPose(r.chassis.getPose());
    vexsim::test::forget();
    mcl.update();
    const Uses expected = {{13, "obstacle"}, {14, "used"}, {15, "disabled"}, {16, "out_of_range"}, {17, "used"}};
    {
        std::lock_guard<std::mutex> lock(calls().mutex);
        REQUIRE(calls().sensorUse.size() == 1);
        CHECK(uses(calls().sensorUse[0]) == expected);
    }

    // The tracking task's updates report as well, and stopping it clears the report
    mcl.startTracking();
    pros::delay(200);
    mcl.stopTracking();
    std::lock_guard<std::mutex> lock(calls().mutex);
    const auto& reports = calls().sensorUse;
    REQUIRE(reports.size() >= 4);
    CHECK(uses(reports[reports.size() - 2]) == expected);
    CHECK(reports.back().empty());
}

// MCL's disabling obstacles are drawn on vexsim's field in red, in a layer of
// their own: each set in place of the last, and none clears it
TEST(Simulator_MclsObstaclesAreDrawnOnTheField) {
    TestRobot r;
    MclTracking& mcl = r.chassis.mcl();
    static const std::vector<MclTracking::LineObstacle> lines = {{{-72.0f, 72.0f}, {30.0f, -30.0f}},
                                                                 {{30.0f, 30.0f}, {30.0f, 72.0f}}};
    static const std::vector<MclTracking::CircleObstacle> circles = {{-23.5f, 47.0f, 4.5f}};
    const auto drawn = [] {
        std::lock_guard<std::mutex> lock(calls().mutex);
        std::vector<std::string> made;
        made.swap(calls().drawn);
        return made;
    };
    vexsim::test::forget();
    mcl.setObstacles(&lines, &circles);
    CHECK(drawn() == (std::vector<std::string>{"clear mcl_obstacles", "line mcl_obstacles -72 72 30 -30 red",
                                               "line mcl_obstacles 30 30 30 72 red",
                                               "circle mcl_obstacles -23.5 47 4.5 red"}));
    mcl.setObstacles(nullptr, &circles);
    CHECK(drawn() == (std::vector<std::string>{"clear mcl_obstacles", "circle mcl_obstacles -23.5 47 4.5 red"}));
    mcl.setObstacles();
    CHECK(drawn() == std::vector<std::string>{"clear mcl_obstacles"});

    // Where nobody watches (a sweep's trials, a benchmark), nothing is drawn
    {
        std::lock_guard<std::mutex> lock(calls().mutex);
        calls().drawing = false;
    }
    mcl.setObstacles(&lines, &circles);
    CHECK(drawn().empty());
    vexsim::test::forget();  // (drawings shown again)
}

// MCL's particles are drawn on vexsim's field with the estimate, thinned, in a
// layer of their own: the latest every 50 ms, by a task that goes with the
// tracking. Where nobody watches there's neither.
TEST(Simulator_MclsParticlesAreDrawnOnTheField) {
    const int before = fakepros::liveTaskCount();
    RobotOptions o = fbtest::withDistanceSensors();
    o.start = {55.0f, -45.0f, 0.0f};  // three sensors see a wall
    TestRobot r(o);
    MclTracking& mcl = r.chassis.mcl();
    const auto drawing = [] {
        const std::vector<std::string> names = fakepros::liveTaskNames();
        return std::count(names.begin(), names.end(), "FBLib drawing");
    };
    const auto drawn = [] {
        std::lock_guard<std::mutex> lock(calls().mutex);
        std::vector<std::string> made;
        made.swap(calls().drawn);
        return made;
    };
    vexsim::test::forget();
    mcl.startTracking();
    pros::delay(1010);
    CHECK_EQ(drawing(), 1);
    const Pose estimate = mcl.getRawEstimate();
    mcl.stopTracking();
    pros::delay(100);
    CHECK_EQ(drawing(), 0);

    const std::vector<std::string> made = drawn();
    REQUIRE(made.size() > 130u);
    CHECK_EQ((made.size() - 1) % 130, 0u);  // each time: clear, 128 points and the estimate
    const std::size_t times = (made.size() - 1) / 130;
    fbtest::note(fbtest::format("%u updates, %d clouds drawn", mcl.stats().updates, static_cast<int>(times)));
    CHECK_GE(times, 18u);  // in a second
    CHECK_LE(times, 22u);
    float x = 0.0f, y = 0.0f, sumX = 0.0f, sumY = 0.0f;
    const std::size_t last = (times - 1) * 130;
    CHECK(made[last] == "clear mcl_particles");
    for (std::size_t k = last + 1; k <= last + 128; k++) {
        REQUIRE(std::sscanf(made[k].c_str(), "point mcl_particles %f %f 3 violet", &x, &y) == 2);
        sumX += x / 128.0f;
        sumY += y / 128.0f;
    }
    REQUIRE(std::sscanf(made[last + 129].c_str(), "pose mcl_particles %f %f", &x, &y) == 2);
    CHECK_NEAR(x, estimate.x, 0.3f);
    CHECK_NEAR(y, estimate.y, 0.3f);
    CHECK_NEAR(sumX, x, 0.5f);  // the cloud is around it
    CHECK_NEAR(sumY, y, 0.5f);
    CHECK(made.back() == "clear mcl_particles");  // (tracking stopped)

    {
        std::lock_guard<std::mutex> lock(calls().mutex);
        calls().drawing = false;
    }
    mcl.startTracking();
    pros::delay(200);
    CHECK_EQ(drawing(), 0);
    mcl.stopTracking();
    CHECK(drawn().empty());
    vexsim::test::forget();  // (drawings shown again)
    CHECK_EQ(fakepros::liveTaskCount(), before + 2);  // the chassis's two
}
