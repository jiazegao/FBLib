// The competition template's routes, two ways: as the selector previews them
// (dry-run: only the simulated drivetrain moves), and run for real on the
// simulated field with the template's six-bar robot (mixed drive, tracking
// wheel, six distance sensors) and localization, to check they still fit in
// the 15 s autonomous period and end where they should.

#include <cmath>
#include <mutex>
#include <vector>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "robot/autons.hpp"
#include "robot/config.hpp"
#include "robot/mechanisms.hpp"
#include "sim/drive_world.hpp"

using namespace FBLIB;

namespace {

const std::vector<int> LEFT_PORTS = {-15, -14, -13};
const std::vector<int> RIGHT_PORTS = {8, 7, 10};

/// No drive motor is being driven: each is braking or at 0 V
bool driveMotorsIdle() {
    std::lock_guard<std::mutex> g(fakepros::deviceMutex());
    for (const auto* ports : {&LEFT_PORTS, &RIGHT_PORTS}) {
        for (int port : *ports) {
            const auto& m = fakepros::motor(port);
            if (m.mode == fakepros::MotorMode::Voltage && m.voltageMv != 0.0) return false;
        }
    }
    return true;
}

/// The template's distance sensors (config.hpp) on the simulated robot
std::vector<sim::DistanceSensorSpec> templateSensors() {
    std::vector<sim::DistanceSensorSpec> out;
    for (int i = 0; i < MAX_DISTANCE_SENSORS; i++) {
        pros::Distance* sensor = robot::chassisConfig.distanceSensors[i];
        if (sensor == nullptr) continue;
        const Pose& mount = robot::chassisConfig.sensorMounts[i];
        out.push_back({sensor->get_port(), mount.x, mount.y, mount.theta,
                       ((robot::chassisConfig.mclConfig.highSensors >> i) & 1u) != 0});
    }
    return out;
}

/// The template robot on the simulated field
sim::DriveSpec templateRobot() {
    sim::DriveSpec spec;
    spec.leftPorts = LEFT_PORTS;
    spec.rightPorts = RIGHT_PORTS;
    spec.smallMotorPorts = {-15, 8};  // the 5.5 W motors
    spec.imuPort = 6;
    spec.trackWidth = 11.4135;
    spec.wheelDiameter = 2.75;
    spec.wheelRpm = 450.0;
    spec.imuScale = 354.343 / 360.0;  // what the template's ScaledIMU corrects for
    spec.vertPort = -9;               // the tracking wheel
    spec.vertDiameter = 2.75;
    spec.walls = true;
    spec.distanceSensors = templateSensors();
    return spec;
}

void setUpOnce() {
    static bool done = false;
    if (done) return;
    done = true;
    robot::chassis.calibrate();
    robot::initMechanisms();
    robot::initLocalization();
}

/// The simulated field: the template's elements, which come and go as the
/// routine says (as vexsim's field does, by the groups' names). Call
/// robot::fieldObstacles.onChange(nullptr) before the world goes.
void showField(sim::DriveWorld& world) {
    world.setField(robot::fieldObstacles.mclMap());
    for (int g = 0; g < FieldObstacles::MAX_GROUPS; g++) world.setFieldGroup(g, robot::fieldObstacles.isVisible(g));
    robot::fieldObstacles.onChange([&world](int group, bool visible) { world.setFieldGroup(group, visible); });
}

struct Route {
    const char* name;
    void (*run)();
    Pose start;   // the route's start (config.hpp)
    float endX, endY;  // where its last motion goes
};
const Route ROUTES[] = {
    {"left 5 pin AWP", robot::left5pinAWP, robot::leftStart, 47.5f, -23.5f},
    {"right 5 pin AWP", robot::right5pinAWP, robot::rightStart, -23.5f, 47.5f},
};

}  // namespace

TEST(Template_PreviewsComplete) {
    setUpOnce();
    for (const Route& route : ROUTES) {
        robot::chassis.setDryRun(true);
        const std::uint32_t start = pros::millis();
        route.run();
        robot::chassis.waitUntilSettled();
        const std::uint32_t took = pros::millis() - start;
        const Pose end = robot::chassis.getPose();
        const std::size_t points = robot::chassis.dryRunPath().size();
        robot::chassis.setDryRun(false);

        fbtest::note(fbtest::format("%s: preview took %u ms of virtual time, %zu points, ends at (%.1f, %.1f)",
                                    route.name, took, points, end.x, end.y));
        CHECK_LT(took, 2000u);  // previews skip the waits and fast-forward the motions
        CHECK_GT(points, 100u);
        // (The preview skips the routes' open-loop pushes, so only the end of
        // the last motion is checked)
        CHECK_LT(std::hypot(end.x - route.endX, end.y - route.endY), 3.0f);
        CHECK(driveMotorsIdle());
    }
}

// On the simulated field: walls and distance sensors that read them and the
// season's field elements, with MCL running as on the robot. The robot is set
// down 1.5" off the start along the front sensor's beam and 1.5" off across
// it: the front sensor fixes the first at the start, and MCL has to find the
// second.
//
// The routes keep 1239E's LemLib timeline (12/5/26), but for the drive's times
// from the fourth pin on: with those the last motion only started at about
// 14.1 s on the left and 14.2 s on the right, and at 15 s the robot was still
// 6 to 8" from the neutral base, with the lift move after it to come. So it
// has to be over by then, and the robot is checked at 15 s.
TEST(Template_RoutesRunWithinAutonomous) {
    setUpOnce();
    for (const Route& route : ROUTES) {
        const float c = std::cos(route.start.theta), s = std::sin(route.start.theta);
        const Pose truth0{route.start.x + 1.5f * c - 1.5f * s, route.start.y + 1.5f * s + 1.5f * c,
                          route.start.theta};
        sim::DriveWorld world(templateRobot(), truth0);
        robot::chassis.calibrate();

        // What the robot looks like when autonomous ends
        struct AtEnd {
            Pose truth, believed;
            std::uint32_t lastMotionId = 0;
            bool taken = false;
        } atEnd;
        robot::startAutonomous();
        showField(world);  // (as the match starts: the alliance bases unscored)
        pros::Task watcher([&] {
            while (robot::chassis.autonElapsedMs() < 15000) pros::delay(5);
            atEnd = {world.pose(), robot::chassis.getPose(), 0, true};
        });
        route.run();
        robot::chassis.waitUntilSettled();
        const std::uint32_t overMs = robot::chassis.autonElapsedMs();
        const MclTracking::Stats stats = robot::chassis.mcl().stats();
        robot::chassis.mcl().stopTracking();
        robot::chassis.disarmFinish();
        robot::fieldObstacles.onChange(nullptr);
        while (!atEnd.taken) pros::delay(10);

        const Pose truth = world.pose();
        const Pose believed = robot::chassis.getPose();
        const float toTargetAt15 = std::hypot(atEnd.truth.x - route.endX, atEnd.truth.y - route.endY);
        fbtest::note(fbtest::format("%s, over after %u ms. At 15 s: (%.2f, %.2f), %.2f in from the target, odometry %.2f in off; "
                                    "settled at (%.2f, %.2f), odometry %.2f in off",
                                    route.name, static_cast<unsigned>(overMs), atEnd.truth.x, atEnd.truth.y, toTargetAt15,
                                    std::hypot(atEnd.truth.x - atEnd.believed.x, atEnd.truth.y - atEnd.believed.y),
                                    truth.x, truth.y, std::hypot(truth.x - believed.x, truth.y - believed.y)));
        fbtest::note(fbtest::format("  MCL: %u updates every %.0f ms (at most %.0f), %u resamples, %u collapses",
                                    stats.updates, stats.periodMedianMs, stats.periodMaxMs, stats.resamples,
                                    stats.collapses));
        // Odometry 0.2-0.6" off with MCL, 1.2-1.8" without (its correction off)
        CHECK_LT(overMs, 15000u);  // (at the latest when its time is up)
        CHECK_LT(robot::chassis.lastResult().distanceError, 1.5f);
        CHECK_LT(toTargetAt15, 1.5f);
        CHECK_LT(std::hypot(atEnd.truth.x - atEnd.believed.x, atEnd.truth.y - atEnd.believed.y), 1.0f);
        CHECK_LT(std::hypot(truth.x - route.endX, truth.y - route.endY), 1.5f);
        CHECK_LT(std::hypot(truth.x - believed.x, truth.y - believed.y), 1.0f);
        CHECK_EQ(stats.collapses, 0u);
    }
}

// setAllianceBaseScored() and setPinTaken() reach MCL and RCL alike, by the
// groups config.hpp gives them, and startAutonomous() puts the field back as
// a match starts
TEST(Template_FieldChangesReachMclAndRcl) {
    setUpOnce();
    const MclTracking& mcl = robot::chassis.mcl();
    const RclTracking& rcl = robot::chassis.rcl();
    // 1 or 0 where MCL and RCL agree the group is seen or not, -1 where not
    auto seen = [&](int group) {
        const bool m = mcl.fieldGroupPresent(group), r = rcl.fieldGroupPresent(group);
        return m != r ? -1 : (m ? 1 : 0);
    };
    robot::startAutonomous();
    robot::chassis.disarmFinish();
    for (int i = 0; i < robot::ALLIANCE_BASES; i++) CHECK_EQ(seen(robot::ALLIANCE_BASE_GROUP + i), 0);
    for (int i = 0; i < robot::PINS; i++) CHECK_EQ(seen(robot::PIN_GROUP + i), 1);
    CHECK(robot::fieldObstacles.groupName(robot::ALLIANCE_BASE_GROUP + 2) == "scored alliance base 2");
    CHECK(robot::fieldObstacles.groupName(robot::PIN_GROUP + 11) == "pin or cup 11");

    robot::setAllianceBaseScored(2, true);
    robot::setPinTaken(3, true);
    CHECK_EQ(seen(robot::ALLIANCE_BASE_GROUP + 2), 1);
    CHECK_EQ(seen(robot::PIN_GROUP + 3), 0);
    // Out of range: nothing (alliance base 4 would be pin 0's group, pin 12
    // the group after the last)
    const std::uint64_t before = robot::fieldObstacles.visibleMask();
    robot::setAllianceBaseScored(4, false);
    robot::setAllianceBaseScored(-1, true);
    robot::setPinTaken(12, true);
    CHECK_EQ(robot::fieldObstacles.visibleMask(), before);
    // A path preview changes nothing
    robot::chassis.setDryRun(true);
    robot::setPinTaken(0, true);
    robot::chassis.setDryRun(false);
    CHECK_EQ(seen(robot::PIN_GROUP + 0), 1);

    robot::startAutonomous();
    robot::chassis.disarmFinish();
    CHECK_EQ(seen(robot::ALLIANCE_BASE_GROUP + 2), 0);
    CHECK_EQ(seen(robot::PIN_GROUP + 3), 1);

    // MCL's map is as config.hpp had it before FieldObstacles: the goal
    // bases declared for RCL alone aren't in it
    const MclTracking::FieldMap map = robot::fieldObstacles.mclMap();
    CHECK_EQ(map.lowLines.size(), 80u);  // the bases' sides 8 x 4, the wall stacks' 8 x 3, the pins' 12 x 2
    CHECK_EQ(map.lowCircles.size(), 1u);  // the centre's post
    CHECK_EQ(map.universalLines.size(), 12u);  // the match loaders
    CHECK(map.universalCircles.empty());
}

namespace {

/// The field as the simulated sensors see it: MCL's map, and the goal bases
/// config.hpp declares for RCL alone, which MCL's map assumes no sensor sees
/// (vexsim's field has the side and back sensors see them)
MclTracking::FieldMap fieldWithEveryBase() {
    MclTracking::FieldMap map = robot::fieldObstacles.mclMap();
    for (const auto& l : robot::fieldObstacles.layout().lines()) {
        if (!l.options.inMclMap) map.lowLines.push_back({l.a, l.b, l.options.group});
    }
    return map;
}

}  // namespace

// A wall reset slightly off square, past a goal base MCL's map assumes no
// sensor sees: RCL keeps clear of every base, so it takes neither for the
// wall. Without them in RCL's view it would, by 50" or more. (The review's
// two cases: the left sensor past alliance base 2, unscored; the back sensor
// past the centre base's low part, the robot 0.6" further up than there, as that
// sensor's place was corrected since.)
TEST(Template_AWallResetSkipsTheBasesMclsMapThinksUnseen) {
    setUpOnce();
    struct Case {
        const char* name;
        Pose truth;
        robot::DistanceSlot slot;
        pros::Distance* sensor;
        float wallIn;  // its wall's distance from the sensor (more or less)
    };
    const Case cases[] = {
        {"left, past alliance base 2", {51.8f, 6.4f, degToRad(5.0f)}, robot::LEFT, &robot::leftDist, 57.0f},
        {"back, past the centre base", {-12.0f, -5.4f, degToRad(170.0f)}, robot::BACK, &robot::backDist, 76.0f},
    };
    // RCL as it would be with only MCL's map
    FieldObstacles::Layout mclOnly;
    for (int g = 0; g < FieldObstacles::MAX_GROUPS; g++) {
        const auto& group = robot::fieldObstacles.layout().groups()[g];
        if (group.defined) mclOnly.defineGroup(g, group.name, group.startsVisible);
    }
    for (const auto& l : robot::fieldObstacles.layout().lines()) {
        if (l.options.inMclMap) mclOnly.addLine(l.a, l.b, l.options);
    }
    for (const auto& c : robot::fieldObstacles.layout().circles()) mclOnly.addCircle(c.x, c.y, c.radius, c.options);
    FieldObstacles withoutThem(mclOnly);

    for (const Case& c : cases) {
        sim::DriveWorld world(templateRobot(), c.truth);
        robot::chassis.calibrate();
        robot::startAutonomous();
        robot::chassis.disarmFinish();
        world.setField(fieldWithEveryBase());
        for (int g = 0; g < FieldObstacles::MAX_GROUPS; g++) world.setFieldGroup(g, robot::fieldObstacles.isVisible(g));
        const float readIn = static_cast<float>(c.sensor->get()) / 25.4f;
        CHECK_LT(readIn, 0.3f * c.wallIn);  // the base is what the sensor sees

        robot::chassis.setPose(c.truth);
        CHECK(robot::chassis.resetFromSensor(c.slot).first == CoordType::INVALID);

        withoutThem.attach(robot::chassis);
        robot::chassis.setPose(c.truth);
        const auto [axis, value] = robot::chassis.resetFromSensor(c.slot);
        const float truth = axis == CoordType::X ? c.truth.x : c.truth.y;
        fbtest::note(fbtest::format("%s: the sensor reads %.1f in; RCL without the bases puts the robot at %.1f "
                                    "(truly %.1f)", c.name, readIn, value, truth));
        CHECK(axis != CoordType::INVALID);
        CHECK_GT(std::fabs(value - truth), 40.0f);
        robot::initLocalization();  // the template's field again
    }
}

// Each route's wall reset at its start (startLocalization's FRONT) still
// reads its wall, now that RCL sees the pins, the wall stacks and the route's
// exclusion lines as MCL does
TEST(Template_EachRoutesStartResetStillReadsItsWall) {
    setUpOnce();
    struct Start {
        const char* name;
        Pose pose;
        const std::vector<MclTracking::LineObstacle>* exclusions;
        CoordType axis;
    };
    const Start starts[] = {
        {"left", robot::leftStart, &robot::leftAutonObstacles, CoordType::X},
        {"right", robot::rightStart, &robot::rightAutonObstacles, CoordType::Y},
    };
    for (const Start& start : starts) {
        sim::DriveWorld world(templateRobot(), start.pose);
        robot::chassis.calibrate();
        robot::startAutonomous();
        robot::chassis.disarmFinish();
        showField(world);
        robot::fieldObstacles.setExclusions(start.exclusions);
        robot::chassis.setPose(start.pose);
        const auto [axis, value] = robot::chassis.resetFromSensor(robot::FRONT);
        const float truth = start.axis == CoordType::X ? start.pose.x : start.pose.y;
        fbtest::note(fbtest::format("%s start: the front sensor gives %.2f (truly %.2f)", start.name, value, truth));
        CHECK(axis == start.axis);
        CHECK_NEAR(value, truth, 0.8f);
        robot::fieldObstacles.onChange(nullptr);
    }
    robot::startAutonomous();
    robot::chassis.disarmFinish();
}

// A wall reset whose beam meets a pin first: RCL would take the pin for the
// wall. The front sensor, facing east along y = 0 from (14.75, 0), has
// pin 10's cross at (23.5, 0) in its beam until the pin is taken.
TEST(Template_AWallResetSkipsAPinInTheBeamUntilItIsTaken) {
    setUpOnce();
    const Pose truth{12.0f, -6.5f, 0.0f};  // the front sensor is 6.5" left of the centre
    sim::DriveWorld world(templateRobot(), truth);
    robot::chassis.calibrate();
    robot::startAutonomous();
    robot::chassis.disarmFinish();
    showField(world);

    robot::chassis.setPose({10.0f, truth.y, truth.theta});
    CHECK(robot::chassis.resetFromSensor(robot::FRONT).first == CoordType::INVALID);
    CHECK_NEAR(robot::chassis.getPose().x, 10.0f, 1e-4f);

    robot::setPinTaken(10, true);
    const auto [axis, x] = robot::chassis.resetFromSensor(robot::FRONT, 200);
    fbtest::note(fbtest::format("pin 10 taken: the wall reads, x = %.2f (truly 12)", x));
    CHECK(axis == CoordType::X);
    CHECK_NEAR(x, 12.0f, 0.5f);
    robot::fieldObstacles.onChange(nullptr);
    robot::startAutonomous();
    robot::chassis.disarmFinish();
}

// The 5.5 W motors are a fixed 200 rpm: with their gearing set (as
// initialize() does) the drive's encoders still measure the wheels
TEST(Template_MixedDriveIsWithinR11) {
    setUpOnce();
    sim::DriveWorld world(templateRobot(), robot::leftStart);
    CHECK_NEAR(robot::drivetrain.motorWatts(), 55.0f, 1e-4f);
}
