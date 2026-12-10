// FieldObstacles: the field's elements declared once, for MCL and RCL. What
// each of them gets, that every change of what the sensors can see reaches
// both (and a listener), and what RCL then makes of a wall reading past an
// element, on the simulated robot with distance sensors.

#include <cmath>
#include <cstdint>
#include <tuple>
#include <utility>
#include <vector>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;
using namespace fbtest;  // sensor slots

namespace {

RobotOptions at(Pose truth) {
    RobotOptions o = withDistanceSensors();
    o.start = truth;
    o.config.rclConfig.autoSync = false;
    return o;
}

/// The simulated field shows the layout's elements and follows the groups
void follow(TestRobot& r, FieldObstacles& field) {
    r.world.setField(field.mclMap());
    for (int g = 0; g < FieldObstacles::MAX_GROUPS; g++) r.world.setFieldGroup(g, field.isVisible(g));
    field.onChange([&r](int group, bool visible) { r.world.setFieldGroup(group, visible); });
}

/// FRONT_L's beam, facing east from (40, 0): y = 5.694, from x = 44.656 to
/// the wall at 70.2
constexpr float BEAM_Y = 5.694f;

/// A 4" pin (a cross) at (x, y)
void addPin(FieldObstacles::Layout& layout, float x, float y, const FieldElementOptions& options) {
    layout.addLine({x - 2.0f, y}, {x + 2.0f, y}, options);
    layout.addLine({x, y - 2.0f}, {x, y + 2.0f}, options);
}

}  // namespace

// MCL's map holds each element in the tiers its SeenBy names; RCL gets every
// element that blocks it, each blocking only the sensors that see it
TEST(FieldObstacles_EachElementGoesWhereItIsSeen) {
    FieldObstacles::Layout layout;
    layout.addLine({0.0f, 0.0f}, {1.0f, 0.0f});  // every sensor
    layout.addLine({0.0f, 1.0f}, {1.0f, 1.0f}, {.seenBy = FieldSeenBy::Low, .group = 2});
    layout.addLine({0.0f, 2.0f}, {1.0f, 2.0f}, {.seenBy = FieldSeenBy::High});
    layout.addLine({0.0f, 3.0f}, {1.0f, 3.0f}, {.blocksRcl = false});
    layout.addCircle(5.0f, 5.0f, 1.0f, {.seenBy = FieldSeenBy::Universal, .group = 3});
    layout.addRect(10.0f, 10.0f, 4.0f, 2.0f);
    layout.addPolyline({{20.0f, 0.0f}, {21.0f, 0.0f}, {21.0f, 1.0f}}, false, {.seenBy = FieldSeenBy::Universal});
    layout.addCircle(30.0f, 30.0f, 2.0f, {.inMclMap = false});  // for RCL alone
    FieldObstacles field(layout);

    const MclTracking::FieldMap map = field.mclMap();
    CHECK_EQ(map.lowLines.size(), 7u);   // 2 for every sensor, the low one, the rectangle's 4
    CHECK_EQ(map.highLines.size(), 7u);  // the same with the high one
    CHECK_EQ(map.universalLines.size(), 2u);
    CHECK_EQ(map.universalCircles.size(), 1u);
    CHECK(map.lowCircles.empty() && map.highCircles.empty());
    CHECK_EQ(map.lowLines[1].group, 2);
    CHECK_EQ(map.universalCircles[0].group, 3);
    // The rectangle's corners: (8, 9), (12, 9), (12, 11), (8, 11)
    CHECK_NEAR(map.lowLines[3].p1.x, 8.0f, 1e-6f);
    CHECK_NEAR(map.lowLines[3].p1.y, 9.0f, 1e-6f);
    CHECK_NEAR(map.lowLines[4].p1.x, 12.0f, 1e-6f);
    CHECK_NEAR(map.lowLines[5].p1.y, 11.0f, 1e-6f);
    CHECK_NEAR(map.lowLines[6].p2.x, 8.0f, 1e-6f);
    CHECK_NEAR(map.lowLines[6].p2.y, 9.0f, 1e-6f);

    // Slots 0, 1 and 3 high
    const std::vector<RclTracking::FieldBlocker> blockers = field.rclBlockers(0b1011);
    CHECK_EQ(blockers.size(), 11u);  // the 9 segments that block RCL, then the 2 circles
    CHECK_EQ(blockers[0].sensors, 0xFF);
    CHECK_EQ(blockers[1].sensors, 0xF4);  // the low sensors
    CHECK_EQ(blockers[1].group, 2);
    CHECK_EQ(blockers[2].sensors, 0x0B);  // the high ones
    CHECK_NEAR(blockers[3].x1, 8.0f, 1e-6f);  // the rectangle: the line RCL may see past is left out
    CHECK(blockers[3].radius < 0.0f);
    CHECK_NEAR(blockers[9].radius, 1.0f, 1e-6f);
    CHECK_EQ(blockers[9].group, 3);
    CHECK_NEAR(blockers[10].radius, 2.0f, 1e-6f);  // the one MCL's map hasn't
    CHECK_NEAR(blockers[10].x1, 30.0f, 1e-6f);
}

TEST(FieldObstacles_GroupsStartAsDefinedWithOneNameEach) {
    FieldObstacles::Layout layout;
    CHECK(layout.defineGroup(0, "pin 0"));
    CHECK(layout.defineGroup(1, "scored base", false));
    CHECK(!layout.defineGroup(1, "again"));   // already defined
    CHECK(!layout.defineGroup(2, "pin 0"));   // the name is another group's
    CHECK(!layout.defineGroup(64, "too far"));
    CHECK(!layout.defineGroup(-1, "always there"));
    CHECK(layout.defineGroup(2, ""));  // no name, no simulator element: any number of those
    CHECK(layout.defineGroup(3, ""));
    FieldObstacles field(layout);
    CHECK(field.isVisible(0));
    CHECK(!field.isVisible(1));
    CHECK(field.isVisible(5));   // used without being defined
    CHECK(field.isVisible(-1));  // an element in no group is always there
    CHECK_EQ(field.visibleMask(), ~std::uint64_t{0} & ~std::uint64_t{2});
    CHECK_EQ(field.groupNamed("scored base"), 1);
    CHECK_EQ(field.groupNamed("nothing"), -1);
    CHECK_EQ(field.groupNamed(""), -1);
    CHECK(field.groupName(0) == "pin 0");
    CHECK(field.groupName(2).empty());
    CHECK(field.groupName(70).empty());
}

// The point of it: MCL and RCL never disagree about what is on the field
TEST(FieldObstacles_EveryChangeReachesMclAndRcl) {
    TestRobot r;
    FieldObstacles::Layout layout;
    layout.defineGroup(0, "pin");
    layout.defineGroup(1, "base", false);
    layout.addCircle(20.0f, 20.0f, 2.0f, {.group = 0});
    layout.addRect(30.0f, 30.0f, 5.0f, 5.0f, {.group = 1});
    FieldObstacles field(layout);
    MclTracking& mcl = r.chassis.mcl();
    RclTracking& rcl = r.chassis.rcl();
    auto agree = [&](int group, bool visible) {
        return field.isVisible(group) == visible && mcl.fieldGroupPresent(group) == visible &&
               rcl.fieldGroupPresent(group) == visible;
    };

    // A sensor at the robot's centre, facing its way, 8" below the pin
    mcl.setSensorMounts({{{0.0f, 0.0f, 0.0f}}});
    const Pose belowThePin{20.0f, 10.0f, HALF_PI};

    // Before attach() only the object itself changes; attach() sends every
    // group as it then is
    field.setVisible(0, false);
    CHECK(!field.isVisible(0));
    CHECK(mcl.fieldGroupPresent(0) && rcl.fieldGroupPresent(0));
    CHECK(!field.isAttached());
    field.attach(r.chassis);
    CHECK(field.isAttached());
    CHECK(agree(0, false));
    CHECK(agree(1, false));
    CHECK(agree(2, true));
    auto [dist, isWall] = mcl.expectedReading(belowThePin, 0);  // the pin is gone: the wall
    CHECK(isWall);
    CHECK_NEAR(dist, 70.2f - 10.0f, 1e-3f);

    std::vector<std::pair<int, bool>> heard;
    field.onChange([&heard](int group, bool visible) { heard.emplace_back(group, visible); });
    field.setVisible(1, true);  // something is scored on the base
    CHECK(agree(1, true));
    field.setVisible(1, true);  // no change: not heard again
    field.setVisible(0, true);
    CHECK(agree(0, true));
    CHECK_NEAR(mcl.expectedReading(belowThePin, 0).first, 8.0f, 1e-3f);
    REQUIRE(heard.size() == 2u);
    CHECK(heard[0] == std::make_pair(1, true));
    CHECK(heard[1] == std::make_pair(0, true));

    // MCL's own setter leaves RCL behind; the next setVisible() of the group
    // puts both right, even with nothing to change
    mcl.setFieldGroup(0, false);
    field.setVisible(0, true);
    CHECK(agree(0, true));

    // Every group as it starts
    field.setVisible(0, false);
    heard.clear();
    field.resetVisibility();
    CHECK(agree(0, true));
    CHECK(agree(1, false));
    REQUIRE(heard.size() == 2u);
    CHECK(heard[0] == std::make_pair(0, true));
    CHECK(heard[1] == std::make_pair(1, false));

    // Groups outside 0-63 are nobody's
    field.setVisible(64, false);
    field.setVisible(-1, false);
    CHECK_EQ(field.visibleMask(), ~std::uint64_t{0} & ~std::uint64_t{2});
    CHECK_EQ(heard.size(), 2u);

    // resetVisibility() sends every group again, changed or not: it puts
    // right what MCL's or RCL's own setters did
    rcl.setFieldGroup(0, false);
    field.resetVisibility();
    CHECK(agree(0, true));
    CHECK_EQ(heard.size(), 2u);  // (nothing changed here)

    // The listener hears each change in turn, and may change the field
    // itself: hiding the pin hides the base with it
    heard.clear();
    field.setVisible(1, true);
    field.onChange([&](int group, bool visible) {
        heard.emplace_back(group, visible);
        if (group == 0 && !visible) field.setVisible(1, false);
    });
    field.setVisible(0, false);
    CHECK(agree(0, false));
    CHECK(agree(1, false));
    REQUIRE(heard.size() == 3u);
    CHECK(heard[0] == std::make_pair(1, true));
    CHECK(heard[1] == std::make_pair(0, false));
    CHECK(heard[2] == std::make_pair(1, false));
    field.onChange(nullptr);
}

// A routine previewed on the screen (the selector's dry run) moves nothing,
// so it changes nothing on the field either
TEST(FieldObstacles_APreviewChangesNothing) {
    TestRobot r(at({10.0f, 0.0f, 0.0f}));
    FieldObstacles::Layout layout;
    layout.defineGroup(0, "pin");
    FieldObstacles field(layout);
    field.attach(r.chassis);
    int heard = 0;
    field.onChange([&heard](int, bool) { heard++; });
    static const std::vector<MclTracking::LineObstacle> across = {{{40.0f, -72.0f}, {40.0f, 72.0f}}};

    r.chassis.setDryRun(true);
    field.setVisible(0, false);
    field.setExclusions(&across);
    r.chassis.setDryRun(false);
    CHECK(field.isVisible(0));
    CHECK(r.chassis.mcl().fieldGroupPresent(0) && r.chassis.rcl().fieldGroupPresent(0));
    CHECK_EQ(heard, 0);
    // The exclusion line didn't reach RCL: the east wall still reads
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::X);
    field.onChange(nullptr);
}

// A pin between a sensor and its wall. RCL alone takes the pin for the wall
// and puts the robot 12" off; with the field attached it skips the reading
// while the pin is there, and reads the wall again once it is taken.
TEST(FieldObstacles_RclSkipsAWallReadingPastAVisibleElement) {
    TestRobot r(at({40.0f, 0.0f, 0.0f}));
    FieldObstacles::Layout layout;
    layout.defineGroup(0, "pin");
    addPin(layout, 58.0f, BEAM_Y, {.group = 0});  // 13.3" in front of FRONT_L
    FieldObstacles field(layout);
    follow(r, field);

    r.chassis.setPose({38.0f, 0.0f, 0.0f});
    auto [axis, x] = r.chassis.resetFromSensor(FRONT_L);
    fbtest::note(fbtest::format("RCL without the field: x = %.2f (truly 40)", x));
    CHECK(axis == CoordType::X);
    CHECK_GT(x - 40.0f, 10.0f);

    field.attach(r.chassis);
    r.chassis.setPose({38.0f, 0.0f, 0.0f});
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::INVALID);
    CHECK_NEAR(r.chassis.getPose().x, 38.0f, 1e-4f);
    // FRONT_R's beam passes 9.4" from it: that reading counts
    std::tie(axis, x) = r.chassis.resetFromSensor(FRONT_R);
    CHECK(axis == CoordType::X);
    CHECK_NEAR(x, 40.0f, 0.8f);

    // Taken: gone from the simulated field and from RCL's
    r.chassis.setPose({38.0f, 0.0f, 0.0f});
    field.setVisible(0, false);
    std::tie(axis, x) = r.chassis.resetFromSensor(FRONT_L, 300);
    fbtest::note(fbtest::format("the pin taken: x = %.2f", x));
    CHECK(axis == CoordType::X);
    CHECK_NEAR(x, 40.0f, 0.3f);
    field.onChange(nullptr);
}

// RCL lets a beam pass a visible element no closer than the margin (the pose
// that places the beam is only so good), and only the sensors that see an
// element are blocked by it: a low base doesn't block a high sensor
TEST(FieldObstacles_RclKeepsItsMarginFromWhatItsSensorSees) {
    for (const float offset : {1.0f, 2.0f}) {
        TestRobot r(at({40.0f, 0.0f, 0.0f}));
        FieldObstacles::Layout layout;
        layout.addLine({55.0f, BEAM_Y + offset}, {60.0f, BEAM_Y + offset});  // along the beam, beside it
        FieldObstacles field(layout, {.rclMargin = 1.5f});
        field.attach(r.chassis);
        const CoordType axis = r.chassis.resetFromSensor(FRONT_L).first;
        fbtest::note(fbtest::format("an element %.1f in beside the beam: %s", offset,
                                    axis == CoordType::INVALID ? "skipped" : "used"));
        CHECK(axis == (offset < 1.5f ? CoordType::INVALID : CoordType::X));
    }

    for (const bool frontHigh : {true, false}) {
        RobotOptions o = at({40.0f, 0.0f, 0.0f});
        o.drive.distanceSensors[FRONT_L].high = frontHigh;  // (the robot's MCL is told which are)
        TestRobot r(o);
        CHECK_EQ(((r.chassis.mcl().config().highSensors >> FRONT_L) & 1u) != 0, frontHigh);
        FieldObstacles::Layout layout;
        layout.addRect(58.0f, BEAM_Y, 5.0f, 5.0f, {.seenBy = FieldSeenBy::Low});  // a low base in the beam
        FieldObstacles field(layout);
        follow(r, field);
        field.attach(r.chassis);
        const auto [axis, x] = r.chassis.resetFromSensor(FRONT_L);
        if (frontHigh) {
            CHECK(axis == CoordType::X);  // it sees over the base, to the wall
            CHECK_NEAR(x, 40.0f, 0.8f);
        } else {
            CHECK(axis == CoordType::INVALID);
        }
        field.onChange(nullptr);
    }
}

// The route's exclusion lines reach MCL and RCL alike: both skip the same
// beams, out to MCL's range, so a line drawn behind a wall excludes that
// wall's readings
TEST(FieldObstacles_ExclusionsReachMclAndRcl) {
    TestRobot r(at({40.0f, 0.0f, 0.0f}));
    FieldObstacles field{FieldObstacles::Layout{}};
    field.attach(r.chassis);
    MclTracking& mcl = r.chassis.mcl();
    static const std::vector<MclTracking::LineObstacle> behindEastWall = {{{72.0f, -72.0f}, {72.0f, 72.0f}}};

    field.setExclusions(&behindEastWall);
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::INVALID);
    mcl.setPose(r.chassis.getPose());
    mcl.update();
    CHECK(mcl.sensorStatus()[FRONT_L] == MclTracking::SensorStatus::Obstacle);
    CHECK(mcl.sensorStatus()[FRONT_R] == MclTracking::SensorStatus::Obstacle);

    field.setExclusions(nullptr);
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::X);
    mcl.update();
    CHECK(mcl.sensorStatus()[FRONT_L] == MclTracking::SensorStatus::Used);

    // An exclusion circle, as MCL's: the beam may not touch it
    static const std::vector<MclTracking::CircleObstacle> post = {{60.0f, BEAM_Y + 0.5f, 1.0f}};
    field.setExclusions(nullptr, &post);
    CHECK(r.chassis.resetFromSensor(FRONT_L).first == CoordType::INVALID);
    CHECK(r.chassis.resetFromSensor(FRONT_R).first == CoordType::X);
    mcl.update();
    CHECK(mcl.sensorStatus()[FRONT_L] == MclTracking::SensorStatus::Obstacle);
    CHECK(mcl.sensorStatus()[FRONT_R] == MclTracking::SensorStatus::Used);
}
