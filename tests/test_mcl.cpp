// Monte Carlo localization: the motion noise, the culled ray casts, which
// readings count, and (on the simulated robot with distance sensors)
// tracking and correcting odometry.

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;
using namespace fbtest;  // sensor slots

namespace FBLIB {
/// Reaches the filter's private ray casting
struct MclTestAccess {
    static std::pair<float, bool> full(const MclTracking& m, float x, float y, float c, float s, bool high) {
        const auto hit = m.castRay(x, y, c, s, high);
        return {hit.distance, hit.wall};
    }
    static std::pair<float, bool> culled(const MclTracking& m, float x, float y, float c, float s, bool high,
                                         float x0, float x1, float y0, float y1) {
        const MclTracking::Beam beam{0.0f, 0.0f, c, s};
        MclTracking::Candidates candidates;
        m.buildCandidates(candidates, beam, high, x0, x1, y0, y1);
        const auto hit = m.castRayCulled(x, y, beam, candidates);
        return {hit.distance, hit.wall};
    }
};
}  // namespace FBLIB

namespace {

RobotOptions at(Pose truth) {
    RobotOptions o = withDistanceSensors();
    o.start = truth;
    return o;
}

/// A field with a bit of everything: goal-base squares, a post, loaders
/// against the walls, and a base that only appears with its group
MclTracking::FieldMap testMap() {
    MclTracking::FieldMap map;
    auto square = [](std::vector<MclTracking::LineObstacle>& out, float cx, float cy, float half, int group = -1) {
        out.push_back({{cx - half, cy - half}, {cx + half, cy - half}, group});
        out.push_back({{cx + half, cy - half}, {cx + half, cy + half}, group});
        out.push_back({{cx + half, cy + half}, {cx - half, cy + half}, group});
        out.push_back({{cx - half, cy + half}, {cx - half, cy - half}, group});
    };
    square(map.lowLines, -47.0f, 23.5f, 2.5f);
    square(map.lowLines, 23.5f, -47.0f, 2.5f);
    square(map.lowLines, 47.0f, 23.5f, 2.5f, 3);
    map.highCircles.push_back({0.0f, 0.0f, 1.6f});
    map.lowCircles.push_back({0.0f, 0.0f, 4.0f});
    square(map.universalLines, 68.5f, 58.75f, 2.0f);
    square(map.universalLines, -68.5f, -58.75f, 2.0f);
    return map;
}

}  // namespace

// At rest and with no distance sensors, each update only adds the constant
// sideways jitter. Fresh noise every update spreads the particles like a
// random walk (about sqrt(n)). Noise that repeats from one update to the
// next pushes every particle the same way each time, so the cloud grows
// like n: a steady drift instead of uncertainty.
TEST(Mcl_MotionNoiseIsFreshEachUpdate) {
    RobotOptions o;
    o.config.mclConfig.resampleJitter = 1e-4f;  // start as a point
    TestRobot r(o);
    MclTracking& mcl = r.chassis.mcl();
    mcl.setPose(r.chassis.getPose());
    for (int i = 0; i < 25; i++) mcl.update();
    const float after25 = mcl.spread().first;  // facing +Y: sideways is X
    for (int i = 0; i < 75; i++) mcl.update();
    const float after100 = mcl.spread().first;
    fbtest::note(fbtest::format("sideways spread: %.3f in after 25 updates, %.3f after 100 (ratio %.2f)", after25,
                                after100, after100 / after25));
    CHECK_GT(after100 / after25, 1.6f);
    CHECK_LT(after100 / after25, 2.6f);  // sqrt(4) = 2; repeating noise gives about 4
}

// Each beam is only cast against the map pieces it can reach from the box
// around the particles. For every start in the box that must give exactly
// what the whole map gives.
TEST(Mcl_CulledRaysMatchTheFullMap) {
    TestRobot r;
    MclTracking& mcl = r.chassis.mcl();
    mcl.setFieldMap(testMap());
    mcl.setFieldGroup(3, false);
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> unit(0.0f, 1.0f);
    int checked = 0, mismatched = 0, hitWall = 0;
    for (int box = 0; box < 400; box++) {
        const float x0 = -64.0f + 120.0f * unit(rng), y0 = -64.0f + 120.0f * unit(rng);
        const float x1 = std::min(x0 + 8.0f * unit(rng), 64.0f), y1 = std::min(y0 + 8.0f * unit(rng), 64.0f);
        const float angle = 2.0f * PI * unit(rng);
        const float c = std::cos(angle), s = std::sin(angle);
        const bool high = unit(rng) < 0.5f;
        for (int k = 0; k < 50; k++) {
            const float x = x0 + (x1 - x0) * unit(rng), y = y0 + (y1 - y0) * unit(rng);
            const auto full = MclTestAccess::full(mcl, x, y, c, s, high);
            const auto culled = MclTestAccess::culled(mcl, x, y, c, s, high, x0, x1, y0, y1);
            checked++;
            hitWall += full.second;
            if (full.first != culled.first || full.second != culled.second) mismatched++;
        }
    }
    fbtest::note(fbtest::format("%d beams (%d ending at a wall), %d differ", checked, hitWall, mismatched));
    CHECK_EQ(mismatched, 0);
    CHECK_GT(hitWall, checked / 4);
}

// Elements in a group count only while it's present (a base that blocks the
// beams once something is scored on it, a pin taken off the field)
TEST(Mcl_FieldGroupsComeAndGo) {
    TestRobot r;
    MclTracking& mcl = r.chassis.mcl();
    mcl.setSensorMounts({{{4.656f, 5.694f, 0.0f}}});
    mcl.setFieldMap(testMap());
    const Pose pose{30.0f, 23.5f - 5.694f, 0.0f};  // the sensor's beam runs at the group-3 base at (47, 23.5)
    const float wall = 70.2f - (30.0f + 4.656f);
    CHECK_NEAR(mcl.expectedReading(pose, FRONT_L).first, 44.5f - (30.0f + 4.656f), 1e-3f);
    mcl.setFieldGroup(3, false);
    CHECK(!mcl.fieldGroupPresent(3));
    auto [dist, isWall] = mcl.expectedReading(pose, FRONT_L);
    CHECK_NEAR(dist, wall, 1e-3f);
    CHECK(isWall);
    mcl.setFieldGroup(3, true);
    CHECK_NEAR(mcl.expectedReading(pose, FRONT_L).first, 44.5f - (30.0f + 4.656f), 1e-3f);
}

// Near the south-east corner, facing east: the front sensors see the east
// wall, the right one the south wall. Odometry starts 2" off on both axes;
// MCL finds the robot and pulls the odometry to it.
TEST(Mcl_CorrectsOdometryFromWallReadings) {
    TestRobot r(at({55.0f, -45.0f, 0.0f}));
    r.chassis.setPose({57.0f, -43.0f, 0.0f});
    r.chassis.mcl().startTracking();
    pros::delay(3000);
    const Pose odom = r.chassis.getPose();
    const auto [estimate, nEff] = r.chassis.mcl().getEstimate();
    const MclTracking::Stats stats = r.chassis.mcl().stats();
    r.chassis.mcl().stopTracking();
    fbtest::note(fbtest::format("after 3 s: MCL (%.2f, %.2f), odometry (%.2f, %.2f), N_eff %.0f, %u updates every %.0f ms",
                                estimate.x, estimate.y, odom.x, odom.y, nEff, stats.updates, stats.periodMedianMs));
    CHECK_NEAR(estimate.x, 55.0f, 0.6f);
    CHECK_NEAR(estimate.y, -45.0f, 0.6f);
    CHECK_NEAR(odom.x, 55.0f, 0.4f);
    CHECK_NEAR(odom.y, -45.0f, 0.4f);
    CHECK_EQ(stats.sensorsUsed, 3);
    CHECK_NEAR(stats.periodMedianMs, 35.0f, 1.0f);  // stopped: the idle period
    CHECK_GT(stats.syncProp, 0.17f);                 // ...and the idle sync
}

// A robot parked in one beam: nothing on the map explains that reading, so it
// costs every particle about the same bounded factor (faultTolerance)
// instead of pulling the estimate toward the robot.
TEST(Mcl_ShrugsOffARobotInOneBeam) {
    TestRobot r(at({55.0f, -45.0f, 0.0f}));
    r.world.setObjects({{62.0, -45.0 - 5.694, 2.0}});  // in front of the front-right sensor
    r.chassis.setPose({57.0f, -43.0f, 0.0f});
    r.chassis.mcl().startTracking();
    pros::delay(3000);
    const Pose odom = r.chassis.getPose();
    const auto estimate = r.chassis.mcl().getEstimate().first;
    r.chassis.mcl().stopTracking();
    fbtest::note(fbtest::format("front-right reads %.1f in; MCL (%.2f, %.2f), odometry (%.2f, %.2f)",
                                r.chassis.mcl().sensorReadings()[FRONT_R], estimate.x, estimate.y, odom.x, odom.y));
    CHECK_NEAR(estimate.x, 55.0f, 0.6f);
    CHECK_NEAR(estimate.y, -45.0f, 0.6f);
    CHECK_NEAR(odom.x, 55.0f, 0.5f);
    CHECK_NEAR(odom.y, -45.0f, 0.5f);
}

// Beams meeting a wall far off square read short: past maxWallAngle (50°)
// they are ignored.
TEST(Mcl_IgnoresBeamsAtSteepWallAngles) {
    for (float headingDeg : {30.0f, 55.0f}) {
        TestRobot r(at({40.0f, 0.0f, degToRad(headingDeg)}));
        r.chassis.mcl().update();
        const auto status = r.chassis.mcl().sensorStatus();
        fbtest::note(fbtest::format("heading %.0f deg: front-left %d, right %d", headingDeg,
                                    static_cast<int>(status[FRONT_L]), static_cast<int>(status[RIGHT])));
        // The front beams meet the east wall headingDeg off square
        CHECK(status[FRONT_L] == (headingDeg > 50.0f ? MclTracking::SensorStatus::WallAngle
                                                    : MclTracking::SensorStatus::Used));
    }
}

// A very near reading of something small is the robot itself (a claw in
// front of the sensor): Config::nearCuts ignores it. The field is big.
TEST(Mcl_NearCutsIgnoreTheRobotItself) {
    RobotOptions o = at({-62.5f, 0.0f, 0.0f});  // the back sensor 6.8" from the west wall
    o.config.mclConfig.nearCuts[BACK] = {200, 400};  // anything under 200 mm
    o.config.mclConfig.nearCuts[LEFT] = {200, 24};   // only small things
    TestRobot r(o);
    r.chassis.mcl().update();
    auto status = r.chassis.mcl().sensorStatus();
    CHECK(status[BACK] == MclTracking::SensorStatus::NearCut);

    // The same for a sensor whose near cut only covers small objects: a wall
    // is big (the simulated sensor reports size 200), so it counts
    RobotOptions o2 = at({0.0f, 62.0f, 0.0f});  // the left sensor 2.3" from the north wall
    o2.config.mclConfig.nearCuts[LEFT] = {200, 24};
    TestRobot r2(o2);
    r2.chassis.mcl().update();
    status = r2.chassis.mcl().sensorStatus();
    CHECK(status[LEFT] == MclTracking::SensorStatus::Used);
}

// Shoved 16" sideways, where odometry has no wheel to see it: every particle is
// left behind, and none explains the readings better than another. The right
// sensor's, longer than the wall it should meet, says so, and the particles
// spread out until they find the robot (Config::missedSlideNoise). A short
// reading says no such thing: a robot may be in the beam.
TEST(Mcl_FindsTheRobotAgainAfterASlideOdometryMissed) {
    float off[2];
    for (int spreading = 0; spreading < 2; spreading++) {
        RobotOptions o = at({50.0f, -30.0f, 0.0f});  // facing the east wall, the south one on its right
        o.config.mclConfig.seed = 1;
        if (!spreading) o.config.mclConfig.missedSlideNoise = 0.0f;
        TestRobot r(o);
        r.chassis.mcl().startTracking();
        pros::delay(1000);
        r.world.shove(0.0, 16.0);
        pros::delay(2000);
        off[spreading] = r.trueDistanceTo(r.chassis.getPose().x, r.chassis.getPose().y);
        r.chassis.mcl().stopTracking();
    }
    fbtest::note(fbtest::format("2 s after a 16 in shove: %.1f in off without it, %.2f with", off[0], off[1]));
    CHECK_GT(off[0], 10.0f);
    CHECK_LT(off[1], 1.0f);

    TestRobot r(at({50.0f, -30.0f, 0.0f}));
    r.chassis.mcl().startTracking();
    pros::delay(1000);
    r.world.setObjects({{47.0, -54.0, 2.0}});  // in the right sensor's beam, 16" short of the wall
    pros::delay(2000);
    const auto [x, y] = r.chassis.mcl().spread();
    fbtest::note(fbtest::format("a robot in the right beam: %.2f in off, particles %.2f and %.2f in wide",
                                r.trueDistanceTo(r.chassis.getPose().x, r.chassis.getPose().y), x, y));
    CHECK_LT(r.trueDistanceTo(r.chassis.getPose().x, r.chassis.getPose().y), 1.0f);
    CHECK_LT(y, 4.0f);  // (nothing sees Y now: they drift apart a little; spreading, some 15" in this time)
    r.chassis.mcl().stopTracking();
}

// A sensor disabled for a while comes back by the clock: the time MCL is
// stopped counts too.
TEST(Mcl_DisabledSensorsComeBackByTheClock) {
    TestRobot r(at({55.0f, -45.0f, 0.0f}));
    MclTracking& mcl = r.chassis.mcl();
    mcl.disableSensorFor(FRONT_L, 300.0f);
    mcl.startTracking();
    pros::delay(100);
    CHECK(mcl.sensorStatus()[FRONT_L] == MclTracking::SensorStatus::Disabled);
    mcl.stopTracking();
    pros::delay(300);
    mcl.startTracking();
    pros::delay(20);
    mcl.stopTracking();
    CHECK(mcl.sensorStatus()[FRONT_L] == MclTracking::SensorStatus::Used);

    mcl.disableSensorFor(FRONT_L, 100.0f);
    mcl.disableSensor(FRONT_L);  // for good
    pros::delay(200);
    mcl.update();
    CHECK(mcl.sensorStatus()[FRONT_L] == MclTracking::SensorStatus::Disabled);
}

// Particles farther than maxDistFromOdom from odometry can't be the robot.
// If odometry jumps away from all of them (a reset the filter wasn't told
// about), every weight collapses and the filter starts again around odometry.
TEST(Mcl_StartsAgainWhenOdometryLeavesEveryParticle) {
    TestRobot r(at({50.0f, -50.0f, 0.0f}));
    MclTracking& mcl = r.chassis.mcl();
    mcl.update();
    CHECK_EQ(mcl.stats().collapses, 0u);
    r.chassis.odom().translate(-20.0f, 0.0f);  // odometry alone moves 20"
    const Pose odom = r.chassis.getPose();
    mcl.update();
    const auto stats = mcl.stats();
    const Pose est = mcl.getRawEstimate();
    fbtest::note(fbtest::format("%u collapse(s); estimate (%.2f, %.2f), odometry (%.2f, %.2f)", stats.collapses,
                                est.x, est.y, odom.x, odom.y));
    CHECK_EQ(stats.collapses, 1u);
    CHECK_NEAR(est.x, odom.x, 1e-4f);  // re-seeded around odometry (and not synced to it)
    CHECK_NEAR(est.y, odom.y, 1e-4f);
    CHECK_NEAR(odom.x, 30.0f, 0.1f);
}

// Readings are a little old when used (the simulated sensors: 4 ms plus the
// 36 ms refresh). Driving at speed toward a wall, a filter that compares
// them from where the robot was then (sensorLagMs) stays with the robot;
// one that doesn't drags odometry behind it.
TEST(Mcl_CompensatesSensorLagWhileDriving) {
    float worst[2];
    for (int lag = 0; lag < 2; lag++) {
        RobotOptions o = at({0.0f, -50.0f, 0.0f});
        o.config.mclConfig.sensorLagMs = lag ? 20.0f : 0.0f;
        TestRobot r(o);
        r.chassis.mcl().startTracking();
        r.chassis.moveDistance(48.0f, 3000, {}, true);
        worst[lag] = 0.0f;
        while (!r.chassis.isSettled()) {
            worst[lag] = std::max(worst[lag], std::fabs(r.chassis.getPose().x - r.world.pose().x));
            pros::delay(10);
        }
        r.chassis.mcl().stopTracking();
    }
    fbtest::note(fbtest::format("worst odometry error while driving: %.2f in without lag compensation, %.2f with",
                                worst[0], worst[1]));
    // Readings are 4-40 ms old against the 20 ms compensated, so some error
    // stays at 76 in/s (0.7-1.0" over runs, against 2.1-2.4" without)
    CHECK_LT(worst[1], 1.3f);
    CHECK_LT(worst[1], worst[0] * 0.55f);
}

// An update takes a Brain 10-25 ms, and its estimate is of where the robot was
// as it began. So it's compared with odometry's pose then: what the robot has
// driven since is no error, and isn't pulled back out. (No time passes in a
// test's update, so here it passes between the update and its sync.)
TEST(Mcl_ComparesWithOdometryAsTheUpdateBegan) {
    RobotOptions o;  // no distance sensors: the estimate is odometry's motion
    o.start = {0.0f, 0.0f, 0.0f};
    o.config.mclConfig.resampleJitter = 1e-4f;  // start as a point
    o.config.mclConfig.autoSync = false;
    TestRobot r(o);
    MclTracking& mcl = r.chassis.mcl();
    r.chassis.moveDistance(48.0f, 3000, {}, true);
    // (between two of odometry's own updates, every 10 ms: read at the moment of
    // one, the pose may be from before it once and from after it the next time)
    pros::delay(405);
    mcl.update();
    const float before = r.chassis.getPose().x;
    pros::delay(20);
    const float since = r.chassis.getPose().x - before;
    mcl.syncToOdometry();
    const float kept = r.chassis.getPose().x - before;
    fbtest::note(fbtest::format("%.2f in driven since the update began, %.2f of it kept", since, kept));
    CHECK_GT(since, 0.5f);
    CHECK_NEAR(kept, since, 0.05f);

    // Nor is a pose set meanwhile taken back towards the old one
    r.chassis.waitUntilSettled();
    mcl.update();
    r.chassis.odom().setPosition(-40.0f, 30.0f);
    mcl.syncToOdometry();
    CHECK_NEAR(r.chassis.getPose().x, -40.0f, 0.1f);
    CHECK_NEAR(r.chassis.getPose().y, 30.0f, 0.1f);
}

// A sensor that reads 3% long and 1" over: a fit from readings at three
// known distances corrects it, for MCL and for RCL resets.
TEST(Mcl_CalibrationCorrectsABiasedSensor) {
    const std::vector<std::pair<float, float>> samples = {
        {12.0f * 1.03f + 1.0f, 12.0f}, {30.0f * 1.03f + 1.0f, 30.0f}, {60.0f * 1.03f + 1.0f, 60.0f}};
    const SensorCalibration fit = SensorCalibration::fit(samples);
    CHECK_NEAR(fit.apply(30.0f * 1.03f + 1.0f), 30.0f, 1e-3f);
    CHECK_NEAR(fit.scale, 1.0f / 1.03f, 1e-4f);

    float errors[2];
    for (int calibrated = 0; calibrated < 2; calibrated++) {
        RobotOptions o = at({40.0f, -50.0f, 0.0f});
        for (auto& sensor : o.drive.distanceSensors) {
            sensor.scale = 1.03;
            sensor.offset = 1.0;
        }
        if (calibrated) o.config.sensorCalibration.fill(fit);
        TestRobot r(o);
        auto [axis, x] = r.chassis.resetFromSensor(FRONT_L, 300);
        errors[calibrated] = std::fabs(x - 40.0f);
        CHECK(axis == CoordType::X);
    }
    fbtest::note(fbtest::format("RCL reset error: %.2f in uncalibrated, %.2f calibrated", errors[0], errors[1]));
    CHECK_GT(errors[0], 1.0f);
    CHECK_LT(errors[1], 0.2f);
}
