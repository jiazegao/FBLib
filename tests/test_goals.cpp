// What each motion says it aims for (Motion::goal()), which reports and the
// vexsim simulator read; and MCL's seed, which makes a filter repeat.

#include <cmath>
#include <vector>

#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;

namespace {

MotionContext context(PID& lateral, PID& angular) {
    return {lateral, angular, 12.0f, 76.6f};
}

}  // namespace

TEST(Goal_EveryMotionNamesItsTarget) {
    PID lateral(PIDGains{}), angular(PIDGains{});
    const MotionContext ctx = context(lateral, angular);

    // A distance is a point once the motion has started: along the heading it had
    MoveDistanceMotion drive(24.0f, {.targetTolerance = 0.5f, .earlyExitRange = 2.0f});
    drive.start({10.0f, 5.0f, HALF_PI}, ctx);
    MotionGoal g = drive.goal();
    CHECK(std::string(g.name) == "moveDistance");
    CHECK_NEAR(g.x, 10.0f, 1e-4f);
    CHECK_NEAR(g.y, 29.0f, 1e-4f);
    CHECK(std::isnan(g.theta) && !g.facing);
    CHECK_NEAR(g.tolerance, 2.0f, 1e-6f);  // it ends on getting this close
    MoveDistanceMotion back(24.0f, {.forwards = false});
    back.start({10.0f, 5.0f, HALF_PI}, ctx);
    CHECK_NEAR(back.goal().y, -19.0f, 1e-4f);

    g = MoveToPointMotion(-3.0f, 7.0f, {.targetTolerance = 1.5f}).goal();
    CHECK(std::string(g.name) == "moveToPoint");
    CHECK_NEAR(g.x, -3.0f, 1e-6f);
    CHECK_NEAR(g.y, 7.0f, 1e-6f);
    CHECK_NEAR(g.tolerance, 1.5f, 1e-6f);
    CHECK(std::isnan(g.headingTolerance));

    g = TurnToHeadingMotion(vexToStdRad(90.0f), {.targetTolerance = 3.0f}).goal();
    CHECK(std::string(g.name) == "turnToHeading");
    CHECK(std::isnan(g.x) && std::isnan(g.y) && !g.facing);
    CHECK_NEAR(g.theta, 0.0f, 1e-6f);  // VEX 90 is +X
    CHECK_NEAR(g.headingTolerance, 3.0f, 1e-6f);

    // Facing a point, 180 degrees clockwise of it: counter-clockwise is positive here
    g = TurnToPointMotion(23.5f, 47.0f, {.offset = 180.0f}).goal();
    CHECK(std::string(g.name) == "turnToPoint");
    CHECK(g.facing);
    CHECK_NEAR(g.x, 23.5f, 1e-6f);
    CHECK_NEAR(g.theta, -PI, 1e-5f);
    CHECK_NEAR(TurnToPointMotion(1.0f, 2.0f, {}).goal().theta, 0.0f, 1e-6f);

    g = SwingMotion(vexToStdRad(0.0f), SwingSide::Left, {}).goal();
    CHECK(std::string(g.name) == "swingToHeading");
    CHECK_NEAR(g.theta, HALF_PI, 1e-6f);

    // Like turning to a point, on one side
    g = SwingToPointMotion(23.5f, 47.0f, SwingSide::Right, {.targetTolerance = 1.0f, .earlyExitRange = 5.0f}).goal();
    CHECK(std::string(g.name) == "swingToPoint");
    CHECK(g.facing);
    CHECK_NEAR(g.y, 47.0f, 1e-6f);
    CHECK_NEAR(g.headingTolerance, 5.0f, 1e-6f);  // it ends on getting this close

    // An arc's end heading is known once it has started: a quarter turn to the left from +X
    ArcMotion arc(12.0f, 12.0f, 12.0f, {.targetTolerance = 0.75f});
    CHECK(std::isnan(arc.goal().theta));
    arc.start({0.0f, 0.0f, 0.0f}, ctx);
    g = arc.goal();
    CHECK(std::string(g.name) == "moveArc");
    CHECK_NEAR(g.x, 12.0f, 1e-6f);
    CHECK_NEAR(g.theta, HALF_PI, 1e-4f);
    CHECK_NEAR(g.tolerance, 0.75f, 1e-6f);
    ArcMotion backwards(12.0f, 12.0f, 12.0f, {.forwards = false});
    backwards.start({0.0f, 0.0f, PI}, ctx);
    CHECK_NEAR(backwards.goal().theta, -HALF_PI, 1e-4f);  // its back leads

    g = BoomerangMotion(30.0f, 30.0f, HALF_PI, {.targetTolerance = 2.0f, .headingTolerance = 4.0f}).goal();
    CHECK(std::string(g.name) == "moveBoomerang");
    CHECK_NEAR(g.theta, HALF_PI, 1e-6f);
    CHECK_NEAR(g.tolerance, 2.0f, 1e-6f);
    CHECK_NEAR(g.headingTolerance, 4.0f, 1e-6f);

    const std::vector<Pose> path = {{0.0f, 0.0f, 0.0f}, {10.0f, 0.0f, 0.0f}, {20.0f, 5.0f, 0.5f}};
    g = RamseteMotion(path, {}).goal();
    CHECK(std::string(g.name) == "moveRAMSETE");
    CHECK_NEAR(g.x, 20.0f, 1e-6f);
    CHECK_NEAR(g.y, 5.0f, 1e-6f);
    CHECK_NEAR(g.theta, 0.5f, 1e-6f);
    CHECK(std::isnan(RamseteMotion({}, {}).goal().x));
    CHECK_NEAR(RamseteMotion(path, {.forwards = false}).goal().theta, 0.5f - PI, 1e-6f);

    // A motion of your own says nothing until it overrides goal()
    struct Idle : Motion {
        MotionOutput update(const Pose&, float, const MotionContext&) override { return {}; }
    } idle;
    g = idle.goal();
    CHECK(std::string(g.name) == "motion");
    CHECK(std::isnan(g.x) && std::isnan(g.theta) && std::isnan(g.tolerance));
}

// MclTracking::Config::seed: the same seed gives the same particles, so the
// same estimate; another seed gives others. 0 (the default) takes a new seed
// each time.
TEST(Mcl_ASeedMakesTheFilterRepeat) {
    auto estimate = [](std::uint32_t seed) {
        RobotOptions o;
        o.config.mclConfig.seed = seed;
        o.config.mclConfig.resampleJitter = 2.0f;  // a wide cloud: its mean shows the draws
        TestRobot r(o);
        r.chassis.mcl().setPose({10.0f, 20.0f, 0.0f});
        return r.chassis.mcl().getEstimate().first;
    };
    const Pose a = estimate(7), again = estimate(7), other = estimate(8);
    CHECK_EQ(a.x, again.x);
    CHECK_EQ(a.y, again.y);
    CHECK(a.x != other.x || a.y != other.y);
    CHECK_NEAR(a.x, 10.0f, 0.5f);  // (the cloud is still centred where it was put)
    const Pose free1 = estimate(0), free2 = estimate(0);
    CHECK(free1.x != free2.x || free1.y != free2.y);
}
