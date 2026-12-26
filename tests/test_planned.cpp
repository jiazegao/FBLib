// The planned motions (Planned.hpp) and what plans them (Plan.hpp): the plans
// are vexsim's and keep to their limits, and on the simulated robot they are
// driven as planned, forwards and backwards, taken over at speed and handed
// over at speed, put right after a shove, and end as Chassis ends any motion.

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;

namespace {

constexpr double NONE = std::numeric_limits<double>::quiet_NaN();
constexpr float TRACK = 12.0f;
constexpr float MAX_SPEED = 76.6f;  // in/s

/// About the six-bar's drive, on six omni wheels
PlanLimits omni() {
    PlanLimits limits;
    limits.speed = 55.0;
    limits.wheelSpeed = 60.0;
    limits.maxAccel = 130.0;
    limits.maxLateralAccel = 13.0;
    limits.trackWidth = 11.5;
    limits.kS = 1.1;
    limits.kV = 0.14;
    limits.kA = 0.0275;
    limits.kT = 1.4;
    return limits;
}

/// ... with a pair of traction wheels in the middle
PlanLimits traction() {
    PlanLimits limits = omni();
    limits.maxLateralAccel = 70.0;
    return limits;
}

const std::vector<Pose> POINTS = {{30.0f, 0.0f, 0.0f}, {50.0f, 30.0f, 0.0f}, {80.0f, 30.0f, 0.0f}};

/// The simulated drive's model: DriveSpec's friction, top speed and time constant
DriveModel simulatedDrive() {
    DriveModel drive;
    drive.kS = 1.0f;
    drive.kV = 11.0f / MAX_SPEED;
    drive.kA = drive.kV * 0.10f;
    return drive;
}

/// The simulated robot, facing +X, with its drive's model and a limit in bends
RobotOptions planned(float maxLateralAccel = 70.0f) {
    RobotOptions options;
    options.start = {0.0f, 0.0f, 0.0f};
    options.config.driveModel = simulatedDrive();
    options.config.maxLateralAccel = maxLateralAccel;
    return options;
}

void describe(const std::string& what, const MotionResult& r) {
    fbtest::note(fbtest::format("%s: %s after %.0f ms, %.2f in / %.1f deg off, at %.1f in/s", what.c_str(),
                                toString(r.exit), r.durationMs, r.distanceError, r.headingError, r.exitSpeed));
}

/// A state of a plan as vexsim's Python has it
struct Expected {
    std::size_t at;
    PlanState state;
};

void checkPlan(const char* name, const MotionPlan& plan, std::size_t size, const std::vector<Expected>& expected) {
    CHECK_EQ(plan.size(), size);
    if (plan.size() != size) return;
    for (const Expected& e : expected) {
        const PlanState& p = plan[e.at];
        fbtest::note(fbtest::format("%s, state %d: %.3f s, (%.2f, %.2f) at %.2f in/s", name, static_cast<int>(e.at),
                                    p.t, p.x, p.y, p.v));
        CHECK_NEAR(p.t, e.state.t, 1e-3);
        CHECK_NEAR(p.s, e.state.s, 1e-3);
        CHECK_NEAR(p.x, e.state.x, 1e-3);
        CHECK_NEAR(p.y, e.state.y, 1e-3);
        CHECK_NEAR(p.heading, e.state.heading, 1e-4);
        CHECK_NEAR(p.v, e.state.v, 1e-3);
        CHECK_NEAR(p.omega, e.state.omega, 1e-4);
        CHECK_NEAR(p.a, e.state.a, 1e-2);
        CHECK_NEAR(p.alpha, e.state.alpha, 1e-3);
    }
}

/// The most of each thing a plan asks for
struct Most {
    double wheel{0.0}, accel{0.0}, lateral{0.0}, volts{0.0}, drop{0.0}, jerk{0.0};
};

Most mostOf(const MotionPlan& plan, const PlanLimits& limits) {
    Most most;
    for (std::size_t i = 0; i < plan.size(); i++) {
        const PlanState& p = plan[i];
        most.accel = std::max(most.accel, std::fabs(p.a));
        most.lateral = std::max(most.lateral, std::fabs(p.v * p.omega));
        if (i > 0 && plan[i].t - plan[i - 1].t > 1e-6) {
            most.jerk = std::max(most.jerk, std::fabs(p.a - plan[i - 1].a) / plan[1].t);
        }
        for (const double side : {-1.0, 1.0}) {
            const double v = p.v + side * p.omega * limits.trackWidth / 2.0;
            const double a = p.a + side * p.alpha * limits.trackWidth / 2.0;
            const double way = v < 0.0 ? -1.0 : 1.0;
            most.wheel = std::max(most.wheel, std::fabs(v));
            most.drop = std::max(most.drop, limits.kS + way * limits.kA * a);
            most.volts = std::max(most.volts, limits.kS + limits.kV * std::fabs(v) + way * limits.kA * a +
                                                  limits.kT * std::fabs(scrubShare(p.omega)));
        }
    }
    return most;
}

MotionContext contextOf(PID& lateral, PID& angular) {
    MotionContext ctx{lateral, angular, TRACK, MAX_SPEED};
    ctx.maxLateralAccel = 70.0f;
    ctx.drive = simulatedDrive();
    ctx.leftSpeed = 0.0f;
    ctx.rightSpeed = 0.0f;
    return ctx;
}

/// How far a place is from a plan's way (inches)
double offThePlan(const MotionPlan& plan, double x, double y) {
    double best = 1e9;
    for (const PlanState& p : plan) best = std::min(best, std::hypot(p.x - x, p.y - y));
    return best;
}

/// The plan a motion makes from `start` at rest, with the simulated robot's context
MotionPlan planOf(PlannedMotion& motion, const Pose& start) {
    PID lateral(PIDGains{}), angular(PIDGains{});
    motion.start(start, contextOf(lateral, angular));
    return motion.plan();
}

}  // namespace

// ============================================================================
// The plan
// ============================================================================

// The numbers are vexsim's (vexsim/algorithms/control/trajectory.py, plan_arc()
// and plan_path()): the plan its autonomous maker draws is the one that's driven.
TEST(Plan_IsTheOneVexsimDraws) {
    checkPlan("arc", planArc(1, 2, 0.5, 18, -M_PI / 2, true, omni()), 209,
              {{26, {0.2600, 2.2779, 3.0628, 2.9626, 0.37345, 15.2971, -0.84984, 0.000, 0.0000}},
               {139, {1.3900, 19.5636, 19.5971, 1.1916, -0.58686, 15.2971, -0.84984, 0.000, 0.0000}},
               {208, {2.0705, 28.2743, 25.4261, -5.1668, -1.07080, 0.0000, 0.0000, 0.000, 0.0000}}});
    checkPlan("path", planThrough(-40, -20, 0.3, POINTS, true, NONE, false, traction()), 389,
              {{48, {0.4800, 10.3433, -30.0478, -17.1857, 0.25592, 42.5635, -0.12799, 65.134, 0.1706}},
               {259, {2.5900, 105.2081, 46.6923, 26.6605, 1.00290, 27.9987, -1.95723, -20.692, -8.9180}},
               {388, {3.8769, 140.4759, 80.0000, 30.0000, 0.00000, 0.0000, 0.00000, 0.000, 0.0000}}});
    checkPlan("backwards", planThrough(100, 40, 0.3, POINTS, false, 1.0, false, omni()), 684,
              {{85, {0.8500, 25.8917, 76.6029, 29.0341, 0.52642, -50.8805, 0.22245, -21.575, -0.3863}},
               {456, {4.5600, 121.2389, 50.6913, 30.3886, -2.65478, -14.5017, -0.89729, -36.607, 1.9806}},
               {683, {6.8246, 155.3892, 80.0000, 30.0000, -5.28319, 0.0000, 0.0000, 0.000, 0.0000}}});
    PlanLimits chained = traction();
    chained.startSpeed = 20.0;
    chained.endSpeed = 30.0;
    checkPlan("smooth", planThrough(-40, -20, 0.3, POINTS, true, NONE, true, chained), 337,
              {{42, {0.4200, 14.9495, -25.3673, -17.0289, 0.12898, 47.3239, -0.29356, 32.249, 1.1395}},
               {224, {2.2400, 100.5838, 42.5649, 22.7419, 0.99252, 38.0764, -0.98746, -32.636, -4.2204}},
               {336, {3.3517, 141.4263, 80.0000, 30.0000, 0.00000, 30.0000, 0.77355, 0.000, 3.2552}}});
}

// The regulator's gains are those of vexsim's exported motions (ltvGains()),
// for a robot that turns about a point 4 in ahead of its tracking centre
TEST(Plan_TheGainsAreVexsims) {
    const MotionPlan arc = planArc(1, 2, 0.5, 18, -M_PI / 2, true, omni());
    const std::vector<PlanGain> gains = planGains(arc, 4.0, 9.1);
    REQUIRE(gains.size() == 209);
    const PlanGain& u = gains[139];
    CHECK_NEAR(u.vx, 7.37487, 1e-4);
    CHECK_NEAR(u.vy, 16.75388, 1e-4);
    CHECK_NEAR(u.vh, 2.90706, 1e-4);
    CHECK_NEAR(u.wx, 1.18404, 1e-4);
    CHECK_NEAR(u.wy, 5.96230, 1e-4);
    CHECK_NEAR(u.wh, 4.79270, 1e-4);
    CHECK_NEAR(u.v, -0.72819, 1e-4);
    CHECK_NEAR(u.w, -0.37925, 1e-4);
}

TEST(Plan_KeepsToItsLimits) {
    PlanLimits chained = traction();
    chained.startSpeed = 30.0;
    chained.endSpeed = 25.0;
    struct Case {
        const char* name;
        PlanLimits limits;
        MotionPlan plan;
    };
    for (const Case& c : {Case{"arc", omni(), planArc(0, 0, 0, 18, 1.5, true, omni())},
                          Case{"tight arc back", traction(), planArc(0, 0, 0, 8, -3.0, false, traction())},
                          Case{"path", omni(), planThrough(0, 0, 0, POINTS, true, NONE, false, omni())},
                          Case{"path back", traction(), planThrough(0, 0, 3, POINTS, false, 2.0, false, traction())},
                          Case{"smooth", chained, planThrough(0, 0, 0, POINTS, true, NONE, true, chained)},
                          Case{"line", omni(), planStraight(0, 0, 0, 60, true, omni())}}) {
        const Most most = mostOf(c.plan, c.limits);
        fbtest::note(fbtest::format("%s: %.2f s; at most %.1f in/s a side, %.0f in/s2, %.1f sideways, %.2f V, %.2f over "
                                    "the back EMF", c.name, c.plan.back().t, most.wheel, most.accel, most.lateral,
                                    most.volts, most.drop));
        // (between two of its places a plan's bend and speed are straight lines: a little over)
        CHECK_LT(most.wheel, c.limits.wheelSpeed + 0.1);
        CHECK_LT(most.accel, c.limits.maxAccel + 0.1);
        CHECK_LT(most.lateral, c.limits.maxLateralAccel * 1.01);
        CHECK_LT(most.volts, c.limits.maxVolts + 0.01);
        CHECK_LT(most.drop, c.limits.maxDrop + 0.01);
    }
}

// A limit on the jerk: the line takes longer by about the time the acceleration
// takes to build up, and starts and ends where and as fast as without one
TEST(Plan_AJerkLimitMakesAnSCurve) {
    PlanLimits limits = omni();
    const MotionPlan quick = planStraight(1, 2, 0.5, 48, true, limits);
    limits.maxJerk = 1200.0;
    const MotionPlan gentle = planStraight(1, 2, 0.5, 48, true, limits);
    Most most = mostOf(gentle, limits);
    fbtest::note(fbtest::format("48 in: %.2f s at %.0f in/s3, %.2f s without a limit (%.0f)", gentle.back().t, most.jerk,
                                quick.back().t, mostOf(quick, limits).jerk));
    CHECK_LT(most.jerk, 1200.0 * 1.01);
    CHECK_GT(mostOf(quick, limits).jerk, 5000.0);
    CHECK_LT(most.volts, limits.maxVolts + 0.01);
    CHECK_LT(most.accel, limits.maxAccel + 0.1);
    CHECK_NEAR(gentle.back().t, quick.back().t + 130.0 / 1200.0, 0.02);
    CHECK_NEAR(gentle.back().x, 1.0 + 48.0 * std::cos(0.5), 1e-6);
    CHECK_NEAR(gentle.back().v, 0.0, 1e-9);

    limits.startSpeed = 30.0;  // taken over at speed, backwards, and handed over
    limits.endSpeed = 20.0;
    const MotionPlan chained = planStraight(0, 0, 0, -40, false, limits);
    most = mostOf(chained, limits);
    CHECK_LT(most.jerk, 1200.0 * 1.01);
    CHECK_NEAR(chained.front().v, -30.0, 1e-6);
    CHECK_NEAR(chained.back().v, -20.0, 1e-6);
    CHECK_NEAR(chained.back().x, -40.0, 1e-6);
    for (std::size_t i = 1; i < chained.size(); i++) {  // where it is goes with how fast it is
        const double went = chained[i - 1].x - chained[i].x;
        const double speeds = -(chained[i].v + chained[i - 1].v) / 2.0 * (chained[i].t - chained[i - 1].t);
        CHECK_NEAR(went, speeds, 0.002);
    }

    limits.endSpeed = 0.0;  // no room to be gentle in: it stops as it can
    CHECK_NEAR(planStraight(0, 0, 0, 4, true, limits).back().x, 4.0, 1e-6);
}

// Points that are as good as where the robot is, and a voltage that can't move it
TEST(Plan_NowhereToGoAndNothingToGoWith) {
    const MotionPlan there = planThrough(5, 5, 1, {{5.2f, 5.1f, 0.0f}}, true, NONE, false, omni());
    REQUIRE(there.size() == 1);
    CHECK_NEAR(there[0].x, 5.2, 1e-6);  // (it's still the point it settles on)
    CHECK_NEAR(there[0].heading, 1.0, 1e-9);
    CHECK_EQ(planThrough(5, 5, 1, {}, true, NONE, false, omni()).size(), 1u);
    CHECK_EQ(planArc(5, 5, 1, 0, 1.5, true, omni()).size(), 1u);  // a turn on the spot
    PlanLimits weak = omni();
    weak.maxVolts = 2.5;  // under kS + kT
    CHECK(planThrough(0, 0, 0, POINTS, true, NONE, false, weak).empty());
}

// ============================================================================
// On the simulated robot
// ============================================================================

// Every shape, both ways: at rest on its target, facing the way it ends, a
// little after its plan does, and all the way within half an inch of the plan
TEST(Planned_ArrivesAsPlanned) {
    struct Case {
        const char* name;
        std::unique_ptr<PlannedMotion> motion;
        float x, y, theta;
    };
    const PlanParams back{.forwards = false};
    std::vector<Case> cases;
    cases.push_back({"path", PlannedMotion::through({{24, 0, 0}, {40, 24, 0}}, {}, {}), 40, 24, std::atan2(24.0f, 16.0f)});
    cases.push_back({"path to a heading", PlannedMotion::through({{24, 12, 0}, {48, 0, 0}}, {.endHeading = 180.0f}, {}),
                     48, 0, -HALF_PI});
    cases.push_back({"smooth path", PlannedMotion::through({{24, 0, 0}, {40, 24, 0}, {70, 24, 0}}, {.smooth = true}, {}),
                     70, 24, 0});
    cases.push_back({"path back", PlannedMotion::through({{-24, 12, 0}, {-48, 0, 0}}, {.endHeading = 90.0f}, back), -48, 0, 0});
    cases.push_back({"arc right", PlannedMotion::arc(18, 90, {}), 18, -18, -HALF_PI});
    cases.push_back({"arc left, back", PlannedMotion::arc(24, -60, back), -24 * std::sin(PI / 3), -12, PI / 3});
    cases.push_back({"ahead", PlannedMotion::straight(36, {}), 36, 0, 0});
    cases.push_back({"back", PlannedMotion::straight(-30, {}), -30, 0, 0});
    cases.push_back({"back, the other way to say it", PlannedMotion::straight(30, back), -30, 0, 0});
    cases.push_back({"gently ahead", PlannedMotion::straight(36, {.maxJerk = 800.0f}), 36, 0, 0});
    for (Case& c : cases) {
        const MotionPlan plan = planOf(*c.motion, {0.0f, 0.0f, 0.0f});
        TestRobot r(planned());
        double worst = 0.0;
        r.chassis.runMotion(std::move(c.motion), 6000, true);
        while (!r.chassis.isSettled()) {
            const Pose p = r.world.pose();
            worst = std::max(worst, offThePlan(plan, p.x, p.y));
            pros::delay(10);
        }
        const MotionResult result = r.chassis.lastResult();
        describe(c.name, result);
        fbtest::note(fbtest::format("   planned %.0f ms; %.2f in off its way at most", plan.back().t * 1000.0, worst));
        CHECK(result.exit == MotionExit::Settled);
        CHECK_LT(result.durationMs, plan.back().t * 1000.0 + 300.0);
        CHECK_LT(worst, 0.6);
        pros::delay(300);
        CHECK_LT(r.trueDistanceTo(c.x, c.y), 0.4f);
        CHECK_LT(std::fabs(radToDeg(angleDiffRad(r.world.pose().theta, c.theta))), 3.0f);
    }
}

// Without a model of the drive: the top speed is all it goes by. It arrives, a little later.
TEST(Planned_WithoutADriveModel) {
    RobotOptions options = planned(0.0f);  // nor a limit in bends: 20
    options.config.driveModel = {};
    TestRobot r(options);
    const MotionResult path = r.chassis.movePlanned({{24, 0, 0}, {40, 24, 0}}, 6000);
    describe("path", path);
    CHECK(path.exit == MotionExit::Settled);
    pros::delay(300);
    CHECK_LT(r.trueDistanceTo(40.0f, 24.0f), 1.1f);
    const MotionResult back = r.chassis.movePlannedDistance(-24, 4000);
    describe("back", back);
    CHECK(back.exit == MotionExit::Settled);
}

// RAMSETE's law in place of the regulator, asked for or by one of its gains
TEST(Planned_HeldToItsPlanByRamsete) {
    for (const PlanParams& params : {PlanParams{.ltv = false}, PlanParams{.bBar = 3.0f}}) {
        TestRobot r(planned());
        const MotionResult result = r.chassis.movePlanned({{24, 0, 0}, {40, 24, 0}}, 6000, params);
        describe("RAMSETE", result);
        CHECK(result.exit == MotionExit::Settled);
        pros::delay(300);
        CHECK_LT(r.trueDistanceTo(40.0f, 24.0f), 0.8f);
    }
}

// An exit at speed, and the next motion goes on at the speed the wheels have
TEST(Planned_HandsOverAtSpeed) {
    auto drive = [](float endVelocity) {
        TestRobot r(planned());
        const MotionResult first = r.chassis.movePlanned({{30, 0, 0}}, 4000, {.endVelocity = endVelocity});
        describe("first", first);
        CHECK(first.exit == (endVelocity > 0.0f ? MotionExit::Passed : MotionExit::Settled));
        // (which of a tick's tasks runs first isn't the same each time here, so its odometry may
        // be a tick old, and the wheels a few in/s off for it)
        CHECK_NEAR(r.world.speed(), endVelocity, 12.0);
        CHECK_LT(first.distanceError, 1.2f);
        float slowest = 1e9f;
        r.chassis.movePlannedArc(24, 90, 4000, {}, true);
        const float began = static_cast<float>(pros::millis());
        while (!r.chassis.isSettled()) {
            if (pros::millis() - began < 200) slowest = std::min(slowest, static_cast<float>(r.world.speed()));
            pros::delay(10);
        }
        const MotionResult second = r.chassis.lastResult();
        describe("second", second);
        fbtest::note(fbtest::format("   %.1f in/s at the slowest between them", slowest));
        CHECK(second.exit == MotionExit::Settled);
        if (endVelocity > 0.0f) CHECK_GT(slowest, endVelocity - 14.0f);
        pros::delay(300);
        CHECK_LT(r.trueDistanceTo(54.0f, -24.0f), 1.2f);
        return first.durationMs + second.durationMs;
    };
    const float chained = drive(35.0f), stopping = drive(0.0f);
    fbtest::note(fbtest::format("chained %.0f ms, with a stop between them %.0f", chained, stopping));
    CHECK_LT(chained, stopping - 200.0f);
}

TEST(Planned_EndsEarlyOrWithItsPlanWhenAsked) {
    TestRobot r(planned());
    const MotionResult early = r.chassis.movePlanned({{36, 0, 0}}, 4000, {.earlyExitRange = 6.0f});
    describe("within 6 in", early);
    CHECK(early.exit == MotionExit::EarlyExit);
    CHECK_LT(early.distanceError, 6.0f);
    CHECK_GT(early.distanceError, 4.5f);

    // A path that comes by its end before it's there doesn't end then
    TestRobot loop(planned());
    const std::vector<Pose> round = {{30, 0, 0}, {40, 20, 0}, {20, 30, 0}, {12, 4, 0}};
    const MotionResult by = loop.chassis.movePlanned(round, 8000, {.earlyExitRange = 6.0f});
    describe("round a loop", by);
    CHECK(by.exit == MotionExit::EarlyExit);
    CHECK_GT(by.durationMs, 1500.0f);

    TestRobot q(planned());
    const MotionResult plan = q.chassis.movePlannedDistance(24, 4000, {.settle = false});
    describe("no settling", plan);
    CHECK(plan.exit == MotionExit::Passed);
    CHECK_LT(plan.distanceError, 1.0f);
}

// The estimate jumps, as when the robot is shoved or a localization fix moves
// it: on the way it comes back to its plan, and near the end it's put right by
// turning to the target, driving there and turning back
TEST(Planned_AShoveIsPutRight) {
    for (const float before : {30.0f, 12.0f, 3.0f}) {
        for (const float off : {2.0f, -4.0f}) {
            TestRobot r(planned());
            r.chassis.movePlannedDistance(48, 8000, {}, true);
            bool moved = false;
            while (!r.chassis.isSettled()) {
                const Pose p = r.chassis.getPose();
                if (!moved && p.x >= 48.0f - before) {
                    r.chassis.setPosition(p.x - 1.0f, p.y + off);
                    moved = true;
                }
                pros::delay(10);
            }
            const MotionResult result = r.chassis.lastResult();
            describe(fbtest::format("%.0f in aside, %.0f in before its end", off, before), result);
            CHECK(result.exit == MotionExit::Settled);
            CHECK_LT(result.distanceError, 1.0f);
            CHECK_LT(result.headingError, 3.0f);
            CHECK_LT(result.durationMs, 4000.0f);
        }
    }
}

// A timeout doesn't cut it off on its way to a target beside it, facing that
// way: it goes only with the time to be back, and turns back while there is time
TEST(Planned_ATimeoutFindsItFacingTheRightWay) {
    float shortest = 1e9f;
    for (float timeout = 1700.0f; timeout <= 3500.0f; timeout += 150.0f) {
        TestRobot r(planned());
        r.chassis.movePlannedDistance(36, timeout, {}, true);
        bool moved = false;
        while (!r.chassis.isSettled()) {
            const Pose p = r.chassis.getPose();
            if (!moved && p.x >= 33.0f) {
                r.chassis.setPosition(p.x, p.y + 5.0f);
                moved = true;
            }
            pros::delay(10);
        }
        const MotionResult result = r.chassis.lastResult();
        describe(fbtest::format("%.0f ms for it", timeout), result);
        CHECK_LT(result.headingError, 8.0f);
        if (result.exit == MotionExit::Settled) shortest = std::min(shortest, timeout);
    }
    CHECK_LT(shortest, 3500.0f);  // (and with time enough, it gets there)
}

// Held for good, it stalls: against a wall on its way, and at its target
TEST(Planned_ARobotThatIsHeldStalls) {
    RobotOptions options = planned();
    options.drive.staticVolts = 13.0;  // it can't move
    TestRobot r(options);
    const MotionResult path = r.chassis.movePlanned({{40, 20, 0}}, 0);
    describe("held at its start", path);
    CHECK(path.exit == MotionExit::Stalled);
    CHECK_NEAR(path.durationMs, 1000.0f, 150.0f);
    const MotionResult close = r.chassis.settleAt(1.0f, 0.0f, 0);  // near its target it gives up sooner
    describe("held beside its target", close);
    CHECK(close.exit == MotionExit::Stopped);
    CHECK_LT(close.durationMs, 1100.0f);

    RobotOptions walled = planned();
    walled.drive.walls = true;
    walled.start = {50.0f, 0.0f, 0.0f};
    TestRobot w(walled);
    const MotionResult wall = w.chassis.movePlannedDistance(30, 0);  // the wall is 12.7 in ahead of its front
    describe("at a wall", wall);
    CHECK(wall.exit == MotionExit::Stalled);
}

// Met at an angle, a wall lets the robot swing to and fro against it. That
// isn't being carried off, however often: it gives up.
TEST(Planned_GivesUpOnATargetInAWall) {
    for (float x : {0.0f, 5.0f, -12.0f}) {
        for (float y : {65.0f, 66.0f, 67.0f, 70.0f}) {
            RobotOptions options;  // (with no drive model)
            options.drive.walls = true;
            options.start = {0.0f, 20.0f, HALF_PI};
            TestRobot r(options);
            r.chassis.movePlanned({{x, y}}, 0, {}, {}, true);  // no timeout
            for (int i = 0; i < 2500 && !r.chassis.isSettled(); i++) pros::delay(10);
            const bool over = r.chassis.isSettled();
            CHECK(over);
            if (!over) r.chassis.cancelMotion();
        }
    }
}

// What can't be driven to ends at once, with nothing on the motors
TEST(Planned_ATargetThatIsNoNumberEndsAtOnce) {
    constexpr float N = std::numeric_limits<float>::quiet_NaN(), I = std::numeric_limits<float>::infinity();
    TestRobot r(planned());
    Chassis& c = r.chassis;
    for (const MotionResult& result :
         {c.movePlannedDistance(N), c.movePlannedDistance(I), c.movePlannedArc(N, 90.0f), c.movePlannedArc(18.0f, I),
          c.movePlanned({{N, 20.0f}}), c.settleAt(N, 2.0f), c.movePlannedDistance(1e6f), c.movePlannedArc(1e6f, 90.0f),
          c.moveToPoint(N, 20.0f), c.moveArc(20.0f, 20.0f, N), c.moveBoomerang(N, 20.0f, 0.0f)}) {
        CHECK(result.exit == MotionExit::Stalled);
        CHECK_LT(result.durationMs, 100.0f);
    }
    CHECK(c.moveThrough({{N, 20.0f}}).durationMs < 200.0f);  // (a path without that point: nowhere to go)
    CHECK(c.movePurePursuit({{N, 20.0f}}).durationMs < 200.0f);
    CHECK_LT(r.trueDistanceTo(0.0f, 0.0f), 0.1f);
}

// A limit of its own is the motion's, and a negative one none at all
TEST(Planned_ANegativeLimitIsNone) {
    auto takes = [](float own) {
        TestRobot r(planned(13.0f));
        const MotionResult result = r.chassis.movePlannedArc(18.0f, 90.0f, 0, {.maxLateralAccel = own});
        CHECK(result.exit == MotionExit::Settled);
        return result.durationMs;
    };
    const float robots = takes(0.0f), own = takes(40.0f), none = takes(-1.0f);
    fbtest::note(fbtest::format("%.0f ms at the robot's 13, %.0f at 40, %.0f with none", robots, own, none));
    CHECK_LT(own, robots - 200.0f);
    CHECK_LT(none, own + 20.0f);
}

// A drive model in other units, or for another robot, doesn't send it off
TEST(Planned_AWildDriveModelIsReinedIn) {
    for (float wrong : {0.2f, 2.0f, 10.0f}) {
        RobotOptions options = planned();
        options.config.driveModel.kV *= wrong;
        TestRobot r(options);
        const MotionResult result = r.chassis.movePlanned({{24.0f, 6.0f}, {36.0f, 30.0f}}, 8000);
        fbtest::note(fbtest::format("kV x%.1f: %s after %.0f ms", wrong, toString(result.exit), result.durationMs));
        CHECK(result.exit == MotionExit::Settled);
        CHECK_LT(r.trueDistanceTo(36.0f, 30.0f), 1.5f);
    }
}

// The plan waits for a robot that falls behind it, and goes on with it: held for
// 0.6 s, the robot doesn't cut across to where it should have been, and the wait
// isn't taken for a stall
TEST(Planned_ThePlanWaitsForTheRobot) {
    PID lateral(PIDGains{}), angular(PIDGains{});
    MotionContext ctx = contextOf(lateral, angular);
    const std::unique_ptr<PlannedMotion> motion = PlannedMotion::straight(60, {});
    motion->start({0.0f, 0.0f, 0.0f}, ctx);
    MotionOutput out;
    for (int i = 0; i < 60; i++) out = motion->update({0.0f, 0.0f, 0.0f}, 0.01f, ctx);
    fbtest::note(fbtest::format("held for 0.6 s: the plan is %.2f in ahead, %.1f in to go", out.planX, out.remaining));
    CHECK_GT(out.planX, 2.0f);
    CHECK_LT(out.planX, 6.0f);
    CHECK_NEAR(out.remaining, 60.0f, 0.01f);
    CHECK(out.proximity == Proximity::Far);

    PlanParams stubborn;  // without that, it's gone
    stubborn.timeScaling = false;
    const std::unique_ptr<PlannedMotion> gone = PlannedMotion::straight(60, stubborn);
    gone->start({0.0f, 0.0f, 0.0f}, ctx);
    for (int i = 0; i < 60; i++) out = gone->update({0.0f, 0.0f, 0.0f}, 0.01f, ctx);
    CHECK_GT(out.planX, 12.0f);
}

// A crawl isn't a stall, and its last inch no "Stopped"
TEST(Planned_ASlowOneIsntCutShort) {
    TestRobot r(planned());
    const MotionResult result = r.chassis.movePlannedDistance(6, 0, {.maxVelocity = 3.0f, .maxAccel = 6.0f});
    describe("6 in at 3 in/s", result);
    CHECK(result.exit == MotionExit::Settled);
    CHECK_GT(result.durationMs, 2300.0f);
    CHECK_LT(result.distanceError, 0.3f);
}

TEST(Planned_SettlesAtAPoint) {
    struct Case {
        float x, y, heading;
    };
    for (const Case& c : {Case{3.0f, 0.0f, 0.0f}, Case{-2.0f, 0.0f, 0.0f}, Case{0.0f, 3.0f, 0.0f}, Case{-3.0f, -2.0f, 0.0f}}) {
        for (const bool faces : {false, true}) {
            TestRobot r(planned());
            SettleParams params;
            if (faces) params.heading = 90.0f;  // the way it starts
            const MotionResult result = r.chassis.settleAt(c.x, c.y, 4000, params);
            describe(fbtest::format("(%.0f, %.0f)%s", c.x, c.y, faces ? ", facing as before" : ""), result);
            CHECK(result.exit == MotionExit::Settled);
            pros::delay(300);
            CHECK_LT(r.trueDistanceTo(c.x, c.y), 0.6f);
            CHECK_EQ(std::isnan(result.headingError), !faces);
            if (faces) CHECK_LT(r.trueHeadingErrorDeg(90.0f), 3.5f);
        }
    }
    TestRobot r(planned());  // there already
    CHECK_LT(r.chassis.settleAt(0.0f, 0.1f, 4000).durationMs, 200.0f);
}

// A preview's ideal drive follows the plan itself, at the speeds it has, and
// takes as long; and the robot's own estimate of its slide is left alone
TEST(Planned_APreviewDrivesThePlan) {
    TestRobot r(planned(20.0f));
    const std::vector<Pose> points = {{24, 0, 0}, {40, 24, 0}};
    r.chassis.setDryRun(true);
    r.chassis.resetDryRunPath();
    const MotionResult result = r.chassis.movePlanned(points, 0);
    const Pose end = r.chassis.getPose();
    const std::vector<Pose> driven = r.chassis.dryRunPath();
    r.chassis.setDryRun(false);
    describe("preview", result);
    CHECK(result.exit == MotionExit::Settled);
    CHECK_LT(distance(end.x, end.y, 40.0f, 24.0f), 0.3f);
    CHECK_LT(std::fabs(r.world.pose().x), 0.01f);  // the robot itself stays

    PID lateral(PIDGains{}), angular(PIDGains{});
    MotionContext ctx = contextOf(lateral, angular);
    ctx.maxLateralAccel = 20.0f;
    const std::unique_ptr<PlannedMotion> motion = PlannedMotion::through(points, {}, {});
    motion->start({0.0f, 0.0f, 0.0f}, ctx);
    double worst = 0.0;
    for (const Pose& p : driven) worst = std::max(worst, offThePlan(motion->plan(), p.x, p.y));
    fbtest::note(fbtest::format("planned %.0f ms; %.2f in off its way at most", motion->plan().back().t * 1000.0, worst));
    CHECK_LT(worst, 0.35);
    CHECK_NEAR(result.durationMs, motion->plan().back().t * 1000.0, 120.0);
}

// A voltage that leaves nothing to drive with: it says so at once
TEST(Planned_NothingToDriveWith) {
    TestRobot r(planned());
    const MotionResult result = r.chassis.movePlanned({{24, 0, 0}}, 0, {.maxVolts = 0.8f});
    describe("0.8 V", result);
    CHECK(result.exit == MotionExit::Stalled);
    CHECK(!result.reached());
    CHECK_LT(result.durationMs, 20.0f);
}

// On omni wheels a robot turns about a point ahead of its tracking centre in a
// hard bend. The motions measure how far ahead, keep it for those after, and end
// nearer their line for it.
TEST(Planned_LearnsHowTheRobotSlides) {
    constexpr double AHEAD = 1.5;  // inches
    SlideEstimate slides;
    PID lateral(PIDGains{}), angular(PIDGains{});
    MotionContext ctx = contextOf(lateral, angular);
    ctx.maxLateralAccel = 13.0f;
    ctx.preview = true;  // (a command is a speed, for the ideal but sliding drive below)
    ctx.slides = &slides;
    double beside[2] = {};
    for (double& worst : beside) {
        const std::unique_ptr<PlannedMotion> motion = PlannedMotion::arc(18, 90, {});
        Pose pose{0.0f, 0.0f, 0.0f};
        motion->start(pose, ctx);
        for (int i = 0; i < 500; i++) {
            const MotionOutput out = motion->update(pose, 0.01f, ctx);
            const double left = out.left * MAX_SPEED / 127.0, right = out.right * MAX_SPEED / 127.0;
            const double v = (left + right) / 2.0, w = (right - left) / TRACK;
            const double aside = -AHEAD * w;
            const double mid = pose.theta + w * 0.005;
            pose.x += static_cast<float>((v * std::cos(mid) - aside * std::sin(mid)) * 0.01);
            pose.y += static_cast<float>((v * std::sin(mid) + aside * std::cos(mid)) * 0.01);
            pose.theta = wrapRad(pose.theta + static_cast<float>(w * 0.01));
            ctx.leftSpeed = static_cast<float>(left);
            ctx.rightSpeed = static_cast<float>(right);
            ctx.speed = static_cast<float>(std::hypot(v, aside));
            if (!std::isnan(out.planX)) worst = std::max(worst, offThePlan(motion->plan(), pose.x, pose.y));
        }
    }
    fbtest::note(fbtest::format("it turns about a point %.1f in ahead, measured %.2f; %.2f in beside the first arc, %.2f "
                                "beside the second", AHEAD, slides.pivot, beside[0], beside[1]));
    CHECK_NEAR(slides.pivot, AHEAD, 0.1);
    CHECK_LT(beside[1], 0.6 * beside[0]);
}

TEST(Planned_SaysWhatItAimsFor) {
    PID lateral(PIDGains{}), angular(PIDGains{});
    const MotionContext ctx = contextOf(lateral, angular);
    const Pose start{10.0f, 5.0f, HALF_PI};

    auto path = PlannedMotion::through({{10, 30, 0}, {30, 50, 0}}, {.endHeading = 90.0f}, {.targetTolerance = 0.75f});
    CHECK(std::string(path->goal().name) == "movePlanned");
    CHECK_NEAR(path->goal().y, 50.0f, 1e-6f);  // (before it starts, too)
    path->start(start, ctx);
    MotionGoal g = path->goal();
    CHECK_NEAR(g.x, 30.0f, 1e-4f);
    CHECK_NEAR(g.theta, 0.0f, 1e-4f);
    CHECK_NEAR(g.tolerance, 0.75f, 1e-6f);
    CHECK_NEAR(g.headingTolerance, 3.0f, 1e-6f);

    auto arc = PlannedMotion::arc(18, 90, {.earlyExitRange = 3.0f});
    arc->start(start, ctx);
    g = arc->goal();
    CHECK(std::string(g.name) == "movePlannedArc");
    CHECK_NEAR(g.x, 28.0f, 1e-3f);  // clockwise from +Y: to the right
    CHECK_NEAR(g.y, 23.0f, 1e-3f);
    CHECK_NEAR(g.theta, 0.0f, 1e-4f);
    CHECK_NEAR(g.tolerance, 3.0f, 1e-6f);  // it ends on getting this close

    auto line = PlannedMotion::straight(-24, {});
    line->start(start, ctx);
    g = line->goal();
    CHECK(std::string(g.name) == "movePlannedDistance");
    CHECK_NEAR(g.x, 10.0f, 1e-4f);
    CHECK_NEAR(g.y, -19.0f, 1e-4f);
    CHECK_NEAR(g.theta, HALF_PI, 1e-4f);

    auto point = PlannedMotion::settle(12, 6, {});
    point->start(start, ctx);
    g = point->goal();
    CHECK(std::string(g.name) == "settleAt");
    CHECK_NEAR(g.x, 12.0f, 1e-6f);
    CHECK(std::isnan(g.theta) && std::isnan(g.headingTolerance));
    CHECK_NEAR(g.tolerance, 0.5f, 1e-6f);
    auto facing = PlannedMotion::settle(12, 6, {.heading = 180.0f});
    facing->start(start, ctx);
    CHECK_NEAR(facing->goal().theta, -HALF_PI, 1e-4f);
    CHECK_NEAR(facing->goal().headingTolerance, 3.0f, 1e-6f);
}
