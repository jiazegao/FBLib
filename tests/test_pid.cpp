// PID controller: integral zone and limit, sign-flip reset, reset() between
// motions, derivative smoothing; and on the simulated robot, an integral
// zone pushing a turn the last few degrees against friction.

#include <cmath>

#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;

namespace {
constexpr float DT = 0.01f;
}

TEST(Pid_Proportional) {
    PID pid(2.0f, 0.0f, 0.0f);
    CHECK_NEAR(pid.update(3.0f, DT), 6.0f, 1e-6);
    CHECK_NEAR(pid.update(-1.5f, DT), -3.0f, 1e-6);
}

TEST(Pid_NoDerivativeKickAfterReset) {
    PID pid(0.0f, 0.0f, 1.0f, {.derivativeFilter = 1.0f});
    CHECK_NEAR(pid.update(50.0f, DT), 0.0f, 1e-6);  // first sample: nothing to difference
    CHECK_NEAR(pid.update(49.0f, DT), -100.0f, 1e-3);
    pid.reset();
    CHECK_NEAR(pid.update(-20.0f, DT), 0.0f, 1e-6);
}

TEST(Pid_DerivativeSmoothing) {
    PID raw(0.0f, 0.0f, 1.0f, {.derivativeFilter = 1.0f});
    PID smooth(0.0f, 0.0f, 1.0f);  // default 0.1
    raw.update(0.0f, DT);
    smooth.update(0.0f, DT);
    CHECK_NEAR(raw.update(1.0f, DT), 100.0f, 1e-3);
    CHECK_NEAR(smooth.update(1.0f, DT), 10.0f, 1e-3);  // 10% of the new sample
    CHECK_NEAR(smooth.update(1.0f, DT), 9.0f, 1e-3);   // decays by 90% per tick
    CHECK_EQ(PIDOptions{}.derivativeFilter, 0.1f);     // unchanged default
    // Out-of-range weights mean no smoothing rather than a frozen derivative
    PID zero(0.0f, 0.0f, 1.0f, {.derivativeFilter = 0.0f});
    zero.update(0.0f, DT);
    CHECK_NEAR(zero.update(1.0f, DT), 100.0f, 1e-3);
}

TEST(Pid_IntegralZone) {
    PID pid(0.0f, 1.0f, 0.0f, {.integralZone = 5.0f});
    for (int i = 0; i < 100; i++) pid.update(20.0f, DT);  // outside the zone: nothing builds
    CHECK_NEAR(pid.update(20.0f, DT), 0.0f, 1e-6);
    float out = 0.0f;
    for (int i = 0; i < 100; i++) out = pid.update(2.0f, DT);  // inside: builds
    CHECK_NEAR(out, 2.0f, 1e-3);                               // 1 s x 2
    CHECK_NEAR(pid.update(6.0f, DT), 0.0f, 1e-6);              // leaving the zone clears it
}

TEST(Pid_IntegralLimit) {
    PID pid(0.0f, 1.0f, 0.0f, {.integralLimit = 0.5f});
    float out = 0.0f;
    for (int i = 0; i < 500; i++) out = pid.update(10.0f, DT);
    CHECK_NEAR(out, 0.5f, 1e-6);
    for (int i = 0; i < 500; i++) out = pid.update(-10.0f, DT);
    CHECK_NEAR(out, -0.5f, 1e-6);
}

TEST(Pid_SignFlipReset) {
    PID flip(0.0f, 1.0f, 0.0f, {.signFlipReset = true});
    PID keep(0.0f, 1.0f, 0.0f);
    for (int i = 0; i < 100; i++) {
        flip.update(1.0f, DT);
        keep.update(1.0f, DT);
    }
    // Crossing the target: the flip-reset integral restarts from this tick
    CHECK_NEAR(flip.update(-1.0f, DT), -0.01f, 1e-5);
    CHECK_NEAR(keep.update(-1.0f, DT), 0.99f, 1e-4);
    // Touching zero isn't a crossing
    PID touch(0.0f, 1.0f, 0.0f, {.signFlipReset = true});
    touch.update(1.0f, DT);
    touch.update(0.0f, DT);
    CHECK_NEAR(touch.update(1.0f, DT), 0.02f, 1e-5);
}

// No windup on the way to a far target: with a zone, the integral only
// starts near the target, so the output there is the P term plus a little.
TEST(Pid_NoWindupOnALongApproach) {
    PID zoned(1.0f, 2.0f, 0.0f, {.integralZone = 3.0f});
    PID plain(1.0f, 2.0f, 0.0f);
    float zonedOut = 0.0f;
    float plainOut = 0.0f;
    for (float error = 48.0f; error > 1.0f; error -= 0.5f) {  // 0.94 s closing in
        zonedOut = zoned.update(error, DT);
        plainOut = plain.update(error, DT);
    }
    fbtest::note(fbtest::format("at 1.5 in: zoned %.2f, plain %.2f", zonedOut, plainOut));
    CHECK_LT(zonedOut, 2.0f);
    CHECK_GT(plainOut, 40.0f);  // ~23 in*s of integral pushing it past the target
}

// reset() at both ends of a motion (what Chassis does) must not carry the
// integral into the next motion. The old flipReset negated it twice.
TEST(Pid_NoIntegralCarryOverBetweenMotions) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    PID legacy(PIDGains{0.0f, 1.0f, 0.0f}, 0.0f, true);  // the old flipReset = true
    PID modern(0.0f, 1.0f, 0.0f, {.signFlipReset = true});
    CHECK(legacy.getOptions().signFlipReset);
#pragma GCC diagnostic pop
    for (PID* pid : {&legacy, &modern}) {
        for (int i = 0; i < 100; i++) pid->update(3.0f, DT);
        pid->reset();  // end of the motion
        pid->reset();  // start of the next one
        CHECK_NEAR(pid->update(0.5f, DT), 0.005f, 1e-6);  // one tick of integral, nothing carried
    }
}

TEST(Pid_DeprecatedWindupRangeStillLimits) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    PID pid(0.0f, 1.0f, 0.0f, 0.25f);
    pid.setWindupRange(0.5f);
    CHECK_EQ(pid.getWindupRange(), 0.5f);
#pragma GCC diagnostic pop
    float out = 0.0f;
    for (int i = 0; i < 500; i++) out = pid.update(10.0f, DT);
    CHECK_NEAR(out, 0.5f, 1e-6);
}

TEST(Pid_ChassisFoldsInDeprecatedSettings) {
    RobotOptions o;
    o.config.angularWindupRange = 0.3f;
    o.config.angularFlipReset = true;
    o.config.lateralOptions.integralZone = 4.0f;
    TestRobot r(o);
    // Behavioral check: the chassis still drives normally with them set
    const MotionResult result = r.chassis.turnToHeading(90.0f, 3000);
    CHECK(result.exit == MotionExit::Settled);
}

// The library's default angular gains leave a turn ~4 degrees short against
// the simulated friction (test_exits). A little integral, kept to the last
// few degrees and cleared on crossing, finishes it.
TEST(Pid_IntegralZoneFinishesAWeakTurn) {
    RobotOptions o;
    o.config = ChassisConfig{};  // default gains: kP 100, kD 5
    o.config.angularGains.kI = 600.0f;
    o.config.angularOptions = {.integralZone = degToRad(8.0f), .signFlipReset = true};
    o.config.exits.nearMs = 500.0f;  // give the integral time to work
    TestRobot r(o);
    const MotionResult result = r.chassis.turnToHeading(90.0f, 4000);
    fbtest::note(fbtest::format("%s after %.0f ms, %.2f deg off", toString(result.exit), result.durationMs,
                                result.headingError));
    CHECK(result.exit == MotionExit::Settled);
    pros::delay(300);
    CHECK_LT(r.trueHeadingErrorDeg(90.0f), 2.0f);
}
