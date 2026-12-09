// Routines registered from their own files (FBLIB_AUTON), which the selector
// lists after those registerAuton() gives it, and FBLIB::wait(), whose pause
// a path preview skips.

#include <atomic>
#include <cstdint>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::TestRobot;

namespace {

int selfRegisteredRuns = 0;
void selfRegistered() { selfRegisteredRuns++; }

int givenRuns = 0;
void given() { givenRuns++; }

}  // namespace

FBLIB_AUTON("Self-registered", selfRegistered);
FBLIB_AUTON("Given", given);  // registerAuton() gives it too: listed once

TEST(Autons_RegisteredInTheirFileAreListedAfterTheGivenOnes) {
    REQUIRE(registeredAutons().size() == 2u);
    CHECK(registeredAutons()[0].name == "Self-registered");
    CHECK(registeredAutons()[1].name == "Given");

    AutonSelector selector;
    selector.registerAuton("Given", given);
    selector.addRegisteredAutons();
    selector.addRegisteredAutons();  // only the first call adds them
    REQUIRE(selector.count() == 2);
    CHECK(selector.select("Self-registered"));
    CHECK_EQ(selector.getSelectedIndex(), 1);
    CHECK(selector.getSelected().name == "Self-registered");

    const int before = selfRegisteredRuns;
    selector.forceRunSelected();
    CHECK_EQ(selfRegisteredRuns, before + 1);
    CHECK_EQ(givenRuns, 0);
}

TEST(Autons_RunSelectedRunsOneEvenWithoutTheScreen) {
    // A selector never shown (no init()) still lists them when it runs
    AutonSelector selector;
    selector.setSkills(true);  // (Match mode would wait for an alliance)
    const int before = selfRegisteredRuns;
    selector.runSelected();
    CHECK_EQ(selector.count(), 2);
    CHECK_EQ(selfRegisteredRuns, before + 1);
}

TEST(Autons_WaitSkipsItsPauseInADryRunOnly) {
    TestRobot r;
    CHECK(!inDryRun());
    std::uint32_t start = pros::millis();
    FBLIB::wait(500);
    CHECK_GE(pros::millis() - start, 500u);

    r.chassis.setDryRun(true);
    CHECK(inDryRun());
    start = pros::millis();
    FBLIB::wait(500);
    CHECK_LT(pros::millis() - start, 5u);

    // Only the previewing task skips: another one still waits
    std::atomic<bool> otherInDryRun{true};
    std::atomic<std::uint32_t> otherWaited{0};
    std::atomic<bool> otherDone{false};
    pros::Task other([&] {
        otherInDryRun = inDryRun();
        const std::uint32_t t = pros::millis();
        FBLIB::wait(100);
        otherWaited = pros::millis() - t;
        otherDone = true;
    });
    while (!otherDone.load()) pros::delay(10);
    CHECK(!otherInDryRun.load());
    CHECK_GE(otherWaited.load(), 100u);

    r.chassis.setDryRun(false);
    CHECK(!inDryRun());
    start = pros::millis();
    FBLIB::wait(50);
    CHECK_GE(pros::millis() - start, 50u);
}

TEST(Autons_AChassisGoneIsNoLongerInADryRun) {
    {
        TestRobot r;
        r.chassis.setDryRun(true);
        CHECK(inDryRun());
    }
    CHECK(!inDryRun());
}
