#pragma once

// ============================================================================
// Autonomous routines: registering one from its own file, and pausing in one
// ============================================================================
//
//   void left2Pin() {
//       chassis.setPose({-48, -60, vexToStdRad(0)});
//       chassis.moveToPoint(-48, -24, 2000);
//       wait(500);  // skipped in a path preview
//   }
//   FBLIB_AUTON("Left 2 pin", left2Pin);
//
// AutonSelector::init() lists every routine registered this way after the
// ones registerAuton() gave it, so a routine's file is the only one that
// changes when a routine is added.
// ============================================================================

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "pros/rtos.hpp"

namespace FBLIB {

using AutonFunc = std::function<void()>;

struct AutonEntry {
    std::string name;
    AutonFunc function;
};

/// The routines registered with FBLIB_AUTON, in the order they were
/// registered: within a file, top to bottom. They are registered as the
/// program starts, before initialize().
const std::vector<AutonEntry>& registeredAutons();

/// What FBLIB_AUTON makes: registers `function` under `name` as the program
/// starts. The registry is made on first use, so it doesn't matter which
/// file's globals are made first.
class AutonRegistration {
public:
    AutonRegistration(const char* name, AutonFunc function);
};

/// Pause a routine for `ms` milliseconds, except in a path preview: in a dry
/// run (Chassis::setDryRun) it returns at once, since a preview only needs
/// the path. Elsewhere it is pros::delay(ms).
void wait(std::uint32_t ms);

/// True when the calling task is in a dry run on any chassis
/// (Chassis::isDryRun() asks about one chassis)
bool inDryRun();

namespace detail {
/// Chassis::setDryRun()'s note of which task previews on `chassis`
/// (nullptr: none)
void noteDryRun(const void* chassis, pros::task_t task);
}  // namespace detail

}  // namespace FBLIB

#define FBLIB_AUTON_JOIN2(a, b) a##b
#define FBLIB_AUTON_JOIN(a, b) FBLIB_AUTON_JOIN2(a, b)

/// Register a routine from its own file: FBLIB_AUTON("Left 2 pin", left2Pin);
/// after the function, at namespace scope in a .cpp file (in a header, every
/// file that includes it would register it again).
#define FBLIB_AUTON(name, function)                                                   \
    static const ::FBLIB::AutonRegistration FBLIB_AUTON_JOIN(fblibAuton_, __COUNTER__)( \
        name, function)
