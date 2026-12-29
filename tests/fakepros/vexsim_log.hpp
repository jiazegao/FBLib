#pragma once

// A stand-in for vexsim's logger, which a team adds to its project as
// include/vexsim_log.hpp and src/vexsim_log.cpp (`vexsim logger add`): the one
// call FBLib makes where a project has it, kept for a test to read. A project
// without it builds the same code without the call.

#include <mutex>
#include <vector>

namespace vexsim_log {

namespace test {
inline std::mutex mutex;
inline std::vector<double> updatesUs;  // guarded by mutex
}  // namespace test

/// How long one localization update took (microseconds)
inline void localization_update_us(double elapsed) {
    std::lock_guard<std::mutex> lock(test::mutex);
    test::updatesUs.push_back(elapsed);
}

}  // namespace vexsim_log
