#pragma once

#include "auton.hpp"
#include "main.h" // IWYU pragma: keep
#include "FBLib/FB_API.hpp"

// Autonomous selection variables (FBLib port: kept in step with FBLib's selector below)
inline bool runningSkills = false;
inline bool autonMoveToPose = false;

using voidFunc = void(*)();
struct AutonEntry {
    std::string_view Name;
    voidFunc AutonFunc;
};

// Auton Collection
inline int autonCount = 0;
inline void noAuton() {}
constexpr std::array<AutonEntry, 10> AutonCollection = {{
    {"L_5P", left5pin},
    {"L_5P_E", left5pinElims},
    {"L_5P_A", left5pinAWP},
    {"L_4P", left4pin},
    {"L_4P_E", left4pinElims},
    {"R_5P", right5pin},
    {"R_5P_E", right5pinElims},
    {"R_5P_A", right5pinAWP},
    {"R_4P", right4pin},
    {"R_4P_E", right4pinElims}
}};

// FBLib port: FBLib's touchscreen selector replaces the six-bar's own buttons (Color, Type, Skills and
// Recal are its Color, Routine, Match/Skills and Recal buttons), with a preview of the selected route
// on the field behind them. Globals: the screen keeps pointers to both.
inline FBLIB::AutonSelector selector;
inline FBLIB::PathPreview preview;

// Initialize autonomous selector GUI
void init_auton_selector();

void runAuton();
