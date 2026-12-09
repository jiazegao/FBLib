
#include "custom/auton_selector.hpp"
#include "custom/auton.hpp"
#include "custom/field_image.h"

// FBLib port: FBLib's AutonSelector draws the screen and handles the buttons (the six-bar's
// toggle_color(), toggle_type(), toggle_skills() and recalibrate() callbacks). It previews the
// selected route by running it in a dry run whenever the selection changes.

// The routine the selector runs (and previews) for an entry of AutonCollection: skills() when
// Skills is on, as runAuton() did
static void runEntry(int index) {
    if (selector.isSkills()) {
        skills();
        return;
    }
    AutonCollection[index].AutonFunc();
}

// Initialize autonomous selector GUI
void init_auton_selector() {
    for (int i = 0; i < (int)AutonCollection.size(); i++) {
        selector.registerAuton(std::string(AutonCollection[i].Name), [i]() { runEntry(i); });
    }

    // Keep the six-bar's selection variables in step (the lift reads runningSkills, the controller
    // display all three)
    selector.onSelectionChanged([]() {
        switch (selector.getAlliance()) {
            case FBLIB::Alliance::RED: allianceColor = alliance_color::RED; break;
            case FBLIB::Alliance::BLUE: allianceColor = alliance_color::BLUE; break;
            case FBLIB::Alliance::NONE: allianceColor = alliance_color::NONE; break;
        }
        autonCount = selector.getSelectedIndex();
        runningSkills = selector.isSkills();
    });

    selector.init();
    preview.init(&robot_field_image);
    selector.enableDryRun(chassis, preview);  // previews, and the Recal button
}

// Call the according autonomous
void runAuton() {
    // Auton Selection: the selected routine, or skills() when Skills is on. FBLib's selector runs
    // nothing in Match mode until an alliance color is picked.
    selector.runSelected();
}
