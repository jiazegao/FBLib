// Routines: FBLIB_AUTON's registry, wait(), and the AutonSelector's list of
// routines and the choices made from code. Nothing here touches the screen
// (GUI.cpp has that), so the host tests build it.

#include "FBLib/Auton_Selector/Routines.hpp"

#include <atomic>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <utility>
#include <vector>

#include "FBLib/Auton_Selector/GUI.hpp"
#include "FBLib/Chassis.hpp"
#include "FBLib/Simulator.hpp"
#include "pros/rtos.hpp"

namespace FBLIB {

// ============================================================================
// FBLIB_AUTON's registry
// ============================================================================

namespace {
/// Made on first use, by the first registration, whichever file's globals
/// are made first
std::vector<AutonEntry>& registry() {
    static std::vector<AutonEntry> entries;
    return entries;
}
}  // namespace

const std::vector<AutonEntry>& registeredAutons() {
    return registry();
}

AutonRegistration::AutonRegistration(const char* name, AutonFunc function) {
    registry().push_back({name, std::move(function)});
}

// ============================================================================
// wait(): a pause a path preview skips
// ============================================================================

namespace {
/// Which task is in a dry run on which chassis. A slot is claimed by its
/// chassis; only a task itself sets or clears its own entries, so a task
/// asking about itself always sees what it set.
constexpr int DRY_RUN_SLOTS = 8;
struct DryRunSlot {
    std::atomic<const void*> chassis{nullptr};
    std::atomic<pros::task_t> task{nullptr};
};
DryRunSlot* dryRunSlots() {
    static DryRunSlot slots[DRY_RUN_SLOTS];
    return slots;
}
}  // namespace

void detail::noteDryRun(const void* chassis, pros::task_t task) {
    DryRunSlot* slots = dryRunSlots();
    for (int i = 0; i < DRY_RUN_SLOTS; i++) {
        if (slots[i].chassis.load() != chassis) continue;
        slots[i].task = task;
        if (task == nullptr) slots[i].chassis = nullptr;
        return;
    }
    if (task == nullptr) return;
    for (int i = 0; i < DRY_RUN_SLOTS; i++) {
        const void* free = nullptr;
        if (slots[i].chassis.compare_exchange_strong(free, chassis)) {
            slots[i].task = task;
            return;
        }
    }
    // (more chassis previewing at once than slots: wait() can't tell for this one)
}

bool inDryRun() {
    const pros::task_t current = pros::c::task_get_current();
    DryRunSlot* slots = dryRunSlots();
    for (int i = 0; i < DRY_RUN_SLOTS; i++) {
        if (slots[i].chassis.load() != nullptr && slots[i].task.load() == current) return true;
    }
    return false;
}

void wait(std::uint32_t ms) {
    if (!inDryRun()) pros::delay(ms);
}

// ============================================================================
// AutonSelector: its routines
// ============================================================================

AutonSelector::AutonSelector() = default;

void AutonSelector::registerAuton(const std::string& name, AutonFunc func) {
    const int n = mCount.load();
    if (n >= MAX_AUTONS) return;
    mAutons[n] = {name, func};
    mCount.store(n + 1);  // publish after the entry is written
    mLabelsDirty = true;
}

void AutonSelector::addRegisteredAutons() {
    if (mRegisteredAdded.exchange(true)) return;
    for (const AutonEntry& entry : registeredAutons()) {
        bool listed = false;
        for (int i = 0; i < mCount.load() && !listed; i++) listed = mAutons[i].name == entry.name;
        if (listed) continue;
        if (mCount.load() >= MAX_AUTONS) {
            std::printf("FBLib: the selector holds %d routines, so \"%s\" isn't listed\n", MAX_AUTONS,
                        entry.name.c_str());
            continue;
        }
        registerAuton(entry.name, entry.function);
    }
}

void AutonSelector::update() {
    mLabelsDirty = true;
}

const AutonEntry& AutonSelector::getSelected() const {
    const int index = mSelectedIndex.load();
    if (index >= mCount.load()) {
        static const AutonEntry empty;
        return empty;
    }
    return mAutons[index];
}

// ============================================================================
// Choosing from code
// ============================================================================

bool AutonSelector::select(int index) {
    if (index < 0 || index >= mCount.load()) return false;
    mSelectedIndex = index;
    changedFromCode();
    return true;
}

bool AutonSelector::select(const std::string& name) {
    const int n = mCount.load();
    for (int pass = 0; pass < 2; pass++) {  // as written, then whatever its capitals
        for (int i = 0; i < n; i++) {
            const std::string& registered = mAutons[i].name;
            bool same = registered.size() == name.size();
            for (std::size_t k = 0; same && k < name.size(); k++) {
                const auto a = static_cast<unsigned char>(registered[k]);
                const auto b = static_cast<unsigned char>(name[k]);
                same = pass == 0 ? a == b : std::tolower(a) == std::tolower(b);
            }
            if (same) return select(i);
        }
    }
    return false;
}

void AutonSelector::setAlliance(Alliance alliance) {
    mAlliance = alliance;
    changedFromCode();
}

void AutonSelector::setSkills(bool skills) {
    mSkillsMode = skills;
    changedFromCode();
}

void AutonSelector::changedFromCode() {
    // No LVGL call here: the display task redraws the labels on its next
    // refresh (see "Threading" in GUI.hpp)
    mLabelsDirty = true;
    mCallbackPending = true;
    requestPreview();
}

void AutonSelector::applyRunSelection() {
    if (!simulator::active() || mCount.load() == 0) return;  // (routines may be registered later)
    if (mRunSelectionApplied.exchange(true)) return;
    // (the routines there are, for vexsim's app to offer where a run picks one)
    std::vector<std::string> names;
    for (int i = 0; i < mCount.load(); i++) names.push_back(mAutons[i].name);
    simulator::group("Routine");
    const std::string auton = simulator::choice("auton", names);
    bool found = true;
    if (!auton.empty() && !select(auton)) {
        char* end = nullptr;
        const long number = std::strtol(auton.c_str(), &end, 10);
        found = end != auton.c_str() && *end == '\0' && select(static_cast<int>(number) - 1);
        if (!found) {
            std::printf("FBLib: the run asks for the routine \"%s\", which isn't registered, so none will run. "
                        "There are:\n", auton.c_str());
            printRoutines();
        }
    }
    // With a routine and no alliance, red: runSelected() runs nothing without one
    std::string alliance = simulator::choice("alliance", {"red", "blue", "none"});
    if (alliance.empty() && !auton.empty() && found) alliance = "red";
    for (char& c : alliance) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (alliance == "red") {
        setAlliance(Alliance::RED);
    } else if (alliance == "blue") {
        setAlliance(Alliance::BLUE);
    } else if (alliance == "none" || !found) {
        setAlliance(Alliance::NONE);
    } else if (!alliance.empty()) {
        std::printf("FBLib: the alliance \"%s\" is neither red, blue nor none\n", alliance.c_str());
    }
    const bool skills = simulator::flag("skills", false);
    if (simulator::has("skills") && found) setSkills(skills);
    simulator::group("");
}

void AutonSelector::printRoutines() const {
    for (int i = 0; i < mCount.load(); i++) std::printf("FBLib:   %d  %s\n", i + 1, mAutons[i].name.c_str());
}

// ============================================================================
// Running
// ============================================================================

void AutonSelector::runSelected() {
    // In the vexsim simulator, a routine its autonomous maker runs by name runs
    // in the selected one's place (nothing on the robot: see FBLib/Simulator.hpp)
    if (simulator::runRoute()) return;
    addRegisteredAutons();  // (if init() never ran)
    applyRunSelection();    // (a simulated run's choice, if init() came before the routines)
    // Match mode: an alliance must be chosen (Skills mode needs none)
    if (!mSkillsMode.load() && mAlliance.load() == Alliance::NONE) {
        if (simulator::active() && !simulator::has("auton")) {
            // Nobody can tap the simulated screen: say how a run chooses
            std::printf("FBLib: no routine ran, as on a robot whose alliance color nobody picked. Give the run "
                        "FBLIB_AUTON, a routine's name or number:\n");
            printRoutines();
        }
        return;
    }
    forceRunSelected();
}

void AutonSelector::forceRunSelected() {
    const int index = mSelectedIndex.load();
    if (index < mCount.load() && mAutons[index].function) {
        mAutons[index].function();
    }
}

void AutonSelector::onSelectionChanged(PathPreviewCallback callback) {
    {
        std::lock_guard<pros::Mutex> lock(mCallbackMutex);
        mPathPreviewCallback = std::move(callback);
    }
    mCallbackPending = true;  // fire once from the display task
    requestPreview();
}

void AutonSelector::requestPreview() {
    mPreviewRequest++;
    pros::Task* task = mPreviewTask.load();
    if (task != nullptr) task->notify();
}

std::vector<Pose> AutonSelector::runDryRun(Chassis& chassis) {
    // Dry-run is scoped to this task: the routine's motions and setPose()
    // calls only drive the simulation, while the real robot's localization
    // and any other task's motions are untouched.
    chassis.setDryRun(true);
    chassis.setPose({0.0f, 0.0f, 0.0f});  // default: origin (simulated)
    forceRunSelected();                    // auton may call setPose to override origin
    chassis.waitUntilSettled();            // finish any async motions it left running
    std::vector<Pose> path = chassis.dryRunPath();
    chassis.setDryRun(false);
    chassis.resetDryRunPath();
    return path;
}

}  // namespace FBLIB
