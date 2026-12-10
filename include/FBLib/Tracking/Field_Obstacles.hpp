#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "pros/rtos.hpp"

#include "FBLib/Tracking/MCL_Tracking.hpp"
#include "FBLib/Tracking/RCL_Tracking.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

class Chassis;

// ============================================================================
// FieldObstacles — the field's obstacles in one place, for MCL and RCL
// ============================================================================
//
// MCL predicts what each distance sensor should read from a map of the field.
// RCL only trusts readings of a wall, so it has to know what stands in front
// of the walls. Both have to follow the match: a pin taken off the field no
// longer stops a beam, and a goal base starts to once something is scored on
// it. Declare the season's elements here once, attach them to the chassis,
// and every change of what the sensors can see reaches both at once, and the
// vexsim simulator's field as well:
//
//   FieldObstacles::Layout layout;
//   layout.defineGroup(0, "pin 0");                       // comes and goes
//   layout.addRect(47.0f, 23.5f, 5.0f, 5.0f);             // always there
//   layout.addCircle(23.5f, 23.5f, 2.0f, {.group = 0});
//   FieldObstacles field(layout);
//
//   field.attach(chassis);    // in initialize()
//   field.setVisible(0, false);  // in a routine: the pin is taken
//
// What each of them gets:
//   - MCL: the elements as its FieldMap (MclTracking::setFieldMap), in the
//     tiers SeenBy says, and each group's state as its field groups
//     (MclTracking::setFieldGroup).
//   - RCL: each element as a FieldBlocker with the same group, grown by
//     Config::rclMargin for the error in the pose that places a beam: a
//     reading whose beam passes that close to a visible element on its way
//     to the wall is ignored (RclTracking::setFieldBlockers, setFieldGroup).
//     Only the sensors that see an element are blocked by it.
//   - The vexsim simulator: a group with a name is the simulated field's
//     element of that name (simulator::setElement), which leaves or returns
//     with it. Nothing on the robot.
// Exclusion zones (setExclusions) reach both too: each ignores a sensor whose
// beam crosses one. The vexsim simulator draws them on its field, in red
// (MclTracking::setObstacles). Nothing on the robot.
//
// MCL can afford a wrong guess about what a sensor sees: a reading its map
// can't explain only costs each particle a bounded factor. RCL can't: it takes
// a reading of an element for the wall, and a wall reset moves the robot by
// all of it. So where the map assumes a sensor doesn't see something that is
// there (a low base the sensors are thought to pass over, say), declare that
// something for RCL alone (ElementOptions::inMclMap = false): RCL keeps clear
// of it, and MCL's map stays as it was.
//
// Once attached, change the field through this object: MclTracking's and
// RclTracking's own setters would leave the other one behind. In a path
// preview (Chassis::setDryRun) the routine's changes do nothing, as its
// motions move nothing.
// ============================================================================

/// Which distance sensors see a field element (MclTracking::FieldMap's tiers;
/// the high sensors are MclTracking::Config::highSensors)
enum class FieldSeenBy : std::uint8_t {
    All,        // every sensor
    Low,        // the sensors that aren't high: e.g. a low goal base the high ones see over
    High,       // the high sensors only
    Universal,  // every sensor, but only where nothing else is hit first: an element
                //   against a wall, such as a match loader (MCL's universal tier)
};

/// How FieldObstacles::Layout adds an element
struct FieldElementOptions {
    FieldSeenBy seenBy{FieldSeenBy::All};
    int group{-1};          // 0-63: seen only while the group is visible; -1: always there
    bool inMclMap{true};    // false: for RCL alone, which keeps clear of it, though MCL's
                            //   map expects no reading of it (see the class comment)
    bool blocksRcl{true};   // false: RCL may use readings past it
};

struct FieldObstaclesConfig {
    float rclMargin{1.5f};  // inches: how close RCL lets a beam pass a visible element
};

class FieldObstacles {
public:
    static constexpr int MAX_GROUPS = MclTracking::MAX_FIELD_GROUPS;
    static_assert(MAX_GROUPS == RclTracking::MAX_FIELD_GROUPS, "MCL and RCL must have the same field groups");

    using SeenBy = FieldSeenBy;
    using ElementOptions = FieldElementOptions;
    using Config = FieldObstaclesConfig;

    // ========================================================================
    // Declaring the field
    // ========================================================================

    /// The field's elements and the groups they come and go in. Build one,
    /// then make the FieldObstacles from it; it can't change after that.
    class Layout {
    public:
        /// Name a group and say whether it starts visible. The name is also
        /// the vexsim simulator's element of that name (simulator::setElement);
        /// leave it empty for none. False (and nothing changes) if `group` is
        /// outside 0-63 or already defined, or another group has the name.
        /// A group used without being defined starts visible, with no name.
        bool defineGroup(int group, const std::string& name, bool startsVisible = true);

        /// A segment from a to b (their theta is ignored)
        void addLine(const Pose& a, const Pose& b, const ElementOptions& options = {});
        void addCircle(float x, float y, float radius, const ElementOptions& options = {});
        /// A rectangle's four sides, centred on (cx, cy), axis-aligned
        void addRect(float cx, float cy, float width, float height, const ElementOptions& options = {});
        /// Segments through the points in turn, and back to the first if closed
        void addPolyline(const std::vector<Pose>& points, bool closed, const ElementOptions& options = {});

        struct Group {
            std::string name;
            bool startsVisible{true};
            bool defined{false};
        };
        struct Line {
            Pose a, b;
            ElementOptions options;
        };
        struct Circle {
            float x, y, radius;
            ElementOptions options;
        };
        const std::array<Group, MAX_GROUPS>& groups() const { return mGroups; }
        const std::vector<Line>& lines() const { return mLines; }
        const std::vector<Circle>& circles() const { return mCircles; }

    private:
        std::array<Group, MAX_GROUPS> mGroups{};
        std::vector<Line> mLines;
        std::vector<Circle> mCircles;
    };

    explicit FieldObstacles(const Layout& layout, const Config& config = {});
    FieldObstacles(const FieldObstacles&) = delete;
    FieldObstacles& operator=(const FieldObstacles&) = delete;

    // ========================================================================
    // Using it
    // ========================================================================

    /// Give the chassis's MCL and RCL the field's elements and every group's
    /// state (and the simulator every named group's), and from now on each
    /// change. Call once, in initialize(), before the selector previews
    /// anything: path previews are recognized from here on. Calling again
    /// sends it all again.
    void attach(Chassis& chassis);
    bool isAttached() const { return mChassis.load() != nullptr; }

    /// Show or hide a group's elements to every sensor of MCL and RCL (sent
    /// to both even when nothing changes, which puts right a change made with
    /// their own setters; the simulator and the listener hear of changes).
    /// Groups outside 0-63 are ignored; in a path preview nothing changes.
    void setVisible(int group, bool visible);
    /// Whether a group's elements are visible (-1, and anything else outside
    /// 0-63, is "always there": true)
    bool isVisible(int group) const;
    /// Bit k: group k is visible
    std::uint64_t visibleMask() const { return mVisible.load(); }
    /// Every group back to how it starts (Layout::defineGroup), each sent to
    /// MCL, RCL and the simulator again whether it changed or not
    void resetVisibility();

    /// Exclusion zones: MCL and RCL ignore a sensor whose beam (out to MCL's
    /// maxSensorRange, past the wall) crosses one of these, e.g. to keep the
    /// readings on the robot's side of the field. MclTracking::setObstacles()
    /// for both: MCL keeps the pointers (the vectors must outlive their use),
    /// RCL a copy. nullptr for none.
    void setExclusions(const std::vector<MclTracking::LineObstacle>* lines,
                       const std::vector<MclTracking::CircleObstacle>* circles = nullptr);

    /// Called after a group becomes visible or hidden (not for attach()), in
    /// the task that changed it and with this object's lock held, so that
    /// changes are heard one at a time, in the order they were made. It may
    /// change the field itself; it must not wait for another task that does.
    void onChange(std::function<void(int group, bool visible)> listener);

    /// The group with this name, or -1
    int groupNamed(const std::string& name) const;
    /// A group's name ("" for none)
    const std::string& groupName(int group) const;

    /// What MCL gets (the elements in its map)
    MclTracking::FieldMap mclMap() const;
    /// What RCL gets, with these sensor slots high (MclTracking::Config::highSensors)
    std::vector<RclTracking::FieldBlocker> rclBlockers(std::uint8_t highSensors) const;

    const Layout& layout() const { return mLayout; }
    const Config& config() const { return mConfig; }

private:
    /// Send a group's state to MCL and RCL (caller holds mMutex)
    void pushUnlocked(Chassis& chassis, int group, bool visible) const;
    /// Send every group's state to MCL and RCL, and the named ones' to the
    /// simulator (caller holds mMutex)
    void pushAllUnlocked(Chassis& chassis, std::uint64_t mask) const;
    /// Send the exclusion zones to MCL and RCL (caller holds mMutex)
    void sendExclusionsUnlocked(Chassis& chassis) const;
    /// Tell the listener of the groups in `changed` (caller holds mMutex)
    void notifyUnlocked(std::uint64_t changed, std::uint64_t mask) const;
    /// In a path preview (only the routine's motions are simulated)
    bool previewing() const;

    const Layout mLayout;
    const Config mConfig;
    const std::uint64_t mStartMask;

    std::atomic<std::uint64_t> mVisible;
    std::atomic<Chassis*> mChassis{nullptr};
    const std::vector<MclTracking::LineObstacle>* mExclusionLines{nullptr};
    const std::vector<MclTracking::CircleObstacle>* mExclusionCircles{nullptr};
    std::function<void(int, bool)> mListener;

    // Serializes the changes, so that MCL, RCL and the simulator always end
    // up agreeing, and the listener hears them in order. Recursive: the
    // listener may change the field. Lock order: this, then MCL's or RCL's.
    mutable pros::RecursiveMutex mMutex;
};

}  // namespace FBLIB
