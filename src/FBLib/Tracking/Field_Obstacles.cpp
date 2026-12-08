#include "FBLib/Tracking/Field_Obstacles.hpp"

#include <algorithm>
#include <mutex>
#include <utility>

#include "FBLib/Chassis.hpp"
#include "FBLib/Simulator.hpp"

namespace FBLIB {

// ============================================================================
// Layout
// ============================================================================

bool FieldObstacles::Layout::defineGroup(int group, const std::string& name, bool startsVisible) {
    if (group < 0 || group >= MAX_GROUPS || mGroups[group].defined) return false;
    if (!name.empty()) {
        for (const Group& other : mGroups) {
            if (other.defined && other.name == name) return false;
        }
    }
    mGroups[group] = {name, startsVisible, true};
    return true;
}

void FieldObstacles::Layout::addLine(const Pose& a, const Pose& b, const ElementOptions& options) {
    mLines.push_back({a, b, options});
}

void FieldObstacles::Layout::addCircle(float x, float y, float radius, const ElementOptions& options) {
    mCircles.push_back({x, y, radius, options});
}

void FieldObstacles::Layout::addRect(float cx, float cy, float width, float height, const ElementOptions& options) {
    const float hx = 0.5f * width, hy = 0.5f * height;
    addPolyline({{cx - hx, cy - hy}, {cx + hx, cy - hy}, {cx + hx, cy + hy}, {cx - hx, cy + hy}}, true, options);
}

void FieldObstacles::Layout::addPolyline(const std::vector<Pose>& points, bool closed, const ElementOptions& options) {
    for (std::size_t i = 0; i + 1 < points.size(); i++) addLine(points[i], points[i + 1], options);
    if (closed && points.size() > 2) addLine(points.back(), points.front(), options);
}

// ============================================================================
// Construction
// ============================================================================

namespace {

/// Bit k: group k starts visible (a group used without being defined does)
std::uint64_t startMask(const FieldObstacles::Layout& layout) {
    std::uint64_t mask = 0;
    for (int g = 0; g < FieldObstacles::MAX_GROUPS; g++) {
        const auto& group = layout.groups()[g];
        if (!group.defined || group.startsVisible) mask |= std::uint64_t{1} << g;
    }
    return mask;
}

bool bitSet(std::uint64_t mask, int bit) {
    return ((mask >> bit) & 1u) != 0;
}

}  // namespace

FieldObstacles::FieldObstacles(const Layout& layout, const Config& config)
    : mLayout(layout), mConfig(config), mStartMask(startMask(layout)), mVisible(mStartMask) {}

// ============================================================================
// What MCL and RCL get
// ============================================================================

MclTracking::FieldMap FieldObstacles::mclMap() const {
    MclTracking::FieldMap map;
    for (const auto& l : mLayout.lines()) {
        if (!l.options.inMclMap) continue;
        const MclTracking::LineObstacle line{l.a, l.b, l.options.group};
        switch (l.options.seenBy) {
            case SeenBy::All:
                map.lowLines.push_back(line);
                map.highLines.push_back(line);
                break;
            case SeenBy::Low: map.lowLines.push_back(line); break;
            case SeenBy::High: map.highLines.push_back(line); break;
            case SeenBy::Universal: map.universalLines.push_back(line); break;
        }
    }
    for (const auto& c : mLayout.circles()) {
        if (!c.options.inMclMap) continue;
        const MclTracking::CircleObstacle circle{c.x, c.y, c.radius, c.options.group};
        switch (c.options.seenBy) {
            case SeenBy::All:
                map.lowCircles.push_back(circle);
                map.highCircles.push_back(circle);
                break;
            case SeenBy::Low: map.lowCircles.push_back(circle); break;
            case SeenBy::High: map.highCircles.push_back(circle); break;
            case SeenBy::Universal: map.universalCircles.push_back(circle); break;
        }
    }
    return map;
}

std::vector<RclTracking::FieldBlocker> FieldObstacles::rclBlockers(std::uint8_t highSensors) const {
    auto sensorsSeeing = [highSensors](SeenBy seenBy) -> std::uint8_t {
        switch (seenBy) {
            case SeenBy::Low: return static_cast<std::uint8_t>(~highSensors);
            case SeenBy::High: return highSensors;
            default: return 0xFF;
        }
    };
    std::vector<RclTracking::FieldBlocker> out;
    for (const auto& l : mLayout.lines()) {
        if (!l.options.blocksRcl) continue;
        out.push_back({l.a.x, l.a.y, l.b.x, l.b.y, -1.0f, l.options.group, sensorsSeeing(l.options.seenBy)});
    }
    for (const auto& c : mLayout.circles()) {
        if (!c.options.blocksRcl) continue;
        out.push_back({c.x, c.y, c.x, c.y, std::max(0.0f, c.radius), c.options.group, sensorsSeeing(c.options.seenBy)});
    }
    return out;
}

// ============================================================================
// Attaching and changing
// ============================================================================

bool FieldObstacles::previewing() const {
    const Chassis* chassis = mChassis.load();
    return chassis != nullptr && chassis->isDryRun();
}

void FieldObstacles::pushUnlocked(Chassis& chassis, int group, bool visible) const {
    chassis.mcl().setFieldGroup(group, visible);
    chassis.rcl().setFieldGroup(group, visible);
}

void FieldObstacles::pushAllUnlocked(Chassis& chassis, std::uint64_t mask) const {
    for (int g = 0; g < MAX_GROUPS; g++) {
        pushUnlocked(chassis, g, bitSet(mask, g));
        const std::string& name = mLayout.groups()[g].name;
        if (!name.empty()) simulator::setElement(name, bitSet(mask, g));
    }
}

void FieldObstacles::sendExclusionsUnlocked(Chassis& chassis) const {
    MclTracking& mcl = chassis.mcl();
    mcl.setObstacles(mExclusionLines, mExclusionCircles);
    std::vector<RclTracking::LineObstacle> lines;
    std::vector<RclTracking::CircleObstacle> circles;
    if (mExclusionLines != nullptr) {
        for (const auto& l : *mExclusionLines) lines.push_back({l.p1.x, l.p1.y, l.p2.x, l.p2.y});
    }
    if (mExclusionCircles != nullptr) {
        for (const auto& c : *mExclusionCircles) circles.push_back({c.x, c.y, c.radius});
    }
    chassis.rcl().setExclusions(lines, circles, mcl.config().maxSensorRange);
}

void FieldObstacles::notifyUnlocked(std::uint64_t changed, std::uint64_t mask) const {
    const auto listener = mListener;  // (a copy: the listener may replace itself)
    if (!listener) return;
    for (int g = 0; g < MAX_GROUPS; g++) {
        if (bitSet(changed, g)) listener(g, bitSet(mask, g));
    }
}

void FieldObstacles::attach(Chassis& chassis) {
    std::lock_guard<pros::RecursiveMutex> lock(mMutex);
    mChassis.store(&chassis);  // (first: a preview can't change the field from now on)
    MclTracking& mcl = chassis.mcl();
    mcl.setFieldMap(mclMap());
    chassis.rcl().setFieldBlockers(rclBlockers(mcl.config().highSensors), mConfig.rclMargin);
    pushAllUnlocked(chassis, mVisible.load());
    sendExclusionsUnlocked(chassis);
}

void FieldObstacles::setVisible(int group, bool visible) {
    if (group < 0 || group >= MAX_GROUPS || previewing()) return;
    const std::uint64_t bit = std::uint64_t{1} << group;
    std::lock_guard<pros::RecursiveMutex> lock(mMutex);
    const std::uint64_t before = mVisible.load();
    const std::uint64_t after = visible ? (before | bit) : (before & ~bit);
    mVisible.store(after);
    Chassis* chassis = mChassis.load();
    // Sent even with nothing to change: MCL's or RCL's own setters may have
    // moved it
    if (chassis != nullptr) pushUnlocked(*chassis, group, visible);
    if (after == before) return;
    const std::string& name = mLayout.groups()[group].name;
    if (chassis != nullptr && !name.empty()) simulator::setElement(name, visible);
    notifyUnlocked(after ^ before, after);
}

bool FieldObstacles::isVisible(int group) const {
    if (group < 0 || group >= MAX_GROUPS) return true;
    return bitSet(mVisible.load(), group);
}

void FieldObstacles::resetVisibility() {
    if (previewing()) return;
    std::lock_guard<pros::RecursiveMutex> lock(mMutex);
    const std::uint64_t changed = mVisible.exchange(mStartMask) ^ mStartMask;
    if (Chassis* chassis = mChassis.load()) pushAllUnlocked(*chassis, mStartMask);
    notifyUnlocked(changed, mStartMask);
}

void FieldObstacles::setExclusions(const std::vector<MclTracking::LineObstacle>* lines,
                                   const std::vector<MclTracking::CircleObstacle>* circles) {
    if (previewing()) return;
    std::lock_guard<pros::RecursiveMutex> lock(mMutex);
    mExclusionLines = lines;
    mExclusionCircles = circles;
    if (Chassis* chassis = mChassis.load()) sendExclusionsUnlocked(*chassis);
}

void FieldObstacles::onChange(std::function<void(int group, bool visible)> listener) {
    std::lock_guard<pros::RecursiveMutex> lock(mMutex);
    mListener = std::move(listener);
}

// ============================================================================
// Names
// ============================================================================

int FieldObstacles::groupNamed(const std::string& name) const {
    if (name.empty()) return -1;
    for (int g = 0; g < MAX_GROUPS; g++) {
        if (mLayout.groups()[g].name == name) return g;
    }
    return -1;
}

const std::string& FieldObstacles::groupName(int group) const {
    static const std::string none;
    if (group < 0 || group >= MAX_GROUPS) return none;
    return mLayout.groups()[group].name;
}

}  // namespace FBLIB
