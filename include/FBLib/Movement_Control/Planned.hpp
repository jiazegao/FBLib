#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

#include "FBLib/Movement_Control/Motion.hpp"
#include "FBLib/Movement_Control/Path.hpp"
#include "FBLib/Movement_Control/Plan.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// Parameter structs
// ============================================================================

/// movePlanned(), movePlannedArc() and movePlannedDistance()
struct PlanParams {
    bool forwards{true};            // false drives it backwards
    float maxVelocity{0.0f};        // in/s, the most the robot goes. 0 = as fast as the drive model
                                    // lets its wheels, and more than that does nothing
    float maxAccel{0.0f};           // in/s², speeding up and slowing down (0 = the drive model's)
    float maxLateralAccel{0.0f};    // in/s² sideways in a bend: lower it if the robot runs wide.
                                    // 0 = the robot's (ChassisConfig), or 20 if it has none;
                                    // negative = no limit
    float startVelocity{std::numeric_limits<float>::quiet_NaN()};  // in/s as it starts. NaN = as
                                    // fast as the robot goes then
    float endVelocity{0.0f};        // in/s as it ends: > 0 hands over to the next motion at that
                                    // speed, without stopping (chaining)
    float maxVolts{10.5f};          // the most the plan asks of a side's motors. What's left of the
                                    // battery's 12 or so is for putting errors right
    float maxJerk{0.0f};            // in/s³: how fast a straight line's acceleration may change, for
                                    // a gentler start and stop (an S-curve; 1200 is gentle). 0 = at
                                    // once. movePlannedDistance() alone
    float targetTolerance{1.0f};    // inches
    float headingTolerance{3.0f};   // VEX degrees
    float earlyExitRange{0.0f};     // end as soon as within this range of the target, without
                                    // stopping (0 = off)
    bool settle{true};              // come to rest on the target and put right what's left there;
                                    // false = end when the plan does
    bool timeScaling{true};         // the plan slows once the robot is 2 in behind it, and waits at
                                    // 6 in or while something holds the robot
    bool ltv{true};                 // held to the plan by the regulator worked out for it (LTV);
                                    // false = by RAMSETE's law, as is a gain below
    float bBar{std::numeric_limits<float>::quiet_NaN()};  // RAMSETE's gains: how hard it steers
                                    // back to the plan (2)
    float zeta{std::numeric_limits<float>::quiet_NaN()};  // and how damped it is (0.7)
};

/// settleAt()
struct SettleParams {
    float targetTolerance{0.5f};    // inches
    float heading{std::numeric_limits<float>::quiet_NaN()};  // VEX degrees to end facing. NaN =
                                    // whichever way it got there
    float headingTolerance{3.0f};   // VEX degrees
};

// ============================================================================
// PlannedMotion — a motion planned as it starts, and held to its plan
// ============================================================================
//
// The other motions answer where the robot is: full power until it is close,
// then less. These know the whole way before they set off (Plan.hpp): how fast
// the robot may take each bend, when it has to brake, and the volts for that.
// So a path or an arc is driven at the speed the robot can hold it at, it takes
// about as long as the plan says each time, and the robot ends on its line
// instead of beside it. They are vexsim's motions (vexsim/bridge/cpp/motions),
// so a route driven with them goes as vexsim's autonomous maker draws it.
//
// What they need, in ChassisConfig, besides a track width measured well:
//   driveModel        how the drive answers voltage (DriveModel, Motion.hpp).
//                     vexsim works it out from the robot's config, and its
//                     calibration fits it to a real robot's log. 15% off either
//                     way hardly shows. Without one (0 for each), a drive without
//                     friction or inertia is taken, and the volts for the speed
//                     the wheels lack make up for the rest: that works too, a
//                     little less exactly, at 120 in/s² where the drive may have
//                     200.
//   maxLateralAccel   how hard the wheels hold it in a bend. The plan is as good
//                     as this number: on omni wheels alone 10 to 30, with a pair
//                     of traction wheels in the middle about 70. 0 is taken as 20.
//                     Too high, the robot slides out of its bends.
//
// How it's held to its plan. Each tick has the plan's speed and turning, and
// what the regulator adds for how far off it the robot is (LTV: gains worked
// out for each moment of the plan, planGains()). Each side then gets the volts
// that the drive model says, and more for the speed its wheels lack. A robot
// that falls behind, on a low battery or held by another robot, is waited for
// (timeScaling), so it goes on along the path instead of cutting across to
// where it should have been. Held for good, it stalls as in any motion.
//
// Sliding. On omni wheels a robot slides outwards in a hard bend: it turns
// about a point some inches ahead of its tracking centre. How far ahead shows
// in how fast that centre goes sideways, so the motions measure it as they
// drive and keep it for those after (SlideEstimate): the first hard bend of a
// run is the least exact. The regulator steers against it ahead of time. Only
// a sideways tracking wheel, MCL or RCL sees a slide. Odometry without them
// measures none, and the robot really ends beside where it believes it is, by
// about an inch after a path on six omni wheels: lower maxLateralAccel, or turn
// on MCL.
//
// The end. With the plan over, the robot takes up what's left along its
// heading and turns to the way the plan ends. If it's out of tolerance to the
// side by then, it turns to its target, drives there and turns back, four
// times at most, and only with the time for it before the timeout. A robot
// with its grip or its weight at one end turns about a point off its middle,
// and each turn moves its middle aside: that point is measured and allowed for
// too. Before it turns on the spot the robot comes to rest, since nothing
// stops one on four omni wheels that slides while it turns.
// Chassis ends the motion as it does any other (ExitConditions).
//
// In a preview the plan is the robot's, and the ideal drive follows it.
// ============================================================================

class PlannedMotion : public Motion {
public:
    /// Along a smooth path through `points`, from where the robot is
    static std::unique_ptr<PlannedMotion> through(const std::vector<Pose>& points, const PathParams& path,
                                                  const PlanParams& params);
    /// `radius` inches, turning the robot `degrees` (clockwise positive)
    static std::unique_ptr<PlannedMotion> arc(float radius, float degrees, const PlanParams& params);
    /// `distance` inches along the heading it starts with, negative = back
    static std::unique_ptr<PlannedMotion> straight(float distance, const PlanParams& params);
    /// Only the end of the others: to rest on a point close by
    static std::unique_ptr<PlannedMotion> settle(float x, float y, const SettleParams& params);

    void start(const Pose& pose, const MotionContext& ctx) override;
    MotionOutput update(const Pose& pose, float dt, const MotionContext& ctx) override;
    MotionGoal goal() const override;

    /// What it drives, once start() has planned it. One state: a point to
    /// settle on, no way to go. None: maxVolts leaves nothing to drive with.
    const MotionPlan& plan() const { return mPlan; }

private:
    enum class Kind : std::uint8_t { Path, Arc, Straight, Point };

    /// What the robot is told: its speed and turning, and how fast those change
    struct Command {
        double v{0.0}, w{0.0};  // inches/second, radians/second
        double a{0.0}, alpha{0.0};
    };

    PlannedMotion(Kind kind, const PlanParams& params) : mKind(kind), mParams(params) {}

    /// The robot's, and this motion's own
    PlanLimits limits(const MotionContext& ctx) const;
    /// How the robot moves in its own frame, and what that says of its slide
    void measure(const Pose& pose, double dt, const MotionContext& ctx);
    /// The plan's speed and turning, and the regulator's
    Command track(const Pose& pose, const PlanState& want);
    /// To rest on the target. Fills in the wheel travel left.
    Command comeToRest(const Pose& pose, double dt, const MotionContext& ctx, MotionOutput& out);
    /// What Chassis' exits should know of how it gets on
    void countProgress(const Command& command, double dt, MotionOutput& out);
    /// A command as the drive's
    void drive(const Command& command, const MotionContext& ctx, MotionOutput& out);

    // What it was asked for
    Kind mKind;
    PlanParams mParams;
    PathParams mPath;
    std::vector<Pose> mPoints;  // a path's, or the one to settle on
    float mRadius{0.0f};        // an arc's
    float mDegrees{0.0f};
    float mDistance{0.0f};      // a line's
    bool mFaces{true};          // it has a heading to end at

    // The plan
    MotionPlan mPlan;
    PlanLimits mLimits;
    bool mRamsete{false};          // held to it by RAMSETE's law, not by LTV's gains
    std::vector<PlanGain> mGains;  // LTV's, at each of its states
    double mGainsPivot{0.0};       // the pivot they are worked out for
    double mBeta{0.0};             // RAMSETE's (1/m²)
    double mZeta{0.0};
    double mTime{0.0};             // how far into the plan it is (seconds)
    double mRate{1.0};             // how fast that goes: < 1 waits for the robot

    // The robot
    bool mBegun{false};
    double mElapsed{0.0};          // seconds
    Pose mLast;
    double mForward{0.0}, mAside{0.0}, mSpin{0.0};  // in/s ahead and to the left, rad/s
    SlideEstimate mSlides;
    double mHeld{-1.0};            // seconds it has hardly moved though told to (-1: it moves)
    double mTold{0.0};             // the speed it was told last (in/s)
    double mLeast{std::numeric_limits<double>::infinity()};  // the least wheel travel it had left
    double mNearest{std::numeric_limits<double>::infinity()};  // and the least of the way, without its turning
    int mCarried{0};               // how often it was carried off from there
    double mStuck{0.0};            // seconds since then
    std::array<std::array<double, 2>, 2> mToldSides{};  // each side's, one and two ticks ago

    // Coming to rest
    bool mArrived{false};          // the plan is over
    bool mAiming{false};           // on its way to a target beside it
    bool mReverse{false};          // ... backing onto it
    int mTries{0};                 // how often it has set off to one
    double mAimBy{0.0};            // when it gives this one up (seconds, by mElapsed)
    bool mPivoting{false};         // it turns on the spot
    double mResting{0.0};          // seconds it has waited to be at rest before it does
    double mRested{0.0};           // ... in all
};

}  // namespace FBLIB
