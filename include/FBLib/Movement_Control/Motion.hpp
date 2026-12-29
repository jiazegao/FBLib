#pragma once

#include <cstdint>
#include <limits>

#include "FBLib/Util/Util.hpp"
#include "FBLib/Util/pid.hpp"

namespace FBLIB {

// ============================================================================
// Motion — common interface for every autonomous movement
// ============================================================================
//
// Each movement type (move to point, turn, arc, boomerang, RAMSETE, ...) is a
// Motion subclass that turns the current pose into left/right drive commands.
// Motions contain only the control math: they never touch hardware, tasks,
// timeouts or cancellation. Chassis owns those and calls update() every
// 10 ms, both on the robot and during dry-run simulation. A motion reports
// how close it is (Proximity) and its errors; Chassis measures the speed and
// decides when it has settled (see ExitConditions in Chassis.hpp).
//
// Conventions:
//   - Pose.theta is standard math: radians, 0 = +X, counter-clockwise positive.
//   - Drive commands are -127..127, positive drives that side forward.
//   - A positive angular command turns the robot counter-clockwise, i.e. it
//     drives the RIGHT side faster (see mixDrive()).
// ============================================================================

/// How the drive answers voltage, for the planned motions (Planned.hpp), which
/// work out the volts their plan takes. A side whose wheels go v in/s and
/// speed up at a in/s² needs
///   volts = kS sign(v) + kV v + kA a,
/// kT more on the outside of a turn (less on the inside) against the wheels'
/// scrub, and kP more for each in/s its wheels are slower than that. A number
/// left at 0 is the one after it. The vexsim simulator works a robot's model
/// out from its config, and its calibration from a real robot's log.
struct DriveModel {
    float kS{0.0f};           // volts that get it moving
    float kV{0.0f};           // volts per in/s (0: 12 V at the drivetrain's top speed)
    float kA{0.0f};           // volts per in/s²
    float kT{0.0f};           // volts a side against the scrub of a turn
    float kP{0.0f};           // volts per in/s the wheels are behind (0: 4 kV)
    float maxVelocity{0.0f};  // in/s, either side's wheels (0: 80% of the top speed)
    float maxAccel{0.0f};     // in/s², speeding up and slowing down (0: 120)
};

/// How the robot slides in a bend, as the planned motions measure it: kept from
/// one motion to the next, since it is the robot's (Planned.hpp)
struct SlideEstimate {
    float slide{0.06f};  // seconds: how long it slides before it follows its nose round a bend
    float pivot{0.0f};   // inches: how far ahead of its tracking centre the point is that it turns
                         // about in one
};

/// What a motion needs besides the pose. Supplied by Chassis every tick.
struct MotionContext {
    PID& lateralPID;          // distance controller (error in inches)
    PID& angularPID;          // heading controller (error in radians)
    float trackWidth;         // inches, left-to-right wheel spacing
    float maxSpeedInPerSec;   // drivetrain top linear speed, inches/second
    float nearFactor{3.0f};   // "near" the target = within this many tolerances (ExitConditions)
    bool atRest{true};        // the robot is stopped, as ExitConditions measures it (slower than
                              // stopSpeed and stopTurnSpeed over speedWindowMs); Chassis updates
                              // it every tick. True where nothing measures it.
    float maxLateralAccel{0.0f};  // in/s², what the robot's wheels hold it with in a bend
                              // (ChassisConfig); 0 = no limit. See bendLimit().
    float slew{0.0f};         // motor units/second a motion's forward command may grow by
                              // (ChassisConfig); 0 = no limit. See Slew.
    DriveModel drive{};       // how the drive answers voltage (ChassisConfig)
    bool preview{false};      // a preview's ideal drive: a command is a speed there, not a voltage
    float timeLeft{std::numeric_limits<float>::infinity()};  // seconds until its timeout
    // How the robot moves, measured by Chassis every tick
    float speed{0.0f};        // inches/second it travels, whichever way (over speedWindowMs)
    float turnRate{0.0f};     // radians/second, counter-clockwise positive (likewise)
    float leftSpeed{std::numeric_limits<float>::quiet_NaN()};   // inches/second each side's wheels
    float rightSpeed{std::numeric_limits<float>::quiet_NaN()};  // go, from the drive motors (NaN: unknown)
    float ahead{0.0f};        // inches its tracking centre is ahead of the point it turns about on the
                              // spot (TurningPoint, below)
    SlideEstimate* slides{nullptr};  // the robot's, for a motion to use and improve (null in a preview,
                              // whose ideal drive doesn't slide)
};

/// How close the robot is to a motion's target, reported every tick. Chassis
/// ends a motion that isn't chained once the robot has come to rest
/// InTolerance (or Near and no longer closing in); see ExitConditions.
enum class Proximity : std::uint8_t {
    Far,          // the default: a motion that never reports this never settles
    Near,         // within MotionContext::nearFactor x its tolerances
    InTolerance,  // within its tolerances (position and heading, where it has both)
};

/// Why a motion ended.
enum class MotionExit : std::uint8_t {
    Pending,    // not ended yet: what an async movement call returns
    Settled,    // came to rest within tolerance
    Stopped,    // came to rest near the target but outside tolerance
    Passed,     // chained (minSpeed > 0): reached or passed the target without stopping
    EarlyExit,  // within earlyExitRange
    Finished,   // the motion ended itself (MotionOutput::done), e.g. a custom motion
    Stalled,    // no progress for ChassisConfig::stallTimeoutMs
    Timeout,    // its timeout expired
    Cancelled,  // cancelMotion(), or the Chassis shut down
};

/// "settled", "stopped", ... for printing
const char* toString(MotionExit exit);

/// Result of one control tick.
struct MotionOutput {
    float left{0.0f};       // left side command, -127..127
    float right{0.0f};      // right side command, -127..127
    bool brakeLeft{false};  // keep this side still instead of driving it (a swing's
    bool brakeRight{false}; //   pivot side): held, whatever the drive's brake mode
    bool done{false};       // end the motion now (chained exits, or a motion that
                            // decides for itself); `exit` says why
    MotionExit exit{MotionExit::Finished};
    Proximity proximity{Proximity::Far};  // for the settle exits (see Proximity)
    float remaining{-1.0f}; // wheel travel still needed (inches); Chassis ends a
                            // motion that stops making progress on this number.
                            // Negative = not reported (no stall exit).
    bool restartProgress{false};  // `remaining` is measured afresh from this tick (the
                            // motion entered a new phase, with work it didn't count
                            // before): the stall and "Stopped" exits start over
    bool underway{false};   // the robot drives on as it should, though `remaining` doesn't shrink
                            // this tick (a way round): those exits wait, and what was left at
                            // the least still counts
    float distanceError{std::numeric_limits<float>::quiet_NaN()};  // inches from the target
                            // position, >= 0 (NaN: the motion has no position target)
    float headingError{std::numeric_limits<float>::quiet_NaN()};   // degrees from the target
                            // heading, >= 0 (NaN: no heading target)
    float planX{std::numeric_limits<float>::quiet_NaN()};  // where the motion's plan has the robot
    float planY{std::numeric_limits<float>::quiet_NaN()};  // now (NaN: it has no plan). For reports.
};

/// How a motion went. The blocking movement calls return it; Chassis keeps
/// the latest ones (lastResult(), recentResults()).
struct MotionResult {
    MotionExit exit{MotionExit::Pending};
    float distanceError{std::numeric_limits<float>::quiet_NaN()};  // inches, at the end
    float headingError{std::numeric_limits<float>::quiet_NaN()};   // degrees, at the end
    float durationMs{0.0f};      // first tick to last (simulated time in a preview)
    float exitSpeed{0.0f};       // inches/second at the end, over ExitConditions::speedWindowMs
    float exitTurnSpeed{0.0f};   // degrees/second at the end, same window
    std::uint32_t id{0};         // 1, 2, 3, ... in the order motions were issued

    /// Settled, Passed, EarlyExit or Finished: it ended the way it was asked to
    bool reached() const;
};

/// What a motion aims for, for reports and logs: its name and its target.
/// Filled in by each motion (Motion::goal()); a field left NaN is one the
/// motion doesn't have (a turn has no position to reach).
struct MotionGoal {
    const char* name{"motion"};
    float x{std::numeric_limits<float>::quiet_NaN()};  // where it should end (inches)
    float y{std::numeric_limits<float>::quiet_NaN()};
    float theta{std::numeric_limits<float>::quiet_NaN()};  // the heading to end at
                             // (standard-math radians); with `facing`, how far
                             // counter-clockwise of the point to face
    bool facing{false};      // it should end facing (x, y), not there
    float tolerance{std::numeric_limits<float>::quiet_NaN()};         // inches
    float headingTolerance{std::numeric_limits<float>::quiet_NaN()};  // degrees
};

class Motion {
public:
    virtual ~Motion() = default;

    /// What this motion aims for. Valid once start() has run: a motion
    /// defined relative to where the robot is (moveDistance) fixes its target
    /// there. The default says only "motion".
    virtual MotionGoal goal() const;

    /// Called once, immediately before the first update(), with the pose at
    /// that moment. Motions that are defined relative to where the robot is
    /// (e.g. moveDistance) capture their target here.
    virtual void start(const Pose& pose, const MotionContext& ctx);

    /// Compute one control tick. `dt` is the time since the previous tick in
    /// seconds.
    virtual MotionOutput update(const Pose& pose, float dt, const MotionContext& ctx) = 0;
};

// ============================================================================
// Shared helpers for motion implementations
// ============================================================================

/// Distance inside which point-chasing motions stop steering at the target.
/// Very close to a point, the bearing to it swings wildly with tiny position
/// errors; steering at it there makes the robot spin or orbit the target.
constexpr float MOTION_CLOSE_RANGE = 7.5f;  // inches

// Bends. Going round one asks the wheels for a sideways push: speed² x
// curvature, which is speed x turn rate (in/s²). Wheels that can't give it let
// the robot slide outwards, and odometry without a sideways tracking wheel
// doesn't see it slide. How much they can give is the robot's: omni wheels
// only have their rollers' friction (10 to 30 in/s², by how many there are and
// how well those grip), a pair of traction wheels in the middle several times
// that. So the limit is a number of the robot's (ChassisConfig::
// maxLateralAccel), and every motion that curves takes one of its own
// (`maxLateralAccel`) for a bend that may slide, or mustn't.

/// The sideways acceleration (in/s²) a motion keeps its bends to: its own
/// `maxLateralAccel`, or with 0 the robot's. 0 = no limit (a negative one of
/// its own says so whatever the robot's is).
float bendLimit(float own, const MotionContext& ctx);

/// The most a motion may drive (motor units) round a bend of `curvature`
/// (1/inches, either sign) within `limit` in/s² sideways (0 = no limit: 127)
float bendSpeed(float limit, float curvature, const MotionContext& ctx);

/// The curvature (1/inches) of the arc that leaves along the robot's heading
/// and passes a point `distance` inches away, `error` radians off that heading
float curvatureTo(float distance, float error);

/// The most a motion may drive (motor units) within `limit` in/s² sideways
/// while the robot turns as fast as it does now. One that steers with the
/// angular PID turns much harder than its way asks for when it faces away from
/// it: it has to turn first and drive then, or it slides.
float turningSpeed(float limit, const MotionContext& ctx);

/// ... and for a motion that steers at a point, round the arc that passes that
/// point `distance` inches away, `error` radians off its heading, too
float steeringSpeed(float limit, float distance, float error, const MotionContext& ctx);

// Holding a speed. What a motion works out in speeds, along a path or in a
// bend, a drive is told in volts. Those only get it that speed on a drive
// without friction: a real one goes slower, at a low speed not at all, and in a
// turn, where its wheels scrub sideways, it turns less than it is told. By how
// much is the robot's: 1239E's six-bar, as its logs show it, half as much in a
// slow bend, and it ran inches wide of its paths. So what the wheels lack, by
// the speeds the drive motors measure, is asked for on top.
//
// Nothing is added in a preview, whose drive does what it is told, nor where
// the motors' speeds aren't known. All in motor units: a speed as a share of
// the drivetrain's top speed, 127 being that.
class SpeedHold {
public:
    /// `turning`: added for each unit a side lacks in a turn. `scrub`: and a
    /// second, until the robot turns as it should however hard that is. (The
    /// simulated six-bar starts to swing past 8 for the first.)
    explicit SpeedHold(float turning = 3.0f, float scrub = 10.0f) : mTurning(turning), mScrub(scrub) {}

    /// What to add to a forward command for the robot to go `speed`: as much
    /// again as it lacks. Never less than 0: it doesn't brake.
    float forward(float speed, const MotionContext& ctx) const;

    /// What to add to a turning command for each side's wheels to go `speed`
    /// faster (right) or slower (left) than the robot's middle. Once a tick.
    float turning(float speed, float dt, const MotionContext& ctx);

    /// A forward command within `most`, the speed a bend may be taken at: as
    /// it is while it asks for less, and else that speed's, with more for as
    /// long as friction keeps the robot under `share` of it, but never more
    /// than was asked for. A motion that knows its bend holds all of it (1).
    /// One that steers at a point, whose limit changes as it turns, would
    /// overshoot, and only wants to get there. Once a tick.
    float within(float command, float most, float share, float dt, const MotionContext& ctx);

    /// mixDrive(), for a motion that has to turn under a low `maxSpeed` too.
    /// That caps what the sides are told, the turn with the drive, and at 40
    /// what is left of the turn can be less than its scrub takes: the robot
    /// drives past its target. So wheels that turn it at less than half the
    /// speed they are told get more, past maxSpeed: up to `most`, what the
    /// motion would turn with at 127 (127 for one that works out speeds), and
    /// to the battery's 127 a side. A robot that turns easily drives as it
    /// would without. From half of 127 up, where a turn has more left of its
    /// own, it is held to less than that, and at 127 to nothing: that is
    /// mixDrive(). Once a tick, on a hold that turning() isn't called on.
    MotionOutput mix(float lateral, float angular, float most, float maxSpeed, float dt, const MotionContext& ctx);

    /// The same for a swing, which only `side` turns: its command
    float swing(float side, float most, float maxSpeed, float dt, const MotionContext& ctx);

    void reset() { mAdded = mFriction = 0.0f; }

private:
    /// What mix() adds to a turn of `turn` a side, toward it: at most `spare`
    float more(float turn, float spare, float maxSpeed, float dt, const MotionContext& ctx);

    float mTurning;
    float mScrub;
    float mAdded{0.0f};     // against the scrub, so far
    float mFriction{0.0f};  // within(): against the drive's friction, so far
};

/// Keeps a motion's forward command from growing by more than a limit (motor
/// units a second), for a start that spins no wheel and tips no tall robot. It
/// falls as fast as the motion says. A motion that takes over at speed goes on
/// from the speed the robot has.
class Slew {
public:
    /// `command` within the limit: the motion's `own`, or with 0 the robot's
    /// (MotionContext::slew). A negative one of its own is none.
    float operator()(float command, float own, float dt, const MotionContext& ctx);

private:
    bool mStarted{false};
    float mLast{0.0f};  // motor units
};

// Turning on the spot. A robot turns about a point among its wheels: its
// middle if both ends are alike, and nearer the end with more grip (traction
// wheels at the back, say) or more weight. Its tracking centre should be that
// point (README, "Where the tracking centre goes"). One that isn't goes
// sideways as the robot turns, and a motion that has turned onto its target is
// no longer on it.

/// How far ahead of the point it turns about on the spot the robot's tracking
/// centre is (MotionContext::ahead), measured from its poses while it turns
/// there: how fast the centre goes sideways for the robot's turning, once that
/// is steady (until then the robot still slides from a push or a bend).
/// Odometry has to see it go sideways: with a sideways tracking wheel. Chassis
/// keeps one going through every motion.
class TurningPoint {
public:
    void start(const Pose& pose, float known);
    void update(const Pose& pose, float dt);
    float ahead() const { return mAhead; }  // inches

private:
    Pose mLast;
    float mAhead{0.0f};
    // Smoothed: inches/second along its heading and sideways, radians/second,
    // and how fast the last two change
    float mForward{0.0f}, mAside{0.0f}, mSpin{0.0f}, mAsideRate{0.0f}, mSpinRate{0.0f};
    float mSwung{0.0f}, mTurned{0.0f};  // the sums the estimate comes from
};

// Driving backwards. A robot that drives backwards is one that drives
// forwards with its back as its front: its heading is half a turn on, its left
// side is the other one, and what drives it forwards drives it back. So a
// motion made for driving forwards does both, given these.

/// The pose, and what's measured of the robot, with its back as its front
Pose turnedRound(const Pose& pose);
MotionContext turnedRound(const MotionContext& ctx);
/// The commands for that robot as the real one's
MotionOutput turnedRound(const MotionOutput& output);

/// Mix lateral and angular commands into left/right. Positive angular turns
/// counter-clockwise. If either side would exceed maxSpeed, both are scaled
/// down together so the commanded curvature is preserved.
MotionOutput mixDrive(float lateral, float angular, float maxSpeed);

/// Raise a non-zero command to at least minSpeed in magnitude (sign kept).
float applyMinSpeed(float command, float minSpeed);

/// The chained-motion floor: never slower than minSpeed on the way to the
/// target (`towardSign` +1 or -1: the direction that gets there). A command
/// below that, braking or reversing included, becomes minSpeed toward the
/// target. 0 stays 0: the caller chose not to drive (e.g. turning first).
float applyMinSpeed(float command, float minSpeed, float towardSign);

/// InTolerance when error < tolerance, Near when error < nearFactor x
/// tolerance, else Far (error and tolerance >= 0, same units).
Proximity proximityOf(float error, float tolerance, float nearFactor);

/// The further of two proximities (e.g. a position and a heading).
Proximity furthest(Proximity a, Proximity b);

}  // namespace FBLIB
