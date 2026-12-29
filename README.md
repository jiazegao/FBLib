# FBLib

A C++ robotics library for VEX V5RC, built on the PROS kernel. It provides:

- **Localization:** odometry (IMU + tracking wheels or drive encoders), Monte Carlo localization (MCL) and wall-distance localization (RCL) with V5 distance sensors.
- **Motion control:** move a distance, move to a point, turn or swing to a heading or a point, arcs, boomerang curves to a pose, and paths through points (RAMSETE, pure pursuit, or on a plan worked out before it starts), all with blocking or async calls. Motions slow down for a bend by what the robot's wheels can hold, omni or traction.
- **Autonomous selector:** an LVGL touchscreen menu that previews each routine's path on the brain screen by simulating it.
- **Simulation:** the project runs as it is in the [vexsim](https://github.com/jiazegao/vexsim) simulator, which lists each motion against where the robot really was, sweeps gains and settings over many runs without a rebuild, and draws routes on the field that it exports as routines for the selector ([sim/](sim/README.md)).

**Target:** VEX V5 Brain, PROS kernel 4.2.2 · **Language:** C++20 or newer (the PROS template builds with gnu++26) · **Namespace:** `FBLIB`

## Quick start

```cpp
#include "main.h"
#include "FBLib/FB_API.hpp"
using namespace FBLIB;

// Hardware. Give the motor groups their gearset: odometry uses it to turn
// motor rotations into wheel travel.
pros::MotorGroup leftMotors({-11, -12, -13}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({18, 19, 20}, pros::MotorGearset::blue);
pros::Imu imu(15);

// Track width 10.4", 3.25" wheels, 450 rpm at the wheels
Drivetrain drivetrain(&leftMotors, &rightMotors, 10.4f, 3.25f, 450.0f);

// IMU for heading, drive motor encoders for distance (no tracking wheels)
OdomSensors sensors{
    .vertWheelCollection = {},
    .horizWheelCollection = {},
    .imuCollection = {&imu},
    .drivetrain = &drivetrain,
};

Chassis chassis(drivetrain, sensors);  // starts the odometry and motion tasks

void initialize() {
    chassis.calibrate();  // ~2 s, the robot must be still
}

void autonomous() {
    chassis.setPose({0, 0, vexToStdRad(0)});    // at the origin, facing +Y (VEX 0°)
    chassis.moveToPoint(0, 24, 2000);           // 24" forward, 2 s timeout
    chassis.turnToHeading(90, 1000);            // turn right to face +X
    chassis.moveDistance(-12, 1500, {}, true);  // back up 12" without blocking
    chassis.waitUntilSettled();
}
```

On this branch, [src/main.cpp](src/main.cpp), [src/auton.cpp](src/auton.cpp) and [src/custom/](src/custom) are team 1239E's six-bar competition program on the library. See [Six-bar branch](#six-bar-branch).

## Conventions

| Quantity | Unit and direction |
|---|---|
| Field coordinates | inches; you choose the origin with `setPose()` |
| `Pose.theta` | radians, standard math: 0 = +X, counter-clockwise positive |
| Headings you pass in (`turnToHeading`, `swingToHeading`, `moveBoomerang`, `setHeading`, `PathParams::endHeading`) | VEX degrees: 0° = +Y, 90° = +X, clockwise positive |
| Heading tolerances, `TurnToPointParams::offset`, a turn's `earlyExitRange` | VEX degrees |
| Drive commands, `maxSpeed`, `minSpeed` | motor units, -127 to 127 (the [planned motions](#planned-motions) take inches a second) |
| `maxLateralAccel`, `maxAccel` | in/s² |
| Timeouts | milliseconds, 0 = none |

Convert with `vexToStdRad()` and `stdRadToVexDeg()` when you work with `Pose.theta` directly.

## Moving the robot

| Call | What it does |
|---|---|
| `moveDistance(dist, timeout, params, async)` | Drives `dist` inches along the heading the robot had when the motion started (negative = backwards). |
| `moveToPoint(x, y, …)` | Steers to a point. Inside 7.5" it turns in place until aimed, then holds that heading, so it can't orbit the point; an overshoot backs up. |
| `turnToHeading(deg, …)` | Turns in place to a VEX heading. |
| `turnToPoint(x, y, …)` | Turns in place to face a point. |
| `swingToHeading(deg, side, …)` | Turns by pivoting on one side: `SwingSide::Left` holds the left wheels still, whatever the brake mode. |
| `swingToPoint(x, y, side, …)` | The same, until the robot faces a point from where the swing has taken it (`offset` 180: its back to it). |
| `moveArc(x, y, radius, …)` | Follows the circle of `radius` through the start position and the target: positive = counter-clockwise, always the shorter arc, 0 = straight line. It ends on the target, facing the way the arc goes there. A radius that isn't the one along the robot's heading has it turn onto the arc first, and with a bend limit slowly: about 0.4 s more. |
| `moveBoomerang(x, y, deg, …)` | Curves into a pose, arriving at heading `deg`. Inside 7.5" it only drives along the final heading. A pose that wants the robot turned well round leaves no curve to arrive by: within a foot of it, it drives to the point and turns there. (A chained one goes by the point, facing another way.) |
| `moveRAMSETE(path, …)` | Follows a list of poses; each `theta` is the direction of travel, in radians. It speeds up with the time since the start as well as the distance covered, so it leaves the start whatever its top speed, and goes on from the speed the robot already has; it slows for a bend, and for the end as every other motion does (the lateral PID on the distance left). Over the last `approachDist` (12") it steers with the angular PID at the path a little ahead, then at the end point itself, so it arrives on the point; within `lookaheadDist` of the end it settles on the last pose and turns to its heading, unless it's chained. At rest outside its tolerance it pushes harder until it moves (`settlePush`). |
| `moveThrough(points, timeout, params, path, async)` | A smooth path through `points`, made as the motion starts from where the robot is then and the way it faces (`pathThrough()`), and followed as `moveRAMSETE` follows one. It ends the way its last stretch goes, or facing `PathParams::endHeading` (the robot's heading, VEX degrees). `chassis.moveThrough({{40, 29}, {38, 38}}, 2500, {.bBar = 4});` |
| `movePurePursuit(points, timeout, params, path, async)` | The path `moveThrough` drives, followed by steering at the point of it `lookahead` (8") ahead: simple, with one number to tune. It slows for its bends and for the end as `moveRAMSETE` does, and settles as it does. `chassis.movePurePursuit({{40, 29}, {38, 38}}, 2500, {.lookahead = 6});` |
| `movePlanned(points, timeout, params, path, async)` | A smooth path through `points`, as `moveThrough` makes it, on a plan: worked out whole as it starts, how fast the robot is to be at each moment, within what its motors and its wheels' grip allow. See [Planned motions](#planned-motions). |
| `movePlannedArc(radius, degrees, …)` | The same for an arc of `radius` inches from where the robot is, turning it `degrees` (clockwise positive). |
| `movePlannedDistance(dist, …)` | The same for a straight line (negative = backwards). `.maxJerk = 1200` starts and stops it gently. |
| `settleAt(x, y, …)` | Comes to rest on a point close by, within 0.5", to put right what the motion before left. `.heading` has it end facing that way. |
| `runMotion(motion, timeout, async)` | Runs your own `Motion` subclass (see [Custom motions](#custom-motions)). |

A motion that curves (`moveArc`, `moveBoomerang`, the paths) can come to rest beside its target: it slid in a bend, was shoved, or a localization fix moved the pose in the last inches. Once it is at rest it then turns to face the target (or backs onto it), drives there and turns to the final heading, up to four times. That takes a second or two, so it only starts if the timeout leaves that long: cut off half-way, the robot would face some way in between. A chained motion, which doesn't stop, doesn't do it.

### Parameters

Each call takes an optional params struct; designated initializers keep it short:

```cpp
chassis.moveToPoint(24, 24, 2000, {.forwards = false, .maxSpeed = 80});
```

| Field | Default | Meaning | Used by |
|---|---|---|---|
| `forwards` | `true` | `false` drives backwards | all but the turns |
| `maxSpeed` | 127 | output limit, for the drive and the turn together; a turn it leaves too little for gets more ([below](#slow-motions)) | all but the planned |
| `minSpeed` | 0 | if > 0, never slows below this and ends as soon as it passes the target (motion chaining) | all but the planned; for a path it is the slowest profiled speed |
| `maxLateralAccel` | 0 | how hard it may go round a bend, in/s² sideways; 0 = the robot's own (`ChassisConfig`), negative = no limit. See [Bends](#bends) | all that curve |
| `targetTolerance` | 1" or 2° | how close counts as arrived: true distance to the target (along the start heading for `moveDistance`), or heading error for turns | all |
| `earlyExitRange` | 0 | ends the motion this far from the target, without stopping: inches (of the arc or path still to go, for those), or degrees for a turn or a swing | all |
| `slew` | 0 | how fast the forward command may grow, in motor units a second (600: full power after a fifth of a second), for a start that spins no wheels and tips no tall robot; 0 = the robot's own (`ChassisConfig`), negative = no limit. It may fall as fast as it likes | distance, point, arc, boomerang |
| `direction` | `SHORTEST` | `CW` or `CCW` forces the turn direction until the robot first passes the target | turns, swings |
| `offset` | 0 | faces this many VEX degrees clockwise of the point (180 = face away) | turn or swing to a point |
| `headingTolerance` | 2° (arc 5°, planned 3°) | final heading window | arc, boomerang, paths, planned |
| `lead` | 0.5 | how far behind the target the boomerang's carrot point sits, as a fraction of the distance | boomerang |
| `leadDecay` | 0 | fraction of that offset dropped while far away | boomerang |
| `bBar`, `zeta` | 2.0, 0.7 | RAMSETE gains. The correction for a sideways error is b = `bBar` / track width², so one `bBar` suits any robot. The old metre-based `b` still works for one release: its old default of 2 was `bBar` 0.14 on a 10.4" track, far too soft. | RAMSETE |
| `lookaheadDist` | 2" | reference point this far ahead along the path | RAMSETE |
| `lookahead` | 8" | how far ahead along the path it steers: short keeps closer to the path, long cuts corners | pure pursuit |
| `maxAccel` | 100 in/s² | the speed along the path: how fast it rises and falls. Where neither the motion nor the robot has a `maxLateralAccel`, half of `maxAccel` takes its place | RAMSETE, pure pursuit |
| `useVelocityProfile` | `true` | `false`: no such profile, and no limit for bends: full speed until the end is near | RAMSETE |
| `settlePush` | 100 /s | how fast the output grows while the robot sits at rest outside its tolerance, in motor units a second, up to half of `maxSpeed`; 0 = never | RAMSETE |
| `approachDist` | 12" | the last stretch of the path, steered with the angular PID at the path ahead and then at the end point. A path shorter than it is steered that way from its start; 0 = RAMSETE's steering to the end | RAMSETE |

`MoveToPointParams::lead` and `ArcParams::lead` have no effect. Use `moveBoomerang()` for a curved approach.

The shape of a path through points is `PathParams`: `endHeading` (NaN = the way its last stretch goes), `spacing` (0.5" between its poses), and `smooth`, a rounder curve whose bends change gradually at the points too, for a little more way. Points that nearly coincide count as one: within 0.5" of the one before, or 1.5" of where the path starts.

### Slow motions

`maxSpeed` caps what the two sides are told, so it holds a turn back with the drive. On a robot whose wheels scrub hard sideways that leaves too little: 1239E's six-bar, as its logs show it, doesn't turn at all under a cap of about 34. So where the drive motors show that the wheels turn the robot at less than half the speed they are told, the turn gets more than `maxSpeed`, up to what the motion would turn with at 127. There is nothing to set: a robot that turns easily drives as it would without. From half speed up it is held to less than that, and at 127 to nothing.

In the simulator at a `maxSpeed` of 40, on that robot: `moveToPoint` takes 3.6 s, `moveBoomerang` 6.0, `moveArc` 2.9 and `moveThrough` 5.9, each 0.5 to 0.9" off its target. With traction wheels in the middle, and rollers that scrub less: 2.5, 3.9, 2.3 and 4.7 s, 0.5 to 0.6" off. (Means over 5 to 8 targets, with no bend limit.)

`moveToPoint` does so only for a target more than 30° off to the side, until it faces it, and not in its last 7.5". Otherwise it drives as it always has, since routines have their timeouts tuned to that.

### Bends

Going round a bend takes a sideways push from the wheels: speed² / radius, in in/s². Past what they can give, the robot slides outwards, and odometry without a sideways tracking wheel doesn't see it. What they can give is the robot's own. Omni wheels start to slide somewhere from 10 to 30 in/s², depending on how many there are and how well their rollers grip; with a pair of traction wheels in the middle it is about 70.

So it is a number in the config, and every motion that curves slows down for its bends by it:

```cpp
.maxLateralAccel = 13.0f,  // ChassisConfig: in/s² sideways, 0 = no limit (the default)
```

A motion's own `maxLateralAccel` takes its place for that motion, for a bend that may slide (30, or -1 for no limit) or mustn't (8). `chassis.setMaxLateralAccel()` changes the robot's from the next motion on.

It trades time for accuracy, and how much depends on the wheels. In the simulator, 1239E's six-bar (six omni wheels) and the same robot with traction wheels in the middle, on odometry alone. How far each motion really ended from its target, and how long it took:

| | Six omni, no limit | 20 in/s² | 13 in/s² | Traction, no limit | 71 in/s² |
|---|---|---|---|---|---|
| `moveArc` | 10.6" in 1.0 s | 1.6" in 1.5 s | 0.9" in 1.8 s | 1.1" in 0.9 s | 0.8" in 1.0 s |
| `moveBoomerang` | 7.2" in 1.4 s | 0.9" in 2.4 s | 0.4" in 2.7 s | 0.6" in 1.4 s | 0.4" in 1.5 s |
| `moveToPoint` | 2.3" in 1.2 s | 1.0" in 1.2 s | 0.7" in 1.2 s | 1.0" in 1.2 s | 0.9" in 1.2 s |
| `moveThrough` | 5.7" in 2.2 s | 1.2" in 2.8 s | 0.6" in 3.3 s | 0.5" in 2.1 s | 0.5" in 1.9 s |

(13 and 71 are what vexsim works out for the two. Means of 15 to 24 runs a cell, over 5 to 8 targets. By the robot's own odometry the misses average an inch or less in every cell: it doesn't see the rest.)

- **To find a robot's number,** drive the same arc at 10, 15, 20 and 30 (`moveArc(24, 24, -24, 0, {.maxLateralAccel = 15})` from (0, 0) facing +Y) and tape where it ends each time. The largest that still ends where odometry says is the one. For a robot vexsim has a config of, `vexsim calibrate ROBOT.yaml` prints what the simulated one can hold, to start from.
- **Localization** (MCL, RCL or a sideways tracking wheel) sees a slide and the motion corrects it at the end, so a robot that has one can take its bends faster than one that hasn't.
- **Straight lines and turns in place** have no bends: the limit doesn't touch them. A motion that begins facing away from where it goes turns first and then drives.
- **`minSpeed` goes before the limit.** A chained motion never drives slower than that, in a bend either.

### Planned motions

The other motions answer where the robot is: full power until it is close, then less. `movePlanned`, `movePlannedArc` and `movePlannedDistance` know the whole way before they set off: how fast each bend may be taken, when to brake, and the volts for that. The robot is then held to its plan, which slows down or waits for one that falls behind. So it keeps nearer its line, and takes about as long each time as the plan says. They are vexsim's own motions, so a routine drives what vexsim's autonomous maker draws.

Besides a track width measured well, they need two things in the config:

```cpp
.maxLateralAccel = 13.0f,  // how hard the wheels hold the robot in a bend (0 is taken as 20 here)
.driveModel = {.kS = 0.56f, .kV = 0.154f, .kA = 0.0173f, .kT = 0.63f},  // how the drive answers voltage
```

A side whose wheels go v in/s and speed up at a in/s² takes kS + kV v + kA a volts, and kT more on the outside of a turn. `vexsim calibrate ROBOT.yaml` works both settings out from vexsim's config of the robot and prints them as C++ to paste; with a log of the real robot after the config, it fits them to that. Up to 15% off hardly shows. Left at 0 the planned motions still work, a little less exactly. `DriveModel` also has the top speed and acceleration they plan with (0: 80% of the drivetrain's, and 120 in/s²).

| `PlanParams` | Default | Meaning |
|---|---|---|
| `forwards` | `true` | `false` drives it backwards |
| `maxVelocity`, `maxAccel` | 0 | in/s and in/s²; 0 = the drive model's |
| `maxLateralAccel` | 0 | in/s² sideways in a bend; 0 = the robot's, or 20 if it has none |
| `startVelocity`, `endVelocity` | as fast as it goes, 0 | in/s; with an `endVelocity` it hands over to the next motion at that speed and ends `Passed` |
| `maxVolts` | 10.5 | the most the plan asks of a side; what's left of the battery's 12 or so puts errors right |
| `maxJerk` | 0 | in/s³: how fast a straight line's acceleration may change (an S-curve); 0 = at once. `movePlannedDistance` alone |
| `targetTolerance`, `headingTolerance` | 1", 3° | (`settleAt`: 0.5", 3°) |
| `earlyExitRange` | 0 | ends it this far from the target, without stopping |
| `settle`, `timeScaling` | `true` | come to rest on the target and put right what's left; let the plan wait for the robot |
| `ltv`, `bBar`, `zeta` | `true`, unset | the regulator worked out for the plan holds the robot to it; `false`, or either gain, has RAMSETE's law do it (2 and 0.7) |

### Which one for a path

`moveThrough`, `movePurePursuit` and `movePlanned` drive the same path through the same points:

- **`moveThrough`** is the one to start with. Its gains are those that turns and drives are tuned with, and it needs nothing else from the config but a bend limit.
- **`movePlanned`** keeps nearest to the path, and takes about as long each time, whatever the robot's friction. It wants a drive model.
- **`movePurePursuit`** is the easiest to understand, with one number. A short `lookahead` keeps closer to the path, a long one cuts corners.

A path sets off the way the robot faces, so one to a point behind it starts with a loop no robot can follow. All three turn to it there and go on, forwards or backwards, so there is no need to turn first. (`moveThrough` leaves the loop out once it gets no further on it, about 0.3 s after it starts.) They keep 1 to 2" from the path on their way round, `movePurePursuit` 6 to 7". Where either end of the robot may lead, driving such a path backwards saves the turn.

In the simulator, on 1239E's six-bar with its limit of 13 in/s², with traction wheels in its middle (71), and as its logs show it (heavier, and with rollers that grip and scrub more: 32); 24 runs of 8 paths each, on odometry alone. The time, how far it really ended from its target, and how far it strayed from the path on the way (the mean of each run's worst):

| | Six omni | Traction in the middle | As its logs show it |
|---|---|---|---|
| `moveThrough` | 3.3 s, 0.6", 0.8" | 1.9 s, 0.5", 0.7" | 2.9 s, 0.6", 1.8" |
| `movePurePursuit` | 3.5 s, 0.8", 0.8" | 1.9 s, 0.5", 0.6" | 2.9 s, 1.0", 1.5" |
| `movePlanned` | 3.1 s, 0.9", 0.7" | 2.0 s, 0.4", 0.4" | 2.9 s, 0.6", 0.5" |

`moveRAMSETE` follows a list of poses you made some other way.

### Blocking, async and when a motion ends

A call blocks until its motion ends unless you pass `async = true`. A single background task runs motions in order, with at most one queued behind the running one. Calling a second async motion queues it, and a third waits until the queue has room.

```cpp
chassis.moveToPoint(48, 24, 3000, {}, true);  // returns immediately
chassis.waitUntilDist(12);                    // after 12" of driving, bends included (or when the motion ends)
intake.move(127);
chassis.waitUntilSettled();                   // until every queued motion is done
bool idle = chassis.isSettled();              // non-blocking check
chassis.waitUntilTurned(45);                  // the same for turning: after 45° from here, either way
chassis.cancelMotion();                       // stop the running motion and drop queued ones
```

A motion ends when the first of these happens:
1. **Settled:** it is within tolerance and has stopped, for 60 ms. Stopped means slower than 8 in/s and 13°/s. Speed is measured as travel over the last 30 ms, never from one 10 ms tick, which is too coarse.
2. **Stopped:** it came to rest near the target but outside tolerance (within 3× the tolerance, no longer getting closer for 200 ms). The result says how far off it ended.
3. **Chained:** with `minSpeed > 0`, it reaches or passes the target; with `earlyExitRange`, it gets that close (on its way it slows down as it would for the target, unless `minSpeed` says otherwise). Either way it ends without stopping, so the next motion takes over at speed.
4. **Timeout:** its timeout expires.
5. **Stalled:** it makes no progress for `ChassisConfig::stallTimeoutMs` (default 1000 ms; 0 disables this). This covers a pinned robot, even when the timeout is 0.
6. **Cancelled:** `cancelMotion()` is called.

Tolerances are judged on the true distance to the target. Close in, `moveToPoint` stops steering, so a robot that ends up beside its point reports the miss instead of arriving; `settleAt()` puts such a miss right.

`ChassisConfig::exits` (an `ExitConditions`) holds these numbers; `chassis.setExitConditions()` changes them from the next motion.

How the drive stops at the end:
- **A motion that isn't chained, or is cancelled,** ends with `brake()`, which applies the brake mode (`chassis.setBrakeMode()`). A 0 V command wouldn't: PROS documents that `move_voltage()` "will not respect brake modes", so a HOLD drive would roll on. In the simulator, a robot cut off at 76 in/s rolls 0.04" in HOLD and 7" in COAST.
- **A chained motion,** `Passed` or `EarlyExit`, hands straight over to a queued motion, with no stop and no 0 V tick in between. With nothing queued after it, it coasts rather than locking the wheels at speed.

A blocking call returns a `MotionResult`; an async call returns one with `exit == MotionExit::Pending`, and `chassis.lastResult()` has it once the motion is done:

```cpp
MotionResult r = chassis.moveToPoint(24, 24, 2000);
if (!r.reached()) printf("%s, %.1f in off\n", toString(r.exit), r.distanceError);
```

| Field | Meaning |
|---|---|
| `exit` | `Settled`, `Stopped`, `Passed` (chained), `EarlyExit`, `Finished` (the motion ended itself), `Stalled`, `Timeout`, `Cancelled` |
| `reached()` | true for `Settled`, `Passed`, `EarlyExit` and `Finished` |
| `distanceError`, `headingError` | inches and degrees from the target at the end; NaN where the motion has no such target (a turn has no position target) |
| `durationMs`, `exitSpeed`, `exitTurnSpeed` | how long it ran, and how fast the robot was still moving when it ended (in/s, °/s) |
| `id` | 1, 2, 3, … in the order motions were issued |

`chassis.recentResults()` returns the last 16. Printing them after a routine shows which motions lost time or accuracy. A preview keeps its own results.

Joystick input to `tank()`, `arcade()` and `curvature()` is ignored while a motion is queued or running, so a macro triggered from driver control isn't fought by the sticks.

### Finishing autonomous off the wall

The autonomous win point needs both robots off the field perimeter when autonomous ends (SC8 in the 2026-27 manual):
- `chassis.startAutonClock()` starts a clock (call it first in `autonomous()`); `autonElapsedMs()` reads it.
- `chassis.backOffFromWall(2)` drives straight away from the nearest wall until the robot's centre is 2" farther from it: forward or backward, whichever leaves it (both walls in a corner), with more travel if it meets the wall at an angle.
- `chassis.finishOffWallAt(14700, 2)` is for a route that may run long. At 14.7 s on the clock, if the robot's centre is within 10" of a wall (`onlyWithin`), it stops the running motion, backs off, and refuses the route's later motions until autonomous is over. Away from the walls it does nothing.

### Custom motions

Every movement is a `Motion` subclass ([Motion.hpp](include/FBLib/Movement_Control/Motion.hpp)): it receives the current pose every 10 ms and returns left/right commands. Your own subclasses get the same queueing, timeouts, cancellation and dry-run preview:

```cpp
class DriveForTime : public Motion {
public:
    explicit DriveForTime(float seconds) : mSeconds(seconds) {}

    MotionOutput update(const Pose& pose, float dt, const MotionContext& ctx) override {
        mElapsed += dt;
        MotionOutput out;
        out.left = 60;
        out.right = 60;
        out.done = mElapsed >= mSeconds;
        return out;  // leaving out.remaining unset opts out of the stall exit
    }

private:
    float mSeconds;
    float mElapsed = 0;
};

chassis.runMotion(std::make_unique<DriveForTime>(0.5f));
```

`MotionContext` gives a motion the shared lateral and angular PID controllers, the track width, the drivetrain's top speed, how the robot is moving (`speed`, `turnRate`, `leftSpeed` and `rightSpeed`, and whether it is `atRest`) and what the config says of the robot (`maxLateralAccel`, `drive`). A motion that sets `done` ends with `exit` (default `Finished`). Optional `MotionOutput` fields bring in the other exits:
- `remaining`: wheel travel still needed, in inches. The stall exit needs it.
- `restartProgress`: set it on the tick a motion enters a phase with work it didn't count before (RAMSETE's settle does, when it has to aim); the stall and "Stopped" exits then measure progress from there.
- `underway`: set it while the robot drives on as it should though `remaining` doesn't shrink, on a way round. Those exits wait, but what was left at the least still counts.
- `proximity`: `Far`, `Near` or `InTolerance`. With it, the motion settles like the built-in ones; `proximityOf(error, tolerance, ctx.nearFactor)` computes it.
- `distanceError`, `headingError`: copied into the result.
- `brakeLeft`, `brakeRight`: hold that side still instead of driving it, as a swing's pivot side is, whatever the brake mode.
- `planX`, `planY`: where the motion's own plan has the robot now, if it has one: the simulator scores how closely the robot keeps to it.

A motion can also say what it aims for by overriding `goal()`, which returns a `MotionGoal`: a name, the target position or heading, and the tolerances. The built-in motions do. Nothing on the robot reads it; in the [simulator](#simulating-with-vexsim) it is what each motion's true error is measured against.

The helpers in Motion.hpp mix lateral and angular commands into left/right (`mixDrive`, positive angular = counter-clockwise), apply a minimum speed (`applyMinSpeed`; given the direction of the target, it also turns a braking command into `minSpeed` toward it, as the built-in motions do when chained), and say how fast a bend may be taken (`bendSpeed(bendLimit(own, ctx), curvature, ctx)`). `turnedRound()` lets a motion written for driving forwards drive backwards: give it the pose and the context turned round, and turn its output round. `PoseSettle` (Settle.hpp) is the end the built-in motions come to rest on a pose with.

## Localization

### Odometry

Odometry runs in its own task at 100 Hz from the moment the `Chassis` is constructed.

- **Heading:** the IMU is authoritative for rotation. Each update adds the IMU's change in rotation to the pose heading, so `setPose()` and `setHeading()` decide which way the robot faces on the field, and the IMU tracks every turn from there. After `calibrate()` the heading follows the IMU: VEX 0° = +Y.
- **Forward distance:** the average of `vertWheelCollection`; without tracking wheels, the drive motor encoders (set `OdomSensors::drivetrain`); otherwise none. Each motor's encoder is converted to the wheel by its own ratio, so a drive can mix 11 W and 5.5 W motors: a 5.5 W motor is a fixed 200 rpm, so give it green gearing (`set_gearing(pros::MotorGears::green, index)`) for PROS to report its degrees right. `drivetrain.motorWatts()` totals the drive (R11 allows 55 W).
- **Sideways distance:** the average of `horizWheelCollection`; a tank drive's motor encoders can't measure it.

**Where the tracking centre goes.** Every offset (tracking wheels, distance sensors) is measured from one point of the robot, its tracking centre, and that is the point the poses are of. Take the point the robot turns about on the spot:
- the middle between the wheels, if the front and the back have the same ones;
- between the traction wheels, if only the front or only the back has them. The robot turns about that end, 4.75" from the middle of 1239E's wheelbase.

Without a sideways tracking wheel, odometry takes it that this point never goes sideways, which is only true there. And turning onto a target swings any other point off it again. In the simulator, with traction wheels at one end, MCL on and the tracking centre in the middle of the robot, 5 of 32 `moveArc` calls settled, and they ended 3" off on average; with the tracking centre between those wheels 30 of 32 did, 0.6" off. (With a sideways wheel, the chassis measures where the robot turns whenever it turns on the spot, and the motions that come to rest on a pose go by that: 30 of 32 then settle even with the tracking centre in the middle.)

Tracking wheels can use V5 Rotation sensors or ADI encoders:

```cpp
pros::Rotation vertRot(5);
pros::Rotation horizRot(-6);                        // negative port = reversed
TrackingWheel vertWheel(vertRot, 2.75f, 1.5f);      // 2.75" wheel, 1.5" right of center
TrackingWheel horizWheel(horizRot, 2.75f, -3.0f);   // 3" behind center

OdomSensors sensors{
    .vertWheelCollection = {&vertWheel},
    .horizWheelCollection = {&horizWheel},
    .imuCollection = {&imu},
};
```

- **Sign conventions:** vertical wheels must read positive driving forward, and horizontal wheels positive moving **left**. Reverse the sensor if one reads the wrong way.
- **Offsets:** a vertical wheel's offset is how far it sits right (+) or left (-) of the tracking center; a horizontal wheel's is how far ahead (+) or behind (-) it is. Odometry uses them to cancel the travel a wheel registers while the robot turns in place, so measure them.

V5 IMUs often under-report rotation (for example 354.25° for a full turn). Correct it in one of two ways, never both:
- `ScaledIMU imu(15, 360.0, 354.25);` in place of `pros::Imu`.
- `OdomSensors::imuScaleFactor = 360.0f / 354.25f;` with a plain `pros::Imu`.

### MCL and RCL

Both use V5 distance sensors to correct the odometry **position**. They never change the heading.

| | How it works |
|---|---|
| **MCL** | A particle filter (1024 particles by default, up to 2048), every 25 ms while driving and 35 ms stopped. Each particle is a possible (x, y); the heading is odometry's. Particles move with odometry, and their weights multiply by how well each distance reading matches a ray cast against the walls and the season's field map. It pulls odometry toward the weighted mean: 35% of the gap per update while driving, 17.3% stopped. Ported from team 1239E's 2026-27 code, tuned on their robot's logs. |
| **RCL** | Each sensor that points squarely at a wall gives one coordinate (east/west walls → X, north/south → Y). At 25 Hz RCL takes a fix per axis from the mean of the readings within `maxDelta` (4") of its estimate, skipping fixes that would move it less than `minDelta` (0.5"). Between fixes the estimate follows odometry, and odometry is pulled toward it at up to `maxSyncPerSec` (3"/s). |

```cpp
pros::Distance frontDist(1), leftDist(2);

ChassisConfig config{
    // up to MAX_DISTANCE_SENSORS (8); slots may be left empty
    .distanceSensors = {&frontDist, &leftDist},
    // matching mounts: x forward, y left, theta = pointing angle (rad)
    .sensorMounts = {{
        {6.0f, 0.0f, 0.0f},     // front: 6" ahead of center, pointing forward
        {0.0f, 3.5f, HALF_PI},  // left: 3.5" left of center, pointing left
    }},
    .useMclTracking = true,     // and/or .useRclTracking
};

Chassis chassis(drivetrain, sensors, config);

void autonomous() {
    chassis.setPose({-48, -60, vexToStdRad(0)});
    chassis.startTracking();   // starts MCL/RCL tasks for the enabled systems
    // ...
}
```

Wall resets need no tracking task:
- `chassis.resetFromSensor(slot)` sets X or Y from one sensor facing a wall, and re-centres MCL and RCL on the result. Use it at the start of a route, for example. `resetFromSensor(slot, 200)` averages the sensor's readings over 200 ms first (the robot must keep still).
- `chassis.rcl().accumulateFor(ms)` averages every sensor's readings for `ms`, takes one RCL fix from the averages and moves odometry to it. While RCL tracking runs, `startAccumulating()` and `stopAccumulating()` do the same around other work.

Field geometry:
- **Walls:** the 140.4" × 140.4" perimeter is built in.
- **The season's elements, for MCL and RCL at once:** `FieldObstacles` ([Field_Obstacles.hpp](include/FBLib/Tracking/Field_Obstacles.hpp)). Declare the elements once, as lines and circles, each with the sensors that see it and the group it comes and goes with. Attach them to the chassis, then change what the sensors can see with `setVisible(group, visible)`:

  ```cpp
  FieldObstacles::Layout layout;
  layout.defineGroup(0, "scored alliance base 0", false);  // seen once scored; also vexsim's element
  layout.addRect(-47.0f, -23.5f, 5.0f, 5.0f, {.group = 0});
  layout.addCircle(0.0f, 0.0f, 1.594f);                   // always there, every sensor
  layout.addPolyline({{70.5f, 56.75f}, {66.5f, 56.75f}, {66.5f, 60.75f}, {70.5f, 60.75f}}, false,
                     {.seenBy = FieldSeenBy::Universal});  // a match loader against a wall
  FieldObstacles field(layout);

  field.attach(chassis);      // in initialize()
  field.setVisible(0, true);  // in a routine: something is scored on the base
  field.resetVisibility();    // each group as it starts, at the start of autonomous
  ```

  Each change reaches all of these together, so MCL and RCL work from the same field:
  - **MCL** gets the elements as its field map and each group as a field group. A particle expects each reading to end at the first thing the beam hits, searched in tiers, each only if the one before hits nothing:
    1. elements at the sensor's height: those `SeenBy::All` (the default), and `SeenBy::High` ones for the sensors set in `mclConfig.highSensors` (bit i = slot i) or `SeenBy::Low` ones for the rest. A low goal base passes under a high sensor's beam.
    2. `SeenBy::Universal` elements, which every sensor sees.
    3. the walls.

    An earlier tier's hit counts even when a later tier's is nearer, so the universal tier suits elements against the walls, such as match loaders. `chassis.mcl().expectedReading(pose, slot)` gives what a sensor should read at a pose, for checking the map against real readings.
  - **RCL** only trusts readings of a wall. It skips a reading whose beam passes within `rclMargin` (1.5") of a visible element on its way to the wall: the beam is only placed as well as the pose that places it. An element only blocks the sensors that see it. (`blocksRcl = false` lets RCL read past one.)

    MCL can afford a wrong guess about what a sensor sees: a reading its map can't explain costs each particle a bounded factor. RCL can't: it takes a reading of an element for the wall, and a wall reset moves the robot by all of it. So where the map assumes the sensors don't see something that is there, such as a low base they're thought to pass over, declare it for RCL alone (`inMclMap = false`): RCL keeps clear of it, and MCL's map stays as it is.
  - **The vexsim simulator:** a group's name is the simulated field's element of that name, which leaves or returns with it. On the robot this does nothing.

  `field.setExclusions(&lines, &circles)` gives both the same exclusion zones, tested the same way: each ignores a sensor whose beam (out to MCL's `maxSensorRange`, past the wall) crosses one, the beam placed by its own estimate. Use them, for example, to keep the readings on the robot's own side of the field. The [vexsim simulator](#simulating-with-vexsim) draws MCL's on its field, in red. During a path preview, `setVisible()`, `resetVisibility()` and `setExclusions()` change nothing. Once it is attached, change the field only through it: the setters below change one filter and leave the other behind. (`main`'s template declares the 2026-27 field this way. This branch's program keeps 1239E's: [configs.hpp](include/custom/configs.hpp) has its MCL map and RCL obstacles, which `initLocalization()` hands to each filter, and `setAllianceBaseScored()` and `setPinAndCupDisability()` change MCL's field groups and the simulated field.)
- **One filter at a time** (what FieldObstacles calls): `chassis.mcl().setFieldMap(map)` sets MCL's map (`lowLines`, `highLines`, `universalLines` and the same for circles; tiers as above). `chassis.mcl().setFieldGroup(group, present)` adds or removes the elements tagged with a `group` (0-63) mid-match, and `chassis.mcl().setObstacles(&lines, &circles)` sets MCL's exclusion zones. For RCL, `chassis.rcl().setFieldBlockers(...)`, `setFieldGroup(...)` and `setExclusions(...)` do the same.
- **RCL obstacles of your own:** a reading only counts if no obstacle lies between the sensor and its wall, wherever the reading ends. Add them, such as a robot you know is parked there, with `chassis.rcl().addLineObstacle(...)` or `addCircleObstacle(...)`. A lifetime in ms makes one temporary, and `disableSensorFor(slot, ms)` leaves a sensor out for a while: both run out by the clock, whether or not RCL's tracking runs. `clearObstacles()` removes these, and leaves the field's alone.

Which readings MCL uses, and how much it trusts them (`ChassisConfig::mclConfig`):
- **Ignored:** readings over 2000 mm (9999 means nothing in range; the sensor returns some readings out to about 2600 mm, but they're unreliable) or under 10 mm; over 200 mm with confidence under 20 (1239E found those a median 23" short); a beam meeting a wall more than `maxWallAngle` (50°) off square, which reads short; and per sensor, `nearCuts`: readings closer than some distance of something small, which is the robot itself (a claw or lift in front of the sensor). `chassis.mcl().sensorStatus()` says why each reading was or wasn't used; in the [vexsim simulator](#simulating-with-vexsim) the beams it left out are drawn fainter, and the app's readout of the sensors says why.
- **Sigma:** 0.787" up to 200 mm; beyond, 5% of the reading, scaled by the sensor's confidence. The more readings at once, the larger each sigma (`sensorCountScaling`), so the filter isn't overconfident.
- **Misses:** a reading's likelihood is a Gaussian plus `faultTolerance` (0.20), so a reading nothing on the map explains, such as a robot in the beam, costs every particle about the same instead of pulling the estimate. A reading longer than the wall a particle expects (by over 1") can't be another robot, so it gets only `longReadingTolerance` (0.05).
- **Timing:** 1239E measured readings 20-25 ms behind a wheel read made at the same moment, so each is compared from where the robot was `sensorLagMs` (20) earlier. FBLib compares them with odometry, which trails such a read by a few ms, but 20-25 ms still worked best in the simulator. The estimate, in turn, is compared with odometry's pose as the update began: an update takes a Brain some milliseconds, and what the robot drives meanwhile is no error.
- **Particles** off the field (past 65.2") or over `maxDistFromOdom` (14") from odometry can't be the robot. If no particle explains anything, the filter starts again around odometry (`collapseSpread`, 4").
- **A slide odometry can't see.** Shoved, or thrown out of a bend, a robot moves where it has no tracking wheel to tell. The particles keep up with a slow slide. A fast one leaves them behind, and then none explains the readings better than another. A reading longer than the wall it should have met gives that away (a beam can't pass through a wall, where a short reading may be a robot in the way), and while there is one the particles spread by `missedSlideNoise` (2" an update) along each axis without a tracking wheel, until they find the robot. In the simulator, 1239E's six-bar was shoved sideways for 0.4 s at 20 to 60 in/s: seconds later its position was still over 4" off in 17 of 144 runs without this, and in 4 with it. With traction wheels in the middle it was in none either way. On routes without a shove the difference is within chance.
- **Pushing against a wall or a goal** doesn't lose the robot for good: after 1 to 3 s of it, 0 to 60° off square, its position was right to 4" again in all of 912 runs once it drove off. But a robot that slides along a wall while it pushes can be a foot off (13" at worst) for as long as no sensor sees along that wall, and nothing on board can know it. So don't aim by the pose straight after: back off first, where sensors see a wall in both directions. That took 0.3 s at the median and 1.2 s at most. A sideways tracking wheel sees the slide itself.
- **Cost:** each beam is only tested against the map pieces it can reach from where the particles are. One update of the template's route (on `main`) takes 0.09 ms at the median and 0.25 ms at worst on a desktop PC; 1239E's 2048-particle filter took 3.3-6.5 ms on the Brain. `chassis.mcl().stats()` reports the real update time (median, p95, max), the real period, N_eff, resamples and re-seeds: check them on your Brain. The task always sleeps at least `minPauseMs` (15) between updates, so it can't starve odometry and the motions. In a project with vexsim's logger (`vexsim logger add` copies `vexsim_log.hpp` in), MCL tells it how long each update took: a log from the robot then has what vexsim's test of a Brain's speed compares, with no line of yours.
- `chassis.mcl().setSyncing(false)` stops it pulling odometry (say, while pushing another robot), and the filter keeps running.
- **A log of every update:** `chassis.mcl().startLog(MclLog::nextPath(), options)` writes each update to the SD card: every sensor's reading, confidence, object size and whether it was used, the estimate, and the filter's state (N_eff, resamples, the motion it applied). The format and the numbering (`mcl_log<N>.1239e`) are team 1239E's, so their visualizer reads FBLib's logs, and so does the [vexsim simulator](#simulating-with-vexsim): it plays a log beside a simulated run, replays its path, and `vexsim mcl-stats` scores the sensors and the filter from it. A task of the log's own does the writing, so an update only queues its entry. With no card in, `nextPath()` is empty: log nothing. `setLogMarker(n)` puts a number of yours in every update from then on, to find a moment of the routine ([MclLog.hpp](include/FBLib/Tracking/MclLog.hpp) has the format).
- **Random numbers:** the filter seeds itself from the hardware, so no two runs draw the same particles. `mclConfig.seed` (any number but 0) makes it draw the same ones every time, for a test that must repeat. In the simulator the run's seed does that.

**Calibrating distance sensors.** V5 distance sensors can read a few percent off, each its own way. Measure each sensor at three or more distances with a tape measure (a fit against MCL's own position is circular), then fit and enter it; MCL and RCL both use it:

```cpp
// {reading, true distance} in inches
SensorCalibration front = SensorCalibration::fit(std::vector<std::pair<float, float>>{
    {12.6f, 12.0f}, {31.4f, 30.0f}, {62.3f, 60.0f}});
config.sensorCalibration[FRONT] = front;  // true = reading x scale + offset
```

## Autonomous selector and path preview

```cpp
AutonSelector selector;  // globals: the screen keeps pointers to both
PathPreview preview;

void leftSide() {
    chassis.setPose({-48, -60, vexToStdRad(0)});
    chassis.moveToPoint(-48, -24, 2000);
    if (!chassis.isDryRun()) intake.move(127);  // don't run mechanisms during a preview
}

void initialize() {
    chassis.calibrate();
    selector.registerAuton("Left side", leftSide);  // up to 16 routines
    selector.init();                                // builds and shows the selector screen
    preview.init();                                 // field square behind the buttons
    selector.enableDryRun(chassis, preview);        // preview on every selection change
}

void autonomous() {
    selector.runSelected();
}
```

The field preview fills the middle 240×240 square of the 480×240 screen. It shows the field image passed to `preview.init()`, or else the 24" tiles as a grid:
- **Left column:** the routine name, a button that cycles through the routines, and a status line.
- **Right column:** buttons for alliance color (none/red/blue), Match/Skills mode and Recal.

A routine can also register itself from its own file, so that adding one changes only that file. Put `FBLIB_AUTON` after the function, at namespace scope in a `.cpp` file ([Routines.hpp](include/FBLib/Auton_Selector/Routines.hpp)):

```cpp
void rightSide() {
    chassis.setPose({48, -60, vexToStdRad(0)});
    chassis.moveToPoint(48, -24, 2000);
    wait(500);  // FBLIB::wait(): skipped in a preview
}
FBLIB_AUTON("Right side", rightSide);
```

`init()` lists these after the routines `registerAuton()` gave it, in the order they were registered (within a file, top to bottom), and leaves out a name it already lists. The 16-routine limit counts both.

How the controls behave:
- **Recal:** recalibrates the IMU, which takes about 2 s. It needs the chassis passed to `enableDryRun()`.
- **`runSelected()`:** does nothing until an alliance is chosen, unless Skills mode is on. The status line reminds you.
- **`onSelectionChanged(callback)`:** runs your callback after every change.
- **From code:** `select(index)` or `select("Left side")`, `setAlliance(Alliance::RED)` and `setSkills(true)` choose what the buttons choose, from any task; the screen and the preview follow. `select()` returns false if there is no such routine. Use them for a default, or a jumper on a three-wire port. In the simulator, where nobody can tap the screen, the run chooses ([sim/](sim/README.md#settings)).

To preview, the selector calls your routine in **dry-run mode** from a background task. It does this at start-up and whenever the routine, color or mode changes, since a routine may read `getAlliance()` or `isSkills()` to mirror its path.
- **Simulated, not executed:** its drive motions run against a simulated robot, and `setPose()` and `getPose()` act on the simulated pose.
- **Recorded:** the path is drawn in green, with a yellow arrow for the robot at the start and a red dot at the end.
- **Isolated:** dry-run applies only to the preview task. A real motion from autonomous or driver control is unaffected, and `isSettled()` in other tasks ignores the preview.
- **Only when safe:** under competition control, previews and Recal wait until the robot is disabled. They also wait while a real motion is running.

The routine itself really executes, so:
- Anything that isn't a chassis motion, such as intake motors or pneumatics, really happens unless you guard it with `chassis.isDryRun()`.
- A `pros::delay()` really waits, but only in the preview task, so the screen stays responsive. `wait(ms)` (`FBLIB::wait`) pauses like it, except in a preview, where it returns at once.
- A loop that waits for a sensor (a game object in the intake, say) would never end in a preview. Guard it with `chassis.isDryRun()` too, or every later preview and Recal waits behind it.

`PathPreview` also works on its own:
- `setPath(waypoints)` then `draw()` shows a path.
- `drawRobot(pose)` moves the robot arrow.
- `animate(speed)` plays the path back (10 = real time). It returns immediately.
- `init(fieldImage)` takes an optional LVGL image for the background, stretched to the field square. Frame it like the preview: 144" across, the field centre in the middle, +Y up. A 240×240 RGB565 C array, like [field_image.c](src/custom/field_image.c), is drawn as is. A PNG or JPEG also works, but PROS's LVGL has no image cache, so it would be decoded again on every redraw.

**Threading.** PROS runs LVGL in its own display task without a lock. An LVGL call from another task while that task is drawing can hang the program. So the selector and preview build their widgets only in `init()`, which you call from `initialize()`. After that they change the screen only from the display task. Their other methods just record the request, so you can call them from any task.

## Six-bar branch

On this branch, [src/main.cpp](src/main.cpp) with [include/custom/](include/custom), [src/custom/](src/custom) and [src/auton.cpp](src/auton.cpp) is team 1239E's own program for their six-bar robot: their `six-bar` branch at 6e8f735 (December 7, 2026), which ran on LemLib 0.5.6 with the team's own MCL, RCL and selector, with the route changes they made after their competition of December 8 (686fe20) and the sensor places of December 26 (a145d46). The files, names, numbers and routes are theirs. Code was only changed where FBLib does the job differently; [What changed for FBLib](#what-changed-for-fblib) lists every such change. (`main` has FBLib's competition template instead.)

The robot: 2.75" wheels at 450 rpm with three motors a side, the first of each a 5.5 W motor; one vertical tracking wheel; six distance sensors, the back two angled 45° at the corners; a six-bar lift (motor 19, plus 20 for skills), a claw with grippers and rollers, a front intake and a wedge.

| File | Contents |
|---|---|
| [configs.hpp](include/custom/configs.hpp) | Ports, the PID gains (in LemLib's units, converted for FBLib), drive curves, sensors and their mounts, MCL and RCL settings, the field map, RCL obstacles and the MCL obstacle sets |
| [auton.cpp](src/auton.cpp) | The routes: `left5pin`, `left5pinElims`, `left5pinAWP`, `left4pin`, `left4pinElims`, the five `right` ones, `soloAWP`, `skills`, `testPid` |
| [auton_selector.hpp](include/custom/auton_selector.hpp) | `AutonCollection`: the ten routines in the selector, as `L_5P`, `L_5P_E`, `L_5P_A`, `L_4P`, `L_4P_E`, `R_5P`, ... |
| [lift_control.cpp](src/custom/lift_control.cpp) | Front intake, claw (homing, `clawListen`), lift (PID hold, software hard stop, stall-detecting reset), wedge, and the driver's buttons (`updateLiftMotors()`). Heights and claw positions are in [lift_control.hpp](include/custom/lift_control.hpp) |
| [util_funcs.cpp](src/custom/util_funcs.cpp) | Drive helpers, the routes' LemLib-timed motions, displays, `startMcl()`, the MCL log, the PID tuner |
| [main.cpp](src/main.cpp) | The PROS lifecycle |

**Selector.** FBLib's selector shows the ten routines, with a preview of the selected one on the field. Its buttons do what the six-bar's did: Color, Routine, Match/Skills and Recal. With Skills on, `skills()` runs, whatever routine is selected. In Match mode nothing runs until a color is picked (the six-bar's ran without one).

**Driver control** (tank drive, coasting):
| [sim/](sim/README.md), [.vexsim/](.vexsim) | The robot and the 2026-27 field for the vexsim simulator, benchmarks of single motions, and the saved runs and sweeps of the routines |

| Button | Action |
|---|---|
| R1 / R2 (hold) | Lift up (stops at the hard stop) / down (76 with both lift motors, else 127). On release the PID holds that height. Either one cancels a lift reset. |
| Up | Lift to `TOGGLE_STACK` |
| Down | Toggle the wedge |
| L2 (hold) | On the press, reset the lift to the bottom. While held: claw closed, front intake and claw rollers in. On release the rollers keep pulling at 50 rpm. |
| L1 (hold) | Claw open, rollers out |
| B (hold) | Claw open, rollers stopped, front intake out |
| Right (hold) | Claw open, front intake in, rollers in at 50 rpm |
| Y (hold) | Claw open wide (200°) |
| Left + A | Emergency: stop the intakes, re-home the claw, reset the lift |

With none of L2, L1, B or Right held, the front intake stops.

### What changed for FBLib

Chassis and motions (LemLib's become FBLib's):
- **Objects:** `lemlib::Chassis`, `Drivetrain`, `OdomSensors`, `TrackingWheel`, `ExpoDriveCurve` and the `ControllerSettings` become FBLib's `Chassis`, `Drivetrain`, `OdomSensors`, `TrackingWheel`, `DriveCurve` and `ChassisConfig`, with the same numbers. The six-bar's `ScaledIMU` class is FBLib's `ScaledIMU`.
- **Gains:** `lateral_controller` (10, 0, 20) and `angular_controller` (3, 0, 19.5) keep LemLib's units and are converted: FBLib takes the derivative per second instead of per 10 ms update, and turn errors in radians, so lateral kD becomes 0.2, angular kP 171.9 and kD 11.17. FBLib smooths the derivative by default, and the drive keeps that: with these same gains, `main`'s template settled its turns better with it in the simulator. LemLib's exit ranges, anti-windup and slew were all 0 and have no counterpart: FBLib ends a motion by its exit conditions.
- **Poses:** `chassis.setPose(x, y, deg)` becomes `chassis.setPose({x, y, FBLIB::vexToStdRad(deg)})`. `Pose.theta` is in radians, so the displays, `shake()` and the tuner convert headings to VEX degrees.
- **Motion timing:** the routes were tuned on LemLib, where a motion ran for its whole timeout (exit ranges of 0) unless chained, a motion call first waited for the previous motion to end, and an async call returned 10 ms after starting. FBLib ends a motion once it settles, and an async call queues and returns at once, which would move every lift and claw action earlier. So the routes call `moveToPoint()`, `turnToPoint()` and `turnToHeading()` from [util_funcs.cpp](src/custom/util_funcs.cpp) instead of `chassis.moveToPoint()` and so on. Those run FBLib's motions on LemLib's schedule: a robot that settles early holds still until the motion's time is up.
- **Short approaches:** within 7.5" of its target, LemLib's `moveToPoint()` stops steering and only drives along its heading. FBLib's turns in place until it is aimed, and that close to the point the bearing can be anywhere. The routes often approach a goal twice in a row (`moveToPoint(47, 23, ...)` then `moveToPoint(47, 23.5, ...)`): on FBLib's `moveToPoint()` the robot could spin with a pin over the goal. So a `moveToPoint()` that starts within 7.5" of its target runs FBLib's `moveDistance()` by the distance along the heading, as LemLib drove it.
- **Early exit range:** LemLib ignores a move's `earlyExitRange` without a `minSpeed`, while FBLib would end the move early. The wrapper drops it in that case. (No route has one.)
- **Turn parameters:** `{.forwards = false}` becomes `{.offset = 180}`. `lemlib::AngularDirection::CW_CLOCKWISE` and `CCW_COUNTERCLOCKWISE` become `FBLIB::TurnDirection::CW` and `CCW`. A chained turn's `.earlyExitRange = 3` becomes `.targetTolerance = 3`: FBLib's turns have no early exit range, and a chained one ends inside its tolerance.
- **Relative moves:** `moveForward()` and `moveBackward()` use FBLib's `moveDistance()`, which measures from where the robot is when the motion starts. LemLib's `moveToPoint()` aimed at a point worked out when the function was called.
- **Driver control:** `opcontrol()` starts with `chassis.cancelMotion()`, because FBLib ignores the sticks while a motion runs. LemLib let a motion left over from autonomous fight them.
- **End of a motion:** a motion ends once the robot has settled at its target, has come to rest close to it (Stopped), or has made no progress for a second (Stalled). The drive then holds with its brake mode (HOLD in autonomous) until the motion's time is up. With exit ranges of 0, LemLib kept driving at the target, or pushing against whatever stopped the robot, until the timeout, and then set 0 V.

MCL and RCL (the six-bar's become FBLib's, which were ported from them on December 4):
- **Objects:** `MclMain` and `RclMain` become `chassis.mcl()` and `chassis.rcl()`. The MCL constants go into `chassisConfig.mclConfig` (2048 particles and their resample thresholds, the FRONT and BACK near cuts), and the RCL settings into `rclConfig`. The six-bar listed the sensor mounts twice, once in `MclTracking.hpp` and once in the `RclSensor` objects: they become one `sensorMounts` list.
- **Field map:** the same arrays move from `MclTracking.hpp` into [configs.hpp](include/custom/configs.hpp) and are handed to FBLib's MCL as a `FieldMap`. Scored alliance bases and taken pins are FBLib field groups. `initLocalization()`, a new call in `initialize()`, sets the map and marks the alliance bases unscored. It also adds the RCL obstacles to FBLib's RCL; the six-bar's registered themselves.
- **Calls in the routes:** `MclMain.setObstacles(...)` becomes `setMclObstacles(...)`. `MclMain.setAllianceBaseScored(...)` and `MclMain.setPinAndCupDisability(...)` keep their names without `MclMain.`. `MclMain.stopSyncing()` and `startSyncing()` become `stopMclSyncing()` and `startMclSyncing()`. They take FBLib's MCL lock, so one that comes while the filter is updating waits for it (a few ms on the Brain); the six-bar's just set a variable.
- **`startMcl()`:** `RclMain.updateBotPose(&front_rcl)` and the like become `chassis.resetFromSensor(FRONT)`. FBLib's `setPose()` moves the RCL estimate along, so `RclMain.setRclPose()` is gone.
- **SD-card log:** the six-bar's MCL wrote the log from inside each update. FBLib's MCL has no logger, so a task writes the same lines after each FBLib update, in the same format. Values FBLib doesn't report are `nan`: the particle line, `d_vert`, `d_horiz`, `d_theta`, the `set_pose()` count and the update's compute time. The sensor positions come from the estimate after the update rather than before it, the sensors' confidence, size and velocity are read as the line is written, and the chassis speed is the change since the previous line. SCREEN mode prints FBLib's median compute time where the six-bar printed each update's, with `pros::lcd`, whose screen FBLib's selector covers.
- **Helpers:** `Tracking_Util.hpp` keeps only `Timer`. Its conversions and constants, and `fast_trig.hpp`, are FBLib's.

Selector:
- **Buttons:** FBLib's `AutonSelector` replaces the six-bar's own buttons. `AutonCollection` is kept and registered with it, and Skills runs `skills()` (in the preview too). `allianceColor`, `autonCount` and `runningSkills` are kept and follow the selector, so the lift still halves its heights in skills.
- **Match mode:** FBLib's selector runs nothing until a color is picked. To run without one, as before, call `selector.forceRunSelected()` in `runAuton()`.
- **Previews:** the selector previews a route by running its code in a dry run, so the routes must not move anything real:
  - The mechanism functions in [lift_control.cpp](src/custom/lift_control.cpp), the MCL calls and `startMcl()` do nothing in a dry run.
  - `pros::delay()` in the routes becomes `wait()`, which skips the wait in a preview.
  - `leftMotors.move(a); rightMotors.move(b);` becomes `drive(a, b)`, which skips it in a preview.
  - The routes' `chassis.setBrakeMode(HOLD)` and `enableLiftPID = true` only run outside a preview. `autonomous()` sets both before the route anyway.

Lift and tuner:
- **Lift PID:** `lemlib::PID liftPID(1.2, 0, 0.5)` becomes FBLib's `PID` with kD 0.01, per second instead of per 20 ms update, and no derivative smoothing, as LemLib had none. (The lift loop is still the six-bar's own, so its PID matches LemLib's exactly; the drive's PIDs feed FBLib's motions.) `liftPID.kP = ...` becomes `setGains()`. `liftPID.prevError = error` is dropped: FBLib's `reset()` already starts without a derivative kick.
- **PID tuner:** it still works in LemLib's units and the same `/usd/PIDValues.1239e`. It hands the gains to FBLib, converted, before each move.

Project: the template's `src/robot/` and `include/robot/` are removed, its field picture moves to [src/custom/field_image.c](src/custom/field_image.c), and the host tests no longer build a template.

For the vexsim simulator (none of it changes the robot; [Simulating with vexsim](#simulating-with-vexsim) and [sim/README.md](sim/README.md) say what each is for):
- **Clock:** `Timer` ([Tracking_Util.hpp](include/custom/Tracking_Util.hpp)) reads `pros::micros()` instead of `std::chrono`'s clock: the same time on the robot, and the simulated time in a simulation.
- **Benchmarks:** `autonomous()` first runs a vexsim benchmark's task (`FBLIB::simulator::runBenchmark`), which returns at once otherwise.
- **Settings:** `tracking` (what `startMcl()` starts), `localize` (MCL started in driver control, for replaying a log) and `brake` (driver control's brake mode), each the robot's value unless a simulated run gives another.
- **The field:** `setPinAndCupDisability()` and `setAllianceBaseScored()` tell the simulated field too (`FBLIB::simulator::setElement`).
- **vexsim's autonomous maker:** the ten routines `AutonCollection` lists are registered beside their functions with `FBLIB_AUTON` under the same names (the selector lists a name once); `// vexsim:` comments say how `moveToPoint()`, `turnToPoint()`, `turnToHeading()`, `moveForward()` and `wait()` move the robot; and `moveToPoint()`'s own motion says what it aims for (`Motion::goal()`).

Porting another LemLib route into this program:
- **Poses:** `chassis.setPose(x, y, deg)` becomes `chassis.setPose({x, y, FBLIB::vexToStdRad(deg)})`.
- **Motions:** `chassis.moveToPoint(...)`, `chassis.turnToPoint(...)` and `chassis.turnToHeading(...)` become `moveToPoint(...)`, `turnToPoint(...)` and `turnToHeading(...)` with the same arguments, which keep LemLib's schedule (and `moveToPoint()` LemLib's short approaches).
- **Backwards turns:** `turnToPoint(..., {.forwards = false})` becomes `{.offset = 180}`.
- **Relative moves:** `moveForward()` uses FBLib's `moveDistance()`. It measures from where the motion starts, so it stays correct after an async motion.
- **Horizontal drift:** LemLib slows `moveToPose` for a bend by its drivetrain's `horizontalDrift`. FBLib's `Drivetrain` takes that number and does nothing with it; here `maxLateralAccel` does this, for every motion that curves ([Bends](#bends)). LemLib's d comes to 9.8 d (top speed in in/s / 127)²: on a 65 in/s drive its 2 is 5 in/s² and its 8 is 20.
- **Slew:** LemLib's is per 10 ms tick: multiply it by 100 for `ChassisConfig::slew`. (FBLib's is for the forward command alone, not for turns.)
- **Gains:** LemLib's derivative is per 10 ms tick, and its angular error is in degrees. Multiply lateral kD by 0.01. Multiply angular kP by 57.3 and angular kD by 0.573 (`lemlibLateralToFBLib()` and `lemlibAngularToFBLib()` in configs.hpp do this).
- **PID options:** LemLib's `windupRange` is an integral zone: use `PIDOptions::integralZone`. LemLib doesn't smooth its derivative; `derivativeFilter = 1` matches it exactly. In the simulator the default smoothing settled FBLib's template's turns better, so the drive keeps it here too.
- **Drive curves:** `DriveCurve` uses LemLib's `ExpoDriveCurve` formula, so the same three numbers feel the same.
- **Waits and direct motor commands:** `pros::delay(ms)` becomes `wait(ms)`, and `leftMotors.move(a); rightMotors.move(b);` between motions becomes `drive(a, b)`. Both are skipped in a preview. During a motion, a direct command was overwritten by LemLib's motion loop and is overwritten by FBLib's too.
- **Localization:** keep `startMcl()`. `MclMain` and `RclMain` calls become the ones listed above.

## Tuning

PID errors are in inches (lateral) and radians (angular); outputs are motor units. The defaults in `ChassisConfig` are lateral kP 10, kD 0.3 and angular kP 100, kD 5. They are reasonable starting points for a 450 rpm drive with 3.25" wheels.

1. **Tune the angular gains first,** with `turnToHeading`. Raise kP until turns overshoot, then raise kD until the overshoot is gone.
2. **Then tune the lateral gains,** with `moveDistance`.
3. **Check the results.** A motion only counts as settled once the robot is at rest inside its tolerance. If motions end `Stopped` a few degrees or inches off (`chassis.recentResults()`), friction is beating the P term at that error. Raise kP, or add kI. Turns need it most: in the simulator, with 1 V of friction, the default angular kP of 100 can't push the last 6°.
   - **Add `kI` if a motion stops short.** A small kI with `PIDOptions` keeps it to the last few inches or degrees (see [PID options](#pid-options)). Give it time to act: raise `ExitConditions::nearMs`, the time a robot stuck near the target is given before it ends `Stopped`. In the simulator, angular kI 600 with an 8° zone and sign-flip reset took the default gains from stopping 3.8° short to settling in 710 ms.
4. **Gain changes apply to the next motion.** `setLateralGains()` and `setAngularGains()` don't affect a motion that is already running.
5. **RAMSETE:** keep `lookaheadDist` short; long lookaheads cut corners. Raise `bBar` (2 to 4) to pull back onto the path harder, lower it if the robot weaves. The speed comes from `maxSpeed` and `maxAccel`, and is held down in a bend by `maxLateralAccel` (half of `maxAccel` where there is none): lower that if the robot runs wide there. The stop is the lateral PID's and the last foot is steered with the angular PID, so the gains tuned with `moveDistance` and `turnToHeading` set how it arrives. RAMSETE's own steering fades with the speed: on a drive that turns reluctantly, a path at a low `maxSpeed` runs wide until that last foot, and a larger `approachDist` steers more of it with the angular PID. With a `maxLateralAccel`, the robot's or the motion's, its wheels are held to the speeds it asks for as well, by what the drive motors measure, and it stays nearer its path.
   - **Simulation results:** from a start 3" off a straight path, `bBar` 2 was 0.25" off after 24", against 2" with the old default gain.
6. **Bends:** once turns and drives are tuned, find the robot's `maxLateralAccel` ([Bends](#bends)): every motion that curves goes by it.
7. **Planned motions:** give them a `driveModel` ([Planned motions](#planned-motions)). They don't use the PID gains.
8. **Boomerang:** raise `lead` for wider curves. Raising `leadDecay` straightens the approach, but leaves less room to line up the final heading.

### PID options

`ChassisConfig::lateralOptions` and `angularOptions` (and the `PID` constructor) take a `PIDOptions`:

| Field | Default | Meaning |
|---|---|---|
| `integralZone` | 0 (everywhere) | the integral only builds while the error is inside this, and is cleared outside it, so it can't wind up on the way to a far target |
| `integralLimit` | 0 (no limit) | upper bound on the integral (of error × seconds) |
| `signFlipReset` | `false` | clear the integral when the error changes sign, so it stops pushing the robot past the target |
| `derivativeFilter` | 0.1 | weight of each new derivative sample: 1 = no smoothing, 0.1 ≈ a 95 ms time constant |

```cpp
.angularGains = {100, 600, 5},
.angularOptions = {.integralZone = degToRad(8), .signFlipReset = true},  // errors are in radians
```

`reset()`, which runs at both ends of every motion, clears the integral, so nothing carries into the next motion. The older `windupRange` and `flipReset` settings keep working for one release: the `ChassisConfig` fields as they are, the `PID` constructor arguments and setters with a deprecation warning. `windupRange` is now `integralLimit`. `flipReset` is now `signFlipReset`: it used to negate the integral on reset, and the two resets per motion cancelled out, so the integral silently carried over.

## Architecture

```
FBLib/
├── include/FBLib/
│   ├── FB_API.hpp                ← single include for the whole library
│   ├── Chassis.hpp               ← coordination: Chassis (motion queue, tasks, exits, timeouts,
│   │                                stall exit, cancel, dry-run), Drivetrain, DriveCurve, ChassisConfig
│   ├── Movement_Control/         ← all motion math, one module per movement type
│   │   ├── Motion.hpp            ← Motion interface, MotionContext/MotionOutput/MotionResult, drive mixer
│   │   ├── MoveToPoint.hpp       ← MoveDistanceMotion, MoveToPointMotion
│   │   ├── TurnToPoint.hpp       ← TurnToHeadingMotion, TurnToPointMotion, SwingMotion, SwingToPointMotion
│   │   ├── Arc.hpp               ← ArcMotion + arc geometry helpers
│   │   ├── Boomerang.hpp         ← BoomerangMotion
│   │   ├── Path.hpp              ← a smooth path through points (pathThrough), and where on it the robot is
│   │   ├── RAMSETE.hpp           ← RamseteMotion
│   │   ├── PurePursuit.hpp       ← PurePursuitMotion
│   │   ├── PathSpeed.hpp         ← how far along a path the robot is, and how fast it drives there (RAMSETE, pure pursuit)
│   │   ├── Plan.hpp              ← a plan (where to be and how fast, every 10 ms) and the regulator for it
│   │   ├── Planned.hpp           ← PlannedMotion: a path, an arc or a line on a plan, and settling on a point
│   │   ├── Settle.hpp            ← PoseSettle: how a motion that curves comes to rest on its target
│   │   └── Velocity_Profiles.hpp ← trapezoidal and S-curve profiles
│   ├── Tracking/
│   │   ├── Odom_Tracking.hpp     ← TrackingWheel, OdomSensors, OdomTracking
│   │   ├── MCL_Tracking.hpp      ← Monte Carlo localization
│   │   ├── MclLog.hpp            ← its log of every update, in 1239E's format
│   │   ├── RCL_Tracking.hpp      ← wall-distance localization
│   │   └── Field_Obstacles.hpp   ← FieldObstacles: the field's elements and what is visible, for MCL and RCL
│   ├── Auton_Selector/
│   │   ├── GUI.hpp               ← AutonSelector
│   │   └── Path_Selector.hpp     ← PathPreview
│   ├── Simulator.hpp             ← the library in the vexsim simulator: reports, settings per run
│   └── Util/
│       ├── Util.hpp              ← Pose, angle and unit helpers, Field constants
│       ├── pid.hpp               ← PID controller, PIDOptions
│       ├── FastTrig.hpp          ← lookup-table sin/cos for MCL
│       └── ScaledIMU.hpp         ← IMU with a scale correction
├── include/custom/, src/custom/  ← 1239E's six-bar program: configs, selector, lift, helpers
├── src/FBLib/                    ← implementations, same layout as include/FBLib
├── src/auton.cpp, src/main.cpp   ← 1239E's six-bar program: routes, PROS lifecycle
├── sim/, .vexsim/                ← for the vexsim simulator: robot, field, benchmarks, saved runs and sweeps
└── tests/                        ← host tests: PROS stand-ins, simulated drivetrain, test cases
```

The motion math and the coordination are separate:
1. **Build:** `chassis.moveToPoint(...)` creates a `MoveToPointMotion` and queues it.
2. **Run:** the motion task calls the motion's `start()` once, then `update()` every 10 ms with the latest pose. It sends the returned commands to the motors, or to the simulated robot while previewing.
3. **End:** the task ends the motion once the robot has settled at the target (from the proximity the motion reports and the measured speed), when the motion reports done, or on timeout, stall or cancellation. It records a `MotionResult`.

The motion classes never touch hardware or tasks, which is why they behave identically on the robot and in the preview.

The `Chassis` constructor starts two tasks:
- **Odometry**, at 100 Hz: the only caller of `OdomTracking::update()`.
- **Motion:** the only task that runs motions.

`startTracking()` adds the MCL and RCL tasks (MCL every 25-35 ms, RCL at 25 Hz by default). The movement, pose, calibration and tracking calls lock the state they share, so you can make them from any task. The selector adds a preview task for dry runs and Recal, and draws through LVGL timers on the PROS display task. Each has a name: `FBLib odometry`, `FBLib motion`, `FBLib MCL`, `FBLib RCL`, `FBLib preview`, `FBLib log` (which writes MCL's log) and `FBLib finish` (`finishOffWallAt()`'s), so vexsim's CPU report (`vexsim run --cpu measure`) says which is which.

## Build

A standard PROS project; it needs the [PROS CLI](https://pros.cs.purdue.edu/).

```bash
pros make          # compile
pros make clean    # clean build
pros upload        # upload to the V5 Brain
```

The Makefile builds an application (`IS_LIBRARY:=0`). To build a reusable library template instead, set `IS_LIBRARY:=1` and `LIBNAME:=FBLib`.

## Simulating with vexsim

[vexsim](https://github.com/jiazegao/vexsim) builds this project, 1239E's six-bar program, for a PC, unchanged, and runs it on a simulated robot that slides, lags and reads its sensors late, on the season's field. From this folder:

```bash
vexsim run sim/robot.yaml --program . --field sim/field.yaml --start 62,6.5,0 \
    --env FBLIB_AUTON=L_5P --headless                # one run of a routine: each motion against the truth
vexsim sweep Routines                               # L_5P and R_5P, 8 runs each
vexsim sweep "Routines: RCL and MCL"                # what the wall resets and MCL are worth
vexsim sweep "L_5P: angular gains"                  # L_5P with the turning gains varied
vexsim bench sim/scenarios/turn_90.yaml --seeds 30  # one turn, 7 sets of gains, 30 trials each
vexsim sweep "MCL: sensor lag"                      # MCL's constants, ranked by how well it localizes
vexsim sweep --runs "Replay a left routine's MCL log" --follow ~/logs/mcl_log*.1239e   # the robot's logs, replayed
vexsim route run . L_5P                             # a routine run by its name, step by step
vexsim ui                                           # the same in a browser, with the field drawn
```

- **Each motion against the truth:** a run lists every motion with its `MotionExit`, how far the robot really was from the target, and how far FBLib thought it was.
- **No rebuild to try a value:** gains, exit conditions, MCL's constants and the benchmark motions' parameters are settings of the run (`--env FBLIB_LATERAL_KP=12`).
- **Routines edited on the field:** the autonomous maker opens a routine of [src/auton.cpp](src/auton.cpp) by the selector's name, each of its statements a step, runs it as you change it, with FBLib's own dry run as its plan, and writes every change into the C++ in place. Each routine `AutonCollection` lists is registered beside its function with `FBLIB_AUTON` under the same name, which is how vexsim knows it (the selector lists a name once, so the robot's is unchanged), and `// vexsim:` comments on the helpers in [util_funcs.hpp](include/custom/util_funcs.hpp) say how `moveToPoint()`, `moveForward()` and `wait()` move the robot, for the maker to draw them.
- **MCL on the field:** after each update the beams whose readings MCL left out are drawn fainter, and the readout of the sensors says why (an obstacle in the beam, out of range, ...). Its disabling obstacles, the exclusion lines a routine sets with `setMclObstacles()`, are drawn in red, and its particles and estimate in a layer of their own.
- **Nothing on the robot:** [Simulator.cpp](src/FBLib/Simulator.cpp) is the only file that knows about the simulator, and in a robot build its functions do nothing. The program reaches it through FBLib's functions (`FBLIB::simulator::...`): a benchmark's task first in `autonomous()`, its own settings `tracking`, `localize` and `brake` (the robot's values unless a simulated run gives others), and the pins and bases its routines take or score, for the simulated field.

[sim/README.md](sim/README.md) has the set-up, every setting, and what the first runs showed. How it differs from the tests below: they check the library's logic in milliseconds on an ideal drivetrain that can't slide sideways; vexsim says what the code does on a model of the real robot, over many runs.

## Tests

The tests run on your computer, not the brain. They need `make` and g++ or clang++ with C++20; no PROS toolchain.

```bash
make -C tests                          # build and run every test (the run takes about a second)
make -C tests ARGS=Odom                # only the tests whose name contains "Odom"
make -C tests SAN=address,undefined    # with AddressSanitizer and UBSan
make -C tests SAN=thread               # with ThreadSanitizer
```

They compile the library's own sources against stand-ins for the PROS API ([tests/fakepros](tests/fakepros)):
- **Tasks** are real threads, so ThreadSanitizer sees real races.
- **Time** is virtual and only moves forward when every task is waiting. A 15 s routine takes milliseconds and, MCL's random particles aside (unless a test sets `mclConfig.seed`), runs the same way every time.
- **A simulated drivetrain** ([tests/sim](tests/sim)) moves the fake motors, IMU and tracking wheels. Each side follows its voltage with a 0.1 s lag after 1 V of friction, and the motors and IMU report every 10 ms, like the real ones. `brake()` applies the brake mode (BRAKE and HOLD stop much faster than COAST); 0 V coasts, as PROS documents, unless `DriveSpec::zeroVoltsBrakes` says otherwise. A drive can mix in 5.5 W motors.
- **A simulated field**, where a test asks for one: walls that stop the robot (its wheels stall), and V5 distance sensors that read the walls, the season's field elements at their height (a group of them can leave the field and return), and other objects. Readings follow what 1239E measured on the real sensor: confidence only beyond 200 mm, about 1% noise, a new reading every 36 ms, short readings off a wall met far off square, and an optional bias per sensor. Each describes the robot 4 ms before its refresh, which puts it 16-18 ms behind the odometry MCL compares it with (an estimated 15-20 ms on a robot). The simulated sensor is simpler than the real one: nothing past 2000 mm (a real one returns unreliable readings out to about 2600 mm), no misreadings unless a test puts an object in the beam, confidence that doesn't fall with distance, and every sensor refreshing at once. So the tests show that MCL behaves like 1239E's filter; they can't rank its constants.

| File | Covers |
|---|---|
| [test_chassis.cpp](tests/test_chassis.cpp) | Odometry against the simulated robot; the motion queue: blocking, async, cancel, timeout, stall; dry-run previews |
| [test_drive.cpp](tests/test_drive.cpp) | How motions stop (braking in the brake mode), chained and early hand-overs, how fast a command may grow (`slew`), a swing's still side held in every brake mode, swinging to face a point, `waitUntilDist()` and `waitUntilTurned()` counting the way driven, encoder odometry on a mixed 11 W + 5.5 W drive, and backing off the wall at the end of autonomous |
| [test_curves.cpp](tests/test_curves.cpp) | The motions that curve: each keeps its bends to the robot's `maxLateralAccel` or its own; turns onto an arc, or on a pose that faces back, without sliding; gets back to a target it came to rest beside, wherever the robot turns about, and gives up on one that a wall or anything else keeps it from; takes over at the speed the robot has; drives backwards; ends early at speed. And the path through points: near points merged, how it bends, the smooth one |
| [test_pursuit.cpp](tests/test_pursuit.cpp) | Pure pursuit: following a curve, the lookahead, its bends, leaving the start against static friction, backwards, chaining and early exits, back onto its path after a fix or a shove, paths that are short, go nowhere or pass near themselves; and the settle when a fix or a shove moves the robot on its way |
| [test_planned.cpp](tests/test_planned.cpp) | The planned motions: the plans and gains held to vexsim's; each motion on its plan and at its target, both ways, from any speed and into the next motion at speed; the plan waiting for a robot that is slow or held; the slide measured and allowed for; the end put right, within its tries and its time |
| [test_pid.cpp](tests/test_pid.cpp) | PID integral zone and limit, sign-flip reset, no carry-over between motions, derivative smoothing |
| [test_ramsete.cpp](tests/test_ramsete.cpp) | RAMSETE gain scaling, no speed bias from the lookahead, offset correction, settling at the end (including a sideways jump in the estimate late in the path), chaining; leaving the start at any top speed, slowing for the end and for a bend, steering onto the end point over the last stretch, aiming only at rest, settling inside its tolerances against static friction; a path through points (`pathThrough`, held to the curve vexsim draws) and `moveThrough` starting it where the robot is |
| [test_exits.cpp](tests/test_exits.cpp) | When motions end: no `Settled` while moving or outside tolerance; near misses, chained and early exits (a chained motion never brakes below `minSpeed`); progress restarting for a new phase, and waiting for a way round; `MotionResult` and the result logs |
| [test_mcl.cpp](tests/test_mcl.cpp) | MCL: fresh motion noise; culled ray casts match the whole map; field groups; correcting odometry from wall readings, with a robot in one beam; the wall-angle gate and near cuts; re-seeding when odometry leaves every particle; finding the robot again after a slide odometry missed; sensor lag compensation while driving; the sync keeping what the robot drives during an update; a disabled sensor coming back by the clock; sensor calibration |
| [test_mcllog.cpp](tests/test_mcllog.cpp) | MCL's log: the format (1239E's, line by line), how its files are numbered, and what an update holds: none lost, the travel adding up to the drive, the field's groups and the marker as they stood |
| [test_rcl.cpp](tests/test_rcl.cpp) | One-off wall resets; readings with an obstacle in the way; the field's elements by group, sensor and margin; the `minDelta`/`maxDelta` gate; the estimate between fixes; the sync rate; accumulation; a disabled sensor and an obstacle coming back and going by the clock |
| [test_field_obstacles.cpp](tests/test_field_obstacles.cpp) | FieldObstacles: each element where its sensors see it, in MCL's map and RCL's; groups and names; every change reaching MCL and RCL, and a listener; nothing changed by a preview; RCL skipping a wall reading past a pin until the pin is taken (RCL alone puts the robot 12" off), its margin, a low element not blocking a high sensor; exclusion zones in both |
| [test_sim.cpp](tests/test_sim.cpp) | The simulation's distance sensors and walls |
| [test_goals.cpp](tests/test_goals.cpp) | Every motion names its target (`Motion::goal()`); a seed makes MCL repeat |
| [test_autons.cpp](tests/test_autons.cpp) | Routines registered with `FBLIB_AUTON`: listed by the selector after those `registerAuton()` gave it, once, and run by it; `wait()` skipping its pause in a preview, and only in the previewing task |
| [simulator/test_simulator.cpp](tests/simulator/test_simulator.cpp) | The library as the vexsim simulator builds it (Simulator.cpp with `VEXSIM` defined, against a stand-in that records the calls): the settings it reads told to the simulator with the code's values, settings from the run, the pose and each motion reported, nothing reported by a preview, a benchmark's task run with FBLib's motion for it or any other by its name, the run's seed, MCL left off, FieldObstacles moving the simulated field's elements by their groups' names, MCL's use of each distance sensor reported in vexsim's words after each update and cleared when it stops, its disabling obstacles and its particles drawn |

GitHub Actions ([tests.yml](.github/workflows/tests.yml)) runs them on every push with g++, clang++, ASan+UBSan and TSan, and runs the six-bar program in the vexsim simulator ([sim/check.py](sim/check.py)). They don't cover the selector and path preview, which need the brain's display (vexsim builds and runs both against a stand-in screen that draws nothing), and the simulation is idealized: passing tests don't replace tuning on the robot.

## Design decisions

- **Motion math in modules, coordination in Chassis.** Controllers are plain classes, pose in and drive commands out, so they can be read, tested and previewed on their own.
- **The IMU is authoritative for rotation.** MCL and RCL only correct position, so a distance sensor seeing a game element can never spin the robot's idea of its heading.
- **Async by choice, not by default.** Every movement can block or not, and one task runs them all in order.
- **Previews run the real routine.** No waypoints to keep in sync: the preview is whatever the routine actually does, simulated.
- **No hangs.** With the stall exit, a motion without a timeout still ends when the robot stops making progress.
- **Arrival is measured, not assumed.** A motion settles only when the robot is at rest inside the tolerance, judged on the true distance. Every motion reports how it ended and how far off it was.
- **Stop with the brake mode.** Motions end with `brake()`, never 0 V, which PROS documents as ignoring the brake mode.
- **What the wheels can hold is the robot's.** How fast a bend may be taken is a number in the config, with one per motion to override it, not a speed built into each motion: omni wheels and traction wheels differ by five times.
- **LemLib-independent.** A clean-room implementation; LemLib was a reference only.
