# FBLib

A C++ robotics library for VEX V5RC, built on the PROS kernel. It provides:

- **Localization:** odometry (IMU + tracking wheels or drive encoders), Monte Carlo localization (MCL) and wall-distance localization (RCL) with V5 distance sensors.
- **Motion control:** move a distance, move to a point, turn to a heading or point, swing turns, arcs, boomerang curves to a pose, and RAMSETE path following, all with blocking or async calls.
- **Autonomous selector:** an LVGL touchscreen menu that previews each routine's path on the brain screen by simulating it.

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
| Headings you pass in (`turnToHeading`, `swingToHeading`, `moveBoomerang`, `setHeading`) | VEX degrees: 0° = +Y, 90° = +X, clockwise positive |
| Heading tolerances, `TurnToPointParams::offset` | VEX degrees |
| Drive commands, `maxSpeed`, `minSpeed` | motor units, -127 to 127 |
| Timeouts | milliseconds, 0 = none |

Convert with `vexToStdRad()` and `stdRadToVexDeg()` when you work with `Pose.theta` directly.

## Moving the robot

| Call | What it does |
|---|---|
| `moveDistance(dist, timeout, params, async)` | Drives `dist` inches along the heading the robot had when the motion started (negative = backwards). |
| `moveToPoint(x, y, …)` | Steers to a point. Inside 7.5" it turns in place until aimed, then holds that heading, so it can't orbit the point; an overshoot backs up. |
| `turnToHeading(deg, …)` | Turns in place to a VEX heading. |
| `turnToPoint(x, y, …)` | Turns in place to face a point. |
| `swingToHeading(deg, side, …)` | Turns by pivoting on one side: `SwingSide::Left` keeps the left wheels still (they brake, so the brake mode holds them). |
| `moveArc(x, y, radius, …)` | Follows the circle of `radius` through the start position and the target: positive = counter-clockwise, always the shorter arc, 0 = straight line. |
| `moveBoomerang(x, y, deg, …)` | Curves into a pose, arriving at heading `deg`. Inside 7.5" it only drives along the final heading, so it can't fix a sideways offset there: for a target that close and off to one side, use `moveToPoint` then `turnToHeading`. |
| `moveRAMSETE(path, …)` | Follows a list of poses; each `theta` is the direction of travel, in radians. Within `lookaheadDist` of the end it stops tracking and settles on the last pose, unless it's chained. If the end is out of tolerance to the side (say a localization fix moved the pose late in the path), it turns to face it, drives there and turns to the final heading; after an overshoot it backs up. |
| `runMotion(motion, timeout, async)` | Runs your own `Motion` subclass (see [Custom motions](#custom-motions)). |

### Parameters

Each call takes an optional params struct; designated initializers keep it short:

```cpp
chassis.moveToPoint(24, 24, 2000, {.forwards = false, .maxSpeed = 80});
```

| Field | Default | Meaning | Used by |
|---|---|---|---|
| `forwards` | `true` | `false` drives backwards | distance, point, arc, boomerang |
| `maxSpeed` | 127 | output limit | all |
| `minSpeed` | 0 | if > 0, never slows below this and ends as soon as it passes the target (motion chaining) | all; for RAMSETE it is the slowest profiled speed |
| `targetTolerance` | 1" or 2° | how close counts as arrived: true distance to the target (along the start heading for `moveDistance`), or heading error for turns | all |
| `earlyExitRange` | 0 | ends the motion this far from the target, without stopping | distance, point |
| `direction` | `SHORTEST` | `CW` or `CCW` forces the turn direction until the robot first passes the target | turns, swing |
| `offset` | 0 | faces this many VEX degrees clockwise of the point (180 = face away) | turn to point |
| `headingTolerance` | 2° | final heading window | boomerang, RAMSETE |
| `lead` | 0.5 | how far behind the target the boomerang's carrot point sits, as a fraction of the distance | boomerang |
| `leadDecay` | 0 | fraction of that offset dropped while far away | boomerang |
| `bBar`, `zeta` | 2.0, 0.7 | RAMSETE gains. The correction for a sideways error is b = `bBar` / track width², so one `bBar` suits any robot. The old metre-based `b` still works for one release: its old default of 2 was `bBar` 0.14 on a 10.4" track, far too soft. | RAMSETE |
| `lookaheadDist` | 2" | reference point this far ahead along the path | RAMSETE |
| `useVelocityProfile`, `maxAccel` | `true`, 100 in/s² | the speed along the path: accelerate into it, slow down at the end | RAMSETE |

`MoveToPointParams::lead` and `ArcParams::lead` have no effect. Use `moveBoomerang()` for a curved approach.

### Blocking, async and when a motion ends

A call blocks until its motion ends unless you pass `async = true`. A single background task runs motions in order, with at most one queued behind the running one. Calling a second async motion queues it, and a third waits until the queue has room.

```cpp
chassis.moveToPoint(48, 24, 3000, {}, true);  // returns immediately
chassis.waitUntilDist(12);                    // after 12" of travel (or when the motion ends)
intake.move(127);
chassis.waitUntilSettled();                   // until every queued motion is done
bool idle = chassis.isSettled();              // non-blocking check
chassis.cancelMotion();                       // stop the running motion and drop queued ones
```

A motion ends when the first of these happens:
1. **Settled:** it is within tolerance and has stopped, for 60 ms. Stopped means slower than 8 in/s and 13°/s. Speed is measured as travel over the last 30 ms, never from one 10 ms tick, which is too coarse.
2. **Stopped:** it came to rest near the target but outside tolerance (within 3× the tolerance, no longer getting closer for 200 ms). The result says how far off it ended.
3. **Chained:** with `minSpeed > 0`, it reaches or passes the target; with `earlyExitRange`, it gets that close. Either way it ends without stopping, so the next motion takes over at speed.
4. **Timeout:** its timeout expires.
5. **Stalled:** it makes no progress for `ChassisConfig::stallTimeoutMs` (default 1000 ms; 0 disables this). This covers a pinned robot, even when the timeout is 0.
6. **Cancelled:** `cancelMotion()` is called.

Tolerances are judged on the true distance to the target. Close in, `moveToPoint` and `moveBoomerang` stop steering, so a robot that ends up beside its target reports the miss instead of arriving.

`ChassisConfig::exits` (an `ExitConditions`) holds these numbers; `chassis.setExitConditions()` changes them from the next motion.

How the drive stops at the end:
- **A motion that isn't chained, or is cancelled,** ends with `brake()`, which applies the brake mode (`chassis.setBrakeMode()`). A 0 V command wouldn't: PROS documents that `move_voltage()` "will not respect brake modes", so a HOLD drive would roll on. In the simulator, a robot cut off at 76 in/s rolls 0.04" in HOLD and 7" in COAST.
- **A chained motion** hands straight over to a queued motion, with no stop and no 0 V tick in between. With nothing queued after it, it coasts rather than locking the wheels at speed.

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

`MotionContext` gives a motion the shared lateral and angular PID controllers, the track width and the drivetrain's top speed. A motion that sets `done` ends with `exit` (default `Finished`). Optional `MotionOutput` fields bring in the other exits:
- `remaining`: wheel travel still needed, in inches. The stall exit needs it.
- `restartProgress`: set it on the tick a motion enters a phase with work it didn't count before (RAMSETE's settle does, when it has to aim); the stall and "Stopped" exits then measure progress from there.
- `proximity`: `Far`, `Near` or `InTolerance`. With it, the motion settles like the built-in ones; `proximityOf(error, tolerance, ctx.nearFactor)` computes it.
- `distanceError`, `headingError`: copied into the result.
- `brakeLeft`, `brakeRight`: hold that side with its brake mode instead of driving it, as a swing's pivot side does.

The helpers in Motion.hpp mix lateral and angular commands into left/right (`mixDrive`, positive angular = counter-clockwise) and apply a minimum speed (`applyMinSpeed`; given the direction of the target, it also turns a braking command into `minSpeed` toward it, as the built-in motions do when chained).

## Localization

### Odometry

Odometry runs in its own task at 100 Hz from the moment the `Chassis` is constructed.

- **Heading:** the IMU is authoritative for rotation. Each update adds the IMU's change in rotation to the pose heading, so `setPose()` and `setHeading()` decide which way the robot faces on the field, and the IMU tracks every turn from there. After `calibrate()` the heading follows the IMU: VEX 0° = +Y.
- **Forward distance:** the average of `vertWheelCollection`; without tracking wheels, the drive motor encoders (set `OdomSensors::drivetrain`); otherwise none. Each motor's encoder is converted to the wheel by its own ratio, so a drive can mix 11 W and 5.5 W motors: a 5.5 W motor is a fixed 200 rpm, so give it green gearing (`set_gearing(pros::MotorGears::green, index)`) for PROS to report its degrees right. `drivetrain.motorWatts()` totals the drive (R11 allows 55 W).
- **Sideways distance:** the average of `horizWheelCollection`; a tank drive's motor encoders can't measure it.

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
- **MCL field map:** `chassis.mcl().setFieldMap(map)` sets the season's elements, as lines and circles. A particle expects each reading to end at the first thing the beam hits, searched in tiers, each only if the one before hits nothing:
  1. elements at the sensor's height: `highLines`/`highCircles` for the sensors set in `mclConfig.highSensors` (bit i = slot i), `lowLines`/`lowCircles` for the rest. A low goal base passes under a high sensor's beam.
  2. `universalLines`/`universalCircles`, which every sensor sees.
  3. the walls.

  An earlier tier's hit counts even when a later tier's is nearer, so the universal tier suits elements against the walls, such as match loaders. [configs.hpp](include/custom/configs.hpp) has the 2026-27 map, and `chassis.mcl().expectedReading(pose, slot)` gives what a sensor should read at a pose, for checking a map against real readings.
- **Elements that come and go:** give an element a `group` (0-63) and `chassis.mcl().setFieldGroup(group, present)` adds or removes it mid-match: an alliance base that only blocks the beams once scored, a pin taken off the field.
- **MCL disabling obstacles:** `chassis.mcl().setObstacles(&lines, &circles)` sets obstacles that disqualify any sensor whose beam crosses one, for that update. Use them, for example, to keep the sensors on the robot's own side of the field.
- **RCL obstacles:** a reading only counts if no obstacle lies between the sensor and its wall, wherever the reading ends. Add them, such as the goal bases, with `chassis.rcl().addLineObstacle(...)` or `addCircleObstacle(...)`. A lifetime in ms makes one temporary.

Which readings MCL uses, and how much it trusts them (`ChassisConfig::mclConfig`):
- **Ignored:** readings over 2000 mm (9999 means nothing in range; the sensor returns some readings out to about 2600 mm, but they're unreliable) or under 10 mm; over 200 mm with confidence under 20 (1239E found those a median 23" short); a beam meeting a wall more than `maxWallAngle` (50°) off square, which reads short; and per sensor, `nearCuts`: readings closer than some distance of something small, which is the robot itself (a claw or lift in front of the sensor). `chassis.mcl().sensorStatus()` says why each reading was or wasn't used.
- **Sigma:** 0.787" up to 200 mm; beyond, 5% of the reading, scaled by the sensor's confidence. The more readings at once, the larger each sigma (`sensorCountScaling`), so the filter isn't overconfident.
- **Misses:** a reading's likelihood is a Gaussian plus `faultTolerance` (0.20), so a reading nothing on the map explains, such as a robot in the beam, costs every particle about the same instead of pulling the estimate. A reading longer than the wall a particle expects (by over 1") can't be another robot, so it gets only `longReadingTolerance` (0.05).
- **Timing:** 1239E measured readings 20-25 ms behind a wheel read made at the same moment, so each is compared from where the robot was `sensorLagMs` (20) earlier. FBLib compares them with odometry, which trails such a read by a few ms, but 20-25 ms still worked best in the simulator.
- **Particles** off the field (past 65.2") or over `maxDistFromOdom` (14") from odometry can't be the robot. If no particle explains anything, the filter starts again around odometry (`collapseSpread`, 4").
- **Cost:** each beam is only tested against the map pieces it can reach from where the particles are. One update of the template's route (on `main`) takes 0.09 ms at the median and 0.25 ms at worst on a desktop PC; 1239E's 2048-particle filter took 3.3-6.5 ms on the Brain. `chassis.mcl().stats()` reports the real update time (median, p95, max), the real period, N_eff, resamples and re-seeds: check them on your Brain. The task always sleeps at least `minPauseMs` (15) between updates, so it can't starve odometry and the motions.
- `chassis.mcl().setSyncing(false)` stops it pulling odometry (say, while pushing another robot), and the filter keeps running.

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

How the controls behave:
- **Recal:** recalibrates the IMU, which takes about 2 s. It needs the chassis passed to `enableDryRun()`.
- **`runSelected()`:** does nothing until an alliance is chosen, unless Skills mode is on. The status line reminds you.
- **`onSelectionChanged(callback)`:** runs your callback after every change.

To preview, the selector calls your routine in **dry-run mode** from a background task. It does this at start-up and whenever the routine, color or mode changes, since a routine may read `getAlliance()` or `isSkills()` to mirror its path.
- **Simulated, not executed:** its drive motions run against a simulated robot, and `setPose()` and `getPose()` act on the simulated pose.
- **Recorded:** the path is drawn in green, with a yellow arrow for the robot at the start and a red dot at the end.
- **Isolated:** dry-run applies only to the preview task. A real motion from autonomous or driver control is unaffected, and `isSettled()` in other tasks ignores the preview.
- **Only when safe:** under competition control, previews and Recal wait until the robot is disabled. They also wait while a real motion is running.

The routine itself really executes, so:
- Anything that isn't a chassis motion, such as intake motors or pneumatics, really happens unless you guard it with `chassis.isDryRun()`.
- A `pros::delay()` really waits, but only in the preview task, so the screen stays responsive.
- A loop that waits for a sensor (a game object in the intake, say) would never end in a preview. Guard it with `chassis.isDryRun()` too, or every later preview and Recal waits behind it.

`PathPreview` also works on its own:
- `setPath(waypoints)` then `draw()` shows a path.
- `drawRobot(pose)` moves the robot arrow.
- `animate(speed)` plays the path back (10 = real time). It returns immediately.
- `init(fieldImage)` takes an optional LVGL image for the background, stretched to the field square. Frame it like the preview: 144" across, the field centre in the middle, +Y up. A 240×240 RGB565 C array, like [field_image.c](src/custom/field_image.c), is drawn as is. A PNG or JPEG also works, but PROS's LVGL has no image cache, so it would be decoded again on every redraw.

**Threading.** PROS runs LVGL in its own display task without a lock. An LVGL call from another task while that task is drawing can hang the program. So the selector and preview build their widgets only in `init()`, which you call from `initialize()`. After that they change the screen only from the display task. Their other methods just record the request, so you can call them from any task.

## Six-bar branch

On this branch, [src/main.cpp](src/main.cpp) with [include/custom/](include/custom), [src/custom/](src/custom) and [src/auton.cpp](src/auton.cpp) is team 1239E's own program for their six-bar robot: their `six-bar` branch at 6e8f735 (December 7, 2026), which ran on LemLib 0.5.6 with the team's own MCL, RCL and selector. The files, names, numbers and routes are theirs. Code was only changed where FBLib does the job differently; [What changed for FBLib](#what-changed-for-fblib) lists every such change. (`main` has FBLib's competition template instead.)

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

Porting another LemLib route into this program:
- **Poses:** `chassis.setPose(x, y, deg)` becomes `chassis.setPose({x, y, FBLIB::vexToStdRad(deg)})`.
- **Motions:** `chassis.moveToPoint(...)`, `chassis.turnToPoint(...)` and `chassis.turnToHeading(...)` become `moveToPoint(...)`, `turnToPoint(...)` and `turnToHeading(...)` with the same arguments, which keep LemLib's schedule (and `moveToPoint()` LemLib's short approaches).
- **Backwards turns:** `turnToPoint(..., {.forwards = false})` becomes `{.offset = 180}`.
- **Relative moves:** `moveForward()` uses FBLib's `moveDistance()`. It measures from where the motion starts, so it stays correct after an async motion.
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
5. **RAMSETE:** keep `lookaheadDist` short; long lookaheads cut corners. Raise `bBar` (2 to 4) to pull back onto the path harder, lower it if the robot weaves. The speed comes from `maxSpeed` and `maxAccel` alone.
   - **Simulation results:** from a start 3" off a straight path, `bBar` 2 was 0.25" off after 24", against 2" with the old default gain.
6. **Boomerang:** raise `lead` for wider curves. Raising `leadDecay` straightens the approach, but leaves less room to line up the final heading.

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
│   │   ├── TurnToPoint.hpp       ← TurnToHeadingMotion, TurnToPointMotion, SwingMotion
│   │   ├── Arc.hpp               ← ArcMotion + arc geometry helpers
│   │   ├── Boomerang.hpp         ← BoomerangMotion
│   │   ├── RAMSETE.hpp           ← RamseteMotion + path helpers
│   │   └── Velocity_Profiles.hpp ← trapezoidal and S-curve profiles
│   ├── Tracking/
│   │   ├── Odom_Tracking.hpp     ← TrackingWheel, OdomSensors, OdomTracking
│   │   ├── MCL_Tracking.hpp      ← Monte Carlo localization
│   │   └── RCL_Tracking.hpp      ← wall-distance localization
│   ├── Auton_Selector/
│   │   ├── GUI.hpp               ← AutonSelector
│   │   └── Path_Selector.hpp     ← PathPreview
│   └── Util/
│       ├── Util.hpp              ← Pose, angle and unit helpers, Field constants
│       ├── pid.hpp               ← PID controller, PIDOptions
│       ├── FastTrig.hpp          ← lookup-table sin/cos for MCL
│       └── ScaledIMU.hpp         ← IMU with a scale correction
├── include/custom/, src/custom/  ← 1239E's six-bar program: configs, selector, lift, helpers
├── src/FBLib/                    ← implementations, same layout as include/FBLib
├── src/auton.cpp, src/main.cpp   ← 1239E's six-bar program: routes, PROS lifecycle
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

`startTracking()` adds the MCL and RCL tasks (MCL every 25-35 ms, RCL at 25 Hz by default). The movement, pose, calibration and tracking calls lock the state they share, so you can make them from any task. The selector adds a preview task for dry runs and Recal, and draws through LVGL timers on the PROS display task.

## Build

A standard PROS project; it needs the [PROS CLI](https://pros.cs.purdue.edu/).

```bash
pros make          # compile
pros make clean    # clean build
pros upload        # upload to the V5 Brain
```

The Makefile builds an application (`IS_LIBRARY:=0`). To build a reusable library template instead, set `IS_LIBRARY:=1` and `LIBNAME:=FBLib`.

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
- **Time** is virtual and only moves forward when every task is waiting. A 15 s routine takes milliseconds and, MCL's random particles aside, runs the same way every time.
- **A simulated drivetrain** ([tests/sim](tests/sim)) moves the fake motors, IMU and tracking wheels. Each side follows its voltage with a 0.1 s lag after 1 V of friction, and the motors and IMU report every 10 ms, like the real ones. `brake()` applies the brake mode (BRAKE and HOLD stop much faster than COAST); 0 V coasts, as PROS documents, unless `DriveSpec::zeroVoltsBrakes` says otherwise. A drive can mix in 5.5 W motors.
- **A simulated field**, where a test asks for one: walls that stop the robot (its wheels stall), and V5 distance sensors that read the walls, the season's field elements at their height, and other objects. Readings follow what 1239E measured on the real sensor: confidence only beyond 200 mm, about 1% noise, a new reading every 36 ms, short readings off a wall met far off square, and an optional bias per sensor. Each describes the robot 4 ms before its refresh, which puts it 16-18 ms behind the odometry MCL compares it with (an estimated 15-20 ms on a robot). The simulated sensor is simpler than the real one: nothing past 2000 mm (a real one returns unreliable readings out to about 2600 mm), no misreadings unless a test puts an object in the beam, confidence that doesn't fall with distance, and every sensor refreshing at once. So the tests show that MCL behaves like 1239E's filter; they can't rank its constants.

| File | Covers |
|---|---|
| [test_chassis.cpp](tests/test_chassis.cpp) | Odometry against the simulated robot; the motion queue: blocking, async, cancel, timeout, stall; dry-run previews |
| [test_drive.cpp](tests/test_drive.cpp) | How motions stop (braking in the brake mode), chained hand-overs, the swing pivot, encoder odometry on a mixed 11 W + 5.5 W drive, and backing off the wall at the end of autonomous |
| [test_pid.cpp](tests/test_pid.cpp) | PID integral zone and limit, sign-flip reset, no carry-over between motions, derivative smoothing |
| [test_ramsete.cpp](tests/test_ramsete.cpp) | RAMSETE gain scaling, no speed bias from the lookahead, offset correction, settling at the end (including a sideways jump in the estimate late in the path), chaining |
| [test_exits.cpp](tests/test_exits.cpp) | When motions end: no `Settled` while moving or outside tolerance; near misses, chained and early exits (a chained motion never brakes below `minSpeed`); progress restarting for a new phase; `MotionResult` and the result logs |
| [test_mcl.cpp](tests/test_mcl.cpp) | MCL: fresh motion noise; culled ray casts match the whole map; field groups; correcting odometry from wall readings, with a robot in one beam; the wall-angle gate and near cuts; re-seeding when odometry leaves every particle; sensor lag compensation while driving; sensor calibration |
| [test_rcl.cpp](tests/test_rcl.cpp) | One-off wall resets; readings with an obstacle in the way; the `minDelta`/`maxDelta` gate; the estimate between fixes; the sync rate; accumulation |
| [test_sim.cpp](tests/test_sim.cpp) | The simulation's distance sensors and walls |

GitHub Actions ([tests.yml](.github/workflows/tests.yml)) runs them on every push with g++, clang++, ASan+UBSan and TSan. They don't cover the selector and path preview, which need the brain's display, and the simulation is idealized: passing tests don't replace tuning on the robot.

## Design decisions

- **Motion math in modules, coordination in Chassis.** Controllers are plain classes, pose in and drive commands out, so they can be read, tested and previewed on their own.
- **The IMU is authoritative for rotation.** MCL and RCL only correct position, so a distance sensor seeing a game element can never spin the robot's idea of its heading.
- **Async by choice, not by default.** Every movement can block or not, and one task runs them all in order.
- **Previews run the real routine.** No waypoints to keep in sync: the preview is whatever the routine actually does, simulated.
- **No hangs.** With the stall exit, a motion without a timeout still ends when the robot stops making progress.
- **Arrival is measured, not assumed.** A motion settles only when the robot is at rest inside the tolerance, judged on the true distance. Every motion reports how it ended and how far off it was.
- **Stop with the brake mode.** Motions end with `brake()`, never 0 V, which PROS documents as ignoring the brake mode.
- **LemLib-independent.** A clean-room implementation; LemLib was a reference only.
