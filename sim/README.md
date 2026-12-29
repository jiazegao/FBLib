# FBLib in the vexsim simulator

[vexsim](https://github.com/jiazegao/vexsim) builds this PROS project for a PC, unchanged, and runs it against a simulated robot on a simulated field. Its robot slides sideways in a fast turn, its motors run the V5 firmware's loops, heat and sag the battery, and its sensors answer late and with noise.

FBLib's own tests ([tests/](../tests)) check the library's logic on an ideal drivetrain in milliseconds. vexsim answers the other question: what does this code do on a robot that behaves like the real one, over many runs?

| You want to | Run | Takes |
|---|---|---|
| see a route, and how each of its motions ended | `vexsim run ... --headless`, or `vexsim ui` | 5 s |
| know how a route does over many runs, with the robot put down a little differently each time | `vexsim sweep Routes` | 35 s for 16 runs |
| try gains or MCL settings on a route without a rebuild | `vexsim sweep "Left: angular gains"` | 2 min for 54 runs |
| tune one motion: a turn, a drive, a curve to a pose, a path | `vexsim bench sim/scenarios/turn_90.yaml` | 20 s for 240 trials |
| rank MCL's constants by how well it localizes | `vexsim sweep "MCL: sensor lag"` | 2 min for 60 runs |
| replay your robot's MCL logs through the filter | `vexsim sweep --runs "Replay an MCL log" --follow LOGS` | 1 min for 24 replays |
| change a routine on the field and see it driven, the C++ written as you go | `vexsim ui`, then a routine's *Edit* | a few seconds a run |

(Times are on a 4-core PC, after the first build, which takes about 10 s.)

Nothing here changes what runs on the robot. The library's simulator support is one file, [Simulator.cpp](../src/FBLib/Simulator.cpp), which only does anything in a vexsim build.

## Set up

vexsim needs Python 3.11 or newer and g++ 11 or newer (on Windows, MSYS2's; its README has the steps). It doesn't need the PROS toolchain.

```bash
git clone -b ui https://github.com/jiazegao/vexsim
python -m pip install -e "vexsim[viz,ui]"
vexsim doctor        # checks the compiler
```

The motion reports this folder relies on are on vexsim's `ui` branch (December 2026).

## Run a route

From this project's folder:

```bash
vexsim run sim/robot.yaml --program . --field sim/field.yaml --start 62,6.5,0 \
    --env "FBLIB_AUTON=Left 5 pin AWP" --headless
```

- **`--start`** is where the robot really stands: x, y in inches from the field's centre and its heading in degrees, counter-clockwise from +x. The left route starts at 62, 6.5, 0 and the right one at 6.5, 62, 90.
- **`--env FBLIB_AUTON=...`** picks the routine, since nobody can tap the simulated screen: its name, or its number from 1. Without it no routine runs, and the console lists the registered ones.
- **`--headless`** prints the result; leave it out to watch the run in a window. `--seed 4` gives another run: other sensor noise, another battery charge. The same seed gives the same run exactly, MCL's random particles included.
- **`--mode match`** runs under field control, which ends autonomous at 15 s. The default runs the routine to its end.

The run ends with a table of the motions FBLib made:

```
  the motions the robot code reported (18), each against its own target:
      #    ended    took  motion                                       how it ended  really off        it thought        still moving
      1     2.60    0.50  moveToPoint (35, 14)                         timeout       7.04 in           9.36 in           53.7 in/s, 8°/s
      2     3.05    0.45  turnToPoint to face (23.5, 23.5), 180° off   timeout       4.5°              3.3°              2.3 in/s, 16°/s
     ...
     17    13.86    0.53  turnToPoint to face (47.5, -23.5), 180° off  stopped       4.5°              5.4°              0.0 in/s, 4°/s
     18    15.42    1.29  moveToPoint (47.5, -23.5)                    settled       0.59 in           0.70 in           1.7 in/s, 0°/s
  autonomous took 14.94 s; when it ended the robot was 13.80 in from the nearest wall (clear of the perimeter)
```

| Column | Meaning |
|---|---|
| ended, took | seconds into autonomous when the motion ended, and how long it ran |
| how it ended | the motion's `MotionExit`, as `chassis.recentResults()` has it |
| really off | how far the robot truly was from the motion's target when it ended (for a turn, in degrees) |
| it thought | the same from FBLib's own pose: `MotionResult::distanceError` or `headingError` |
| still moving | the robot's true speed and turning then |

The difference between "really off" and "it thought" is the localization error at that moment. The robot can only correct what it knows about.

The last line is the autonomous win point's perimeter rule (SC8): how long `autonomous()` took, and how far the robot's outline was from the nearest wall when it returned.

The template's routes keep 1239E's LemLib timeline, so most motions are cut off by their timeout while still moving, by design: the next motion takes over. Read those rows for where the robot was at each hand-over.

**In the app.** `vexsim ui` in this folder opens vexsim's browser app. Its run bar has "Left 5 pin AWP", "Right 5 pin AWP" and "Driver control" ([.vexsim/launch.yaml](../.vexsim/launch.yaml)). It draws the field, the robot where it really is and where FBLib thinks it is, the distance sensors' beams (faint where MCL left the reading out, and its readout of the sensors says why), the route's exclusion lines in red, MCL's particles, and plots of anything the run records. A finished run can be scrubbed back and forth. The app's Sweeps page has the sweeps below, and its Bench page the four benchmarks.

- **Motions**, under the field, is the table above as the run makes it. In a finished run, a motion's number takes the playhead to the moment that motion ended.
- **Settings**, in the run bar, is a form of every [setting](#settings) once the project has run: the routine and the alliance to pick, and each gain and constant with the value the code has for it. What you fill in is that run's; a box left empty keeps the code's value. The library tells vexsim which settings it reads, so the form follows the code.

## Routes over many runs: sweeps

A sweep runs saved runs once per seed, and per value of the settings it varies. Each trial puts the robot down a little off its start (here 0.5 in and 1° standard deviation), as a hand does.

```bash
vexsim sweep --list
vexsim sweep Routes
vexsim sweep "Routes: MCL on and off"
vexsim sweep "Left: angular gains"
vexsim sweep --runs "Left 5 pin AWP" --vary FBLIB_STOP_SPEED=4,8 --seeds 10    # one that isn't saved
```

[.vexsim/sweeps.yaml](../.vexsim/sweeps.yaml) has the saved ones. For each run and variation it prints the autonomous time, the perimeter check, how far FBLib's pose was from the truth, and each motion over the trials:

```
Left 5 pin AWP, on: 8 trials
  autonomous: 14.94 / 14.94 / 14.94 s (mean / p95 / max), all within its 15 s
  at its end: clear of the perimeter in 8 of 8 (the nearest wall 12.56 in away at the closest)
  the code's position: off by 0.95 in on average, 0.73 / 1.09 / 1.11 in at the end (mean / p95 / max); lost (over 6 in off at some point) in 0 of 8
    #  step                                         ended (s)  really off: mean / p95 / max    it thought    how it ended
   ...
   18  moveToPoint (47.5, -23.5)                        15.47  1.02 / 1.60 / 1.61 in           1.00 in       stopped 4, settled 4
```

The result is kept in `.vexsim/sweeps/` (`result.json`, `trials.csv`, and `steps.csv` with every motion of every trial). The app's Sweeps page shows it: the variations ranked, each one's autonomous time and perimeter check, and every motion over the trials with the variations side by side. Its *Vary* box offers the settings by name, each with the code's value.

## One motion over many trials: benchmarks

`vexsim bench` gives the project one task per trial: a heading to turn to, a distance, a point, a pose, or a path. `simulator::runBenchmark(chassis)`, first in `autonomous()`, runs it with FBLib's motion for it. Each controller in a scenario is this project with its own settings, so gains are compared without a rebuild, on the same seeds.

```bash
vexsim bench sim/scenarios/turn_90.yaml --seeds 30
vexsim bench sim/scenarios/drive_48.yaml --seeds 30
vexsim bench sim/scenarios/to_pose.yaml --seeds 30
vexsim bench sim/scenarios/s_curve.yaml --seeds 30
vexsim bench sim/scenarios/paths.yaml --seeds 30
```

| Scenario | Task | FBLib motion |
|---|---|---|
| [turn_90.yaml](scenarios/turn_90.yaml) | turn 90° on the spot | `turnToHeading` |
| [drive_48.yaml](scenarios/drive_48.yaml) | drive 48" and stop | `moveDistance` |
| [to_pose.yaml](scenarios/to_pose.yaml) | from the origin to (30, 30) facing +y | `moveBoomerang` |
| [s_curve.yaml](scenarios/s_curve.yaml) | an S through four waypoints, shoved sideways on the way | `moveRAMSETE` |
| [paths.yaml](scenarios/paths.yaml) | the same S, not shoved | `moveThrough`, `movePurePursuit` and `movePlanned` |

A controller's `motion` runs another of the chassis's motions for the task, by its name: `moveThrough`, `movePurePursuit` or `movePlanned` along a path, `moveArc` to a pose, `swingToHeading` to a heading. What the task doesn't say (an arc's radius, a swing's side) is an option too ([settings](#settings)). So motions are compared on the same task and seeds, as [paths.yaml](scenarios/paths.yaml) does ([what it shows](#what-the-motions-that-curve-show)):

```yaml
controllers:  # a path through the task's waypoints, three ways
  - {name: RAMSETE, kind: pros, project: ../.., options: {motion: moveThrough}}
  - {name: planned, kind: pros, project: ../.., options: {motion: movePlanned, max_lateral_accel: 20}}
  - {name: pure pursuit, kind: pros, project: ../.., options: {motion: movePurePursuit, lookahead: 10}}
```

A benchmark scores the true pose, not FBLib's: success within the task's tolerance, the final error, the time, the localization error, and how the motion ended. It writes `report.html` with the charts, and `vexsim bench compare A B` compares two results seed by seed. To try other values, copy a controller line in the scenario and change its `options`.

## Routines edited on the field: the autonomous maker

vexsim's autonomous maker opens a routine of [src/robot/autons.cpp](../src/robot/autons.cpp), draws it on the field, and runs it as you change it. The C++ is the routine: each change is written into the file in place, comments, indentation and all, and nothing else holds a copy of it. Each top-level statement of the routine is a step.

```cpp
void left2Pin() {
    chassis.setPose({57.0f, 6.75f, vexToStdRad(90.0f)});
    robot::startLocalizationHere(RouteLines::LEFT, 0);
    chassis.moveToPoint(35.0f, 14.0f, 2000, {.forwards = false});
    chassis.turnToPoint(23.5f, 23.5f, 1000, {.offset = 180.0f});
    robot::liftTo(LiftHeight::SECOND_STACK);
    wait(300);
    chassis.moveThrough({{40.0f, 29.0f}, {38.0f, 38.0f}}, 2500);
}
FBLIB_AUTON("Left 2 pin", left2Pin);
```

`left2Pin` (abridged above) is a sample: the second pin of the left side, then a path on toward the third. `FBLIB_AUTON` registers it with the selector from its own file, so the selector lists it after the routines [main.cpp](../src/main.cpp) registers, and a new routine changes only this file. The two 5-pin routes open in the maker too.

```bash
vexsim ui                          # in the list: a routine's "…", then Edit
vexsim route run . "Left 2 pin"    # the same run, in a terminal
vexsim routines .                  # the routines, and where each is defined
```

**In the app,** the steps are on the left and the field on the right, and the C++ is a view of its own. *Add a step* finds a motion, a pause or a function by any part of its name. A field tool adds a motion where you click. The selected step's target drags, and so do a path's points: only that number changes in the file.

**Each change runs the routine twice:**

- **FBLib's own dry run** of the routine is the plan: what the selector's preview would draw, on an ideal drive. The field shows its path dotted and each step's end as a numbered outline.
- **The simulated robot's run** is drawn beside it. Each step shows when it ended, how far from the plan, and the motion's `MotionExit` when it isn't `Settled`.

vexsim compiles the routine's file as it is in the maker before each run (a few seconds; nothing else recompiles), with a call before and after each step on that step's own line, so a compiler error is reported on its line of `autons.cpp`. A step whose dry run already ends `Stopped`, `Stalled` or on its timeout is marked *plan:*, since it doesn't reach its target even on an ideal drive.

| Step | What it is |
|---|---|
| `chassis.moveToPoint(35, 14, 2000, {.forwards = false})`, and FBLib's other motions | A motion: its target, timeout, `async`, and its params struct's fields by their own names (the struct's comments are their help). The maker reads FBLib's headers for them, so a field added to a struct appears with no change to vexsim |
| `wait(300)`, `pros::delay(300)` | A pause. FBLib's `wait()` is skipped in a preview |
| `chassis.waitUntilDist(6)`, `chassis.waitUntilSettled()` | A pause on the motion before |
| `robot::closeClaw()`, `setLift(SECOND_STACK)`, `moveTo(35.0f, 14.0f, 500)` | A call of a function the file declares or includes, by its parameters' names; a file-local helper too |
| anything else: an `if`, a loop, a block, `timeline.finish();` | Code, shown and changed as it's written |

A motion waits until it's done unless it says `async` (`true` after its params structs), as FBLib's calls do. An argument that isn't a number, `true`, `false` or an enum's value (`BACK_TO`) is code: it can be changed as text, but not dragged.

**A path** names the points it goes through, and `moveThrough` makes it as the step starts: a smooth curve from where the robot is then, setting off the way it faces, bending through each point. It ends the way its last stretch goes, or facing `PathParams::endHeading`. The maker draws the path from where the step before is planned to end, which is the same curve from a slightly different start.

**New routines** go in this file, after the others, each with its `FBLIB_AUTON` line. `startLocalizationHere(lines, wallSensor)` and `liftTo(height)` were written for the YAML routes the maker used to keep: the first is `startLocalization()` from the pose the routine just set, with the left or right route's exclusion lines, and the second `setLift(height)` under a name of its own.

## Localization

FBLib's own tests show that MCL behaves like 1239E's filter; they can't rank its constants, because their sensor is too simple. vexsim's distance sensors are fitted to the team's SD-card logs: readings arrive late, a wall met at a glancing angle reads short, the lift gets in front of a sensor. Here the constants can be ranked, and your robot's own logs replayed through the filter.

**MCL's log.** The template logs every MCL update to the SD card (`LOG_MCL` in [config.hpp](../include/robot/config.hpp)), and a simulated run has a card when it is given a folder for one:

```bash
vexsim run sim/robot.yaml --program . --field sim/field.yaml --start 62,6.5,0 \
    --env "FBLIB_AUTON=Left 5 pin AWP" --headless --sd card
vexsim mcl-stats card/mcl_log1.1239e
```

`mcl-stats` scores a log, a real robot's or a simulated one's, by the measures 1239E's MCL review used. For the sensors: how often they see nothing, their confidence, the sample period. For the filter: the readings used each update, how many of them the map can't explain, N_eff, resamples, and how far each sensor's readings trail the tracking wheel. The app plays a log on the field, update by update.

**Rank a constant on the routes.** The sweeps named "MCL: ..." vary one constant on both routes and end with the values ranked by how far FBLib's position was from the truth:

```bash
vexsim sweep "MCL: sensor lag"
```
```
ranked by how far the code's position was from the truth, each over 12 trials (2 runs):
   #  FBLIB_MCL_SENSOR_LAG_MS  on average  at the end   at worst  lost (over 6 in off)
   1  20                          1.05 in     0.68 in    5.74 in  0 of 12
   2  40                          1.07 in     0.57 in    5.73 in  0 of 12
   3  30                          1.09 in     0.65 in    7.24 in  1 of 12
   4  10                          1.22 in     1.15 in    6.76 in  2 of 12
   5  0                           1.28 in     1.12 in    6.43 in  2 of 12
```

Any setting in the table below can be ranked the same way: `--vary FBLIB_MCL_NEAR_SIGMA=0.5,0.8,1.2` on a saved sweep or with `--runs`.

**Replay your robot's logs.** `--follow` drives the simulated robot along the path a log recorded, through this program's driver control, and the setting `localize` starts MCL where the log starts. The simulated robot goes where the real one went, with simulated sensors, and vexsim knows where it truly is:

```bash
vexsim run sim/robot.yaml --program . --field sim/field.yaml --mode driver --curve 15,20,1.05 \
    --follow ~/logs/mcl_log162.1239e --env FBLIB_LOCALIZE=left --headless --sd card
vexsim sweep --runs "Replay a left route's MCL log" --follow ~/logs/mcl_log16*.1239e \
    --vary FBLIB_MCL_SENSOR_LAG_MS=0,10,20,30,40 --seeds 2
```

- **`localize`** is `left` or `right` for a log of that route (MCL ignores the beams that cross that route's exclusion lines, as the route sets them), and `on` for any other log.
- **`--curve 15,20,1.05`** is the template's drive curve, which the virtual driver inverts to hold the sticks. The saved runs "Replay ..." have it.
- **The sweep** replays every log with every value, and ranks the values over all the logs.
- **With `--sd`,** the replay writes FBLib's own log of the same drive, to score with `mcl-stats` beside the robot's.

A replay follows the *estimate* the log recorded: where the robot's own localization was wrong, the replay drives the wrong path too. And the simulated field has only what its file has: no other robots, unless the field file adds them.

## Settings

In a simulated run these take the place of the values in `ChassisConfig` and the motions' parameters. Give one as an environment variable, `FBLIB_` and the name in capitals (`--env FBLIB_LATERAL_KP=12`, a sweep's `vary:`), or under its own name in a benchmark controller's `options`. On the robot they don't exist: the code's values are used.

In the app they are a form: the run bar's *Settings*, once the project has run there. Each box shows the value the code has (`lateral_kp` 10, `angular_kp` 171.9), and the routine is a list of the selector's. `vexsim run ... --headless --settings FILE` writes the same list as JSON.

| Setting | In place of |
|---|---|
| `auton`, `alliance`, `skills` | the selector's buttons: a routine's name or its number from 1; `red`, `blue` or `none`; `on` or `off`. With an `auton` and no `alliance`, the alliance is red |
| `lateral_kp`, `lateral_ki`, `lateral_kd`, `angular_kp`, `angular_ki`, `angular_kd` | `lateralGains`, `angularGains` |
| `lateral_integral_zone`, `lateral_integral_limit`, `lateral_sign_flip_reset`, `lateral_derivative_filter` | `lateralOptions` |
| `angular_integral_zone_deg`, `angular_integral_limit`, `angular_sign_flip_reset`, `angular_derivative_filter` | `angularOptions` (the zone in degrees) |
| `settle_ms`, `near_factor`, `near_ms`, `stop_speed`, `stop_turn_speed`, `speed_window_ms` | `exits` |
| `stall_timeout_ms` | `stallTimeoutMs` |
| `max_lateral_accel` | `maxLateralAccel`: how fast bends are taken |
| `slew` | `slew`: how fast a motion's command may grow |
| `drive_ks`, `drive_kv`, `drive_ka`, `drive_kt`, `drive_kp`, `drive_max_velocity`, `drive_max_accel` | `driveModel`, for the planned motions |
| `mcl` | `off`: `startTracking()` doesn't start MCL, so the route runs on odometry and its wall resets |
| `localize` | the template starts MCL when driver control starts, where the run put the robot down: `left` or `right` with that route's exclusion lines, `on` with none. For a [replay of a log](#localization), which runs in driver control |
| `mcl_particles`, `mcl_resample_threshold`, `mcl_critical_resample_threshold`, `mcl_resample_jitter`, `mcl_max_dist_from_odom`, `mcl_tracking_wheel_variance`, `mcl_ime_variance`, `mcl_missed_slide_noise`, `mcl_confidence_threshold`, `mcl_near_sigma`, `mcl_far_sigma_fraction`, `mcl_sensor_count_scaling`, `mcl_fault_tolerance`, `mcl_long_reading_tolerance`, `mcl_max_wall_angle`, `mcl_sensor_lag_ms`, `mcl_sync_prop_driving`, `mcl_sync_prop_idle`, `mcl_seed` | the fields of `mclConfig` |
| `motion` | which of the chassis's motions a benchmark's task runs with, by its name (`moveArc`, `movePlanned`, ...); without it, the one in the table [above](#one-motion-over-many-trials-benchmarks) |
| `radius`, `degrees`, `side`, `face_x`, `face_y`, `end_heading`, `smooth`, `heading` | what that motion needs and the task doesn't say: an arc's radius (and how far `movePlannedArc` turns), the side a swing holds still (`left` or `right`), the point to face, a path's `PathParams`, the heading `settleAt` ends at |
| `backwards`, `max_speed`, `min_speed`, `tolerance`, `heading_tolerance`, `early_exit`, `offset`, `lead`, `lead_decay`, `b_bar`, `zeta`, `lookahead`, `max_accel`, `approach`, `settle_push` | that motion's parameters, where it has them |
| `max_velocity`, `max_accel`, `start_velocity`, `end_velocity`, `max_volts`, `max_jerk`, `settle`, `time_scaling`, `ltv` | the same for the planned motions |
| `hold` | the brake mode in a benchmark: `on` or `off` (coast) |

Your own code can read a setting of its own the same way: `simulator::number("intake_speed", 127)` is 127 on the robot, and whatever `--env FBLIB_INTAKE_SPEED=...` says in a simulated run.

## What the library does in a simulated run

- **Reports its pose** every odometry update. vexsim draws it beside the true pose and measures the difference.
- **Reports each motion:** its target when it starts (`Motion::goal()`), and its `MotionExit` when it ends. A custom motion that doesn't override `goal()` is listed by its timing alone.
- **Reports a planned motion's plan** as it goes: where the robot should be now. A benchmark scores how far from it the robot was. (A vexsim whose `sim.hpp` has no `VEXSIM_PLAN` is told nothing.)
- **Reports which readings MCL used** after each update, each sensor by its port: `used`, or why not (`obstacle`, `out_of_range`, `low_confidence`, `wall_angle`, `near_cut` or `disabled`, its `MclTracking::SensorStatus`). vexsim draws the beams of the ones left out fainter and gives the word in its readout of the sensors. Stopping MCL clears it. A vexsim from before this (its `sim.hpp` has no `VEXSIM_SENSOR_USE`) is told nothing.
- **Draws MCL's disabling obstacles** (`MclTracking::setObstacles()`, which `FieldObstacles::setExclusions()` calls with a route's exclusion lines) on the field in red, in the drawing layer `mcl_obstacles`. Each set takes the place of the last, and none clears it.
- **Draws MCL's particles** and its estimate, in the drawing layer `mcl_particles`: 128 of them, 20 times a second, to 0.1". A recorded left route of the six-bar takes 143 kB for it, not 48, and 6% longer to run. A task of its own draws them (`FBLib drawing`), so that a run that measures its CPU time doesn't count it as MCL's. Where nobody watches (`--headless`, a sweep, a benchmark) there's neither, and the run itself is the same either way.
- **Takes the run's settings** when the `Chassis` is constructed.
- **Tells vexsim which settings it reads,** each with the value the code has for it and the heading it goes under, and for the routine the names the selector has registered. That is what the app's *Settings* form is made from. A setting is told the first time it is read (`simulator::number()`, `flag()`, `text()`, `choice()`), so read the ones a run can give as the program starts.
- **Lets the run choose the routine** (`AutonSelector::select()`, also usable on the robot).
- **Runs a routine by its name in the selected one's place:** `AutonSelector::runSelected()` asks the simulator first (`simulator::runRoute()`), so the routine the maker or `vexsim route run . NAME` runs drives where the selected one would, after everything `autonomous()` does first, registered or not.
- **Finishes its first preview before `initialize()` returns.** A simulated autonomous starts the moment `initialize()` returns, where a field leaves the robot disabled for a while. Without the wait, a routine's first motion queued behind the preview's simulated ones.
- **Seeds MCL from the run's seed** (`MclTracking::Config::seed`), so a run repeats.
- **Names its tasks** (`FBLib MCL`, `FBLib motion`, ...), so that the CPU report of `vexsim run --cpu measure` says which is which. On the robot they have the names too.
- **Logs MCL as on the robot:** to the SD card, which a run has when it is given a folder for one (`--sd FOLDER`).
- **Tells the field what the routine changed.** The simulated claw picks nothing up. So `setPinTaken()` and `setAllianceBaseScored()` in [autons.cpp](../src/robot/autons.cpp) change the template's `fieldObstacles` ([config.hpp](../include/robot/config.hpp)), which tells MCL, RCL and the simulator together: the simulated field's element named as the group is (`simulator::setElement()`) leaves or returns, as it does in MCL's map and RCL's. The simulated distance sensors then see what the real ones would.

## The files here

| File | Contents |
|---|---|
| [robot.yaml](robot.yaml) | 1239E's six-bar robot: the drive with its two 5.5 W motors, the mass, the tracking wheel, the six distance sensors with the errors the team's SD-card logs show. FBLib's own file, begun as a copy of one that vexsim has dropped since; its header says what vexsim has of this robot now |
| [field.yaml](field.yaml) | The 2026-27 field: walls, bases, and the pins and scored bases a routine can take away or add |
| [scenarios/](scenarios) | The five benchmarks |
| [check.py](check.py) | What a push has to keep true in the simulator (below) |
| [../.vexsim/launch.yaml](../.vexsim/launch.yaml), [sweeps.yaml](../.vexsim/sweeps.yaml) | The saved runs (the two routes, driver control, and the replay of a log) and sweeps (routes, gains, MCL's constants), for the commands above and the app |

**For your own robot,** describe it in a `robot.yaml` of your own (vexsim's README, section 4): ports as in your code, mass, wheels, gearing and where the sensors sit. A model nobody measured still shows whether a route's logic works; for numbers worth tuning against, vexsim's calibration guide fits the model to a session of tests on your field.

## What the first runs showed

These are simulation results on vexsim's model of the six-bar robot (6 December 2026), not measurements on the robot. They say what to try first there.

**Routes** (8 runs each, the robot put down 0.5" and 1° off):
- **Both routes run out of time on their last drive.** It starts at about 14.1 s and needs until 15.4-15.5 s; left to finish, it ends 1.0" from its target on both (1.6" at worst).
- **Left, under field control** (`--mode match`): `autonomous()` returns at 14.94 s, the drive goes on, and at 15 s it is cut 4.6" from its target on average (1.8-9.6"), still at 20 in/s.
- **Right, under field control:** `autonomous()` is still running at 15 s (it would return at 15.19 s), and the drive is cut 3.8" from its target on average (0.1-9.0").
- **The perimeter:** the robot is 12.6" or more from the walls when autonomous ends.
- **MCL is what keeps the routes on target.** With it, FBLib's position is 0.9-1.1" off on average. With `mcl` off it is 6-8" off in every run, and the last drive "settles" 3.6" (left) and 8.3" (right) from its target while FBLib believes it is 0.6-0.8" away. Most of that error is there within 3 s, after the opening swing and the first fast drive: a robot sliding sideways is what one forward tracking wheel can't see.

(These numbers, and the ones before them, are from before the library finished its first preview ahead of a simulated autonomous: see [What the library does in a simulated run](#what-the-library-does-in-a-simulated-run). That moves when autonomous starts by a few hundredths of a second, which changes a run as another seed does. The averages hold: on 8 placements each, the routes' position error is 1.02" and 1.14" where it was 0.95" and 1.12". "Lost" counts runs that were ever 6" off, and the template's worst moment is 5.4 to 6.6", on either side of that line: it is 1 run of 8 on each route now, where it was none. Read "never lost" below as "about 6" off at its worst".)

**Where the side sensors sit** (26 December; the routes, 24 runs each, on the robot as it is): with the place the code had for them, 0.3" ahead of the robot's middle, FBLib's position is 1.27" (left) and 1.60" (right) off on average. With the place measured on the robot, 4.5" behind it, 0.95" and 1.12".

**Localization** (the routes: 12 runs per value; replays: the nine logs of 1239E's robot from 12/3, twice each, with the left route's exclusion lines):
- **FBLib's filter in the simulator is scored like the team's on the robot.** By `mcl-stats`, over the nine real logs and over FBLib's logs of their replays: readings used per update 2.48 and 2.42; of those, off the map 32% and 26%; N_eff 765 and 694; resamples 6.2 and 7.5 a second; the estimate's jitter 0.24" and 0.25"; no collapse in either.
- **Sensor lag:** 20 ms does best on the routes (1.05" off on average, never lost) and on the replays (0.96"); 0 ms does worst on both (1.28", lost in 2 of 12; on the replays 1.07"). 1239E found 20-25 ms on the robot.
- **Particles:** on the routes 2048 is never lost; 1024 is lost in 1 run of 12, 512 in 3, 256 in 5 and 128 in 6. On the replays 2048 is 0.96" off on average and lost at some point in 3 of 18; 512 is 1.21" and 7; 128 is 1.40" and 6. Computing time is free in the simulator, so this says what fewer particles cost, not what the Brain can afford.
- **Readings the map doesn't explain** (`faultTolerance`): 0.1 to 0.8 all work (1.04-1.13"); at 0.05 the filter is lost in 6 runs of 12.
- **How hard MCL pulls odometry** (`syncPropDriving`): 0.1 to 0.8 are within noise of each other (1.03-1.13"); the template's 0.35 is never lost.
- **MCL on the replays:** with it 0.96" off on average; without it 3.59", lost in 6 of 18.
- **Where a replay loses the robot** (over 6" off at some point): nearly always in two of the nine logs, one of which runs 87 s, far past the route, where the left route's exclusion lines leave MCL few beams. Replay such a log with `localize` `on`.

**Gains on the left route** (6 runs per value; the last drive's true distance to its target):
- **Angular:** the template's kP 171.9, kD 11.17 gives 1.2" (1.6" at worst). kP 240 gives 0.7-0.9" with kD 8, 11.17 or 16. kP 120 gives 3-8". On the single turn below kD 16 does worst, so kP 240 with kD 8 to 11.17 is what both agree on.
- **Lateral:** kP 10 and 14 give 1.1-1.5" with kD 0.2 or 0.6 (the template's kP 10, kD 0.2: 1.2"): no winner over 6 runs. kP 7 gives 2.0-2.8".

**Single motions** (30 trials each):

| Motion | Template's values | Better in the simulator |
|---|---|---|
| Turn 90° | ends `Stopped` 3.6° off every time (0.68 s); 3% within 2° | kD 8 in place of 11.17: `Settled` every time, 1.3° off, 0.55 s, 87% within 2°. Or kP 240: 1.2° off, 0.67 s |
| Drive 48" | 0.7" off (1.1" at the 95th percentile), 87% within 1" | kD 0.6: 0.4" off, 100%. kP 14, kD 1.0: 0.2" off, 100% |
| Boomerang to (30, 30) | flat out: 3.7" off, and odometry 3.8" off, because the robot slides in the curve (it has a [bend limit](#what-the-motions-that-curve-show) since) | `maxSpeed` 60: 1.1" off, 97% within 2" and 3°, in 3.2 s. At 40 1.0" and 97%, in 5.6 s |
| RAMSETE S-curve with a shove | flat out: `Settled` every time in 3.5 s, 1.8" off at the end, which is how far off its own position is (no sideways wheel: it slides 6.0" wide in the bends and can't see it) | `maxSpeed` 90 with `bBar` 4: strays 3.2", `Settled` in 3.7 s, 1.5" off at the end |

Two things in the first results looked like the library's:
- **The stall exit could end a motion that was moving.** RAMSETE did, at 17 in/s on the S-curve; it slows for the end now and settles ([below](#what-the-makers-first-routes-showed)).
- **The boomerang and RAMSETE didn't finish at low speed limits.** `maxSpeed` caps the output a side gets, the turn's with the drive's, and this robot takes 3.2 V a side to turn at all: a boomerang at 60 was still turning when its 6 s were over, at 40 it drove past its target, 24" to the side, and RAMSETE at 50 always ran out of time. A turn that is held back so gets more than `maxSpeed` now ([README](../README.md#slow-motions)): the boomerang settles in 3.2 s at 60 and 5.6 s at 40, and the S-curve in 6.6 s at 50.

## What the motions that curve show

25 December 2026, with the bend limit (`maxLateralAccel`) and the newer motions: [to_pose.yaml](scenarios/to_pose.yaml) and [paths.yaml](scenarios/paths.yaml), 30 trials a row, on odometry alone. The template sets no limit; vexsim works out 32 in/s² for this robot.

| Motion | Bend limit | Time | Off its target, in truth | Furthest from its path |
|---|---|---|---|---|
| `moveBoomerang` to (30, 30) | none | 1.9 s | 3.7" | |
| | 32 | 2.3 s | 1.5" | |
| | 15 | 3.1 s | 1.2" | |
| `moveThrough` along the S | 32 | 3.9 s | 1.5" | 2.5" |
| | 15 | 5.4 s | 1.4" | 2.9" |
| `movePurePursuit` | 32 | 4.0 s | 2.0" | 2.4" |
| | 15 | 5.8 s | 1.6" | 1.9" |
| `movePlanned` | 32 | 4.0 s | 1.5" | 1.5" |
| | 15 | 4.8 s | 1.5" | 1.5" |

- **What's left at the end of a path is the odometry's:** 1.4" and more of it. No sideways wheel, and no MCL in these runs, so nothing sees the robot slide.
- **A slow bend is hard for this robot.** It takes nearly 5 V between its sides to turn at all. With a bend limit `moveThrough` holds its wheels to the speeds it asks for, and `movePurePursuit` always does: told them as volts alone they ran 3 to 5" wide of the S at 15, and took 7 and 10 s. The plan knows what a turn takes beforehand (`drive_kt`), and stays nearest.

## What the maker's first routes showed

The sample, a route with every motion, and paths (`moveThrough`). Simulation, not the robot.

- **The sample runs to the end of its path:** 8.0 to 9.3 s on six seeds. It scores 0.4 to 0.9" from the alliance base at (47, 23.5). Its path, at FBLib's defaults, ends `Settled` 1.3 to 1.6 s after it starts, within its 1" and 2° by FBLib's own position and 0.8 to 2.0" from (38, 38) in truth: the difference is how far FBLib's position is from the robot's at that moment. Over 40 seeds it settles in 39. (Since 26 December the side sensors are where the robot has them, 4.5" behind its middle: 1.9" from (38, 38) in the middle one of 48 runs, 3.0 to 3.4" in six. With the code's old place for them it was 2.3" in the middle one, and 3" or more in seven.)
- **A backwards `moveToPoint` turns much further than its dry run:** the first step, 23" backwards from the start, ends facing 172 to 198° where the dry run ends it at 113°, and 1.9 to 3.5" from its target: on its 2 s timeout in two runs of three, `Stopped` in the third.
- **Some targets don't work on an ideal drive either:** `moveBoomerang` from (47, 22) facing 68° to (38, 38) facing 0°, lead 0.4, ends `Stalled` 6.6" to the side of its target in FBLib's own dry run. The maker marks such a step before anything is simulated.
- **An exported routine drives as its route did:** with ideal sensors, each of eight motions ended within 0.11" of where the route's run ended it, and the same way. A path is the same call in both (`moveThrough`), made where the robot is.

**Paths** (`moveThrough` alone on the simulated robot, with odometry only; eight seeds a row; the dry run settles on every one). *Before* is the library as it was when the maker first drove a path (`70a0577`); the three things it showed are fixed in the library, below the table.

| Path and settings | Before | Now |
|---|---|---|
| 57" through two points, the defaults | `Stalled` after 3.1 s, facing 159° off the path's end heading, 2.3" off its end | `Settled` in 2.7 s, 2.0" off |
| the same, `max_speed` 90 | `Stalled` after 3.6 s, 3.1 to 3.3" off | `Settled` in 3.0 s, 1.9" off |
| the same, `max_speed` 90, `max_accel` 50 | `Stalled` after 4.0 s, 1.5" off | `Settled` in 3.8 s, 1.0" off |
| the same, `max_speed` 90, `max_accel` 50, `b_bar` 4 | `Settled` in one run, `Stalled` in two, 0.9 to 1.0" off | `Settled` in 3.5 s, 0.9" off |
| the same, `max_accel` 40 | `Settled` in 4.7 s, 2.1" off | `Settled` in 4.2 s, 1.0" off |
| the same, `max_speed` 60 | on its 5 s timeout, 5.0 to 5.3" off | `Settled` in 3.9 s, 1.0" off |
| the same, `max_speed` 40 | | `Settled` in 5.7 s, 0.5" off, given 8 s |
| the sample's 18" path, the defaults | (with `max_accel` 60, `b_bar` 4) `Stopped` after 2.7 s, 1.0 to 1.5" off | `Settled` in 1.7 s, 0.6" off |
| the same, `max_speed` 80 | `Stalled` after 1 s, without having moved | `Settled` in 1.8 s, 0.6" off |
| the same, `max_speed` 50 | | on its 2.5 s timeout, 0.5" off and still turning to the end heading: given 6 s it is `Settled` in 2.9 s, 0.3" off |

What the first paths showed, and what the library does now ([RAMSETE.hpp](../include/FBLib/Movement_Control/RAMSETE.hpp) has each in full):

- **It didn't stop.** The speed profile's fall was a plan the drive followed a tenth of a second late: at `max_speed` 90 it reached the end at about 38 in/s, ran 5" past it, and the stall exit ended the motion while it turned back. *Now* the forward command is never more than the lateral PID's for the distance left, as in every other motion: 13 to 18 in/s two inches out, and about an inch past the end at most.
- **It didn't start.** At `max_speed` 80 the first command was a tenth of the top speed (about 0.75 V), which doesn't move this robot, and the profile rose only with the distance covered. *Now* it rises with the time since the start as well: moving after 0.1 s at any top speed.
- **It didn't settle inside 1" and 2°.** It arrived an inch or more to the side and a few degrees off, where the settle's P output is under the drive's static friction, and ended `Stopped`. Three things changed:
  - *The approach:* over the last 12" (`approach`) it steers with the angular PID at the path a little ahead, then at the end point itself, so it arrives on the point and what is left is a turn to the end heading. RAMSETE's own corrections fade with the speed and came to less than it takes to turn this drive at all. With `approach: 0` the sample's path, in its route, settles in 1 run of 40.
  - *Bends:* the profile takes a bend at half of `max_accel` sideways. Faster than that, this robot can't turn as quickly as the path does, runs wide and slips.
  - *At rest outside its tolerance* the output grows until the robot moves (`settle_push`), and it turns to face an end beside it only once it has stopped.

What is still the robot's, with this model of it:

- **A slower path is a more exact one,** by a lower `max_accel` or a lower `max_speed`: flat out the 57" path ends 2.0" off, at `max_accel` 40 or `max_speed` 60 1.0" (in 4.2 and 3.9 s), at `max_speed` 40 0.5" (5.7 s). On a short path with a tight bend a lower `max_accel` costs more time than it may have (the sample's, in its route, at `max_accel` 50: settled in 25 runs of 40, the rest on its 2.5 s timeout).
- **Its position slides.** Flat out through the 57" path's bend the robot ends 2.0" from the end while FBLib believes it is within an inch: no sideways wheel, and no MCL in these runs. `max_accel` 40 brings that to 1.0".
- **RAMSETE's steering runs wide in bends** on this drive with no bend limit set: 3.8" at most in a run flat out, 2.6" at `max_speed` 80 and 1.5" at 60, on average over 8 paths (`b_bar` 4 pulls it back harder). A larger `approach` steers more of the path with the angular PID: on the sample's route, `approach: 100` ends 0.7" from the end in truth at the median of 40 runs, where the default's 12" ends 1.7".

## Checked on every push

[check.py](check.py) runs in CI ([tests.yml](../.github/workflows/tests.yml), *In the vexsim simulator*) against vexsim's `ui` branch, and by hand with `python sim/check.py`. It takes about a minute after the build.

| It runs | A push fails if |
|---|---|
| both routes, twice each | a run doesn't finish, FBLib's position is 2.5" off on average or 12" off at any moment, or the robot ends autonomous touching the perimeter |
| the sample routine, by its name, five times | a step doesn't end, the robot ends 3" or more from the end of its path in the middle one of the five, or a motion of the dry run doesn't settle |
| the sample routine, picked in the selector | it isn't listed under its `FBLIB_AUTON` name, or doesn't make its motions |
| a run that writes its settings (`--settings`) | the library doesn't tell vexsim its settings: the routines the selector has, a gain with the code's value |
| a benchmark of one turn | it doesn't run |

The limits are wide: they catch a change that breaks a route, not one that makes it a little worse. vexsim's own CI runs its tests of FBLib against this branch's head too.

## Limits

- **The model isn't the robot.** vexsim's six-bar model is fitted to the team's logs where they exist and assumed elsewhere (its file says which). A gain that wins here is a starting point for the robot, not a result.
- **Mechanisms don't handle game pieces.** The lift and claw move, but nothing is picked up or scored; the routine tells the field what changed.
- **Three-wire (ADI) devices** aren't simulated: pneumatics remember their value, inputs read 0.
- **The brain screen** is a stand-in: the selector and the preview build and run, and nothing is drawn.
- **The simulated robot's file is FBLib's own.** It doesn't follow vexsim's model of this robot, `1239e_six_bar_cad_match.yaml`; its header says how the two differ.
- **A route is steps one after another.** It has no `if`, no loop and no open-loop push (`drivetrain.setVoltage`), which the template's own routes use: put those in a function and call it from a step.
