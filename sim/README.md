# 1239E's six-bar program in the vexsim simulator

[vexsim](https://github.com/jiazegao/vexsim) builds this PROS project, team 1239E's six-bar program on FBLib, for a PC, unchanged, and runs it against a simulated robot on a simulated field. Its robot slides sideways in a fast turn, its motors run the V5 firmware's loops, heat and sag the battery, and its sensors answer late and with noise.

FBLib's own tests ([tests/](../tests)) check the library's logic on an ideal drivetrain in milliseconds. vexsim answers the other question: what does this program do on a robot that behaves like the real one, over many runs?

| You want to | Run | Took here (16 workers) |
|---|---|---|
| see a routine, and how each of its motions ended | `vexsim run ... --env FBLIB_AUTON=L_5P --headless`, or `vexsim ui` | 4 s |
| know how a routine does over many runs, the robot put down a little differently each time | `vexsim sweep Routines` | 5 s for 16 runs |
| know what the wall resets and MCL are worth | `vexsim sweep "Routines: RCL and MCL"` | 12 s for 48 runs |
| try gains or MCL's constants on a routine without a rebuild | `vexsim sweep "L_5P: angular gains"` | |
| tune one motion: a turn, a drive, a curve to a pose, a path | `vexsim bench sim/scenarios/turn_90.yaml` | 2 s for 80 trials |
| replay the robot's MCL logs through the filter | `vexsim sweep --runs "Replay a left routine's MCL log" --follow LOGS` | |
| change a routine on the field and see it driven, the C++ written as you go | `vexsim ui`, then a routine's *Edit* | a few seconds a run |

Nothing here changes what runs on the robot. FBLib's simulator support is one file, [Simulator.cpp](../src/FBLib/Simulator.cpp), which only does anything in a vexsim build, and the program reaches it through FBLib's functions (`FBLIB::simulator::...`), which return the robot's values on the robot.

## Set up

vexsim needs Python 3.11 or newer and g++ 11 or newer (on Windows, MSYS2's; its README has the steps). It doesn't need the PROS toolchain.

```bash
git clone -b ui https://github.com/jiazegao/vexsim
python -m pip install -e "vexsim[viz,ui]"
vexsim doctor        # checks the compiler
```

Running a routine by its name (`vexsim route run`, `--routine`, the autonomous maker) needs vexsim's fixes for a program like this one, with 1239E's `include/custom/auton.hpp` beside FBLib's selector and its chassis a global `chassis` (December 2026). Without them vexsim picks the routine from the header and crashes, or fails to compile the routine's run.

## Run a routine

From this project's folder:

```bash
vexsim run sim/robot.yaml --program . --field sim/field.yaml --start 62,6.5,0 --env FBLIB_AUTON=L_5P --headless
```

- **`--start`** is where the robot really stands: x, y in inches from the field's centre and its heading in degrees, counter-clockwise from +x. The left routines start at 62, 6.5, 0 and the right ones at 6.5, 62, 90: a few inches nearer the wall than their `setPose` (57, 6.75), where the team puts the robot (RCL's front reset finds it at x ≈ 62 in the team's logs).
- **`--env FBLIB_AUTON=L_5P`** picks the routine, since nobody can tap the simulated screen: one of `AutonCollection`'s names ([auton_selector.hpp](../include/custom/auton_selector.hpp)) or its number from 1. FBLib runs it as if an alliance color had been picked (red, unless `FBLIB_ALLIANCE` says), and `FBLIB_SKILLS=on` runs `skills()` as the Match/Skills button does.
- **`--routine NAME`** runs a routine by its name instead, registered or not (`skills`, `soloAWP`, `testPid` too), where the selected one would run: `vexsim route run . L_5P` does that step by step ([below](#routines-edited-on-the-field-the-autonomous-maker)).
- **`--headless`** prints the result; leave it out to watch the run in a window. `--seed 4` gives another run. The same seed gives the same run exactly, MCL's random particles included.
- **`--mode match`** runs under field control, which ends autonomous at 15 s. The default runs the routine to its end.

The run ends with a table of the motions FBLib made (L_5P, seed 0):

```
  the motions the robot code reported (18), each against its own target:
      #    ended    took  motion                                       how it ended  really off        it thought        still moving
      1     3.35    0.80  moveToPoint (35, 17)                         timeout       3.58 in           1.15 in           13.7 in/s, 304°/s
      2     3.80    0.45  turnToPoint to face (23.5, 23.5), 180° off   timeout       64.0°             69.4°             0.2 in/s, 411°/s
     ...
      6     5.59    0.28  moveDistance (47.0653, 25.3235)              settled       0.33 in           0.08 in           0.1 in/s, 4°/s
     ...
     18    15.73    1.08  moveToPoint (47.5, -23.5)                    settled       0.77 in           0.65 in           0.9 in/s, 0°/s
  autonomous took 15.46 s, 0.46 s past its time; when its time was up the robot was 15.59 in from the nearest wall (clear of the perimeter)
```

| Column | Meaning |
|---|---|
| ended, took | seconds into autonomous when the motion ended, and how long it ran |
| how it ended | the motion's `MotionExit`, as `chassis.recentResults()` has it |
| really off | how far the robot truly was from the motion's target when it ended (for a turn, in degrees) |
| it thought | the same from FBLib's own pose |
| still moving | the robot's true speed and turning then |

The difference between "really off" and "it thought" is the localization error at that moment. The routines keep 1239E's LemLib timeline (`moveToPoint()`, `turnToPoint()` and `turnToHeading()` in [util_funcs.cpp](../src/custom/util_funcs.cpp) give each motion its whole timeout), so most motions end on their timeout while still moving, by design: read those rows for where the robot was at each hand-over. A `moveToPoint()` that starts within 7.5" of its target is FBLib's `moveDistance()` along the heading, as LemLib drove it (row 6).

The last line is the autonomous win point's perimeter rule (SC8): how long `autonomous()` took, and how far the robot's outline was from the nearest wall when it returned.

**In the app.** `vexsim ui` in this folder opens vexsim's browser app. Its run bar has the saved runs of [.vexsim/launch.yaml](../.vexsim/launch.yaml): L_5P, R_5P, L_4P_E, Skills, Driver control and the replays of a log. It draws the field, the robot where it really is and where FBLib thinks it is, the distance sensors' beams (faint where MCL left the reading out, and its readout of the sensors says why), the routine's exclusion lines in red, MCL's particles, and plots of anything the run records. *Motions*, under the field, is the table above as the run makes it; *Settings*, in the run bar, is a form of every [setting](#settings), each with the value the code has for it.

## Routines over many runs: sweeps

A sweep runs saved runs once per seed, and per value of the settings it varies. Each trial puts the robot down a little off its start (here 0.5 in and 1° standard deviation), as a hand does.

```bash
vexsim sweep --list
vexsim sweep Routines
vexsim sweep "Routines: RCL and MCL"
vexsim sweep "L_5P: angular gains"
vexsim sweep --runs L_5P --vary FBLIB_STOP_SPEED=4,8 --seeds 10    # one that isn't saved
```

[.vexsim/sweeps.yaml](../.vexsim/sweeps.yaml) has the saved ones. For each run and variation a sweep prints the autonomous time, the perimeter check, how far FBLib's pose was from the truth, and each motion over the trials:

```
  autonomous: 15.46 / 15.46 / 15.46 s (mean / p95 / max), 8 of 8 past its 15 s
  at its end: clear of the perimeter in 8 of 8 (the nearest wall 14.31 in away at the closest)
  clear of the walls at 15 s in 8 of 8
  the code's position: off by 0.88 in on average, 0.61 / 0.95 / 1.00 in at the end (mean / p95 / max); lost (over 6 in off at some point) in 0 of 8
    #  step                                         ended (s)  really off: mean / p95 / max    it thought    how it ended
    1  moveToPoint (35, 17)                              3.35  2.96 / 4.11 / 4.24 in           1.74 in       timeout 8
   ...
   18  moveToPoint (47.5, -23.5)                        15.85  0.98 / 1.44 / 1.47 in           0.96 in       stopped 4, settled 4
```

A sweep with more than one variation ends with them ranked, by how far FBLib's position was from the truth. That ranks localization, not the routine: for gains, read each variation's motions (above) too. The result is kept in `.vexsim/sweeps/` (`result.json`, `trials.csv`, and `steps.csv` with every motion of every trial), and the app's Sweeps page shows it.

## One motion over many trials: benchmarks

`vexsim bench` gives the program one task per trial: a heading to turn to, a distance, a point, a pose, or a path. `FBLIB::simulator::runBenchmark(chassis)`, first in `autonomous()` ([main.cpp](../src/main.cpp)), runs it with FBLib's motion for it, with the program's chassis and gains. Each controller in a scenario is this project with its own settings, so gains are compared without a rebuild, on the same seeds.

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

A benchmark scores the true pose, not FBLib's: success within the task's tolerance, the final error, the time, and how the motion ended. It writes `report.html` with the charts, and `vexsim bench compare A B` compares two results seed by seed. To try other values, copy a controller line in the scenario and change its `options`.

## Routines edited on the field: the autonomous maker

vexsim's autonomous maker opens a routine of [src/auton.cpp](../src/auton.cpp), draws it on the field, and runs it as you change it. The C++ is the routine: each change is written into the file in place, comments, indentation and all. Each top-level statement of the routine is a step.

```bash
vexsim ui                     # in the list: a routine's "…", then Edit
vexsim route run . L_5P       # the same run, in a terminal
vexsim routines .             # the routines, and where each is defined
```

- **Which routines.** The ten that `AutonCollection` lists are registered beside their functions too, `FBLIB_AUTON("L_5P", left5pin);`, so vexsim lists them under the selector's names. (FBLib's selector lists a name once, so on the robot that changes nothing: keep the two in step when a routine is added or renamed.) The file's other functions (`skills`, `soloAWP`, `testPid`, the starts) are listed as not registered, and run by their names too. A routine made in the maker gets its own `FBLIB_AUTON` line, which adds it to the selector after the ten.
- **Its steps.** The routines call the program's helpers ([util_funcs.hpp](../include/custom/util_funcs.hpp)), not FBLib's motions directly. A `// vexsim:` comment above a helper's declaration says how it moves the robot: `moveToPoint()` goes to (x, y), so the maker draws it and its point drags; `moveForward()` drives `inches` along the heading; `wait()` is a pause, which the selector's preview skips. `turnToPoint()`, `turnToHeading()`, `drive()` and the mechanisms' calls are calls: no such comment describes a turn to a point or a heading. An argument that isn't a number, `true`, `false` or an enum's value (`{.offset = 180}`, `LIFT_HEIGHTS[SECOND_STACK]`) is code: it can be changed as text, but not dragged.
- **The plan** is FBLib's own dry run of the routine, what the selector previews, and each run of the routine is drawn beside it. vexsim compiles the routine's file before each run, with a call before and after each step on that step's own line.

`vexsim route run . L_5P` (seed 0): 33 steps, done 15.75 s into autonomous, its last move `Settled` 0.62 in from (47.5, -23.5); FBLib's dry run of it settles that move too, after 10.39 s of motion. `--routine skills` runs `skills()` the same way: 54 motions in 52.5 s of the 60 s skills period.

## Localization

vexsim's distance sensors are fitted to the team's SD-card logs: readings arrive late, a wall met at a glancing angle reads short, the lift gets in front of a sensor. Here MCL's constants can be ranked, and the robot's own logs replayed through the filter.

**Rank a constant.** The sweeps named "MCL: ..." vary one constant on L_5P and R_5P and end with the values ranked:

```bash
vexsim sweep "MCL: sensor lag"
```
```
ranked by how far the code's position was from the truth, each over 12 trials (2 runs):
   #  FBLIB_MCL_SENSOR_LAG_MS  on average  at the end   at worst  lost (over 6 in off)
   1  30                          0.96 in     0.63 in    5.38 in  0 of 12
   2  20                          1.04 in     1.16 in    5.81 in  0 of 12
   3  10                          1.05 in     1.22 in    6.20 in  1 of 12
   4  40                          1.06 in     0.52 in    5.96 in  0 of 12
   5  0                           1.31 in     1.15 in   10.48 in  3 of 12
```

Any setting in the table below can be ranked the same way: `--vary FBLIB_MCL_NEAR_SIGMA=0.5,0.8,1.2` on a saved sweep or with `--runs`.

**Replay the robot's logs.** `--follow` drives the simulated robot along the path a log recorded, through this program's driver control, and the setting `localize` starts MCL where the log starts. The simulated robot goes where the real one went, with simulated sensors, and vexsim knows where it truly is:

```bash
vexsim run sim/robot.yaml --program . --field sim/field.yaml --mode driver --curve 15,20,1.05 \
    --follow ~/logs/mcl_log162.1239e --env FBLIB_LOCALIZE=left --env FBLIB_BRAKE=hold --headless
vexsim sweep --runs "Replay a left routine's MCL log" --follow ~/logs/mcl_log16*.1239e \
    --vary FBLIB_MCL_SENSOR_LAG_MS=0,10,20,30,40 --seeds 2
```

- **`localize`** is `left` or `right` for a log of a routine on that side (MCL ignores the beams that cross that side's exclusion lines, as the routines set them), and `on` for any other log. MCL starts as `startMcl()` starts it, without the wall resets.
- **`brake`** `hold` holds the drive in driver control as autonomous does, so a replayed autonomous path stops as it did.
- **`--curve 15,20,1.05`** is the program's throttle curve, which the virtual driver inverts to hold the sticks. The saved runs "Replay ..." have it.

A replay follows the *estimate* the log recorded: where the robot's own localization was wrong, the replay drives the wrong path too. (vexsim's sample log `examples/logs/left40_simulated.1239e`, replayed with `localize` `left`: FBLib's position 1.0" off the truth on average over 12 seeds; without `localize`, MCL never starts and it is 49" off.)

**The program's own MCL log.** `initLog()` writes the team's log to the SD card, and a simulated run has a card when it is given a folder for one (`--sd card`). vexsim reads it as it reads the robot's: `vexsim mcl-stats card/mcl_log1.1239e`, `--follow`, the app's log view. FBLib reports neither its particles nor the odometry step to it, so the log has `nan` for those, and `mcl-stats` leaves out what it works out from them (the sensors' lag, the estimate's jitter).

## Settings

In a simulated run these take the place of the values in `chassisConfig` ([configs.hpp](../include/custom/configs.hpp)) and the motions' parameters. Give one as an environment variable, `FBLIB_` and the name in capitals (`--env FBLIB_LATERAL_KP=12`, a sweep's `vary:`), or under its own name in a benchmark controller's `options`. On the robot they don't exist: the code's values are used.

In the app they are a form: the run bar's *Settings*. Each box shows the value the code has (`lateral_kp` 10, `angular_kp` 171.9), and the routine is a list of the selector's. `vexsim run ... --headless --settings FILE` writes the same list as JSON.

| Setting | In place of |
|---|---|
| `auton`, `alliance`, `skills` | the selector's buttons: a routine's name or its number from 1; `red`, `blue` or `none`; `on` or `off`. With an `auton` and no `alliance`, the alliance is red |
| `tracking` | what `startMcl()` starts: `rcl+mcl` (the robot's), `rcl` (the wall resets only), `mcl` (MCL only) or `odom` (neither) |
| `localize` | `off` (the robot's), or MCL started in driver control where the run put the robot down: `left` or `right` with that side's exclusion lines, `on` with none. For a [replay of a log](#localization) |
| `brake` | driver control's brake mode: `coast` (the robot's), `hold` or `brake` |
| `lateral_kp`, `lateral_ki`, `lateral_kd`, `angular_kp`, `angular_ki`, `angular_kd` | `lateralGains`, `angularGains` |
| `lateral_integral_zone`, `lateral_integral_limit`, `lateral_sign_flip_reset`, `lateral_derivative_filter` | `lateralOptions` |
| `angular_integral_zone_deg`, `angular_integral_limit`, `angular_sign_flip_reset`, `angular_derivative_filter` | `angularOptions` (the zone in degrees) |
| `settle_ms`, `near_factor`, `near_ms`, `stop_speed`, `stop_turn_speed`, `speed_window_ms` | `exits` |
| `stall_timeout_ms` | `stallTimeoutMs` |
| `max_lateral_accel` | `maxLateralAccel`: how fast bends are taken |
| `slew` | `slew`: how fast a motion's command may grow |
| `drive_ks`, `drive_kv`, `drive_ka`, `drive_kt`, `drive_kp`, `drive_max_velocity`, `drive_max_accel` | `driveModel`, for the planned motions |
| `mcl` | `off`: `startTracking()` doesn't start MCL, so a routine runs on odometry and its wall resets (as `tracking` `rcl` does) |
| `mcl_particles`, `mcl_resample_threshold`, `mcl_critical_resample_threshold`, `mcl_resample_jitter`, `mcl_max_dist_from_odom`, `mcl_tracking_wheel_variance`, `mcl_ime_variance`, `mcl_missed_slide_noise`, `mcl_confidence_threshold`, `mcl_near_sigma`, `mcl_far_sigma_fraction`, `mcl_sensor_count_scaling`, `mcl_fault_tolerance`, `mcl_long_reading_tolerance`, `mcl_max_wall_angle`, `mcl_sensor_lag_ms`, `mcl_sync_prop_driving`, `mcl_sync_prop_idle`, `mcl_seed` | the fields of `mclConfig` |
| `motion` | which of the chassis's motions a benchmark's task runs with, by its name (`moveArc`, `movePlanned`, ...); without it, the one in the table [above](#one-motion-over-many-trials-benchmarks) |
| `radius`, `degrees`, `side`, `face_x`, `face_y`, `end_heading`, `smooth`, `heading` | what that motion needs and the task doesn't say: an arc's radius (and how far `movePlannedArc` turns), the side a swing holds still (`left` or `right`), the point to face, a path's `PathParams`, the heading `settleAt` ends at |
| `backwards`, `max_speed`, `min_speed`, `tolerance`, `heading_tolerance`, `early_exit`, `offset`, `lead`, `lead_decay`, `b_bar`, `zeta`, `lookahead`, `max_accel`, `approach`, `settle_push` | that motion's parameters, where it has them |
| `max_velocity`, `max_accel`, `start_velocity`, `end_velocity`, `max_volts`, `max_jerk`, `settle`, `time_scaling`, `ltv` | the same for the planned motions |
| `hold` | the brake mode in a benchmark: `on` or `off` (coast) |

`tracking`, `localize` and `brake` are the program's own ([util_funcs.cpp](../src/custom/util_funcs.cpp)): `FBLIB::simulator::choice("tracking", {...}, "rcl+mcl")` is `rcl+mcl` on the robot, and whatever `--env FBLIB_TRACKING=...` says in a simulated run. Any code can read a setting of its own the same way.

## What the library and the program do in a simulated run

- **FBLib reports its pose** every odometry update. vexsim draws it beside the true pose and measures the difference.
- **FBLib reports each motion:** its target when it starts (`Motion::goal()`), and its `MotionExit` when it ends. The program's own `moveToPoint()` motion says what it aims for too: the motion it chose once it starts, `moveDistance`'s end along the heading within 7.5" or the point.
- **FBLib reports a planned motion's plan** as it goes: where the robot should be now. A benchmark scores how far from it the robot was. (A vexsim whose `sim.hpp` has no `VEXSIM_PLAN` is told nothing.)
- **FBLib reports which readings MCL used** after each update, each sensor by its port: `used`, or why not (`obstacle`, `out_of_range`, `low_confidence`, `wall_angle`, `near_cut` or `disabled`, its `MclTracking::SensorStatus`). vexsim draws the beams of the ones left out fainter and gives the word in its readout of the sensors. Stopping MCL clears it. A vexsim from before this (its `sim.hpp` has no `VEXSIM_SENSOR_USE`) is told nothing.
- **FBLib draws MCL's disabling obstacles** on the field in red, in the drawing layer `mcl_obstacles`: the exclusion lines a routine sets with `setMclObstacles()` (`MclTracking::setObstacles()`), each set in place of the last.
- **FBLib draws MCL's particles** and its estimate, in the drawing layer `mcl_particles`: 128 of them, 20 times a second, to 0.1". A recorded left route of the six-bar takes 143 kB for it, not 48, and 6% longer to run. A task of its own draws them (`FBLib drawing`), so that a run that measures its CPU time doesn't count it as MCL's. Where nobody watches (`--headless`, a sweep, a benchmark) there's neither, and the run itself is the same either way.
- **FBLib takes the run's settings** when the `Chassis` is constructed, and tells vexsim which it reads, each with the value the code has; the program reads its own as it starts ([main.cpp](../src/main.cpp)), so the app's form has them before a run.
- **FBLib lets the run choose the routine** (`AutonSelector::select()`), and **runs a routine by its name in the selected one's place**: `runSelected()`, which `runAuton()` calls, asks the simulator first (`simulator::runRoute()`).
- **FBLib finishes its first preview before `initialize()` returns.** A simulated autonomous starts the moment `initialize()` returns, where a field leaves the robot disabled for a while.
- **FBLib seeds MCL from the run's seed**, so a run repeats.
- **FBLib names its tasks** (`FBLib MCL`, `FBLib motion`, ...), so that the CPU report of `vexsim run --cpu measure` says which is which. On the robot they have the names too.
- **The program tells the field what the routine changed.** The simulated claw picks nothing up. So `setPinAndCupDisability()` and `setAllianceBaseScored()` tell the simulated field as they tell MCL's map (`FBLIB::simulator::setElement()`, by the names of [field.yaml](field.yaml)'s elements), and the simulated distance sensors see what the real ones would. L_5P takes pins 2 and 3 off the field and scores alliance base 2.
- **The program's `Timer` reads the brain's clock** (`pros::micros()`), the simulated one in a simulation.

## The files here

| File | Contents |
|---|---|
| [robot.yaml](robot.yaml) | 1239E's six-bar robot: the drive with its two 5.5 W motors, the mass, the tracking wheel, the six distance sensors with the errors the team's SD-card logs show. FBLib's own file, begun as a copy of one that vexsim has dropped since; its header says what vexsim has of this robot now |
| [field.yaml](field.yaml) | The 2026-27 field: walls, bases, and the pins and scored bases a routine can take away or add |
| [scenarios/](scenarios) | The five benchmarks |
| [check.py](check.py) | What a push has to keep true in the simulator (below) |
| [../.vexsim/launch.yaml](../.vexsim/launch.yaml), [sweeps.yaml](../.vexsim/sweeps.yaml) | The saved runs (L_5P, R_5P, L_4P_E, Skills, driver control, the replays) and sweeps (routines, RCL and MCL, gains, MCL's constants), for the commands above and the app |

## What the runs showed

Simulation results on vexsim's model of the six-bar robot (`robot.yaml`), on 28 December 2026, not measurements on the robot. They say what to try first there.

- **Both routines localize, and both run past the 15 s** (`vexsim sweep Routines`, 8 placements each). L_5P: FBLib's position is 0.88" off on average, 4.8" at worst, never lost (over 6" off), and `autonomous()` returns at 15.46 s in every run (at 14.92 s before the routes of 8 December). R_5P: 1.08" on average, 7.3" at worst, lost in 1 run of 8, and 15.19 s. Under field control the last move of each is cut short: it starts at 14.65 s in L_5P and at 14.18 s in R_5P. Both end clear of the perimeter.
- **RCL and MCL together are what keep them on target** (`"Routines: RCL and MCL"`, 6 placements of each routine): both, 1.03" off on average, lost in 1 run of 12; MCL alone 1.34", lost in 4; odometry alone 2.76" and the wall resets alone 6.15", lost in all 12. (The robot is put down at x 62, where the routines' `setPose` says 57: without the front reset FBLib starts 5" off, which, in these runs, partly cancels the slide of the opening pivot.)
- **Turning gains on L_5P** (`"L_5P: angular gains"`, 6 runs a variation): at kP 171.9 or 240 the last move ends 0.9 to 1.2" from its target on average, whatever kD; with kD 8 it ends `Settled` in 11 runs of 12, where the program's kP 171.9, kD 11.17 settles it in 2 of 6 (1.08" off on average). At kP 120 it ends 1.6 to 4.4" off, and in most runs on its timeout. Localization barely changes with them (0.90 to 1.10").
- **MCL's sensor lag** (`"MCL: sensor lag"`, 12 runs a value): 20 and 30 ms do best (1.03 and 1.04" off on average, lost in 1 of 12 each), 10 and 40 ms are close (1.12 and 1.18"), and 0 ms is worst (1.24").
- **A 90° turn** (`turn_90.yaml`, 10 trials a row): the program's gains end `Stopped` 4.6° off (0.67 s), never within the benchmark's tolerance; kD 8 in place of 11.17 settles 0.6° off in 0.54 s (10 of 10 within), and kP 240 with kD 11.17 1.0° off in 0.63 s (9 of 10).

## What the motions that curve show

25 December 2026, with the bend limit (`maxLateralAccel`) and the newer motions: [to_pose.yaml](scenarios/to_pose.yaml) and [paths.yaml](scenarios/paths.yaml), 30 trials a row, on odometry alone. The program sets no limit; vexsim works out 32 in/s² for this robot file.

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

## Checked on every push

[check.py](check.py) runs in CI ([tests.yml](../.github/workflows/tests.yml), *In the vexsim simulator*) against vexsim's `ui` branch, and by hand with `python sim/check.py`. It took 37 s here after the build.

| It runs | A push fails if |
|---|---|
| L_5P and R_5P, twice each | a run doesn't finish, FBLib's position is 2.5" off on average or 12" off at any moment, or the robot ends autonomous touching the perimeter |
| L_5P, by its name, step by step | a step doesn't end, its last move ends 3" or more from its target, or FBLib's dry run of it doesn't reach its last step and settle that move |
| a run that writes its settings (`--settings`) | the library doesn't tell vexsim its settings with the gains as the code has them, or the program its own with the robot's values |
| every routine the selector lists | vexsim doesn't read it by that name (its `FBLIB_AUTON` line), or, picked by that name, it makes no motion |
| a benchmark of one turn | it doesn't run |

The limits are wide: they catch a change that breaks a routine, not one that makes it a little worse.

## Limits

- **The model isn't the robot.** vexsim's six-bar model is fitted to the team's logs where they exist and assumed elsewhere (its file says which). A gain that wins here is a starting point for the robot, not a result.
- **Mechanisms don't handle game pieces.** The lift and claw move, but nothing is picked up or scored; the routine tells the field what changed.
- **The match robot.** `robot.yaml` has the lift's motor 19 alone; motor 20, plugged in for skills, isn't in it (vexsim says so as a run starts). The saved run *Skills* runs `skills()` by its name with the Match/Skills button off, so the lift's heights are the match's.
- **Three-wire (ADI) devices** aren't simulated: pneumatics remember their value, inputs read 0.
- **The brain screen** is a stand-in: the selector and the preview build and run, and nothing is drawn.
- **The simulated robot's file is FBLib's own.** It doesn't follow vexsim's model of this robot, `1239e_six_bar_cad_match.yaml`; its header says how the two differ.
