"""What a push has to keep true in the vexsim simulator (github.com/jiazegao/vexsim).

    python sim/check.py            from this repository's folder, with vexsim installed

CI runs it on every push (.github/workflows/tests.yml, "In the vexsim simulator"). It builds
the template as it is and checks, on the simulated robot and field of sim/:

  - both routes, twice each from slightly different placements: every run finishes, FBLib's
    position is within 2.5 in of the truth on average and never 12 in from it, and the
    robot ends autonomous clear of the field perimeter;
  - the sample routine of vexsim's autonomous maker (left2Pin in src/robot/autons.cpp), run
    by its name step by step as the maker runs it, five times: each runs to its last step, a
    path through two points (moveThrough), the middle one of the five ends within 3 in of the
    path's end, and FBLib's own dry run of it (the maker's plan) settles on every target;
  - that routine picked in the selector, where it registers itself (FBLIB_AUTON): the
    project builds, the selector lists it under its name, and it makes its motions;
  - the settings the library tells vexsim it reads (the app's Settings form): the routines
    the selector has registered, and the gains with the values the code has for them;
  - a benchmark of a single motion (sim/scenarios/turn_90.yaml).

The numbers are the simulator's, not the robot's: the limits are wide enough that only a
change that breaks something trips them. sim/README.md has what the simulator is good for.
"""

from __future__ import annotations

import json
import math
import statistics
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SAMPLE_NAME = "Left 2 pin"  # the sample routine, registered in its own file
SAMPLE_START = "57,6.75,0"  # its start (57, 6.75, 90), as vexsim's --start has headings
SAMPLE_MOTIONS = [
    "moveToPoint", "turnToPoint", "moveToPoint", "turnToHeading", "moveToPoint", "moveThrough",
]  # fmt: skip
LAST_TARGET = (38.0, 38.0)  # where its path ends
SAMPLE_RUNS = 5  # (about one run in eight ends 3 in or more from it, FBLib's position being that far off)

problems: list[str] = []


def vexsim(*args: str, cwd: Path = ROOT) -> str:
    """Run a vexsim command; its output. A command that fails is a problem."""
    print("$ vexsim " + " ".join(args), flush=True)
    done = subprocess.run(
        [sys.executable, "-m", "vexsim", *args], cwd=cwd, capture_output=True, text=True
    )
    if done.returncode != 0:
        problems.append(f"vexsim {' '.join(args[:3])}... failed:\n{done.stdout[-2000:]}{done.stderr[-2000:]}")
    return done.stdout


def expect(condition: bool, what: str) -> None:
    print(("  ok    " if condition else "  WRONG ") + what, flush=True)
    if not condition:
        problems.append(what)


def read_json(text: str):
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return None


def routes(out: Path) -> None:
    result = read_json(vexsim("sweep", "Routes", "--seeds", "2", "--out", str(out), "--json"))
    if result is None:
        return problems.append("the Routes sweep printed no result")
    for row in result["summary"]:
        name = row["run"]
        expect(row["failed"] == 0 and row["finished"] == row["trials"], f"{name}: every run finishes")
        # (with MCL off it is 6 to 8 in off on average; the worst moment of a good run is
        # about 6 in, so "lost", which vexsim counts from 6 in, isn't asked for here)
        mean = (row.get("mean_in") or {}).get("mean")
        worst = (row.get("max_in") or {}).get("max")
        expect(mean is not None and mean < 2.5, f"{name}: FBLib's position is {mean:.2f} in off on average (under 2.5)")
        expect(worst is not None and worst < 12.0, f"{name}: and never more than {worst:.1f} in off (under 12)")
        expect(
            row["perimeter_checked"] > 0 and row["perimeter_clear"] == row["perimeter_checked"],
            f"{name}: the robot ends autonomous clear of the perimeter",
        )


def sample_routine() -> None:
    """The sample routine run by its name, each top-level statement a step, by several seeds."""
    off = []
    for seed in range(SAMPLE_RUNS):
        result = read_json(vexsim("route", "run", ".", SAMPLE_NAME, "--seed", str(seed), "--json"))
        if result is None:
            return problems.append(f"{SAMPLE_NAME} (seed {seed}) printed no result")
        expect(result["error"] is None and result["finished"], f"{SAMPLE_NAME}: every step ends")
        last = (result["steps"][-1].get("pose") or [math.inf, math.inf])[:2]
        off.append(math.dist(last, LAST_TARGET))
    misses = ", ".join(f"{d:.2f}" for d in off)
    expect(
        statistics.median(off) < 3.0,
        f"{SAMPLE_NAME}: the robot ends {misses} in from its last target (the middle one under 3)",
    )
    plan = result.get("plan") or {}  # (the same for every seed)
    ends = [step["result"] for step in plan.get("steps", []) if step["result"]]
    expect(plan.get("error") is None and bool(ends), f"{SAMPLE_NAME}: FBLib's dry run of it runs")
    expect(all(end == "settled" for end in ends), f"{SAMPLE_NAME}: the dry run settles on every target ({', '.join(ends)})")


def registered(scratch: Path) -> None:
    """The sample routine picked in the selector, where FBLIB_AUTON registers it."""
    motions = scratch / "motions.json"
    vexsim(
        "run", "sim/robot.yaml", "--program", ".", "--field", "sim/field.yaml", "--start", SAMPLE_START,
        "--env", f"FBLIB_AUTON={SAMPLE_NAME}", "--headless", "--motions", str(motions),
    )  # fmt: skip
    made = [m["name"] for m in read_json(motions.read_text())["motions"]] if motions.is_file() else []
    expect(made == SAMPLE_MOTIONS, f"the selector runs it, and it makes its motions ({', '.join(made) or 'none'})")


def settings(scratch: Path) -> None:
    """What the library tells vexsim of the settings it reads, as a run writes them."""
    written = scratch / "settings.json"
    vexsim(
        "run", "sim/robot.yaml", "--program", ".", "--field", "sim/field.yaml", "--start", "62,6.5,0",
        "--env", "FBLIB_AUTON=Left 5 pin AWP", "--env", "FBLIB_LATERAL_KP=14", "--headless", "--seconds", "3",
        "--settings", str(written),
    )  # fmt: skip
    said = {s["name"]: s for s in read_json(written.read_text())["settings"]} if written.is_file() else {}
    expect(len(said) >= 40, f"the library tells vexsim the settings it reads ({len(said)})")
    routines = said.get("FBLIB_AUTON", {}).get("choices", [])
    expect(
        routines[:3] == ["Left 5 pin AWP", "Right 5 pin AWP", SAMPLE_NAME],
        f"with the routines the selector has registered, its own file's after ({', '.join(routines) or 'none'})",
    )
    kp = said.get("FBLIB_LATERAL_KP", {})
    expect(
        kp.get("kind") == "number" and kp.get("value") not in (None, "", "14") and kp.get("group") == "Lateral PID",
        f"and a gain with the value the code has for it, not the run's (lateral_kp: {kp.get('value')})",
    )


def main() -> int:
    with tempfile.TemporaryDirectory() as folder:
        scratch = Path(folder)
        routes(scratch / "routes")
        sample_routine()
        registered(scratch)
        settings(scratch)
        vexsim("bench", "sim/scenarios/turn_90.yaml", "--seeds", "4", "--out", str(scratch / "turn_90"))
    if problems:
        print(f"\n{len(problems)} problem(s):")
        for problem in problems:
            print(" - " + problem)
        return 1
    print("\nall of it holds")
    return 0


if __name__ == "__main__":
    sys.exit(main())
