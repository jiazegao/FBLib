"""What a push has to keep true in the vexsim simulator (github.com/jiazegao/vexsim).

    python sim/check.py            from this repository's folder, with vexsim installed

CI runs it on every push (.github/workflows/tests.yml, "In the vexsim simulator"). It builds
1239E's six-bar program as it is and checks, on the simulated robot and field of sim/:

  - L_5P and R_5P, twice each from slightly different placements: every run finishes, FBLib's
    position is within 2.5 in of the truth on average and never 12 in from it, and the robot
    ends autonomous clear of the field perimeter;
  - L_5P run by its name step by step, as vexsim's autonomous maker runs a routine: every step
    ends, its last move ends within 3 in of its target, and FBLib's own dry run of it (the
    maker's plan) runs to its last step and settles that move;
  - the settings the program tells vexsim it reads (the app's Settings form): the library's,
    with the gains' values as the code has them, and the program's own (tracking, localize,
    brake) with the robot's;
  - every routine the selector lists: vexsim reads it by the same name (its FBLIB_AUTON line
    beside the function), and picked by that name in a run it makes its motions;
  - a benchmark of a single motion (sim/scenarios/turn_90.yaml).

The numbers are the simulator's, not the robot's: the limits are wide enough that only a
change that breaks something trips them. sim/README.md has what the simulator is good for.
"""

from __future__ import annotations

import json
import math
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ROUTINE = "L_5P"  # run by its name, step by step
LAST_TARGET = (47.5, -23.5)  # where its last move goes
STARTS = {"L": "62,6.5,0", "R": "6.5,62,90"}  # where the team puts the robot, by side
PROGRAM_SETTINGS = {"FBLIB_TRACKING": "rcl+mcl", "FBLIB_LOCALIZE": "off", "FBLIB_BRAKE": "coast"}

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


def routines(out: Path) -> None:
    result = read_json(vexsim("sweep", "Routines", "--seeds", "2", "--out", str(out), "--json"))
    if result is None:
        return problems.append("the Routines sweep printed no result")
    for row in result["summary"]:
        name = row["run"]
        expect(row["failed"] == 0 and row["finished"] == row["trials"], f"{name}: every run finishes")
        # (the worst moment of a good run is about 6 in, so "lost", which vexsim counts from
        # 6 in, isn't asked for here)
        mean = (row.get("mean_in") or {}).get("mean")
        worst = (row.get("max_in") or {}).get("max")
        expect(mean is not None and mean < 2.5, f"{name}: FBLib's position is {mean:.2f} in off on average (under 2.5)")
        expect(worst is not None and worst < 12.0, f"{name}: and never more than {worst:.1f} in off (under 12)")
        expect(
            row["perimeter_checked"] > 0 and row["perimeter_clear"] == row["perimeter_checked"],
            f"{name}: the robot ends autonomous clear of the perimeter",
        )


def by_name() -> None:
    """L_5P run by its name, each top-level statement of left5pin() a step."""
    result = read_json(vexsim("route", "run", ".", ROUTINE, "--json"))
    if result is None:
        return problems.append(f"{ROUTINE} printed no result")
    expect(result["error"] is None and result["finished"], f"{ROUTINE}: every step ends")
    moves = [s for s in result["steps"] if s.get("result") not in (None, "-", "done")]
    last = (moves[-1].get("pose") if moves else None) or [math.inf, math.inf]
    off = math.dist(last[:2], LAST_TARGET)
    expect(off < 3.0, f"{ROUTINE}: its last move ends {off:.2f} in from its target (under 3)")
    plan = result.get("plan") or {}
    planned = plan.get("steps", [])
    expect(
        plan.get("error") is None and len(planned) == len(result["steps"]),
        f"{ROUTINE}: FBLib's dry run of it runs to its last step ({len(planned)} of {len(result['steps'])})",
    )
    ends = [s.get("result") for s in planned if s.get("result") not in (None, "-")]
    expect(bool(ends) and ends[-1] == "settled", f"{ROUTINE}: and settles its last move ({ends[-1] if ends else 'none'})")


def settings(scratch: Path) -> list[str]:
    """What the program tells vexsim of the settings it reads, as a run writes them; the
    routines the selector lists."""
    written = scratch / "settings.json"
    vexsim(
        "run", "sim/robot.yaml", "--program", ".", "--field", "sim/field.yaml", "--start", STARTS["L"],
        "--env", f"FBLIB_AUTON={ROUTINE}", "--env", "FBLIB_LATERAL_KP=14", "--headless", "--seconds", "3",
        "--settings", str(written),
    )  # fmt: skip
    said = {s["name"]: s for s in read_json(written.read_text())["settings"]} if written.is_file() else {}
    expect(len(said) >= 40, f"the program tells vexsim the settings it reads ({len(said)})")
    kp = said.get("FBLIB_LATERAL_KP", {})
    expect(
        kp.get("kind") == "number" and kp.get("value") not in (None, "", "14") and kp.get("group") == "Lateral PID",
        f"with a gain's value as the code has it, not the run's (lateral_kp: {kp.get('value')})",
    )
    for name, value in PROGRAM_SETTINGS.items():
        told = said.get(name, {})
        expect(told.get("value") == value, f"and the program's {name} with the robot's value ({told.get('value')})")
    names = said.get("FBLIB_AUTON", {}).get("choices", [])
    expect(len(names) >= 10, f"the selector lists the routines ({', '.join(names) or 'none'})")
    return names


def listed(names: list[str], scratch: Path) -> None:
    """Every routine the selector lists: read by vexsim under the same name, and run when a run
    picks it by that name."""
    out = vexsim("routines", ".")
    registered = out.split("not registered")[0]
    read = set(re.findall(r"^  (\S+)\s+\S+\(\) in ", registered, re.M))
    expect(
        read == set(names),
        "vexsim reads each of them by the selector's name (FBLIB_AUTON beside its function)"
        + ("" if read == set(names) else f": vexsim has {sorted(read)}"),
    )
    for name in names:
        motions = scratch / f"motions-{name}.json"
        printed = vexsim(
            "run", "sim/robot.yaml", "--program", ".", "--field", "sim/field.yaml",
            "--start", STARTS.get(name[:1], STARTS["L"]), "--env", f"FBLIB_AUTON={name}",
            "--headless", "--seconds", "7", "--motions", str(motions),
        )  # fmt: skip
        made = read_json(motions.read_text())["motions"] if motions.is_file() else []
        expect(
            bool(made) and "isn't registered" not in printed,
            f"{name}: picked by its name, it makes its motions ({len(made)} in a 7 s run)",
        )


def main() -> int:
    with tempfile.TemporaryDirectory() as folder:
        scratch = Path(folder)
        routines(scratch / "routines")
        by_name()
        names = settings(scratch)
        listed(names, scratch)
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
