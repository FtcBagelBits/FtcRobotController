#!/usr/bin/env python3
"""How close is Bob Lab's AUTO to the real robot's? Compare the seconds spent in each phase.

  python3 sim/compare-autos.py            medians of the recorded December 12 match autos
  python3 sim/compare-autos.py --volts 11 the same, with another simulated battery

The recordings are runs/*/match-*/slim-trace.csv (v81 to v84, LIVE). Build the simulator first.
"""
import argparse
import csv
import pathlib
import statistics
import subprocess

ROOT = pathlib.Path(__file__).resolve().parent.parent
BUILDS = ("pollen-hive-v81", "pollen-hive-v82", "pollen-hive-v84")
SHOWN = {
    "primary": ["TO_SHOT: TO SHOT SPOT", "ALIGN_SHOT", "SETTLE", "FIRST", "OUTBOUND: TURN INTAKE TO WALL",
                "OUTBOUND: ALIGN WITH FLOWER", "FLOWER: Approach flower", "FLOWER: Left 1", "FLOWER: Right 1",
                "FLOWER: Left 2", "FLOWER: Right 2", "FLOWER: Withdraw drainer", "RETURN: CLEAR COLLECTION SITE",
                "RETURN: TURN SHOOTER TO HIVE", "RETURN: RETURN SHOOT POSITION", "PARK: PARK CORNER", "PARK: PARK"],
    "secondary": ["TO_SHOT: CLEAR END WALL", "TO_SHOT: TO SHOT SPOT", "SETTLE", "OUTBOUND: ALIGN WITH FLOWER",
                  "OUTBOUND: TURN INTAKE TO WALL", "FLOWER: Approach flower", "FLOWER: Left 1", "FLOWER: Right 1",
                  "FLOWER: Left 2", "FLOWER: Right 2", "PARK: PARK"],
}


def first_seconds(rows):
    """Seconds of the first visit to each phase. rows = (phase, start time), one per change."""
    seconds = {}
    for (phase, began), (_, ended) in zip(rows, rows[1:]):
        seconds.setdefault(phase, ended - began)
    return seconds


def recorded(secondary):
    runs = []
    for run in csv.DictReader(open(ROOT / "runs/index.csv")):
        if run["build"] not in BUILDS or not run["run_id"].startswith("match") or (run["secondary"] == "true") != secondary:
            continue
        for path in ROOT.glob(f"runs/*/{run['run_id']}/slim-trace.csv"):
            changes = []
            for row in csv.DictReader(open(path)):
                if not changes or changes[-1][0] != row["phase"]:
                    changes.append((row["phase"], float(row["t_s"])))
            runs.append(first_seconds(changes))
    return runs


def simulated(start, volts, partner):
    seed, line = 31452, "R,1,{},360,270,80,5,140,100,82,65,1,{},12.0,{},650,{}"
    out = subprocess.run(["java", "-jar", str(ROOT / "sim/build/bob.jar"), "auto", line.format(seed, partner, volts, start)],
                         capture_output=True, text=True, check=True).stdout.splitlines()
    rows = [line.split(",") for line in out[1:]]
    seconds = {}
    for phase, _, spent in (row for row in rows if row[0] != "RESULT"):
        seconds.setdefault(phase, float(spent))
    return seconds, rows[-1][1]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--volts", type=float, default=12.0)
    args = parser.parse_args()
    for start, name in ((1, "primary"), (2, "secondary")):
        real = recorded(name == "secondary")
        model, result = simulated(start, args.volts, 0 if start == 1 else 5)
        print(f"\n{name.upper()}  {len(real)} recordings. Simulator: {result}")
        print(f"{'phase':32}{'runs':>5}{'recorded s':>12}{'range':>14}{'Bob Lab s':>11}{'off by':>8}")
        errors = []
        for phase in SHOWN[name]:
            times = sorted(run[phase] for run in real if phase in run)
            if len(times) < 3 or phase not in model:
                continue
            middle = statistics.median(times)
            errors.append(model[phase] - middle)
            print(f"{phase:32}{len(times):5}{middle:12.2f}{f'{times[0]:.2f}-{times[-1]:.2f}':>14}{model[phase]:11.2f}{errors[-1]:+8.2f}")
        print(f"Median size of the error: {statistics.median(map(abs, errors)):.2f} s. Added up: {sum(errors):+.1f} s")


if __name__ == "__main__":
    main()
