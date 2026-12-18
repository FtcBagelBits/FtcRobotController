"""Read-only, aggregate calibration for Bob Lab. No settings or raw files are written."""
import argparse
import csv
import math
from pathlib import Path
from statistics import median
import subprocess
import sys


def read(path):
    with path.open(encoding="utf-8-sig") as source:
        rows = csv.DictReader(line.replace("\0", "") for line in source)
        for r in rows:
            try:
                values = [float(r[k]) for k in (
                    "t_s", "x_in", "y_in", "heading_deg", "wheel_fl", "wheel_fr",
                    "wheel_bl", "wheel_br", "battery_v", "launcher_target_tps", "launcher_measured_tps")]
                if r["odom_status"] != "READY" or not all(map(math.isfinite, values)):
                    yield None
                else:
                    yield values
            except (ValueError, TypeError):
                yield None


def segments(path):
    group = []
    for row in read(path):
        if row is None or (group and not 0 <= row[0]-group[-1][0] <= .16):
            if group:
                yield group
            group = []
        if row:
            if group and group[-1][0] == row[0]:
                group.pop()
            group.append(row)
    if group:
        yield group


def angle(deg):
    return (deg+180) % 360-180


def velocity(a, b):
    dt = b[0]-a[0]
    h = math.radians(a[3]+angle(b[3]-a[3])/2)
    x, y = (b[1]-a[1])/dt, (b[2]-a[2])/dt
    return x*math.cos(h)+y*math.sin(h), x*math.sin(h)-y*math.cos(h), -angle(b[3]-a[3])/dt


def powers(row):
    a, b, c, d = row[4:8]
    return (a+b+c+d)/4, (a-b-c+d)/4, (a-b+c-d)/4


def summary(paths):
    speeds = [[], [], []]
    spin = []
    for path in paths:
        for rows in segments(path):
            start = None
            for i, row in enumerate(rows):
                now, target, rpm = row[0], row[9], row[10]
                if target < 500:
                    start = None
                elif start is None and abs(rpm) < 100:
                    start = now
                elif start is not None and rpm >= target*.96:
                    spin.append(now-start)
                    start = None
                # Require a sustained, nearly isolated wheel command. Normalize to 12 V.
                if i < 2 or not 9 < row[8] < 15:
                    continue
                j = i-2
                while j > 0 and now-rows[j][0] < .32:
                    j -= 1
                if now-rows[j][0] < .32 or now-rows[i-2][0] < .04:
                    continue
                for axis, power in enumerate(powers(row)):
                    if abs(power) < (.4 if axis == 1 else .65):
                        continue
                    if any(abs(value-(power if k == axis else 0)) > (.30 if axis == 1 and k != axis else .12)
                           for r in rows[j:i] for k, value in enumerate(powers(r))):
                        continue
                    rate = velocity(rows[i-2], row)[axis]/power*12/row[8]
                    if rate > 0:
                        speeds[axis].append(rate)
    for name, data in zip(["forward in/s", "strafe in/s", "turn deg/s", "spin-up s"], speeds+[spin]):
        print(name, "n =", len(data), "median =", round(median(data), 3) if data else "unknown")


def validate(paths):
    # Run the same Java drive code open-loop. Start each window at rest with the measured pose.
    samples = []
    for path in paths:
        for rows in segments(path):
            last = -1
            for i, row in enumerate(rows):
                if i < 2 or row[0]-last < 1 or rows[-1][0]-row[0] < 1:
                    continue
                if row[0]-rows[i-2][0] < .04:
                    continue
                speed = velocity(rows[i-2], row)
                if math.hypot(*speed[:2]) > 4 or abs(speed[2]) > 12:
                    continue
                window = []
                for r in rows[i:]:
                    if r[0]-row[0] > 10.1:
                        break
                    window.append(" ".join(map(str, r[:9])))
                samples.append("\n".join(window))
                last = row[0]
    jar = Path(__file__).parent / "build" / "bob.jar"
    sys.stdout.flush()
    subprocess.run(["java", "-cp", str(jar), "bob.Drive"], input="\n\n".join(samples), text=True, check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--day", default="20261212")
    parser.add_argument("--validate", action="store_true")
    args = parser.parse_args()
    # Repeated downloads contain the same recording. Use the last copy of each name.
    paths = sorted(args.folder.glob("hive-session-*/pollen-hive/teleop/teleop-"+args.day+"*.csv"))
    recordings = sorted({p.name: p for p in paths}.values(), key=lambda p: p.name)
    if len(recordings) < 2:
        parser.error("Need at least two different TeleOp recordings")
    split = min(len(recordings)-1, max(1, len(recordings)*4//5))
    print("Training on first", split, "recordings")
    summary(recordings[:split])
    print("Held out last", len(recordings)-split, "recordings")
    summary(recordings[split:])
    if args.validate:
        validate(recordings[split:])
