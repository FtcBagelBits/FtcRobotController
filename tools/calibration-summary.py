#!/usr/bin/env python3
"""Read a stopped download. Suggest one next step, never write settings."""
import csv
import math
from pathlib import Path
from statistics import median
import sys


def correction(start, end):
    """Fit one half-turn using its actual angle, in the robot's starting frame.

    A tracked point away from the pivot traces an arc. Its change in position is
    (rotation - identity) times that offset. A whole turn alone loses this information.
    """
    h = math.radians(start['turned_deg'])
    angle = math.radians(end['turned_deg']) - h
    x = end['forward_in'] - start['forward_in']
    y = end['left_in'] - start['left_in']
    forward = math.cos(h) * x + math.sin(h) * y
    left = -math.sin(h) * x + math.cos(h) * y
    c, s = math.cos(angle) - 1, math.sin(angle)
    scale = 25.4 / (c*c + s*s)
    return (scale * (c*left - s*forward), scale * (c*forward + s*left))


def estimate(rows):
    """Reject incomplete turns, bad tracking and inconsistent pivot estimates."""
    if len(rows) < 20 or any(r['status'] != 'READY' for r in rows):
        raise ValueError('Pinpoint missing or not READY. Wait for READY and repeat.')
    fields = 't_s x_mm y_mm forward_in left_in turned_deg raw_x raw_y stick_x stick_y turn'.split()
    data = [{k: float(row[k]) for k in fields} for row in rows]
    if not all(math.isfinite(v) for r in data for v in r.values()):
        raise ValueError('Invalid reading. Repeat from zero.')
    first, last = data[0], data[-1]
    if abs(first['turned_deg']) > 3 or math.hypot(first['forward_in'], first['left_in']) > .25:
        raise ValueError('Moved during zero. Wait one second after START or Cross.')
    if any(not 0 < b['t_s'] - a['t_s'] <= .25 or abs(b['turned_deg'] - a['turned_deg']) > 35
           for a, b in zip(data, data[1:])):
        raise ValueError('Gap or jump in tracking. Retry with slower turns.')
    direction = 1 if last['turned_deg'] > 0 else -1
    angles = [direction * r['turned_deg'] for r in data]
    if abs(angles[-1] - 720) > 10 or max(angles) > 740:
        raise ValueError(f'Ended at {angles[-1]:.1f}°. Turn twice in one direction and line up on the marks.')
    if any(max(r[k] for r in data) == min(r[k] for r in data) for k in ('raw_x', 'raw_y')):
        raise ValueError('A pod reported no counts. Check tracking before changing offsets.')
    if any((r['x_mm'], r['y_mm']) != (first['x_mm'], first['y_mm']) for r in data):
        raise ValueError('Offsets changed during the run. Repeat with one setting.')
    high = 0
    for a, r in zip(angles, data):
        high = max(high, a)
        if high - a > 12 or (a < 700 and max(abs(r['stick_x']), abs(r['stick_y'])) > .1):
            raise ValueError('Extra movement during the spin. Use only the turn stick until the finish.')
    tail = [r for r in data if last['t_s'] - r['t_s'] <= .5]
    if len(tail) < 4 or any(abs(r['turned_deg'] - last['turned_deg']) > 1 or
                          math.hypot(r['forward_in'] - last['forward_in'], r['left_in'] - last['left_in']) > .1
                          for r in tail):
        raise ValueError('Finish was moving. Pause one second on the marks before STOP.')
    # Use the first reading near each crossing, before any final placement adjustment.
    points = [first]
    for target in (180, 360, 540, 720):
        index = next((i for i, a in enumerate(angles) if a >= target), len(data)-1)
        nearest = min((index-1, index), key=lambda i: abs(angles[i]-target))
        if abs(angles[nearest] - target) > 12:
            raise ValueError('Missed a half-turn. Turn more slowly.')
        points.append(data[nearest])
    fits = [correction(a, b) for a, b in zip(points, points[1:])]
    dx, dy = (median(col) for col in zip(*fits))
    spread = max(max(col) - min(col) for col in zip(*fits))
    closure = max(math.hypot(r['forward_in'], r['left_in']) for r in (points[2], points[4], last))
    travel = max(math.hypot(r['forward_in'], r['left_in']) for r in data)
    label = 'CCW' if direction > 0 else 'CW'
    info = (f"{label}, {last['turned_deg']:.1f}°, offsets ({first['x_mm']:g}, {first['y_mm']:g}) mm, "
            f"peak travel {travel:.2f} in, worst return error {closure:.2f} in, half-turn spread {spread:.1f} mm")
    if spread > 5 or closure > .5:
        raise ValueError(info + '. Pivot moved or tracking disagreed. Repeat on tiles before changing settings.')
    x, y = first['x_mm'] + dx, first['y_mm'] + dy
    if max(abs(x), abs(y)) > 300:
        raise ValueError(info + '. Outside the INIT range. Check pod setup.')
    return direction, x, y, info


def odometry(path, rows):
    groups = {}
    for row in rows:
        groups.setdefault(row['trial'], []).append(row)
    results = []
    for trial, samples in groups.items():
        try:
            direction, x, y, info = estimate(samples)
            results.append((direction, x, y))
            yield f'- Trial {trial} — {info}. Estimated X {x:.1f}, Y {y:.1f} mm.'
        except (ValueError, TypeError, KeyError) as error:
            yield f'- Trial {trial} — repeat. {error}'
    if len(results) < len(groups):
        yield '- Repeat any failed trial before using a correction.'
    elif len({d for d, _, _ in results}) < 2:
        yield '- Repeat in the opposite direction. Tap Cross on the start marks to separate trials.'
    elif max(max(col)-min(col) for col in list(zip(*results))[1:]) > 5:
        yield '- Directions disagree by more than 5 mm. Check for slip or an off-center pivot.'
    else:
        x, y = (round(median(col)*2)/2 for col in list(zip(*results))[1:])
        if max(abs(x-float(rows[0]['x_mm'])), abs(y-float(rows[0]['y_mm']))) <= 1:
            yield '- Offset estimates agree with INIT within 1 mm. Keep them and check distance scale separately.'
        else:
            yield f'- Try X **{x:g} mm**, Y **{y:g} mm** in INIT. Repeat both directions before saving.'


def drainer(path, rows):
    r = rows[0]
    yield f"- Presets up {r['up']}, down {r['down']}, clearance {r.get('clear', '?')}, step {r['step']}."
    moves = [r for r in rows if r['result']]
    for r in moves:
        yield f"- {r['t_s']} s at {r.get('position', '?')} — {r['result']} · {r['hub']}"
    positions = {r.get('position') for r in moves}
    if not {r['up'], r['down']}.issubset(positions):
        yield '- Toggle down and up with a two-second pause after each command.'
    yield '- Hub current covers all servos. Confirm physical clearance by sight.'


def launcher(path, rows):
    """Keep the watch's per-volley measurements even when other samples are missing."""
    finished = 0
    for row in rows:
        result = row['result']
        if not result:
            continue
        if result.startswith('START'):
            yield f"- {result}"
        if result.startswith('VOLLEY'):
            finished += 1
            yield f"- {row['t_s']} s at {row['battery_v']} V — {result}"
    if rows[-1]['feeding'] == 'true' or not finished:
        yield '- No complete final volley. Release R1 before STOP and check recording status.'
    yield '- Compare spin-up and speed recovery across trials. Dips cannot establish the score.'


def camera(path):
    lines = path.read_text(errors='replace').splitlines()
    for line in lines:
        if any(k in line for k in ('build=', 'START camera=', 'version=', 'INCOMPLETE', 'NOT SAVED')):
            yield '- ' + line
    final = lines[-1] if lines else ''
    if any('INCOMPLETE' in line for line in lines) or 'STOP ' not in final:
        yield '- Incomplete capture. Wait for the result before STOP.'
    elif 'UP=true DOWN/blocked=true' not in final:
        yield '- Repeat the missing or rejected label with the same cell. Check frame counts and tag spread above.'
    elif any('BLOCKED ONLY' in line for line in lines):
        yield '- Hidden DOWN was observed. This verifies blocking only. Check visible DOWN if available.'
    else:
        yield '- Both labels checked. Verify the cell ID and recheck the saved profile at the other start.'


def summarize(root):
    yield '# Calibration results'
    yield ''
    yield 'Newest files first by Hub time. These are estimates. No settings were changed.'
    yield 'Spins check offsets only. They cannot establish absolute distance scale.'
    for kind, analyze in [('odometry', odometry), ('drainer', drainer), ('launcher', launcher), ('camera', camera)]:
        folder, ext = ('reports', 'txt') if kind == 'camera' else ('traces', 'csv')
        for path in sorted((root/folder).glob(f'{kind}-*.{ext}'), reverse=True):
            yield ''
            yield '## ' + path.name
            try:
                if kind == 'camera':
                    yield from analyze(path)
                else:
                    with path.open(newline='') as stream:
                        rows = list(csv.DictReader(stream))
                    if not rows:
                        yield '- No samples recorded. Inspect the robot log and storage status.'
                        continue
                    yield '- Build ' + rows[0]['build']
                    yield from analyze(path, rows)
            except (OSError, csv.Error, ValueError, TypeError, KeyError, ArithmeticError) as error:
                yield f'- Unreadable recording. Inspect raw file. {error}'


if __name__ == '__main__':
    print('\n'.join(summarize(Path(sys.argv[1]))))
