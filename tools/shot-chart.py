#!/usr/bin/env python3
"""Shot chart: balls scored per TeleOp shot, by distance to the hive and flywheel speed.

PollenBot TeleOp numbers every volley (R1 or Circle) as a shot and writes SHOT, SHOT_END and
SHOT_RESULT rows (pollen/PollenShotLog.java, docs/POLLEN_LOGGING.md). SHOT_RESULT holds the balls
SCORED that the driver marked on the D-pad (RIGHT +1, LEFT -1); SHOT_END holds the launcher's dip
count, an ESTIMATE of balls launched. This tool collects them and prints, per distance band, how
many balls scored per shot, so the drive team can:
  - check the Circle slope (ticks/s per inch farther; a guess until this data exists), and
  - set the controller light's green range (TeleOp INIT rows "Light green from/to in").

Usage: python3 tools/shot-chart.py PATH... [--out FOLDER] [--band-in 5]
                                      [--base 1140 --slope 8 --base-distance 40]
PATH: TeleOp CSVs, downloaded session folders or ZIPs (pollen-hive/teleop/*.csv), or the run
history (runs/, which keeps the same rows in each TeleOp run's timeline.csv). The same run seen
twice counts once. --out writes shots.csv (one row per shot) and shot-chart.svg (distance against
flywheel speed, coloured by balls scored, with the Circle speed line from --base/--slope/
--base-distance, which default to the code defaults in PollenConfig.java).

circle-attempts.csv follows AIM events even in older runs without numbered volleys.
The start, speed, feed and end columns are elapsed seconds since START.
Only shots marked on the D-pad count as evidence. Distances come from the camera, or from the
odometry when the camera could not see the cell (column "source"). Standard library only.
"""
import argparse
import csv
import io
import math
import re
import sys
import zipfile
from collections import Counter
from pathlib import Path

SHOT_KINDS = ('SHOT', 'AIM')
ATTEMPT_FIELDS = ['run_id', 'circle_n', 'start_s', 'speed_s', 'feed_s', 'end_s', 'outcome', 'phase',
                  'reason', 'initial_in', 'initial_tps', 'distance_in', 'source', 'target_tps',
                  'measured_tps', 'by', 'time_to_feed_s', 'volley_n', 'scored']
EVENTS = ('SHOT', 'SHOT_END', 'SHOT_RESULT')
FIELDS = ['run_id', 'n', 'how', 'distance_in', 'source', 'target_tps', 'scored', 'dips', 'min_pct',
          'feed_s', 'x_in', 'y_in', 'heading_deg', 'battery_v']
REPO = Path(__file__).resolve().parent.parent
CONFIG = REPO / 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/PollenConfig.java'


def number(text):
    try:
        value = float(text)
    except (TypeError, ValueError):
        return math.nan
    return value


def code_defaults():
    """Circle base speed, slope and base distance as written in PollenConfig.java."""
    base, slope, distance = 1040.0, 8.0, 50.0
    try:
        text = CONFIG.read_text()
        found = re.search(r'\bTELEOP_LAUNCHER_TARGET_VELOCITY\s*=\s*(\d+)', text)
        base = float(found.group(1)) if found else base
        # Circle normally uses the TeleOp target but can have its own numeric base.
        found = re.search(r'\bCIRCLE_BASE_TPS\s*=\s*([\d.]+)', text)
        base = float(found.group(1)) if found else base
        found = re.search(r'CIRCLE_TICKS_PER_IN\s*=\s*([\d.]+)', text)
        slope = float(found.group(1)) if found else slope
        found = re.search(r'CIRCLE_BASE_DISTANCE_IN\s*=\s*([\d.]+)', text)
        distance = float(found.group(1)) if found else distance
    except OSError:
        pass
    return base, slope, distance


def parse_note(note):
    """'SHOT_END n=3 dips=4' -> ('SHOT_END', {'n': '3', 'dips': '4'})."""
    parts = (note or '').split()
    if not parts:
        return '', {}
    values = {}
    for part in parts[1:]:
        key, sep, value = part.partition('=')
        if sep:
            values[key] = value
    return parts[0], values


def rows_of(text):
    # A recording cut off mid-write can end in NUL padding, which the csv module refuses.
    reader = csv.DictReader(io.StringIO(text.replace('\0', '')))
    if not reader.fieldnames or 'kind' not in reader.fieldnames or 'note' not in reader.fieldnames:
        return []
    return [r for r in reader if r.get('kind') in SHOT_KINDS]


def run_id_for(name):
    """teleop-20261203-161500.csv -> teleop-20261203-161500; runs/DATE/teleop-X/timeline.csv -> teleop-X."""
    path = Path(name)
    if path.name == 'timeline.csv':
        return path.parent.name
    return path.stem


def is_teleop(name):
    path = Path(name)
    if path.suffix != '.csv':
        return False
    if path.name == 'timeline.csv':
        return path.parent.name.startswith('teleop')
    return path.name.startswith('teleop') or 'teleop' in path.parts


def collect(paths):
    """{run_id: [rows]} keeping one copy of each run."""
    runs = {}

    def quality(events):
        # Prefer the most complete score record, then the longest attempt timeline.
        return sum(row['kind'] == 'SHOT' for row in events), len(events)

    def add(name, text):
        if not is_teleop(name):
            return
        rows = rows_of(text)
        rid = run_id_for(name)
        if rows and quality(rows) > quality(runs.get(rid, [])):
            runs[rid] = rows

    for raw in paths:
        path = Path(raw)
        if path.is_file() and path.suffix == '.zip':
            with zipfile.ZipFile(path) as z:
                for name in z.namelist():
                    if is_teleop(name):
                        add(name, z.read(name).decode('utf-8', 'replace'))
        elif path.is_file():
            add(str(path), path.read_text(errors='replace'))
        elif path.is_dir():
            for file in sorted(path.rglob('*.csv')):
                if is_teleop(str(file.relative_to(path.parent))):
                    add(str(file.relative_to(path.parent)), file.read_text(errors='replace'))
            for file in sorted(path.rglob('*.zip')):
                with zipfile.ZipFile(file) as z:
                    for name in z.namelist():
                        if is_teleop(name):
                            add(name, z.read(name).decode('utf-8', 'replace'))
        else:
            print(f'Not found: {path}', file=sys.stderr)
    return runs


def shots_of(runs):
    shots = {}
    for rid, rows in sorted(runs.items()):
        for row in rows:
            event, v = parse_note(row.get('note'))
            if row.get('kind') != 'SHOT' or event not in EVENTS or not v.get('n', '').isdecimal():
                continue
            shot = shots.setdefault((rid, int(v['n'])), {'run_id': rid, 'n': int(v['n'])})
            if event == 'SHOT':
                for key in ('how', 'distance_in', 'source', 'target_tps', 'x_in', 'y_in', 'heading_deg', 'battery_v'):
                    if key in v:
                        shot[key] = v[key]
            elif event == 'SHOT_END':
                for key in ('dips', 'min_pct', 'feed_s'):
                    if key in v:
                        shot[key] = v[key]
            else:  # SHOT_RESULT: the last one for a shot counts; it repeats the SHOT fields
                shot['scored'] = v.get('scored')
                for key in ('how', 'distance_in', 'source', 'target_tps', 'dips'):
                    if v.get(key) not in (None, 'NaN') and not shot.get(key):
                        shot[key] = v[key]
    return [shots[k] for k in sorted(shots)]


def circle_attempts(runs, shots):
    """AIM numbers count Circle attempts. SHOT numbers count all volleys, including R1.
    Pair by the feed transition in file order, never by equal numbers or estimated times.
    """
    by_volley = {(s['run_id'], s['n']): s for s in shots}
    attempts = []
    for rid, rows in sorted(runs.items()):
        current = None
        waiting_for_volley = False
        for row in rows:
            event, v = parse_note(row['note'])
            t = row.get('t_s', '')
            n = v.get('n', '')
            if row['kind'] == 'SHOT':
                if waiting_for_volley and event == 'SHOT' and v.get('how') == 'circle' and n.isdecimal():
                    current['volley_n'] = n
                    current['scored'] = by_volley.get((rid, int(n)), {}).get('scored', '')
                waiting_for_volley = False
                continue
            if event == 'AIM_START':
                waiting_for_volley = False
                continue
            if event == 'AIM_REFUSED':
                attempts.append(dict(run_id=rid, start_s=t, outcome='refused', reason=v.get('reason', '')))
                waiting_for_volley = False
                continue
            elif event == 'SHOT_START' and n.isdecimal():
                # A second press can replace a shot without a SHOT_CANCEL, even mid-feed.
                if current is not None:
                    current.update(outcome='restarted', end_s=t)
                current = dict(run_id=rid, circle_n=n, start_s=t, outcome='unfinished',
                               initial_in=v.get('distance_in', ''), initial_tps=v.get('target_tps', ''))
                attempts.append(current)
                waiting_for_volley = False
            elif current is None or n != current['circle_n']:
                continue
            elif event == 'SHOT_SPEED':
                current['speed_s'] = t
            elif event == 'SHOT_FEED':
                current.update(feed_s=t, by=v.get('by', ''), measured_tps=v.get('measured_tps', ''),
                               time_to_feed_s=v.get('after_s', ''))
                waiting_for_volley = True
            elif event in ('SHOT_DONE', 'SHOT_CANCEL'):
                current.update(end_s=t, outcome='done' if event == 'SHOT_DONE' else 'canceled',
                               phase=v.get('phase', ''), reason=v.get('reason', ''))
                current = None
                waiting_for_volley = False
                continue
            else:
                continue
            for key in ('distance_in', 'source', 'target_tps'):
                if key in v:
                    current[key] = v[key]
    return attempts


def circle_summary(attempts):
    if not attempts:
        return ''
    starts = [a for a in attempts if a['outcome'] != 'refused']
    feeds = [a for a in starts if 'feed_s' in a]
    counts = Counter(a['outcome'] for a in starts)
    reasons = Counter((a['outcome'], a.get('phase') or 'aim request', a.get('reason') or 'unknown')
                      for a in attempts if a['outcome'] in ('refused', 'canceled'))
    lines = ['', '## Circle attempts', '',
             f"{len(starts)} started, {len(feeds)} reached a feed command. "
             f"{counts['done']} finished, {counts['canceled']} canceled, "
             f"{counts['restarted']} restarted, {counts['unfinished']} missing an ending.",
             f"{len(attempts) - len(starts)} aim requests were refused before a new shot started.", '']
    if feeds:
        lines += [f"Feed began within the speed band {sum(a['by'] == 'up_to_speed' for a in feeds)} time(s) "
                  f"and on the timer {sum(a['by'] == 'spinup_timer' for a in feeds)} time(s).", '']
    if reasons:
        lines += ['| Outcome | Phase | Reason | Count |', '| --- | --- | --- | ---: |']
        for (outcome, phase, reason), count in reasons.most_common():
            lines.append(f'| {outcome} | {phase} | {reason} | {count} |')
        lines.append('')
    lines += ['The chart output includes `circle-attempts.csv` with one row per attempt or refusal. '
              'A feed command can be interrupted. Only driver marks tell us how many scored. '
              'Older logs can show attempts without numbered volleys.']
    return '\n'.join(lines) + '\n'


def band_of(distance, width):
    if math.isnan(distance):
        return 'unknown'
    low = int(distance // width * width)
    return f'{low}-{low + width}'


def summary(shots, width):
    marked = [s for s in shots if not math.isnan(number(s.get('scored')))]
    lines = ['# Shot chart', '',
             f'{len({s["run_id"] for s in shots})} TeleOp run(s), {len(shots)} shot(s), '
             f'{len(marked)} marked with balls scored (D-pad).', '']
    if not shots:
        lines[2] = 'No numbered volleys were recorded.'
    if not marked:
        lines += ['No shot is marked yet: during practice, after each volley, the driver taps D-pad RIGHT',
                  'once per ball that scored (LEFT once for a miss).', '']
        return '\n'.join(lines)
    groups = {}
    for s in marked:
        key = band_of(number(s.get('distance_in')), width)
        groups.setdefault(key, []).append(s)

    def order(key):
        return (1, 0) if key == 'unknown' else (0, int(key.split('-')[0]))

    lines += ['| Distance in | Marked shots | Balls scored | Scored per shot | Launched (dips, estimate) | Mean speed ticks/s | Camera / odometry |',
              '| --- | ---: | ---: | ---: | ---: | ---: | --- |']
    for key in sorted(groups, key=order):
        g = groups[key]
        scored = sum(number(s['scored']) for s in g)
        dips = [number(s.get('dips')) for s in g if not math.isnan(number(s.get('dips')))]
        speeds = [number(s.get('target_tps')) for s in g if not math.isnan(number(s.get('target_tps')))]
        sources = f'{sum(s.get("source") == "camera" for s in g)} / {sum(s.get("source") == "odometry" for s in g)}'
        lines.append(f'| {key} | {len(g)} | {scored:.0f} | {scored / len(g):.2f} | '
                     f'{sum(dips):.0f} | {sum(speeds) / len(speeds) if speeds else math.nan:.0f} | {sources} |')
    lines.append('')
    for how in ('circle', 'r1'):
        g = [s for s in marked if s.get('how') == how]
        if g:
            lines.append(f'- {how}: {len(g)} marked shot(s), {sum(number(s["scored"]) for s in g) / len(g):.2f} scored per shot')
    lines += ['', 'Dips are the launcher\'s estimate of balls launched, not a count. Only the D-pad marks are evidence.']
    return '\n'.join(lines) + '\n'


def colour(scored):
    if math.isnan(scored):
        return '#9e9e9e'
    if scored >= 3:
        return '#2e7d32'
    if scored >= 1:
        return '#f9a825'
    return '#c62828'


def svg(shots, base, slope, base_distance):
    w, h, left, top, right, bottom = 720, 440, 70, 30, 20, 60
    d0, d1, s0, s1 = 20.0, 100.0, 900.0, 1600.0
    pw, ph = w - left - right, h - top - bottom

    def px(d):
        return left + (d - d0) / (d1 - d0) * pw

    def py(s):
        return top + (1 - (s - s0) / (s1 - s0)) * ph

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}" font-family="sans-serif" font-size="12">',
           f'<rect width="{w}" height="{h}" fill="white"/>',
           f'<text x="{left}" y="18" font-size="14">TeleOp shots: camera distance vs flywheel speed, coloured by balls scored</text>']
    for d in range(20, 101, 10):
        out.append(f'<line x1="{px(d):.1f}" y1="{top}" x2="{px(d):.1f}" y2="{top + ph}" stroke="#eee"/>')
        out.append(f'<text x="{px(d):.1f}" y="{top + ph + 16}" text-anchor="middle">{d}</text>')
    for s in range(900, 1601, 100):
        out.append(f'<line x1="{left}" y1="{py(s):.1f}" x2="{left + pw}" y2="{py(s):.1f}" stroke="#eee"/>')
        out.append(f'<text x="{left - 6}" y="{py(s) + 4:.1f}" text-anchor="end">{s}</text>')
    out.append(f'<text x="{left + pw / 2}" y="{h - 18}" text-anchor="middle">distance to our hive cell (in)</text>')
    out.append(f'<text x="16" y="{top + ph / 2}" transform="rotate(-90 16 {top + ph / 2})" text-anchor="middle">flywheel target (ticks/s)</text>')
    line = [(d, min(1600, max(900, base + slope * (min(d, 100) - base_distance)))) for d in range(20, 101, 2)]
    out.append('<polyline fill="none" stroke="#1565c0" stroke-dasharray="6 4" points="'
               + ' '.join(f'{px(d):.1f},{py(s):.1f}' for d, s in line) + '"/>')
    out.append(f'<text x="{px(96):.1f}" y="{py(line[-1][1]) - 6:.1f}" text-anchor="end" fill="#1565c0">Circle: {base:.0f} + {slope:g}/in from {base_distance:g} in</text>')
    for s in shots:
        d, t = number(s.get('distance_in')), number(s.get('target_tps'))
        if math.isnan(d) or math.isnan(t):
            continue
        sc = number(s.get('scored'))
        shape = 'circle' if s.get('how') == 'circle' else 'rect'
        x, y = px(min(max(d, d0), d1)), py(min(max(t, s0), s1))
        fill = colour(sc)
        hollow = math.isnan(sc)
        style = f'fill="{"white" if hollow else fill}" stroke="{fill}" stroke-width="2"'
        if shape == 'circle':
            out.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="6" {style}/>')
        else:
            out.append(f'<rect x="{x - 5:.1f}" y="{y - 5:.1f}" width="10" height="10" {style}/>')
        if not hollow:
            out.append(f'<text x="{x + 8:.1f}" y="{y + 4:.1f}" font-size="10">{sc:.0f}</text>')
    lx = left + 8
    for i, (label, fill) in enumerate((('3+ scored', '#2e7d32'), ('1-2', '#f9a825'), ('0', '#c62828'), ('not marked', '#9e9e9e'))):
        out.append(f'<circle cx="{lx + i * 110}" cy="{top + 12}" r="5" fill="{fill}"/>'
                   f'<text x="{lx + i * 110 + 9}" y="{top + 16}">{label}</text>')
    out.append(f'<text x="{lx + 440}" y="{top + 16}">circle = Circle shot, square = R1</text>')
    out.append('</svg>')
    return '\n'.join(out) + '\n'


def main(argv=None):
    base, slope, distance = code_defaults()
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('paths', nargs='+')
    p.add_argument('--out')
    p.add_argument('--band-in', type=int, default=5)
    p.add_argument('--base', type=float, default=base)
    p.add_argument('--slope', type=float, default=slope)
    p.add_argument('--base-distance', type=float, default=distance)
    a = p.parse_args(argv)
    runs = collect(a.paths)
    shots = shots_of(runs)
    attempts = circle_attempts(runs, shots)
    report = summary(shots, a.band_in) + circle_summary(attempts)
    sys.stdout.write(report)
    if a.out:
        out = Path(a.out)
        out.mkdir(parents=True, exist_ok=True)
        with open(out / 'shots.csv', 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=FIELDS, extrasaction='ignore', lineterminator='\n')
            writer.writeheader()
            for s in shots:
                writer.writerow({k: s.get(k, '') for k in FIELDS})
        with open(out / 'circle-attempts.csv', 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=ATTEMPT_FIELDS, lineterminator='\n')
            writer.writeheader()
            writer.writerows(attempts)
        (out / 'shot-chart.svg').write_text(svg(shots, a.base, a.slope, a.base_distance))
        (out / 'summary.md').write_text(report)
    return 0


if __name__ == '__main__':
    sys.exit(main())
