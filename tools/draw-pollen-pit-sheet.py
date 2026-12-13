#!/usr/bin/env python3
"""Draw the alliance-partner sheet (docs/POLLEN_PIT_SHEET.svg): our two Match autos. Optional: needs matplotlib.
Usage: python3 tools/draw-pollen-pit-sheet.py [output.svg|.pdf|.png]
Match lanes use v75 defaults. Turnarounds and contact maneuvers are omitted.
Print the PDF/SVG landscape on letter paper; the engineering plot is docs/POLLEN_FIELD_ROUTES.svg."""
import os
import sys
sys.dont_write_bytecode = True  # no __pycache__ in tools/
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib
matplotlib.use('Agg')
matplotlib.rcParams['svg.fonttype'] = 'none'  # keep text as text: small, diffable SVG
matplotlib.rcParams['svg.hashsalt'] = 'pollen-pit-sheet'  # stable element ids: regenerating gives no diff
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

from pollen_field_drawing import *  # geometry, colours and helpers shared with the drive-team pictures


def lane(ax, pts, color, blue, dashed=False):
    xs, zs = zip(*[rot(p, blue) for p in pts])
    ax.plot(xs, zs, color=color, lw=2.6 if not dashed else 2.2, ls='--' if dashed else '-',
            marker='o', ms=3, zorder=7)
    (x0, z0), (x1, z1) = rot(pts[-2], blue), rot(pts[-1], blue)
    ax.annotate('', xy=(x1, z1), xytext=((x0 + x1) / 2, (z0 + z1) / 2),
                arrowprops=dict(arrowstyle='-|>', color=color, lw=2, mutation_scale=14), zorder=8)


fig = plt.figure(figsize=(11, 8.5))
fig.patch.set_facecolor('white')
ax = fig.add_axes([.01, .06, .55, .86])
tx = fig.add_axes([.575, .03, .415, .93]); tx.axis('off')

draw_field(ax)
for blue in (False, True):
    lane(ax, HIVE_PA_OUT, P_COL, blue)
    lane(ax, HIVE_PA_PARK, P_COL, blue, dashed=True)
    lane(ax, HIVE_SA_OUT, S_COL, blue)
    lane(ax, HIVE_SA_PARK, S_COL, blue, dashed=True)
    for b in GARDEN_BALLS:
        bx, bz = rot(b, blue)
        ax.add_patch(Circle((bx, bz), 1.5, fc='#f5d76e', ec='#8a5a00', lw=.8, zorder=6))
    robot(ax, HIVE_PA_OUT[0], P_COL, .45, blue, 'P')
    robot(ax, HIVE_PA_PARK[-1], P_COL, .8, blue, 'IN')
    robot(ax, HIVE_SA_OUT[0], S_COL, .45, blue, 'S')
    robot(ax, HIVE_SA_PARK[-1], S_COL, .8, blue, 'OUT')

    for point in (HIVE_PA_SPOT, HIVE_SA_SPOT):
        ax.plot(*rot(point, blue), marker='*', color='#111', ms=11, zorder=10)

ax.text(-W + 2, -W - 2.5, 'RED', color=RED, fontsize=12, weight='bold', va='bottom')
ax.text(W - 2, -W - 2.5, 'BLUE', color=BLUE, fontsize=12, weight='bold', va='bottom', ha='right')
ax.text(0, W + 2.5, 'AUDIENCE END   (dashed line = alliance midline, a tile seam)', fontsize=8, ha='center', va='top')
ax.text(0, -W - 2.5, 'SCORING END', fontsize=8, ha='center', va='bottom')
ax.set_xlim(-W - 3, W + 3); ax.set_ylim(-W - 6, W + 6); ax.set_aspect('equal'); ax.axis('off')
ax.invert_yaxis()  # match-view convention: red left, audience (up cell) at the bottom, loading zones at the top
ax.set_title('Team 31452   /   Solid = pickup lane     Star = shot     Dashes = park', fontsize=10.5, pad=14)

lines = [
    ('Which robot shoots first?', 'h'),
    ('Pick one plan. Both robots need room to turn and park.', ''),
    ('We start back to the wall, front and launcher facing the hive.', ''),
    ('', ''),
    ('P    Primary Shooter - Angled Left', 'hp'),
    ('We shoot first and park INNER. You park OUTER.', 'b'),
    ('Red starts at the audience end, blue at the scoring end.', ''),
    ('We leave 1 inch to the seam, move 8 inches off the wall', ''),
    ('and 10.5 inches left to shoot. Then we turn to the garden.', ''),
    ('We return to the star and shoot again only if our cell is UP.', ''),
    ('Please keep the garden lane and diagonal park path clear.', 'b'),
    ('', ''),
    ('S    Secondary Shooter - Angled', 'hs'),
    ('You shoot first and park INNER. We park OUTER.', 'b'),
    ('Red starts at the scoring end, blue at the audience end.', ''),
    ('We start between the flower and seam with equal gaps.', ''),
    ('We move 8 inches out and 10.5 inches right. We wait for', ''),
    ('our cell to stay UP after settling. No tip means no shot.', ''),
    ('We may turn to the flower and return for a second volley.', ''),
    ('Please tip early and leave the flower lane clear.', 'b'),
    ('', ''),
    ('Before we queue', 'h'),
    ('Our targets are stopped by 29 s while working or 27 s', ''),
    ('while idle. We can leave early from pickup to reach park.', ''),
    ('Confirm the two lanes and which robot parks in each slot.', ''),
    ('', ''),
    ('Partner ___________    Match ______    RED  /  BLUE', 'b'),
    ('Our plan    P  /  S          Partner expects first tip at _____ s', 'b'),
    ('', ''),
    ('pollen-hive-v75   /   Match routes only. Paths are approximate.', 's'),
    ('For a beta route, agree on its pickup lane separately.', 's'),
]
y = 1.0
colors = {'hp': P_COL, 'hs': S_COL}
for text, kind in lines:
    big = kind in ('h', 'hp', 'hs')
    tx.text(0, y, text, fontsize=11.5 if big else (7.8 if kind == 's' else 9.2),
            weight='bold' if big or kind == 'b' else 'normal', va='top',
            color=colors.get(kind, '#555' if kind == 's' else '#111'))
    y -= .031 if text else .016
out = sys.argv[1] if len(sys.argv) > 1 else 'docs/POLLEN_PIT_SHEET.svg'
fig.savefig(out, metadata={'Date': None} if out.endswith(('.svg', '.pdf')) else None)
if out.endswith('.svg'):  # matplotlib leaves trailing spaces in path data; keep git diff --check clean
    with open(out) as f:
        text = '\n'.join(line.rstrip() for line in f.read().splitlines()) + '\n'
    with open(out, 'w') as f:
        f.write(text)
