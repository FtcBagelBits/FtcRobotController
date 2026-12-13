#!/usr/bin/env python3
"""Tests for tools/shot-chart.py with fake TeleOp recordings (no robot)."""
import contextlib
import csv
import importlib.util
import io
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

sys.dont_write_bytecode = True  # loading the tool below must not leave tools/__pycache__ behind
HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('shot_chart', HERE / 'shot-chart.py')
chart = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chart)

HEADER = ['t_s', 'wall_ms', 'kind', 'rehearsal', 'note', 'r1', 'battery_v', 'slowest_loop_ms',
          'intake_amps', 'agitator_amps', 'launcher_amps']


def recording(events):
    """A TeleOp CSV in the robot's format with SAMPLE rows between the events."""
    out = io.StringIO()
    w = csv.writer(out, quoting=csv.QUOTE_ALL, lineterminator='\n')
    w.writerow(HEADER)
    w.writerow(['0', '0', 'START', '0', 'build=pollen-hive-v56', 'false', '12.6', '20', 'NaN', 'NaN', 'NaN'])
    for i, (kind, note) in enumerate(events):
        w.writerow([str(i + 1), '0', 'SAMPLE', '0', '', 'false', '12.5', '20', '0.1', '0.2', '1.5'])
        w.writerow([str(i + 1.5), '0', kind, '0', note, 'false', '12.5', '20', '0.1', '0.2', '1.5'])
    return out.getvalue()


RUN_A = [
    ('LIGHT', 'LIGHT color=GREEN why=camera_45_in'),
    ('SHOT', 'SHOT n=1 how=circle distance_in=45.2 source=camera target_tps=1182 x_in=1.0 y_in=2.0 heading_deg=180.0 battery_v=12.40'),
    ('LAUNCHER', 'VOLLEY n=1 target_tps=1182 spinup_s=0.62 feed_s=3.00 dips=4 min_pct=88.0'),
    ('SHOT', 'SHOT_END n=1 feed_s=3.00 dips=4 min_pct=88.0'),
    ('SHOT', 'SHOT_RESULT n=1 scored=1 how=circle distance_in=45.2 source=camera target_tps=1182 dips=4'),
    ('SHOT', 'SHOT_RESULT n=1 scored=3 how=circle distance_in=45.2 source=camera target_tps=1182 dips=4'),
    ('SHOT', 'SHOT n=2 how=r1 distance_in=61.0 source=odometry target_tps=1160 x_in=NaN y_in=NaN heading_deg=NaN battery_v=10.2'),
    ('SHOT', 'SHOT_END n=2 feed_s=1.90 dips=3 min_pct=85.0'),
    ('SHOT', 'SHOT_RESULT n=2 scored=0 how=r1 distance_in=61.0 source=odometry target_tps=1160 dips=3'),
    ('SHOT', 'SHOT n=3 how=r1 distance_in=NaN source=none target_tps=1160 x_in=NaN y_in=NaN heading_deg=NaN battery_v=10.2'),
    ('SHOT', 'SHOT_END n=3 feed_s=1.00 dips=1 min_pct=90.0'),
]
RUN_B = [
    ('SHOT', 'SHOT n=1 how=circle distance_in=47.9 source=camera target_tps=1203 x_in=0 y_in=0 heading_deg=0 battery_v=12.1'),
    ('SHOT', 'SHOT_END n=1 feed_s=3.00 dips=4 min_pct=86.0'),
    ('SHOT', 'SHOT_RESULT n=1 scored=2 how=circle distance_in=47.9 source=camera target_tps=1203 dips=4'),
]


class ShotChart(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name)
        # A downloaded session folder with run A, a ZIP of another session with runs A and B,
        # and the run history's timeline for run B (notes only, like runs/).
        teleop = root / 'hive-session-1' / 'pollen-hive' / 'teleop'
        teleop.mkdir(parents=True)
        (teleop / 'teleop-20261205-100000.csv').write_text(recording(RUN_A))
        with zipfile.ZipFile(root / 'hive-session-2.zip', 'w') as z:
            z.writestr('hive-session-2/pollen-hive/teleop/teleop-20261205-100000.csv', recording(RUN_A[:4]))
            z.writestr('hive-session-2/pollen-hive/teleop/teleop-20261205-110000.csv', recording(RUN_B))
            z.writestr('hive-session-2/pollen-hive/auto/auto-20261205-090000.csv', recording(RUN_B))
        history = root / 'runs' / '2026-12-05' / 'teleop-20261205-110000'
        history.mkdir(parents=True)
        with open(history / 'timeline.csv', 'w', newline='') as f:
            w = csv.writer(f, lineterminator='\n')
            w.writerow(['t_s', 'kind', 'rehearsal', 'note'])
            for kind, note in RUN_B:
                w.writerow(['1', kind, '0', note])
        self.root = root

    def tearDown(self):
        self.tmp.cleanup()

    def test_collects_each_run_once_and_merges_rows(self):
        runs = chart.collect([self.root / 'hive-session-1', self.root / 'hive-session-2.zip', self.root / 'runs'])
        self.assertEqual(sorted(runs), ['teleop-20261205-100000', 'teleop-20261205-110000'])
        shots = chart.shots_of(runs)
        self.assertEqual(len(shots), 4, 'auto recordings are not TeleOp shots; duplicates count once')
        a1 = shots[0]
        self.assertEqual((a1['how'], a1['scored'], a1['dips'], a1['source']), ('circle', '3', '4', 'camera'),
                         'the last SHOT_RESULT counts; dips from SHOT_END')
        self.assertEqual(shots[2].get('scored'), None, 'an unmarked shot stays unmarked')

    def test_summary_and_files(self):
        out = self.root / 'chart'
        report = io.StringIO()
        with contextlib.redirect_stdout(report):
            chart.main([str(self.root / 'hive-session-1'), str(self.root / 'runs'), '--out', str(out)])
        text = report.getvalue()
        self.assertIn('2 TeleOp run(s), 4 shot(s), 3 marked', text)
        self.assertIn('| 45-50 | 2 | 5 | 2.50 | 8 | 1192 | 2 / 0 |', text)
        self.assertIn('| 60-65 | 1 | 0 | 0.00 | 3 | 1160 | 0 / 1 |', text)
        self.assertIn('- circle: 2 marked shot(s), 2.50 scored per shot', text)
        with (out / 'shots.csv').open() as f:
            rows = list(csv.DictReader(f))
        self.assertEqual([r['n'] for r in rows], ['1', '2', '3', '1'])
        svg = (out / 'shot-chart.svg').read_text()
        self.assertTrue(svg.startswith('<svg') and svg.rstrip().endswith('</svg>'))
        self.assertEqual(svg.count('<circle cx'), 2 + 4, 'two Circle shots plus the four legend dots')
        self.assertEqual(svg.count('<rect x='), 1, 'one R1 shot with a distance (the NaN one is left out)')
        self.assertTrue((out / 'summary.md').exists())

    def test_nothing_marked_says_how(self):
        report = chart.summary(chart.shots_of({'r': chart.rows_of(recording(RUN_A[:4]))}), 5)
        self.assertIn('No shot is marked yet', report)

    def test_defaults_follow_the_code(self):
        text = chart.CONFIG.read_text()
        base, slope, distance = chart.code_defaults()
        if 'CIRCLE_BASE_TPS = TELEOP_LAUNCHER_TARGET_VELOCITY' in text:
            self.assertIn(f' TELEOP_LAUNCHER_TARGET_VELOCITY = {base:.0f};', text)
        else:
            self.assertRegex(text, rf'CIRCLE_BASE_TPS = {base:g}\b')
        self.assertRegex(text, rf'CIRCLE_TICKS_PER_IN = {slope:g}\b')
        self.assertRegex(text, rf'CIRCLE_BASE_DISTANCE_IN = {distance:g}\b')

    def test_rows_fit_the_run_history(self):
        for kind, note in RUN_A + RUN_B:
            self.assertLessEqual(len(note), 200)


if __name__ == '__main__':
    unittest.main(verbosity=1)
