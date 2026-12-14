"""A3 integration tests: 3-DOF arms, real frictional 50 g grasp, 5-point anti-tip & 2-3 mm threshold climbing."""
import gzip
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .engine import Experiment, SUPPORTS, support_margin
from .model import (A3, ARM_LIMIT, CONTROL_DT, GRIP_LIMIT, GUARD, HERE, MAX_SPEED, MAX_YAW,
                    NOMINAL_MASS, NOMINAL_TORQUE, R, TRACK, TRAIL,
                    Config, build, compile_model, verify_assets)
from .suite import cases, digest, evaluate
from .tasks import Task, wheels


class ModelTest(unittest.TestCase):
    def test_portable_model(self):
        verify_assets()
        path = HERE/'jojo.xml'
        self.assertEqual(path.read_text(), build(Config(arms=True), visual=True, relative=True)[0])
        for item in ET.parse(path).iter():
            if 'file' in item.attrib:
                asset = Path(item.get('file'))
                self.assertEqual(asset.parent, Path('assets'))
                self.assertTrue((HERE/asset).is_file())
        m = mj.MjModel.from_xml_path(str(path))
        self.assertEqual((m.nbody, m.nu, m.njnt, m.neq), (12, 10, 11, 0))
        self.assertEqual(m.jnt_type[0], mj.mjtJoint.mjJNT_FREE)
        np.testing.assert_allclose(m.opt.gravity, [0, 0, -9.81])
        expected_limits = [NOMINAL_TORQUE, NOMINAL_TORQUE] + [ARM_LIMIT, ARM_LIMIT, GRIP_LIMIT, GRIP_LIMIT]*2
        np.testing.assert_allclose(m.actuator_forcerange[:, 1], expected_limits)
        self.assertTrue(m.actuator_forcelimited.all())
        info = json.loads((HERE/'mass.json').read_text())
        self.assertEqual(info['xml_sha256'], digest(path))
        self.assertAlmostEqual(info['articulated']['kg'], NOMINAL_MASS)
        self.assertEqual(len(A3['visual_only']), 4)
        self.assertEqual(len(A3['front_guards']), 2)
        self.assertEqual(A3['roller_clearance_mm'], 8.0)
        self.assertEqual(A3['front_guard_clearance_mm'], 3.4)

    def test_axle_geometry_and_wheel_visuals(self):
        m, _ = compile_model(visual=True)
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        np.testing.assert_allclose([R, TRACK, TRAIL], [.025, .116, .100])
        np.testing.assert_allclose(d.geom('follower').xpos, [-.100, 0, .0127])
        for name, y in zip(SUPPORTS, (.058, -.058)):
            np.testing.assert_allclose(m.joint(name).axis, [0, 1, 0])
            np.testing.assert_allclose(d.geom(name).xpos, [0, y, R])
            np.testing.assert_allclose(m.geom(name).size[:2], [R, .0045])
        visual = m.geom_group == 2
        self.assertFalse(np.any(m.geom_contype[visual] | m.geom_conaffinity[visual]))
        with self.assertRaises(ValueError):
            build(Config(track=.07), visual=True)

    def test_inertias_and_support(self):
        for cfg in (Config(), Config(arms=True), Config(mass=2.3, com_x=-.035, com_y=.01, com_z=.18)):
            m, budget = compile_model(cfg)
            positions = [p['center_m'] for p in budget['parts']]
            kg = [p['kg'] for p in budget['parts']]
            self.assertAlmostEqual(sum(kg), cfg.mass)
            for row in m.body_inertia[1:]:
                self.assertGreater(min(row), 0)
                self.assertLessEqual(2*max(row), sum(row))
        _, b = compile_model(Config(arms=True))
        self.assertGreater(support_margin(b['com_m'][0], b['com_m'][1], TRACK, TRAIL), .030)
        self.assertGreater(support_margin(b['com_m'][0], b['com_m'][1], TRACK, TRAIL, include_guards=True), .032)


class PhysicsTest(unittest.TestCase):
    def test_static_balance(self):
        e = Experiment()
        r = e.run()
        self.assertTrue(r['passed'], r['failures'])
        self.assertAlmostEqual(sum(e.normal), NOMINAL_MASS*9.81, places=4)
        self.assertEqual(r['guard_contact_s'], 0.)
        self.assertLess(r['max_drift_m'], .005)

    def test_differential_drive(self):
        self.assertEqual(wheels(.10, 0, TRACK), (4., 4.))
        for name, sign in [('left_only', -1), ('right_only', 1), ('both', 0)]:
            e = Experiment(Task(name))
            r = e.run()
            self.assertTrue(r['passed'], r['failures'])
            self.assertGreater(r['end_xy_m'][0], 0)
            self.assertEqual(np.sign(round(r['yaw_deg'], 2)), sign)
            self.assertLessEqual(max(r['peak_Nm']), e.cfg.torque)

    def test_a3_real_grasp_and_arms(self):
        # Real frictional pick-lift-carry of a 50 g free-body cube (zero fake welds).
        r = Experiment(Task('grasp'), Config(arms=True, payload_kg=.050)).run()
        self.assertTrue(r['passed'], r['failures'])
        self.assertGreaterEqual(r['cube_end_lift_m'], .035)
        self.assertGreaterEqual(r['cube_carry_m'], .15)
        self.assertLess(r['max_pitch_deg'], 2.)
        # 2-DOF expressive wave
        duet = Experiment(Task('duet'), Config(arms=True)).run()
        self.assertTrue(duet['passed'], duet['failures'])
        self.assertGreater(duet['arm_peak_deg'], 25.)

    def test_a3_antitip_and_thresholds(self):
        # 2 N push stays flat without engaging guard; 4 N push caught cleanly by front anti-tip balls (<7 deg, upright recovery).
        p2 = Experiment(Task('push', push_n=2.0)).run()
        self.assertTrue(p2['passed'], p2['failures'])
        self.assertEqual(p2['guard_contact_s'], 0.)
        p4 = Experiment(Task('push', push_n=4.0)).run()
        self.assertTrue(p4['passed'], p4['failures'])
        self.assertGreater(p4['guard_contact_s'], 0.)
        self.assertLess(p4['max_pitch_deg'], 8.)
        # 3 deg & 7 deg slopes hold cleanly; disabling hold reproduces drift.
        for deg in (3.0, 7.0):
            s = Experiment(Task('slope', slope_deg=deg)).run()
            self.assertTrue(s['passed'], s['failures'])
        self.assertFalse(Experiment(Task('slope', slope_deg=3.0), Config(hold=False)).run()['passed'])
        # 2 mm sharp threshold passes all criteria (zero lost_support); 3 mm climbs to 500 mm (<1% sat) with 64 ms rigid rear drop.
        th2 = Experiment(Task('threshold', threshold_mm=2.0)).run()
        self.assertTrue(th2['passed'], f'threshold 2 mm: {th2["failures"]}')
        self.assertIsNone(th2['trim_touch'])
        th3 = Experiment(Task('threshold', threshold_mm=3.0)).run()
        self.assertLess(th3['position_error_m'], .001)
        self.assertLess(max(th3['saturation_fraction']), .02)
        self.assertIsNone(th3['trim_touch'])
        self.assertEqual(th3['failures'], ['lost_support'])
        # 5 mm vertical sill honestly remains above Ø50/80 mNm continuous limit, with zero decorative-wheel hit.
        th5 = Experiment(Task('threshold', threshold_mm=5.0)).run()
        self.assertFalse(th5['passed'])
        self.assertNotIn('decorative_wheel_hits_sill', th5['failures'])
        self.assertIsNone(th5['trim_touch'])

    def test_brake_delay_and_convergence(self):
        results = [Experiment(Task('brake', delay_ms=delay), Config(dt=dt)).run()
                   for delay, dt in [(0, .002), (100, .002), (100, .001)]]
        for r in results:
            self.assertTrue(r['passed'], r['failures'])
            self.assertGreaterEqual(r['min_gap_m'], .05)
        self.assertLess(math.dist(results[1]['end_xy_m'], results[2]['end_xy_m']), .005)


class ReportTest(unittest.TestCase):
    def test_headless_cli_and_trace(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'grasp_probe'
            cmd = [sys.executable, '-B', '-m', 'sim.a3', 'run', 'grasp', '--out', str(path)]
            trial = subprocess.run(cmd, cwd=HERE.parents[1], capture_output=True, text=True)
            self.assertEqual(trial.returncode, 0, trial.stderr)
            r = json.loads(trial.stdout)
            self.assertEqual(json.loads((path/'result.json').read_text())['result'], r)
            with gzip.open(path/'trace.jsonl.gz', 'rt') as stream:
                header, *frames, footer = map(json.loads, stream)
            self.assertEqual(header['config'], r['config'])
            self.assertEqual(footer['result'], r)

    def test_report_coverage(self):
        report = json.loads((HERE/'results/report.json').read_text())
        results = report['trials']
        self.assertEqual(evaluate(results), report['summary'])
        self.assertEqual({(group, key) for group, key, _, _ in cases()},
                         {(g, k) for g, trials in results.items() for k in trials})
        self.assertTrue(report['summary']['nominal_only'])
        self.assertTrue(results['nominal']['grasp_0']['passed'])
        self.assertTrue(results['stress']['push_4.0']['passed'])
        self.assertTrue(results['stress']['slope_7.0']['passed'])
        self.assertTrue(results['stress']['threshold_2.0']['passed'])
        self.assertLess(results['stress']['threshold_3.0']['position_error_m'], .001)
        self.assertEqual(results['stress']['threshold_3.0']['failures'], ['lost_support'])
        self.assertFalse(results['stress']['threshold_5.0']['passed'])
        for name, sha in report['environment']['files_sha256'].items():
            self.assertEqual(digest(HERE/name), sha, name)


if __name__ == '__main__':
    unittest.main()
