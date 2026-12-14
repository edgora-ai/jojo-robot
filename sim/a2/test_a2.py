"""A2 integration tests. No display, network or authoring tools required."""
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
from .model import (A2, ARM_LIMIT, CONTROL_DT, GUARD, HERE, MAX_SPEED, MAX_YAW,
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
        self.assertEqual((m.nbody, m.nmesh, m.nu, m.njnt, m.neq), (6, 47, 4, 5, 0))
        self.assertEqual(m.jnt_type[0], mj.mjtJoint.mjJNT_FREE)
        np.testing.assert_allclose(m.opt.gravity, [0, 0, -9.81])
        np.testing.assert_allclose(m.actuator_forcerange[:, 1],
                                   [NOMINAL_TORQUE, NOMINAL_TORQUE, ARM_LIMIT, ARM_LIMIT])
        self.assertTrue(m.actuator_forcelimited.all())
        info = json.loads((HERE/'mass.json').read_text())
        self.assertEqual(info['xml_sha256'], digest(path))
        self.assertAlmostEqual(info['articulated']['kg'], NOMINAL_MASS)
        self.assertEqual(len(A2['visual_only']), 6)
        self.assertEqual(A2['roller_clearance_mm'], 8.0)
        for wheel in A2['visual_only'].values():
            self.assertAlmostEqual(wheel['center'][2] - wheel['radius'], .008, places=5)
        self.assertEqual(GUARD, .192)
        self.assertEqual(A2['source_objects'], 359)

    def test_axle_geometry_and_wheel_visuals(self):
        m, _ = compile_model(visual=True)
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        np.testing.assert_allclose([R, TRACK, TRAIL], [.02, .108, .093])
        np.testing.assert_allclose(d.geom('follower').xpos, [-.093, 0, .009525])
        for name, y in zip(SUPPORTS, (.054, -.054)):
            np.testing.assert_allclose(m.joint(name).axis, [0, 1, 0])
            np.testing.assert_allclose(d.geom(name).xpos, [0, y, R])
            np.testing.assert_allclose(m.geom(name).size[:2], [R, .0035])
            i = m.mesh(name+'_tire').id
            g = d.geom('view_'+name+'_tire')
            start = m.mesh_vertadr[i]
            points = m.mesh_vert[start:start+m.mesh_vertnum[i]] @ g.xmat.reshape(3, 3).T + g.xpos
            np.testing.assert_allclose(np.ptp(points, axis=0), [.04, .007, .04], rtol=.01)
            self.assertLess(abs(points[:, 2].min()), .0001)
        visual = m.geom_group == 2
        self.assertFalse(np.any(m.geom_contype[visual] | m.geom_conaffinity[visual]))
        with self.assertRaises(ValueError):
            build(Config(track=.07), visual=True)

    def test_inertias_and_support(self):
        for cfg in (Config(), Config(arms=True), Config(mass=2.1, com_x=-.035, com_y=.01, com_z=.18)):
            m, budget = compile_model(cfg)
            positions = [p['center_m'] for p in budget['parts']]
            kg = [p['kg'] for p in budget['parts']]
            self.assertAlmostEqual(sum(kg), cfg.mass)
            if cfg.com_x is not None:
                np.testing.assert_allclose(np.average(positions, axis=0, weights=kg),
                                           [-.035, .01, .18], atol=1e-10)
            for row in m.body_inertia[1:]:
                self.assertGreater(min(row), 0)
                self.assertLessEqual(2*max(row), sum(row))
        _, b = compile_model(Config())
        self.assertGreater(support_margin(b['com_m'][0], b['com_m'][1], TRACK, TRAIL), .028)


class PhysicsTest(unittest.TestCase):
    def test_static_balance(self):
        e = Experiment()
        r = e.run()
        self.assertTrue(r['passed'], r['failures'])
        self.assertAlmostEqual(sum(e.normal), NOMINAL_MASS*9.81, places=4)
        self.assertEqual(r['touchdowns'], [1, 1, 1])
        self.assertLess(r['max_drift_m'], .005)
        self.assertFalse(np.any(e.data.qfrc_applied))

    def test_differential_drive(self):
        self.assertEqual(wheels(.10, 0, TRACK), (5., 5.))
        for name, sign in [('left_only', -1), ('right_only', 1), ('both', 0)]:
            e = Experiment(Task(name))
            r = e.run()
            self.assertTrue(r['passed'], r['failures'])
            self.assertGreater(r['end_xy_m'][0], 0)
            self.assertEqual(np.sign(round(r['yaw_deg'], 2)), sign)
            self.assertLessEqual(max(r['peak_Nm']), e.cfg.torque)
            e.reset()
            self.assertEqual(e.run(), r)

    def test_a2_upgrades_over_a1(self):
        # 1.0 N, 1.5 N & 2.0 N forward pushes now pass (A1 tipped at 1.0 N).
        for f in (1.0, 1.5, 2.0):
            r = Experiment(Task('push', push_n=f)).run()
            self.assertTrue(r['passed'], f'push {f} N: {r["failures"]}')
            self.assertLess(r['max_pitch_deg'], 1.)
        # 3 deg & 7 deg slopes now hold cleanly with active encoder hold (A1 drifted / tipped).
        for deg in (3.0, 7.0):
            r = Experiment(Task('slope', slope_deg=deg)).run()
            self.assertTrue(r['passed'], f'slope {deg}: {r["failures"]}')
            self.assertLess(r['max_drift_m'], .005)
        # Disabling active hold reproduces slope drift cleanly.
        no_hold = Experiment(Task('slope', slope_deg=3.0), Config(hold=False)).run()
        self.assertFalse(no_hold['passed'])
        self.assertIn('static_drift_or_tilt', no_hold['failures'])
        # 2 mm sharp threshold climbs all the way to 500 mm with <2% saturation (A1 stalled at 271 mm / 67% sat),
        # while honestly recording the 50 ms rigid rear-ball drop-off unload.
        sill2 = Experiment(Task('threshold', threshold_mm=2.0)).run()
        self.assertLess(sill2['position_error_m'], .001)
        self.assertLess(max(sill2['saturation_fraction']), .02)
        self.assertIsNone(sill2['trim_touch'])
        self.assertEqual(sill2['failures'], ['lost_support'])
        # 5 mm threshold does NOT hit decorative wheels (raised to 8 mm), though sharp 5 mm step exceeds wheel torque.
        sill5 = Experiment(Task('threshold', threshold_mm=5.0)).run()
        self.assertFalse(sill5['passed'])
        self.assertNotIn('decorative_wheel_hits_sill', sill5['failures'])
        self.assertIsNone(sill5['trim_touch'])
        # 4 N push still honestly exceeds 1.65 kg physical tip limit.
        push4 = Experiment(Task('push', push_n=4.0)).run()
        self.assertFalse(push4['passed'])
        self.assertIn('tilt_over_10deg', push4['failures'])

    def test_brake_delay_and_convergence(self):
        results = [Experiment(Task('brake', delay_ms=delay), Config(dt=dt)).run()
                   for delay, dt in [(0, .002), (100, .002), (100, .001)]]
        for r in results:
            self.assertTrue(r['passed'], r['failures'])
            self.assertGreaterEqual(r['min_gap_m'], .05)
            self.assertAlmostEqual(r['trigger_gap_m']-r['min_gap_m'], r['stopping_m'])
        self.assertAlmostEqual(results[1]['stopping_m']-results[0]['stopping_m'], .010, delta=.002)
        self.assertLess(math.dist(results[1]['end_xy_m'], results[2]['end_xy_m']), .005)

    def test_arms_and_visual_invariance(self):
        sims = [Experiment(Task('brake', delay_ms=50), visual=v) for v in (False, True)]
        for e in sims:
            for _ in range(75):
                e.advance()
        np.testing.assert_allclose(sims[0].data.qpos, sims[1].data.qpos, atol=1e-10)
        duet = Experiment(Task('duet')).run()
        self.assertTrue(duet['passed'], duet['failures'])
        self.assertGreater(duet['arm_peak_deg'], 10)
        self.assertLess(duet['arm_rms_deg'], 5.)


class ReportTest(unittest.TestCase):
    def test_headless_cli_and_trace(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'probe'
            cmd = [sys.executable, '-B', '-m', 'sim.a2', 'run', 'slope', '--slope-deg', '7', '--out', str(path)]
            trial = subprocess.run(cmd, cwd=HERE.parents[1], capture_output=True, text=True)
            self.assertEqual(trial.returncode, 0, trial.stderr)
            r = json.loads(trial.stdout)
            self.assertEqual(json.loads((path/'result.json').read_text())['result'], r)
            with gzip.open(path/'trace.jsonl.gz', 'rt') as stream:
                header, *frames, footer = map(json.loads, stream)
            self.assertEqual(header['config'], r['config'])
            self.assertEqual(footer['result'], r)
            self.assertEqual(frames[-1]['qpos'][:2], r['end_xy_m'])

    def test_report_coverage(self):
        report = json.loads((HERE/'results/report.json').read_text())
        results = report['trials']
        self.assertEqual(evaluate(results), report['summary'])
        self.assertEqual({(group, key) for group, key, _, _ in cases()},
                         {(g, k) for g, trials in results.items() for k in trials})
        self.assertTrue(report['summary']['nominal_only'])
        self.assertTrue(results['stress']['push_1.0']['passed'])
        self.assertTrue(results['stress']['push_1.5']['passed'])
        self.assertTrue(results['stress']['push_2.0']['passed'])
        self.assertTrue(results['stress']['slope_3.0']['passed'])
        self.assertTrue(results['stress']['slope_7.0']['passed'])
        self.assertLess(results['stress']['threshold_2.0']['position_error_m'], .001)
        self.assertEqual(results['stress']['threshold_2.0']['failures'], ['lost_support'])
        self.assertFalse(results['stress']['push_4.0']['passed'])
        self.assertFalse(results['stress']['threshold_5.0']['passed'])
        self.assertNotIn('decorative_wheel_hits_sill', results['stress']['threshold_5.0']['failures'])
        for name, sha in report['environment']['files_sha256'].items():
            self.assertEqual(digest(HERE/name), sha, name)


if __name__ == '__main__':
    unittest.main()
