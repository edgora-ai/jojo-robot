"""A1 integration tests. No display, network or authoring tools required."""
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
from .model import (A1, ARM_LIMIT, CONTROL_DT, GUARD, HERE, MAX_SPEED, MAX_YAW, R, TRACK, TRAIL,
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
        np.testing.assert_allclose(m.actuator_forcerange[:, 1], [.02, .02, ARM_LIMIT, ARM_LIMIT])
        self.assertTrue(m.actuator_forcelimited.all())
        info = json.loads((HERE/'mass.json').read_text())
        self.assertEqual(info['xml_sha256'], digest(path))
        self.assertEqual(info['articulated']['kg'], 1.5)
        self.assertEqual(len(A1['visual_only']), 6)
        self.assertEqual(GUARD, .178)
        self.assertEqual(A1['source_objects'], 358)

    def test_axle_geometry_and_wheel_visuals(self):
        m, _ = compile_model(visual=True)
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        np.testing.assert_allclose([R, TRACK, TRAIL], [.02, .108, .065])
        np.testing.assert_allclose(d.geom('follower').xpos, [-.065, 0, .009525])
        np.testing.assert_allclose(d.cam_xpos[0], [-.00305, 0, .3135], atol=1e-8)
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
        for cfg in (Config(), Config(arms=True), Config(mass=2., com_x=-.03, com_y=.01, com_z=.18)):
            m, budget = compile_model(cfg)
            positions = [p['center_m'] for p in budget['parts']]
            kg = [p['kg'] for p in budget['parts']]
            self.assertAlmostEqual(sum(kg), cfg.mass)
            nominal = [-.01448, 0., .1330333333333]
            expected = nominal if cfg.com_x is None else [-.03, .01, .18]
            np.testing.assert_allclose(np.average(positions, axis=0, weights=kg), expected, atol=1e-10)
            for row in m.body_inertia[1:]:
                self.assertGreater(min(row), 0)
                self.assertLessEqual(2*max(row), sum(row))
        self.assertAlmostEqual(support_margin(-.01448, 0, TRACK, TRAIL), .01448)
        self.assertLess(support_margin(.001, 0, TRACK, TRAIL), 0)


class PhysicsTest(unittest.TestCase):
    def test_static_balance(self):
        e = Experiment()
        r = e.run()
        self.assertTrue(r['passed'], r['failures'])
        self.assertAlmostEqual(sum(e.normal), 1.5*9.81, places=4)
        self.assertAlmostEqual(e.normal[2]*TRAIL, 1.5*9.81*.01448, delta=.0003)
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

    def test_visuals_do_not_drive_motion(self):
        sims = [Experiment(Task('brake', delay_ms=50), visual=v) for v in (False, True)]
        for e in sims:
            self.assertAlmostEqual(e.data.sensor('left_range').data[0], .606)
            for _ in range(75):
                e.advance()
            np.testing.assert_allclose(e.data.qpos[:3], e.data.xpos[1])
            self.assertLess(e.data.sensor('left_range').data[0], .55)
        np.testing.assert_allclose(sims[0].data.qpos, sims[1].data.qpos, atol=1e-10)
        np.testing.assert_allclose(sims[0].data.sensordata, sims[1].data.sensordata, atol=1e-8)

    def test_brake_delay_and_convergence(self):
        results = [Experiment(Task('brake', delay_ms=delay), Config(dt=dt)).run()
                   for delay, dt in [(0, .002), (100, .002), (100, .001)]]
        for r in results:
            self.assertTrue(r['passed'], r['failures'])
            self.assertGreaterEqual(r['min_gap_m'], .05)
            self.assertAlmostEqual(r['trigger_gap_m']-r['min_gap_m'], r['stopping_m'])
        self.assertAlmostEqual(results[1]['stopping_m']-results[0]['stopping_m'], .010, delta=.002)
        self.assertLess(math.dist(results[1]['end_xy_m'], results[2]['end_xy_m']), .005)
        with self.assertRaises(ValueError):
            Experiment(Task('brake', delay_ms=51))

    def test_manual_and_map_guard(self):
        e = Experiment(Task('manual'))
        e.policy.manual = (1., 0.)
        for _ in range(round(5/CONTROL_DT)):
            e.advance()
            self.assertLessEqual(abs(e.policy.v), MAX_SPEED)
        self.assertGreater(e.data.qpos[0], e.policy.start[0]+.1)
        self.assertEqual(e.policy.stage, 'map_stop')
        self.assertGreater(e.min_gap, .05)
        e.policy.manual = (0., 8.)
        for _ in range(40):
            e.advance()
        self.assertAlmostEqual(e.policy.w, MAX_YAW)
        self.assertGreater(e.policy.angle, 0.)

    def test_arms(self):
        e = Experiment(Task('duet'))
        r = e.run()
        self.assertTrue(r['passed'], r['failures'])
        self.assertEqual(r['wave_s'], 10.)
        self.assertGreater(r['arm_peak_deg'], 10)
        self.assertLessEqual(r['arm_peak_rad_s'], .5)
        self.assertLessEqual(max(r['peak_Nm'][2:]), ARM_LIMIT)
        self.assertLess(r['arm_rms_deg'], 5.)

    def test_failures_are_reported(self):
        for task, reason in [(Task('push', push_n=1.), 'tilt_over_10deg'),
                             (Task('threshold'), 'decorative_wheel_hits_sill'),
                             (Task('threshold', threshold_mm=2.), 'saturation'),
                             (Task('slope'), 'static_drift_or_tilt')]:
            r = Experiment(task).run()
            self.assertFalse(r['passed'])
            self.assertIn(reason, r['failures'])
            if task.name == 'push':
                self.assertLess(r['seconds'], 1.25)
                self.assertGreater(r['unloaded_s'][2], .05)


class ReportTest(unittest.TestCase):
    def test_headless_cli_and_trace(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'probe'
            cmd = [sys.executable, '-B', '-m', 'sim', 'run', 'push', '--push-n', '1', '--out', str(path)]
            trial = subprocess.run(cmd, cwd=HERE.parent, capture_output=True, text=True)
            self.assertEqual(trial.returncode, 1, trial.stderr)
            r = json.loads(trial.stdout)
            self.assertEqual(json.loads((path/'result.json').read_text())['result'], r)
            with gzip.open(path/'trace.jsonl.gz', 'rt') as stream:
                header, *frames, footer = map(json.loads, stream)
            self.assertEqual(header['config'], r['config'])
            self.assertEqual(footer['result'], r)
            self.assertEqual(frames[-1]['qpos'][:2], r['end_xy_m'])
            self.assertTrue(any(any(f['external']) for f in frames))
            self.assertEqual(frames[-1]['normal_N'], r['last_normal_N'])
            self.assertEqual(frames[-1]['t'], r['seconds'])
            retry = subprocess.run(cmd, cwd=HERE.parent, capture_output=True)
            self.assertEqual(retry.returncode, 2)

    def test_report_coverage(self):
        report = json.loads((HERE/'results/report.json').read_text())
        results = report['trials']
        self.assertEqual(evaluate(results), report['summary'])
        self.assertEqual({(group, key) for group, key, _, _ in cases()},
                         {(g, k) for g, trials in results.items() for k in trials})
        self.assertTrue(report['summary']['nominal_only'])
        self.assertFalse(results['stress']['threshold_5.0']['passed'])
        for name, sha in report['environment']['files_sha256'].items():
            self.assertEqual(digest(HERE/name), sha, name)


if __name__ == '__main__':
    unittest.main()
