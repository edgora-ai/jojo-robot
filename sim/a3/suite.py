"""Reproducible A3 trials: flat baseline, time-step check, sweep, anti-tip push, slope, thresholds & real 50 g grasp."""
from dataclasses import asdict
import gzip
import hashlib
import importlib.metadata
import json
import math
import platform

import mujoco as mj
import numpy as np

from .engine import Experiment, SUPPORTS
from .model import (A3, ARM_KP, ARM_KV, ARM_LIMIT, CONTROL_DT, GRIP_KP, GRIP_KV, GRIP_LIMIT,
                    GUARD, HOLD_KI, HOLD_KP, HOLD_MAX_BIAS, HERE, MAX_ACCEL, MAX_SPEED,
                    MAX_YAW, WHEEL_KV, Config, build, inertia, verify_assets)
from .tasks import AXES, Task, WAVES


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def write_json(path, obj):
    with path.open('x') as out:
        json.dump(obj, out, indent=2, allow_nan=False, ensure_ascii=False)
        out.write('\n')


def metadata():
    return dict(revision='A3', synthetic_parameters=True, feedback='privileged state, not perception',
                python=platform.python_version(), platform=platform.platform(), mujoco=mj.mj_versionString(),
                packages={k: importlib.metadata.version(k) for k in ('mujoco', 'numpy', 'glfw', 'Pillow')},
                source_sha256=A3['source_sha256'],
                files_sha256={str(f.relative_to(HERE)): digest(f) for f in [
                    HERE/'assets/manifest.json', HERE/'model.py', HERE/'engine.py', HERE/'tasks.py', HERE/'suite.py']},
                solver='Newton, elliptic, implicitfast, impratio 8', control_dt=CONTROL_DT,
                gains=dict(wheel_kv=WHEEL_KV, hold_kp=HOLD_KP, hold_ki=HOLD_KI, hold_max_bias=HOLD_MAX_BIAS,
                           arm_kp=ARM_KP, arm_kv=ARM_KV, arm_limit=ARM_LIMIT,
                           grip_kp=GRIP_KP, grip_kv=GRIP_KV, grip_limit=GRIP_LIMIT),
                command_limits=[MAX_SPEED, MAX_YAW, MAX_ACCEL], skirt_guard_m=GUARD,
                supports=SUPPORTS, front_guards=A3['front_guards'], visual_only=A3['visual_only'],
                unmodelled=['real weights and torques', 'fabric', 'caster bearing', 'thermal',
                            'power-off mechanical brake', 'vision grasp pose estimation',
                            'sensor noise', 'cables', 'children and human contact'])


def record_trial(experiment, path):
    m = experiment.model
    with gzip.open(path, 'xt', compresslevel=2) as stream:
        def save(row):
            stream.write(json.dumps(row, separators=(',', ':'), allow_nan=False)+'\n')
        save(dict(task=asdict(experiment.task), config=asdict(experiment.cfg), budget=experiment.budget,
                  gravity=m.opt.gravity.tolist(), start=experiment.policy.start, route=experiment.policy.route,
                  controls=[m.actuator(i).name for i in range(m.nu)],
                  sensors={m.sensor(i).name: [int(m.sensor_adr[i]), int(m.sensor_dim[i])] for i in range(m.nsensor)},
                  normal_order=SUPPORTS, synthetic_parameters=True))
        result = experiment.run(save)
        save(dict(result=result))
    return result


def run_one(task, cfg, output=None):
    e = Experiment(task, cfg)
    if output is None:
        return e.run()
    output.mkdir(parents=True, exist_ok=False)
    result = record_trial(e, output/'trace.jsonl.gz')
    write_json(output/'result.json', dict(environment=metadata(), result=result))
    return result


def cases():
    for group, dt in (('nominal', .002), ('half_step', .001)):
        cfg = Config(dt=dt)
        for i in range(3):
            for name in ('idle', *AXES, 'forward', 'left', 'right'):
                yield group, f'{name}_{i}', Task(name), cfg
            for ms in (0, 50, 100):
                yield group, f'brake{ms}_{i}', Task('brake', delay_ms=ms), cfg
        for seed in range(20):
            yield group, f'goto_{seed}', Task('goto', seed=seed), cfg
        for name in ('reverse', 'spin', *WAVES):
            yield group, name+'_0', Task(name), Config(dt=dt, arms=name in WAVES)
    probes = dict(mass=(1.4, 2.3), com_x=(-.050, -.035, -.020, -.005), com_y=(-.010, .010),
                  com_z=(.100, .140, .180), track=(.070, .090, .130), trail=(.070, .105),
                  friction=(.3, .9), follower_mu=(.02,), torque=(.020, .040))
    configs = {f'{name}_{val}': Config(**{name: val}) for name, values in probes.items() for val in values}
    configs['no_hold'] = Config(hold=False)
    configs['combined'] = Config(mass=2.3, com_x=-.020, com_z=.18, friction=.3, follower_mu=.02, torque=.040)
    for key, cfg in configs.items():
        for name in ('brake', 'left'):
            yield 'sweep', key+'_'+name, Task(name, delay_ms=100 if name == 'brake' else 0), cfg
    for force in (.5, 1., 2., 4., 5.):
        yield 'stress', f'push_{force}', Task('push', push_n=force), Config()
    for angle in (3., 7.):
        yield 'stress', f'slope_{angle}', Task('slope', slope_deg=angle), Config()
    yield 'stress', 'slope_3.0_no_hold', Task('slope', slope_deg=3.), Config(hold=False)
    for mm in (2., 3., 5.):
        yield 'stress', f'threshold_{mm}', Task('threshold', threshold_mm=mm), Config()
    yield 'stress', 'threshold_2.0_40mNm', Task('threshold', threshold_mm=2.), Config(torque=.040)
    yield 'stress', 'grasp_100g', Task('grasp'), Config(arms=True, payload_kg=.100)
    yield 'stress', 'grasp_150g', Task('grasp'), Config(arms=True, payload_kg=.150)
    yield 'stress', 'grasp_300g', Task('grasp'), Config(arms=True, payload_kg=.300)


def evaluate(results):
    baseline = results['nominal']
    regressions = ('nominal', 'half_step')
    goto = {group: sum(r['passed'] for r in results[group].values() if r['task']['name'] == 'goto')
            for group in regressions}
    fixed = [r for group in regressions for r in results[group].values() if r['task']['name'] != 'goto']
    delta = {}
    for key, trial in results['half_step'].items():
        original = baseline[key]
        xy = math.dist(original['end_xy_m'], trial['end_xy_m'])
        yaw = abs(original['yaw_deg']-trial['yaw_deg'])
        stop = abs((original.get('stopping_m') or 0)-(trial.get('stopping_m') or 0))
        ok = original['passed'] == trial['passed'] and xy <= .005 and yaw <= 1. and stop <= .01
        delta[key] = dict(xy_m=xy, yaw_deg=yaw, stopping_m=stop, within_tolerance=ok)
    counts = {group: dict(passed=sum(r['passed'] for r in trials.values()), total=len(trials))
              for group, trials in results.items()}
    return dict(counts=counts, time_step_check=delta, goto_successes=goto,
                nominal_only=all(v['passed'] for v in fixed) and min(goto.values()) >= 19
                and all(d['within_tolerance'] for d in delta.values()))


def suite(output):
    verify_assets()
    output.mkdir(parents=True, exist_ok=False)
    info = metadata()
    results = {}
    for group, key, task, cfg in cases():
        if group not in results:
            results[group] = {}
            (output/group).mkdir()
        path = output/group/(key+'.jsonl.gz')
        result = record_trial(Experiment(task, cfg), path)
        result['trace_sha256'] = digest(path)
        results[group][key] = result
        if not result['passed']:
            print(group, key, ', '.join(result['failures']), flush=True)
    report = dict(environment=info, summary=evaluate(results), trials=results)
    write_json(output/'report.json', report)
    return report


def check_logs(output):
    report = json.loads((output/'report.json').read_text())
    expected = {(group, key): (asdict(task), asdict(cfg)) for group, key, task, cfg in cases()}
    found = set()
    rows = 0
    for group, trials in report['trials'].items():
        for key, result in trials.items():
            path = output/group/(key+'.jsonl.gz')
            if digest(path) != result['trace_sha256']:
                raise ValueError(f'Checksum mismatch: {path}')
            with gzip.open(path, 'rt') as stream:
                header = json.loads(next(stream))
                frames, last = 0, None
                for line in stream:
                    record = json.loads(line)
                    if 'result' in record:
                        break
                    t = min(result['seconds'], frames*CONTROL_DT)
                    if (not math.isclose(record['t'], t, abs_tol=1e-8) or
                            len(record['ctrl']) != len(header['controls'])):
                        raise ValueError(f'Invalid timeline: {path}')
                    if not frames and record['qpos'][:2] != header['start'][:2]:
                        raise ValueError(f'Invalid initial pose: {path}')
                    last = record
                    frames += 1
                expected_rows = math.ceil(result['steps']/round(CONTROL_DT/result['config']['dt']))+1
                if (not last or record.get('result') != {k: v for k, v in result.items() if k != 'trace_sha256'} or
                        last['t'] != result['seconds'] or frames != expected_rows or stream.read() or
                        last['qpos'][:2] != result['end_xy_m'] or last['normal_N'] != result['last_normal_N'] or
                        header['task'] != result['task'] or header['config'] != result['config'] or
                        (header['task'], header['config']) != expected[group, key]):
                    raise ValueError(f'Incomplete trial: {path}')
                rows += frames
            found.add((group, key))
    if found != set(expected) or evaluate(report['trials']) != report['summary']:
        raise ValueError('Trial coverage or aggregate mismatch')
    return dict(traces=len(found), frames=rows)


def export_model(output):
    verify_assets()
    xml, budget = build(Config(arms=True), visual=True, relative=True)
    if output.resolve() != HERE:
        import shutil
        output.mkdir(parents=True, exist_ok=False)
        shutil.copytree(HERE/'assets', output/'assets')
    path = output/'jojo.xml'
    with path.open('x') as f:
        f.write(xml)
    m = mj.MjModel.from_xml_path(str(path))
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    np.testing.assert_allclose(d.subtree_com[1], budget['com_m'], atol=1e-9)
    write_json(output/'mass.json', dict(environment=metadata(), xml_sha256=digest(path),
                                       locked=inertia(Config()), articulated=budget))
    return path
