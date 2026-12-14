"""A 50 Hz command interface with contact and failure monitoring at physics rate (A2)."""
from collections import deque
from dataclasses import asdict
import math

import mujoco as mj
import numpy as np

from .model import A2, ARM_LIMIT, CONTROL_DT, R, Config, compile_model
from .tasks import AXES, DURATION, WAVES, Controller, Task, heading, wrap


SUPPORTS = ('left_wheel', 'right_wheel', 'follower')


def support_margin(x, y, track, trail):
    half = track/2
    return min(-x, (half*(trail+x)-trail*abs(y))/math.hypot(half, trail))


def loads(model, data, allowed, buffer):
    result = [0., 0., 0.]
    depth = 0.
    unexpected = set()
    for i, c in enumerate(data.contact):
        if c.efc_address < 0:
            continue
        key = allowed.get((c.geom1, c.geom2))
        if key is None:
            unexpected.add('/'.join((model.geom(c.geom1).name, model.geom(c.geom2).name)))
            continue
        depth = max(depth, -c.dist)
        mj.mj_contactForce(model, data, i, buffer)
        result[key] += float(buffer[0])
    return result, depth, unexpected


class Experiment:
    def __init__(self, task=Task('idle'), cfg=None, *, visual=False):
        self.task = task
        self.cfg = cfg or Config(arms=task.name in WAVES)
        if task.name in WAVES and not self.cfg.arms:
            raise ValueError('Wave trials require the two A2 shoulder hinges')
        self.policy = Controller(task)
        self.goal = self.policy.route[-1] if self.policy.route else None
        self.model, self.budget = compile_model(self.cfg, task.obstacles, visual=visual, goal=self.goal)
        self.data = mj.MjData(self.model)
        self.steps = round(CONTROL_DT/self.cfg.dt)
        self.delay = round(task.delay_ms*.001/self.cfg.dt)
        if not math.isclose(self.delay*self.cfg.dt, task.delay_ms*.001):
            raise ValueError('Delay must be an integer number of physics steps')
        slope = math.radians(task.slope_deg if task.name == 'slope' else 0.)
        self.model.opt.gravity[:] = (9.81*math.sin(slope), 0, -9.81*math.cos(slope))
        self.grade = math.tan(slope)
        self.sill = task.obstacles[0] if task.name == 'threshold' else None
        self.barriers = () if self.sill else task.obstacles
        self.pairs = {}
        for surface in (('floor', 'sill') if self.sill else ('floor',)):
            floor = self.model.geom(surface).id
            for index, name in enumerate(SUPPORTS):
                geom = self.model.geom(name).id
                self.pairs[geom, floor] = self.pairs[floor, geom] = index
        self.force = np.empty(6)
        self.limits = np.array([self.cfg.torque]*2 + ([ARM_LIMIT]*2 if self.cfg.arms else []))
        self.reset()

    def reset(self):
        m, d = self.model, self.data
        mj.mj_resetData(m, d)
        self.policy = Controller(self.task)
        x, y, yaw = self.policy.start
        d.qpos[:2] = x, y
        d.qpos[3:7] = math.cos(yaw/2), 0, 0, math.sin(yaw/2)
        mj.mj_forward(m, d)
        self.tick = self.iteration = 0
        self.pending = deque()
        self.request = tuple(d.ctrl)
        self.errors = []
        self.normal, _, _ = loads(m, d, self.pairs, self.force)
        self.touchdowns = [0]*3
        self.min_load = [math.inf]*3
        self.unloaded = [0.]*3
        self.worst_unloaded = [0.]*3
        self.peak = np.zeros(m.nu)
        self.sat = np.zeros(m.nu)
        self.streak = np.zeros(m.nu)
        self.max_streak = np.zeros(m.nu)
        self.max_roll = self.max_pitch = self.max_depth = self.max_drift = 0.
        self.max_speed = self.max_cross = self.max_slip = self.max_lateral = 0.
        self.sq_err = self.slip_dist = 0.
        self.arm_err = np.zeros(2)
        self.arm_samples = 0
        self.arm_peak = self.max_arm_speed = 0.
        self.min_margin = self.min_gap = self.sill_gap = math.inf
        self.trim_touch = None
        self.rest_since = self.stop_at = None
        self.unexpected = set()
        self.push = np.array([self.task.push_n, 0., 0.])
        self.zero = np.zeros(3)

    @property
    def done(self):
        return bool(self.errors) or self.tick >= round(DURATION[self.task.name]/CONTROL_DT)

    def monitor(self, torque):
        m, d, cfg = self.model, self.data, self.cfg
        dt = cfg.dt
        previous = self.normal
        self.normal, depth, unexpected = loads(m, d, self.pairs, self.force)
        for k, f in enumerate(self.normal):
            if previous[k] < .01 <= f:
                self.touchdowns[k] += 1
        self.unexpected.update(unexpected)
        if unexpected:
            self.errors.append('unexpected_contact')
        self.max_depth = max(self.max_depth, depth)
        if depth > .001:
            self.errors.append('penetration_over_1mm')
        if d.time > .12:
            for k, f in enumerate(self.normal):
                self.min_load[k] = min(self.min_load[k], f)
                self.unloaded[k] = self.unloaded[k]+dt if f < .01 else 0.
                self.worst_unloaded[k] = max(self.worst_unloaded[k], self.unloaded[k])
        mat = d.xmat[1]
        roll = abs(math.degrees(math.atan2(mat[7], mat[8])))
        pitch = abs(math.degrees(math.asin(max(-1., min(1., -mat[6])))))
        self.max_roll = max(self.max_roll, roll)
        self.max_pitch = max(self.max_pitch, pitch)
        if max(roll, pitch) > 10:
            self.errors.append('tilt_over_10deg')
        x, y = d.xpos[1, :2]
        dx, dy = d.subtree_com[1, :2] - d.xpos[1, :2]
        yaw = math.atan2(mat[3], mat[0])
        c, s = math.cos(yaw), math.sin(yaw)
        dx += self.grade*d.subtree_com[1, 2]
        margin = support_margin(c*dx+s*dy, -s*dx+c*dy, cfg.track, cfg.trail)
        self.min_margin = min(self.min_margin, margin)
        if self.barriers:
            self.min_gap = min(self.min_gap, *(b.gap(x, y) for b in self.barriers))
            if self.min_gap <= 0:
                self.errors.append('skirt_envelope')
        # Decorative wheels (8 mm nominal clearance in A2) are clearance probes, never load-bearing contacts.
        if self.sill or max(roll, pitch) > 2:
            for name, wheel in A2['visual_only'].items():
                wx, wy, wz = d.xpos[1]+mat.reshape(3, 3) @ wheel['center']
                if self.sill:
                    b = self.sill
                    gap = math.hypot(max(0., abs(wx-b.x)-b.half_x), max(0., abs(wy-b.y)-b.half_y),
                                     max(0., wz-b.height)) - wheel['radius']
                    self.sill_gap = min(self.sill_gap, gap)
                    if gap <= 0:
                        self.errors.append('decorative_wheel_hits_sill')
                        self.trim_touch = name
                        break
                if wz <= wheel['radius'] and not self.trim_touch:
                    self.trim_touch = name
        self.peak = np.maximum(self.peak, torque)
        sat = torque >= self.limits*.999
        self.sat += sat*dt
        self.streak = (self.streak+dt)*sat
        self.max_streak = np.maximum(self.max_streak, self.streak)
        self.max_drift = max(self.max_drift, math.hypot(x-self.policy.start[0], y-self.policy.start[1]))
        self.max_cross = max(self.max_cross, abs(y-self.policy.start[1]))
        vx, vy = d.qvel[:2]
        self.max_speed = max(self.max_speed, math.hypot(vx, vy))
        v, lateral = c*vx+s*vy, -s*vx+c*vy
        half = d.qvel[5]*cfg.track/2
        slip = max(abs(R*d.qvel[6]-v+half), abs(R*d.qvel[7]-v-half))
        self.max_slip = max(self.max_slip, slip)
        self.max_lateral = max(self.max_lateral, abs(lateral))
        self.slip_dist += slip*dt
        self.sq_err += (v-R*(d.ctrl[0]+d.ctrl[1])/2)**2
        if cfg.arms:
            self.arm_peak = max(self.arm_peak, *np.abs(d.qpos[9:11]))
            self.max_arm_speed = max(self.max_arm_speed, *np.abs(d.qvel[8:10]))
            if self.policy.stage == 'wave':
                self.arm_err += (d.qpos[9:11]-d.ctrl[2:])**2
                self.arm_samples += 1
        if math.hypot(vx, vy) <= .01 and abs(d.qvel[5]) <= .035:
            if self.rest_since is None:
                self.rest_since = d.time
        else:
            self.rest_since = None
        if self.policy.trigger is not None:
            self.stop_at = self.rest_since

    def advance(self):
        if self.done:
            return
        m, d = self.model, self.data
        self.request = self.policy.command(self.tick*CONTROL_DT, d, self.cfg)
        self.pending.append((self.iteration+self.delay, self.request))
        for _ in range(self.steps):
            if self.pending and self.pending[0][0] == self.iteration:
                d.ctrl[:] = self.pending.popleft()[1]
            if self.task.name == 'push':
                d.qfrc_applied[:] = 0
                if .8 <= self.iteration*self.cfg.dt < 1.25:
                    # Applied at egg centerline (x=-36 mm in A2 axle frame), z=250 mm, same body point as A1.
                    point = d.xpos[1]+d.xmat[1].reshape(3, 3) @ np.array([-.036, 0., .25])
                    mj.mj_applyFT(m, d, self.push, self.zero, point, 1, d.qfrc_applied)
            mj.mj_step(m, d)
            self.iteration += 1
            if not math.isclose(d.time, self.iteration*self.cfg.dt, abs_tol=1e-8):
                self.errors.append('simulation_reset')
                break
            torque = np.abs(d.actuator_force)
            mj.mj_forward(m, d)
            self.monitor(torque)
            if self.errors:
                break
        self.tick += 1
        if np.any(d.warning.number) or not all(np.isfinite(a).all() for a in (d.qpos, d.qvel, d.qacc, d.sensordata)):
            self.errors.append('solver_warning_or_nonfinite')
        if abs(np.linalg.norm(d.qpos[3:7])-1) > 1e-7:
            self.errors.append('invalid_quaternion')

    def state(self):
        d, p = self.data, self.policy
        local = None
        if self.goal:
            local = (d.xmat[1].reshape(3, 3).T @ (np.array([*self.goal, 0])-d.xpos[1])).tolist()
        return dict(t=d.time, stage=p.stage, waypoint=p.index, qpos=d.qpos.tolist(), qvel=d.qvel.tolist(),
                    goal_local=local, com=d.subtree_com[1].tolist(), sensors=d.sensordata.tolist(),
                    command=[p.v, p.w], requested=list(self.request), ctrl=d.ctrl.tolist(),
                    torque=d.actuator_force.tolist(), normal_N=self.normal, external=d.qfrc_applied.tolist(),
                    gap_m=min((b.gap(*d.qpos[:2]) for b in self.barriers), default=None),
                    unexpected=sorted(self.unexpected), trigger_s=p.trigger)

    def result(self):
        if not self.done:
            raise RuntimeError('Trial still running')
        d, p, name = self.data, self.policy, self.task.name
        x, y = d.qpos[:2]
        yaw = heading(d.qpos)
        total_yaw = p.angle+wrap(yaw-p.old_yaw)-p.start[2]
        rest = d.time-self.rest_since if self.rest_since is not None else 0.
        sat = self.sat/max(d.time, self.cfg.dt)
        failed = self.errors.copy()

        def require(ok, reason):
            if not ok:
                failed.append(reason)

        require(self.min_margin >= .005, 'support_below_5mm')
        require(max(self.worst_unloaded) <= .05 and all(math.isfinite(f) for f in self.min_load), 'lost_support')
        require(np.all(self.peak <= self.limits+1e-8), 'torque_budget')
        require(np.max(sat) <= .10 and np.max(self.max_streak) <= .5, 'saturation')
        position = math.dist((x, y), p.start[:2])
        angle = abs(math.degrees(wrap(p.yaw_goal-yaw)))
        tilt = max(self.max_roll, self.max_pitch)
        metrics = {}
        if name not in AXES:
            require(rest >= 1., 'not_settled_1s')
        if self.trim_touch and not self.sill:
            failed.append('decoration_ground_envelope')
        if name in ('idle', 'slope'):
            require(self.max_drift <= .005 and tilt <= 3, 'static_drift_or_tilt')
        elif name in AXES:
            require(x > .002, 'wheel_polarity')
            if name == 'both':
                require(abs(total_yaw) < .015, 'straight_polarity')
            else:
                require(total_yaw*(1 if name == 'right_only' else -1) > .01, 'yaw_polarity')
        elif name in ('forward', 'reverse', 'threshold'):
            position = abs(x-(-.5 if name == 'reverse' else .5))
            require(position <= .010 and self.max_cross <= .02 and angle <= 5, 'line_tracking')
        elif name in ('left', 'right', 'spin'):
            angle = abs(math.degrees(p.yaw_goal-total_yaw))
            require(angle <= 5 and self.max_drift <= .03, 'turn_tracking')
        elif name in ('goto', 'demo'):
            position = math.dist(self.goal, (x, y))
            require(position <= .03 and angle <= 10 and p.index == len(p.route), 'waypoint_timeout')
        elif name == 'brake':
            position = None
            delay = self.stop_at-p.trigger if self.stop_at is not None and p.trigger is not None else None
            require(delay is not None and 0 <= delay <= 1., 'braking_timeout')
            require(p.trigger_speed is not None and abs(p.trigger_speed-.1) <= .005, 'approach_speed')
            require(self.min_gap >= .05, 'clearance_below_50mm')
            metrics.update(trigger_s=p.trigger, trigger_gap_m=p.trigger_gap, approach_m_s=p.trigger_speed, stop_time_s=delay,
                           stopping_m=p.trigger_gap-self.min_gap if p.trigger is not None else None)
        if name in WAVES:
            rms = math.degrees(math.sqrt(max(self.arm_err)/max(1, self.arm_samples)))
            end_error = math.degrees(np.max(np.abs(d.qpos[9:11])))
            metrics.update(arm_rms_deg=rms, arm_end_deg=end_error, arm_peak_deg=math.degrees(self.arm_peak),
                           arm_peak_rad_s=self.max_arm_speed, wave_s=self.arm_samples*self.cfg.dt)
            require(metrics['wave_s'] >= 9.99 and rms <= 5 and end_error <= 3, 'arm_tracking')
            require(.15 < self.arm_peak <= math.radians(A2['shoulder_degrees'][1]), 'arm_range')
            require(self.max_arm_speed <= .5, 'arm_speed')
            if name != 'demo':
                require(self.max_drift <= .01 and tilt <= 5, 'arm_disturbance')
        return dict(task=asdict(self.task), config=asdict(self.cfg), synthetic_parameters=True,
                    passed=not failed, failures=failed, seconds=d.time, steps=self.iteration,
                    start=p.start, waypoints=p.route, end_xy_m=[x, y], yaw_deg=math.degrees(total_yaw),
                    position_error_m=position, heading_error_deg=angle, rest_s=rest, max_drift_m=self.max_drift,
                    cross_track_m=self.max_cross, max_roll_deg=self.max_roll, max_pitch_deg=self.max_pitch,
                    min_support_m=self.min_margin, min_gap_m=self.min_gap if math.isfinite(self.min_gap) else None,
                    trim_touch=self.trim_touch, min_sill_gap_m=self.sill_gap if math.isfinite(self.sill_gap) else None,
                    min_normal_N=[f if math.isfinite(f) else None for f in self.min_load],
                    last_normal_N=self.normal, touchdowns=self.touchdowns, unloaded_s=self.worst_unloaded,
                    max_penetration_m=self.max_depth,
                    contacts_outside_allowlist=sorted(self.unexpected), peak_m_s=self.max_speed,
                    velocity_rmse_m_s=math.sqrt(self.sq_err/self.iteration), peak_wheel_slip_m_s=self.max_slip,
                    integrated_worst_slip_m=self.slip_dist, peak_lateral_m_s=self.max_lateral,
                    peak_Nm=self.peak.tolist(), saturation_fraction=sat.tolist(),
                    saturation_streak_s=self.max_streak.tolist(), **metrics)

    def run(self, record=None):
        if record:
            record(self.state())
        while not self.done:
            self.advance()
            if record:
                record(self.state())
        return self.result()
