"""Deterministic state-feedback experiments with active encoder hold, 2-DOF arms & real soft-jaw grasp (A3)."""
from dataclasses import dataclass
import math
import random

from .model import (BLOCK, CABINET, CONTROL_DT, GUARD, HOLD_KI, HOLD_KP, HOLD_MAX_BIAS,
                    MAX_ACCEL, MAX_SPEED, MAX_YAW, R, ROOM, Box)


DURATION = {'idle': 10, 'left_only': 1.2, 'right_only': 1.2, 'both': 1.2,
            'forward': 10, 'reverse': 10, 'left': 8, 'right': 8, 'spin': 21,
            'goto': 20, 'brake': 8, 'wave': 12, 'duet': 12, 'grasp': 10,
            'push': 4, 'demo': 54, 'manual': 600, 'slope': 10, 'threshold': 10}
WAVES = ('wave', 'duet', 'demo', 'grasp')
AXES = ('left_only', 'right_only', 'both')
HOLD_STAGES = ('settle', 'idle', 'slope', 'push', 'hold', 'stop', 'wave',
               'open_reach', 'close', 'lift', 'present')
WAVE_TIME = 10.
# Grasp joint targets (rad) for right 3-DOF arm: pitch down to chest height, sweep inward, open/close soft pads.
GRASP_PITCH_REACH = -0.42
GRASP_PITCH_LIFT = 0.25
GRASP_YAW_REACH = 0.62
GRASP_OPEN = 0.52
GRASP_CLOSE = -0.24


def clamp(x, bound):
    return min(bound, max(-bound, x))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def heading(qpos):
    w, x, y, z = qpos[3:7]
    return math.atan2(2*(w*z+x*y), 1-2*(z*z+y*y))


def wheels(v, w, track):
    return (v-w*track/2)/R, (v+w*track/2)/R


def turn_rate(error):
    return math.copysign(min(MAX_YAW, 4*abs(error), math.sqrt(1.6*abs(error))), error)


def approach(remaining):
    d = max(remaining, 0.)
    return min(MAX_SPEED, math.sqrt(1.6*MAX_ACCEL*d), 5*d)


@dataclass(frozen=True)
class Task:
    name: str
    seed: int = 0
    delay_ms: int = 0
    push_n: float = 4.
    slope_deg: float = 7.
    threshold_mm: float = 3.

    def __post_init__(self):
        if self.name not in DURATION:
            raise ValueError(self.name)
        if not 0 <= self.delay_ms <= 1000 or (self.name != 'brake' and self.delay_ms):
            raise ValueError('Delay applies only to brake (0–1000 ms)')
        if not 0 <= self.push_n <= 10:
            raise ValueError('Use a push between 0 and 10 N')
        if not -15 <= self.slope_deg <= 15 or not 0 < self.threshold_mm <= 15:
            raise ValueError('Slope ±15 degrees; threshold (0, 15] mm')

    @property
    def obstacles(self):
        if self.name == 'brake':
            return (BLOCK,)
        if self.name in ('demo', 'manual'):
            return ROOM+(CABINET,)
        if self.name == 'threshold':
            return (Box('sill', .30, 0., .02, .5, self.threshold_mm*.001),)
        return ROOM if self.name == 'goto' else ()

    def route(self):
        if self.name == 'goto':
            rng = random.Random(self.seed)
            yaw, bearing = rng.uniform(-math.pi, math.pi), rng.uniform(-math.pi, math.pi)
            radius = rng.uniform(.3, .8)
            return (0., 0., yaw), [(radius*math.cos(bearing), radius*math.sin(bearing))]
        if self.name == 'manual':
            return (-.64, -.26, 0.), []
        if self.name == 'demo':
            margin = GUARD+.085
            x, y = CABINET.half_x+margin, CABINET.y+CABINET.half_y+margin
            return (-.64, -.26, 0.), [(-x, y), (x, y), (.64, -.26)]
        if self.name == 'grasp':
            return (-.055, 0., 0.), []
        return (0., 0., 0.), []


class Controller:
    def __init__(self, task):
        self.task = task
        self.start, self.route = task.route()
        self.index = 0
        self.angle = self.old_yaw = self.start[2]
        self.v = self.w = 0.
        self.manual = (0., 0.)
        self.trigger = self.trigger_gap = self.trigger_speed = None
        self.wave_start = .5 if task.name in ('wave', 'duet') else None
        self.stage = 'settle'
        self.hold_latched = False
        self.hold_target = [0., 0.]
        self.hold_integ = [0., 0.]
        self.arm_cmd = [0.]*8  # [l_pitch, l_yaw, l_ga, l_gb, r_pitch, r_yaw, r_ga, r_gb]
        self.yaw_goal = {'left': math.pi/2, 'right': -math.pi/2, 'spin': math.tau}.get(task.name, 0.)
        if self.route:
            x, y = self.route[-2] if len(self.route) > 1 else self.start[:2]
            self.yaw_goal = math.atan2(self.route[-1][1]-y, self.route[-1][0]-x)

    def navigate(self, t, x, y, yaw):
        if self.index == len(self.route):
            self.stage = 'hold'
            return 0., turn_rate(wrap(self.yaw_goal-yaw))
        target_x, target_y = self.route[self.index]
        distance = math.hypot(target_x-x, target_y-y)
        if distance < .003:
            self.index += 1
            if self.task.name == 'demo' and self.index == len(self.route):
                self.wave_start = t+.6
            return 0., 0.
        error = wrap(math.atan2(target_y-y, target_x-x)-yaw)
        self.stage = 'approach' if abs(error) < .045 else 'align'
        return (approach(distance) if self.stage == 'approach' else 0.), turn_rate(error)

    def command(self, t, data, cfg):
        name = self.task.name
        x, y = data.qpos[:2]
        yaw = heading(data.qpos)
        self.angle += wrap(yaw-self.old_yaw)
        self.old_yaw = yaw
        v = w = 0.
        arm_target = [0.]*8
        if t >= .30:
            self.stage = 'hold' if name in ('wave', 'duet') else name
            if name in AXES and t < .80:
                l = 0 if name == 'right_only' else .025
                r = 0 if name == 'left_only' else .025
                v, w = (r+l)/2, (r-l)/cfg.track
            elif name == 'manual':
                v, w = clamp(self.manual[0], MAX_SPEED), clamp(self.manual[1], MAX_YAW)
                ahead = x+v*.5*math.cos(yaw), y+v*.5*math.sin(yaw)
                if any(b.gap(*ahead) < min(.06, b.gap(x, y)) for b in self.task.obstacles):
                    self.stage, v = 'map_stop', 0.
            elif name in ('forward', 'reverse', 'threshold'):
                sign = -1 if name == 'reverse' else 1
                v, w = sign*approach(.5-sign*x), turn_rate(-yaw)
            elif name in ('left', 'right', 'spin'):
                w = turn_rate(self.yaw_goal-self.angle)
            elif name in ('goto', 'demo'):
                v, w = self.navigate(t, x, y, yaw)
            elif name == 'brake':
                gap = BLOCK.gap(x, y)
                if self.trigger is None and gap <= .120:
                    self.trigger, self.trigger_gap = t, gap
                    self.trigger_speed = math.hypot(*data.qvel[:2])
                v = MAX_SPEED if self.trigger is None else 0.
                self.stage = 'approach' if v else 'stop'
            elif name == 'grasp':
                # Mobile-manipulation sequence: aim open fingers -> roll forward 55 mm onto cube -> close -> lift -> carry!
                if t < 1.3:
                    self.stage = 'open_reach'
                    arm_target = [0.15, 0.10, 0., 0., GRASP_PITCH_REACH, GRASP_YAW_REACH, GRASP_OPEN, GRASP_OPEN]
                elif t < 2.6:
                    self.stage = 'approach'
                    v = approach(0.002 - x)
                    w = turn_rate(-yaw)
                    arm_target = [0.15, 0.10, 0., 0., GRASP_PITCH_REACH, GRASP_YAW_REACH, GRASP_OPEN, GRASP_OPEN]
                elif t < 3.6:
                    self.stage = 'close'
                    arm_target = [0.15, 0.10, 0., 0., GRASP_PITCH_REACH, GRASP_YAW_REACH, GRASP_CLOSE, GRASP_CLOSE]
                elif t < 5.0:
                    self.stage = 'lift'
                    arm_target = [0.30, 0.25, 0.25, 0.25, GRASP_PITCH_LIFT, GRASP_YAW_REACH, GRASP_CLOSE, GRASP_CLOSE]
                elif t < 8.0:
                    self.stage = 'carry'
                    rem = max(0., 0.18 + x)
                    v = -approach(rem)
                    w = turn_rate(0.32 - yaw) if x < -0.12 else turn_rate(-yaw)
                    arm_target = [0.30, 0.25, 0.25, 0.25, GRASP_PITCH_LIFT, GRASP_YAW_REACH, GRASP_CLOSE, GRASP_CLOSE]
                else:
                    self.stage = 'present'
                    arm_target = [0.30, 0.25, 0.25, 0.25, GRASP_PITCH_LIFT, GRASP_YAW_REACH, GRASP_CLOSE, GRASP_CLOSE]
        self.v += clamp(v-self.v, MAX_ACCEL*CONTROL_DT)
        self.w += clamp(w-self.w, 1.*CONTROL_DT)
        if name in ('left_only', 'right_only'):
            self.v = abs(self.w)*cfg.track/2
        w_l, w_r = wheels(self.v, self.w, cfg.track)
        if cfg.hold and self.stage in HOLD_STAGES and abs(w_l) < 1e-9 and abs(w_r) < 1e-9:
            enc = [float(data.sensor('left_encoder').data[0]), float(data.sensor('right_encoder').data[0])]
            vel = [float(data.sensor('left_rad_s').data[0]), float(data.sensor('right_rad_s').data[0])]
            if not self.hold_latched and (t < .05 or (abs(vel[0]) < .35 and abs(vel[1]) < .35)):
                self.hold_latched = True
                self.hold_target = enc
                self.hold_integ = [0., 0.]
            if self.hold_latched:
                out = []
                for i in range(2):
                    err = self.hold_target[i] - enc[i]
                    self.hold_integ[i] = clamp(self.hold_integ[i] + err*CONTROL_DT, 1.)
                    out.append(clamp(HOLD_KP*err + HOLD_KI*self.hold_integ[i], HOLD_MAX_BIAS))
                w_l, w_r = out
        else:
            self.hold_latched = False
            self.hold_integ = [0., 0.]
        ctrl = (w_l, w_r)
        if cfg.arms:
            if name != 'grasp' and self.wave_start is not None and self.wave_start <= t < self.wave_start+WAVE_TIME:
                self.stage = 'wave'
                tau = (t - self.wave_start) / WAVE_TIME
                p_wave = 0.48 * math.sin(3*math.tau*tau) + 0.16 * math.sin(math.pi*tau)
                y_wave = 0.35 * (0.5 - 0.5*math.cos(2*math.tau*tau))
                g_wave = 0.30 * (0.5 - 0.5*math.cos(3*math.tau*tau))
                if name == 'wave':
                    arm_target = [p_wave, y_wave, g_wave, g_wave, 0., 0., 0., 0.]
                else:
                    arm_target = [p_wave, y_wave, g_wave, g_wave, -p_wave*0.85+0.15, y_wave, g_wave, g_wave]
            # Smooth rate limit on arm targets (<= 1.4 rad/s for pitch/yaw, <= 1.8 rad/s for soft fingers)
            for i in range(8):
                rate = 1.8 if (i % 4) >= 2 else 1.4
                self.arm_cmd[i] += clamp(arm_target[i] - self.arm_cmd[i], rate*CONTROL_DT)
            ctrl += tuple(self.arm_cmd)
        return ctrl
