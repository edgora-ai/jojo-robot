"""Build A3 MJCF: 5-point anti-tip Ø50 mm drive chassis + 3-DOF interactive arms with active soft grippers."""
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
ASSETS = HERE/'assets'
A3 = json.loads((ASSETS/'manifest.json').read_text())
R = A3['wheel_radius']
TRACK = 2*A3['origins']['left_wheel'][1]
TRAIL = -A3['follower'][0]
GUARD = math.ceil(1000*A3['skirt_radius'])/1000
SIDES = (('left', 1), ('right', -1))
CONTROL_DT = .020
MAX_SPEED, MAX_YAW, MAX_ACCEL = .10, .50, .20
WHEEL_KV = .025
HOLD_KP, HOLD_KI, HOLD_MAX_BIAS = 6.0, 2.0, 3.0
# XL330-M288-T shoulder pitch/yaw (stall 0.52 N*m -> conservative 0.20 N*m limit) + gentle soft-jaw gripper (0.08 N*m).
ARM_KP, ARM_KV, ARM_LIMIT = 1.6, .08, .20
GRIP_KP, GRIP_KV, GRIP_LIMIT = 1.4, .04, .08
# Pololu #5195 (298:1 HPCB 6V, same 10x12x32 mm envelope): max-eff continuous ~0.80 kg*cm = 0.080 N*m.
NOMINAL_TORQUE = .080
NOMINAL_MASS = 1.85


@dataclass(frozen=True)
class Config:
    dt: float = .002
    mass: float = NOMINAL_MASS
    track: float = TRACK
    trail: float = TRAIL
    friction: float = .6
    follower_mu: float = 0.
    guard_mu: float = .02
    torque: float = NOMINAL_TORQUE
    com_x: float | None = None
    com_y: float | None = None
    com_z: float | None = None
    arms: bool = False
    hold: bool = True
    payload_kg: float = .050

    def __post_init__(self):
        if self.dt not in (.001, .002):
            raise ValueError('Use a 1 ms or 2 ms physics step')
        for name, value in vars(self).items():
            if isinstance(value, (int, float)) and not isinstance(value, bool) and not math.isfinite(value):
                raise ValueError(name)
        if min(self.mass, self.track, self.trail, self.friction, self.torque) <= 0 or min(self.follower_mu, self.guard_mu, self.payload_kg) < 0:
            raise ValueError('Invalid mass, geometry, friction, torque or payload')


@dataclass(frozen=True)
class Box:
    name: str
    x: float
    y: float
    half_x: float
    half_y: float
    height: float

    def gap(self, x, y):
        return math.hypot(max(0., abs(x-self.x)-self.half_x), max(0., abs(y-self.y)-self.half_y)) - GUARD


ROOM = (Box('east', 1.02, 0, .02, 1., .16), Box('west', -1.02, 0, .02, 1., .16),
        Box('north', 0, 1.02, 1.04, .02, .16), Box('south', 0, -1.02, 1.04, .02, .16))
BLOCK = Box('block', .70, 0, .05, .30, .25)
CABINET = Box('cabinet', 0, -.12, .14, .23, .31)


def verify_assets():
    for item in A3['meshes']:
        path = ASSETS/item['file']
        if hashlib.sha256(path.read_bytes()).hexdigest() != item['sha256']:
            raise ValueError(f'Visual mesh changed: {path}')
        if 'texture' in item:
            tex = item['texture']
            if hashlib.sha256((ASSETS/tex).read_bytes()).hexdigest() != A3['source_sha256'][tex]:
                raise ValueError(f'Screen image changed: {tex}')


# Equivalent fixed boxes: g, centre and full side lengths in mm in the A3 axle frame (DRIVE_Y=-36 mm).
# tail_ballast is a solid C360 brass bar (54.5 x 26 x 18.5 mm, CAD vol ~26,151 mm^3 * 8.49 g/cm^3 = 222 g).
FIXED = (
    ('shell_hatch', 210, (-36, 0, 179), (170, 170, 216)),
    ('frame_mounts', 150, (-45, 0, 121), (119, 116, 144)),
    ('battery', 230, (-46, 0, 110), (50, 90, 30)),
    ('power_compute_bus', 175, (-41, 0, 167), (55, 93, 80)),
    ('servos', 40, (-14, 0, 178), (26, 146, 34)),
    ('face_displays_beak', 60, (35, 0, 225), (39, 110, 86)),
    ('speaker', 60, (21, 0, 142), (18, 40, 40)),
    ('camera_bow_plume', 30, (-24, 0, 315), (62, 96, 51)),
    ('costume', 45, (-36, 0, 111), (260, 260, 70)),
    ('boots_gears_trim', 245, (-12, 0, 48), (110, 128, 76)),
    ('rear_carrier', 55, (-100, 0, 25), (33, 33, 46)),
    ('tail_ballast', 220, (-75, 0, 39.25), (26, 54.5, 18.5)),
    ('wires_misc', 80, (-59, 0, 164), (65, 102, 120)),
)


def inertia(cfg):
    parts = []

    def add(name, link, g, xyz, per_kg):
        parts.append(dict(name=name, link=link, kg=g*.001*cfg.mass/NOMINAL_MASS,
                          center_m=np.array(xyz, float), inertia_per_kg=per_kg))

    def box(name, link, g, xyz, size):
        square = (np.array(size)*.001)**2
        add(name, link, g, xyz, (sum(square)-square)/12)

    for name, g, center, size in FIXED:
        box(name, 'chassis', g, np.array(center)*.001, size)
    for side, sign in SIDES:
        wheel = side+'_wheel'
        transverse = (3*R**2 + A3['wheel_width']**2)/12
        add(wheel, wheel, 50, (0, sign*cfg.track/2, R), (transverse, R**2/2, transverse))
        # 3-DOF articulated arm mass budget: 25 g pitch clevis + 36 g yaw/forearm/micro-servo + 2x7 g fingers = 75 g/side
        p_o = np.array(A3['origins'][side+'_arm_pitch'])
        y_o = np.array(A3['origins'][side+'_arm_yaw'])
        ga_o = np.array(A3['origins'][side+'_grip_a'])
        gb_o = np.array(A3['origins'][side+'_grip_b'])
        box(side+'_arm_pitch', side+'_arm_pitch' if cfg.arms else 'chassis', 25, 0.5*(p_o+y_o), (18, 18, 22))
        box(side+'_arm_yaw', side+'_arm_yaw' if cfg.arms else 'chassis', 36,
            0.5*(y_o + 0.5*(ga_o+gb_o)), (52, 24, 24))
        for suf, go in (('a', ga_o), ('b', gb_o)):
            link = f'{side}_grip_{suf}'
            pad = A3['soft_pads'][link]
            box(link, link if cfg.arms else 'chassis', 7, go + np.array(pad['pos']), (24, 10, 12))
    mass = sum(p['kg'] for p in parts)
    if not math.isclose(mass, cfg.mass):
        raise ValueError(f'Component budget sums to {mass}, expected {cfg.mass}')
    center = sum(p['center_m']*p['kg'] for p in parts)/mass
    requested = (cfg.com_x, cfg.com_y, cfg.com_z)
    delta = [0 if x is None else x-c for x, c in zip(requested, center)]
    shift = np.array(delta)*mass / sum(p['kg'] for p in parts[:len(FIXED)])
    for p in parts[:len(FIXED)]:
        p['center_m'] += shift
    bodies = {}
    for link in dict.fromkeys(p['link'] for p in parts):
        group = [p for p in parts if p['link'] == link]
        kg = sum(p['kg'] for p in group)
        com = sum(p['center_m']*p['kg'] for p in group)/kg
        tensor = np.zeros((3, 3))
        for p in group:
            offset = p['center_m'] - com
            tensor += p['kg']*(np.diag(p['inertia_per_kg']) + np.eye(3)*(offset@offset) - np.outer(offset, offset))
            p['inertia_kg_m2'] = (np.asarray(p.pop('inertia_per_kg'))*p['kg']).tolist()
            p['center_m'] = p['center_m'].tolist()
        moments = np.linalg.eigvalsh(tensor)
        if moments[0] <= 0 or moments[-1] > sum(moments[:2]):
            raise ValueError(f'Invalid principal moments for {link}')
        origin = com if link.endswith('_wheel') else np.array(A3['origins'][link])
        bodies[link] = dict(kg=kg, pos=(com-origin).tolist(), origin=origin.tolist(),
                            tensor=tensor.tolist(), principal=moments.tolist())
    return dict(synthetic_parameters=True, kg=mass, com_m=(center+delta).tolist(),
                fixed_shift_m=shift.tolist(), parts=parts, bodies=bodies)


def fmt(value):
    if isinstance(value, (list, tuple, np.ndarray)):
        return ' '.join(map(fmt, value))
    if isinstance(value, (float, np.floating)):
        return f'{value:.12g}'
    return str(value)


def node(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k: fmt(v) for k, v in attrs.items()})


def visuals(root, links, relative):
    assets = root.find('asset')
    for item in A3['meshes']:
        name = Path(item['file']).stem
        path = Path('assets') if relative else ASSETS
        node(assets, 'mesh', name=name, file=path/item['file'], inertia='shell')
        attrs = dict(rgba=item['rgba'], specular=.22, shininess=.35)
        if 'texture' in item:
            node(assets, 'texture', name=name, type='2d', file=path/item['texture'])
            attrs.update(texture=name, emission=.24, specular=.04)
        node(assets, 'material', name=name, **attrs)
        link = item['link']
        if link in links:
            parent, pos = links[link], (0, 0, 0)
        else:
            parent, pos = links['chassis'], A3['origins'][link]
        node(parent, 'geom', name='view_'+name, type='mesh', mesh=name, material=name, pos=pos,
             group=2, contype=0, conaffinity=0, mass=0)


def build(cfg=Config(), obstacles=(), *, visual=False, relative=False, goal=None, grasp_cube=None):
    budget = inertia(cfg)
    root = ET.Element('mujoco', model='JoJo A3 · 3-DOF arms + 5-point anti-tip chassis')
    node(root, 'compiler', angle='radian', inertiafromgeom='false', autolimits='true')
    node(root, 'option', timestep=cfg.dt, gravity=(0, 0, -9.81), integrator='implicitfast',
         solver='Newton', cone='elliptic', impratio=8, tolerance=1e-10)
    node(root, 'statistic', center=(0, 0, .16), extent=.85)
    view = node(root, 'visual')
    node(view, 'global', azimuth=154, elevation=-17, offwidth=1280, offheight=800, fovy=38)
    node(view, 'headlight', ambient=(.48, .48, .50), diffuse=(.35, .35, .35), specular=(.15, .15, .15))
    node(view, 'map', znear=.004, zfar=12, shadowscale=.65)
    node(view, 'quality', shadowsize=2048, offsamples=4)
    asset = node(root, 'asset')
    node(asset, 'texture', type='skybox', builtin='gradient', width=128, height=768,
         rgb1=(.41, .58, .76), rgb2=(.84, .90, .96))
    node(asset, 'texture', type='2d', name='grid', builtin='checker', width=512, height=512,
         rgb1=(.80, .844, .90), rgb2=(.745, .791, .85))
    node(asset, 'material', name='floor', texture='grid', texrepeat=(5, 5), texuniform='true', reflectance=.04)
    world = node(root, 'worldbody')
    node(world, 'light', pos=(.5, -.6, 1.7), dir=(-.3, .35, -1), diffuse=(.46, .44, .42),
         specular=(.25, .25, .25), directional='true')
    node(world, 'geom', type='plane', name='floor', size=(0, 0, .1), material='floor')
    for b in obstacles:
        node(world, 'geom', name=b.name, type='box', size=(b.half_x, b.half_y, b.height/2),
             pos=(b.x, b.y, b.height/2), rgba=(.22, .37, .48, 1) if b in ROOM else (.83, .40, .23, 1))
    if goal is not None:
        node(world, 'site', type='cylinder', pos=(*goal, .0003), size=(.067, .0003), rgba=(.04, .63, .55, .9))
    contact, drive, sensors = node(root, 'contact'), node(root, 'actuator'), node(root, 'sensor')
    links = {}

    def body(parent, name, parent_origin=np.zeros(3)):
        b = budget['bodies'][name]
        rel = np.array(b['origin']) - np.array(parent_origin)
        link = links[name] = node(parent, 'body', name=name, pos=rel)
        xx, yy, zz = np.diag(b['tensor'])
        xy, xz, yz = np.array(b['tensor'])[np.triu_indices(3, 1)]
        node(link, 'inertial', pos=b['pos'], mass=b['kg'], fullinertia=(xx, yy, zz, xy, xz, yz))
        return link

    def solid(parent, name, kind, size, **attrs):
        attrs.setdefault('rgba', (.14, .59, .81, .68))
        node(parent, 'geom', name=name, type=kind, size=size, group=3, **attrs)

    def ground(name, mu, solref=(.006, 1)):
        for surface in ['floor']+[b.name for b in obstacles if b.name == 'sill']:
            node(contact, 'pair', geom1=surface, geom2=name, condim=3,
                 friction=(mu, mu, .0001, .0001, .0001), solref=solref, solimp=(.96, .99, .001))

    base = body(world, 'chassis')
    node(base, 'freejoint', name='root')
    solid(base, 'shell', 'ellipsoid', (.088, .088, .123), pos=(-.036, 0, .177))
    solid(base, 'beak', 'ellipsoid', (.024, .032, .018), pos=(.062, 0, .19))
    solid(base, 'ballast', 'box', (.013, .0273, .0093), pos=(-.075, 0, .03925))
    solid(base, 'follower', 'sphere', A3['follower'][2], pos=(-cfg.trail, 0, A3['follower'][2]))
    ground('follower', cfg.follower_mu)
    for gname, ginfo in A3['front_guards'].items():
        solid(base, gname, 'sphere', ginfo['radius'], pos=ginfo['center'], rgba=(.86, .32, .42, .85))
        # Urethane-damped anti-tip bumper contact avoids rigid drive-wheel rebound when catching 4-5 N pushes.
        ground(gname, cfg.guard_mu, solref=(.018, 1))
    node(base, 'camera', name='bow', pos=A3['camera'], xyaxes=(0, -1, 0, 0, 0, 1), fovy=A3['fovy'])
    node(base, 'site', name='imu', pos=(-.036, 0, .095), size=.002, group=4)
    for name in ('gyro', 'accelerometer'):
        node(sensors, name, name=name, site='imu')
    for side, sign in SIDES:
        solid(base, side+'_boot', 'box', (.048, .017, .016), pos=(.001, sign*.034, .042))
        node(base, 'site', name=side+'_toe', pos=(.052, sign*.034, .048), zaxis=(1, 0, 0), size=.002, group=4)
        node(sensors, 'rangefinder', name=side+'_range', site=side+'_toe', cutoff=2)
        name = side+'_wheel'
        wheel = body(base, name)
        node(wheel, 'joint', name=name, type='hinge', axis=A3['axes'][name], damping=.00004, armature=.000040)
        solid(wheel, name, 'cylinder', (R, A3['wheel_width']/2), zaxis=(0, 1, 0))
        ground(name, cfg.friction)
        node(drive, 'velocity', name=name, joint=name, kv=WHEEL_KV, forcerange=(-cfg.torque, cfg.torque),
             ctrlrange=(-(MAX_SPEED + MAX_YAW*cfg.track/2)/R, (MAX_SPEED + MAX_YAW*cfg.track/2)/R))
        node(sensors, 'jointpos', name=side+'_encoder', joint=name)
        node(sensors, 'jointvel', name=side+'_rad_s', joint=name)

    # Hierarchical 3-DOF interactive arms (Pitch -> Yaw -> GripA + GripB with real soft friction pads)
    p_lim = np.radians(A3['pitch_degrees'])
    y_lim = np.radians(A3['yaw_degrees'])
    g_lim = np.radians(A3['grip_degrees'])
    for side, sign in SIDES:
        p_o = np.array(A3['origins'][side+'_arm_pitch'])
        y_o = np.array(A3['origins'][side+'_arm_yaw'])
        ga_o = np.array(A3['origins'][side+'_grip_a'])
        gb_o = np.array(A3['origins'][side+'_grip_b'])
        palm_o = 0.5*(ga_o + gb_o)
        if cfg.arms:
            b_pitch = body(base, side+'_arm_pitch')
            node(b_pitch, 'joint', name=side+'_arm_pitch', type='hinge', axis=A3['axes'][side+'_arm_pitch'],
                 range=p_lim, damping=.004, armature=.00008)
            node(drive, 'position', name=side+'_arm_pitch', joint=side+'_arm_pitch', kp=ARM_KP, kv=ARM_KV,
                 forcerange=(-ARM_LIMIT, ARM_LIMIT), ctrlrange=p_lim)

            b_yaw = body(b_pitch, side+'_arm_yaw', p_o)
            node(b_yaw, 'joint', name=side+'_arm_yaw', type='hinge', axis=A3['axes'][side+'_arm_yaw'],
                 range=y_lim, damping=.004, armature=.00008)
            node(drive, 'position', name=side+'_arm_yaw', joint=side+'_arm_yaw', kp=ARM_KP, kv=ARM_KV,
                 forcerange=(-ARM_LIMIT, ARM_LIMIT), ctrlrange=y_lim)
            # End forearm collision capsule at wrist (18 mm behind finger pins) so it clears grasped objects.
            fore = palm_o - y_o
            wrist_rel = fore * max(.2, 1. - .018/np.linalg.norm(fore))
            solid(b_yaw, side+'_forearm', 'capsule', .0075, fromto=(0, 0, 0, *wrist_rel))
            node(contact, 'pair', geom1='shell', geom2=side+'_forearm')

            for suf, go in (('a', ga_o), ('b', gb_o)):
                glink = f'{side}_grip_{suf}'
                b_fin = body(b_yaw, glink, y_o)
                node(b_fin, 'joint', name=glink, type='hinge', axis=A3['axes'][glink],
                     range=g_lim, damping=.002, armature=.00004)
                node(drive, 'position', name=glink, joint=glink, kp=GRIP_KP, kv=GRIP_KV,
                     forcerange=(-GRIP_LIMIT, GRIP_LIMIT), ctrlrange=g_lim)
                pad = A3['soft_pads'][glink]
                # Slightly thickened inner friction pad (+1 mm thickness) for stable rigid-body contact solve
                sz = [pad['size'][0], pad['size'][1], max(pad['size'][2], .003)]
                solid(b_fin, glink+'_pad', 'box', sz, pos=pad['pos'], xyaxes=pad['xyaxes'], rgba=(.22, .85, .65, .85))
        else:
            solid(base, side+'_forearm', 'capsule', .008, fromto=(*y_o, *palm_o))

    # Optional real free-body gift cube (19 mm) + slender pedestal for mobile frictional grasp & carry!
    if grasp_cube is not None:
        cx, cy, cz = grasp_cube
        half = .0095
        stand_h = max(.01, cz - half)
        node(world, 'geom', name='stand', type='box', pos=(cx, cy, stand_h/2), size=(.011, .0085, stand_h/2),
             rgba=(.38, .47, .56, 1))
        cube = node(world, 'body', name='cube', pos=(cx, cy, cz))
        node(cube, 'freejoint', name='cube_jnt')
        c_mass = cfg.payload_kg
        c_i = c_mass * (2*half)**2 / 6.
        node(cube, 'inertial', pos=(0, 0, 0), mass=c_mass, diaginertia=(c_i, c_i, c_i))
        node(cube, 'geom', name='cube', type='box', size=(half, half, half), rgba=(.95, .36, .48, 1))
        node(contact, 'pair', geom1='stand', geom2='cube', condim=3,
             friction=(.5, .5, .0001, .0001, .0001), solref=(.005, 1), solimp=(.96, .99, .001))
        node(contact, 'pair', geom1='floor', geom2='cube', condim=3,
             friction=(.5, .5, .0001, .0001, .0001), solref=(.005, 1), solimp=(.96, .99, .001))
        if cfg.arms:
            for side, _ in SIDES:
                for suf in ('a', 'b'):
                    node(contact, 'pair', geom1=f'{side}_grip_{suf}_pad', geom2='cube', condim=4,
                         friction=(1.15, 1.15, .01, .005, .005), solref=(.005, 1), solimp=(.97, .99, .001))

    if visual:
        if cfg.track != TRACK or cfg.trail != TRAIL:
            raise ValueError('Alternative wheel layouts are physics probes, not A3 artwork')
        visuals(root, links, relative)
    ET.indent(root)
    return ET.tostring(root, encoding='unicode')+'\n', budget


def compile_model(cfg=Config(), obstacles=(), **options):
    xml, budget = build(cfg, obstacles, **options)
    model = mj.MjModel.from_xml_string(xml)
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    expected_mass = budget['kg'] + (cfg.payload_kg if options.get('grasp_cube') is not None else 0.)
    np.testing.assert_allclose(model.body_mass.sum(), expected_mass, atol=1e-10)
    np.testing.assert_allclose(data.subtree_com[1], budget['com_m'], atol=1e-9)
    return model, budget
