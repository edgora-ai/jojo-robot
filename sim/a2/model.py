"""Build A2 MJCF from the measured axle frame and CAD-grounded synthetic mass budgets."""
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
A2 = json.loads((ASSETS/'manifest.json').read_text())
R = A2['wheel_radius']
TRACK = 2*A2['origins']['left_wheel'][1]
TRAIL = -A2['follower'][0]
GUARD = math.ceil(1000*A2['skirt_radius'])/1000
SIDES = (('left', 1), ('right', -1))
CONTROL_DT = .020
MAX_SPEED, MAX_YAW, MAX_ACCEL = .10, .50, .20
WHEEL_KV = .018
HOLD_KP, HOLD_KI, HOLD_MAX_BIAS = 6.0, 2.0, 3.0
ARM_KP, ARM_KV, ARM_LIMIT = .5, .016, .10
# Pololu #5193 max-efficiency continuous point: 0.41 kg*cm = 0.0402 N*m @ 0.39 A.
NOMINAL_TORQUE = .040
NOMINAL_MASS = 1.65


@dataclass(frozen=True)
class Config:
    dt: float = .002
    mass: float = NOMINAL_MASS
    track: float = TRACK
    trail: float = TRAIL
    friction: float = .6
    follower_mu: float = 0.
    torque: float = NOMINAL_TORQUE
    com_x: float | None = None
    com_y: float | None = None
    com_z: float | None = None
    arms: bool = False
    hold: bool = True

    def __post_init__(self):
        if self.dt not in (.001, .002):
            raise ValueError('Use a 1 ms or 2 ms physics step')
        for name, value in vars(self).items():
            if isinstance(value, (int, float)) and not isinstance(value, bool) and not math.isfinite(value):
                raise ValueError(name)
        if min(self.mass, self.track, self.trail, self.friction, self.torque) <= 0 or self.follower_mu < 0:
            raise ValueError('Invalid mass, wheel geometry, friction or torque')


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
    for item in A2['meshes']:
        path = ASSETS/item['file']
        if hashlib.sha256(path.read_bytes()).hexdigest() != item['sha256']:
            raise ValueError(f'Visual mesh changed: {path}')
        if 'texture' in item:
            tex = item['texture']
            if hashlib.sha256((ASSETS/tex).read_bytes()).hexdigest() != A2['source_sha256'][tex]:
                raise ValueError(f'Screen image changed: {tex}')


# Equivalent fixed boxes: g, centre and full side lengths in mm in the A2 axle frame (DRIVE_Y=-36 mm).
# tail_ballast is a solid C360 brass bar (46.15 x 24 x 16 mm, ~17,667 mm^3 * 8.49 g/cm^3 = 150 g).
FIXED = (
    ('shell_hatch', 210, (-36, 0, 179), (170, 170, 216)),
    ('frame_mounts', 150, (-45, 0, 121), (119, 116, 144)),
    ('battery', 230, (-46, 0, 110), (50, 90, 30)),
    ('power_compute_bus', 175, (-41, 0, 167), (55, 93, 80)),
    ('servos', 40, (-10, 0, 178), (26, 146, 34)),
    ('face_displays_beak', 60, (35, 0, 225), (39, 110, 86)),
    ('speaker', 60, (21, 0, 142), (18, 40, 40)),
    ('camera_bow_plume', 30, (-24, 0, 315), (62, 96, 51)),
    ('costume', 45, (-36, 0, 111), (260, 260, 70)),
    ('boots_gears_trim', 225, (-17, 0, 43), (91, 123, 76)),
    ('rear_carrier', 35, (-93, 0, 23), (26, 26, 40)),
    ('tail_ballast', 150, (-71, 0, 32.5), (24, 46.15, 16)),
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
        transverse = (3*R**2 + A2['wheel_width']**2)/12
        add(wheel, wheel, 30, (0, sign*cfg.track/2, R), (transverse, R**2/2, transverse))
        arm = side+'_arm'
        box(arm, arm if cfg.arms else 'chassis', 50, (.004, sign*.112, .209), (18, 50, 66))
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
        origin = com if link.endswith('_wheel') else np.array(A2['origins'][link])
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
    for item in A2['meshes']:
        name = Path(item['file']).stem
        path = Path('assets') if relative else ASSETS
        node(assets, 'mesh', name=name, file=path/item['file'], inertia='shell')
        attrs = dict(rgba=item['rgba'], specular=.22, shininess=.35)
        if 'texture' in item:
            node(assets, 'texture', name=name, type='2d', file=path/item['texture'])
            attrs.update(texture=name, emission=.24, specular=.04)
        node(assets, 'material', name=name, **attrs)
        link = item['link']
        parent, pos = (links[link], (0, 0, 0)) if link in links else (links['chassis'], A2['origins'][link])
        node(parent, 'geom', name='view_'+name, type='mesh', mesh=name, material=name, pos=pos,
             group=2, contype=0, conaffinity=0, mass=0)


def build(cfg=Config(), obstacles=(), *, visual=False, relative=False, goal=None):
    budget = inertia(cfg)
    root = ET.Element('mujoco', model='JoJo A2 · stability chassis')
    node(root, 'compiler', angle='radian', inertiafromgeom='false', autolimits='true')
    node(root, 'option', timestep=cfg.dt, gravity=(0, 0, -9.81), integrator='implicitfast',
         solver='Newton', cone='elliptic', impratio=5, tolerance=1e-10)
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

    def body(parent, name):
        b = budget['bodies'][name]
        link = links[name] = node(parent, 'body', name=name, pos=b['origin'])
        xx, yy, zz = np.diag(b['tensor'])
        xy, xz, yz = np.array(b['tensor'])[np.triu_indices(3, 1)]
        node(link, 'inertial', pos=b['pos'], mass=b['kg'], fullinertia=(xx, yy, zz, xy, xz, yz))
        return link

    def solid(parent, name, kind, size, **attrs):
        node(parent, 'geom', name=name, type=kind, size=size, group=3, rgba=(.14, .59, .81, .68), **attrs)

    def ground(name, mu):
        for surface in ['floor']+[b.name for b in obstacles if b.name == 'sill']:
            node(contact, 'pair', geom1=surface, geom2=name, condim=3,
                 friction=(mu, mu, .0001, .0001, .0001), solref=(.006, 1), solimp=(.96, .99, .001))

    base = body(world, 'chassis')
    node(base, 'freejoint', name='root')
    solid(base, 'shell', 'ellipsoid', (.088, .088, .123), pos=(-.036, 0, .177))
    solid(base, 'beak', 'ellipsoid', (.024, .032, .018), pos=(.062, 0, .19))
    solid(base, 'ballast', 'box', (.012, .0231, .008), pos=(-.071, 0, .0325))
    solid(base, 'follower', 'sphere', A2['follower'][2], pos=(-cfg.trail, 0, A2['follower'][2]))
    ground('follower', cfg.follower_mu)
    node(base, 'camera', name='bow', pos=A2['camera'], xyaxes=(0, -1, 0, 0, 0, 1), fovy=A2['fovy'])
    node(base, 'site', name='imu', pos=(-.036, 0, .095), size=.002, group=4)
    for name in ('gyro', 'accelerometer'):
        node(sensors, name, name=name, site='imu')
    for side, sign in SIDES:
        solid(base, side+'_boot', 'box', (.04, .019, .015), pos=(-.008, sign*.034, .034))
        node(base, 'site', name=side+'_toe', pos=(.044, sign*.034, .04), zaxis=(1, 0, 0), size=.002, group=4)
        node(sensors, 'rangefinder', name=side+'_range', site=side+'_toe', cutoff=2)
        name = side+'_wheel'
        wheel = body(base, name)
        node(wheel, 'joint', name=name, type='hinge', axis=A2['axes'][name], damping=.00004, armature=.000020)
        solid(wheel, name, 'cylinder', (R, A2['wheel_width']/2), zaxis=(0, 1, 0))
        ground(name, cfg.friction)
        node(drive, 'velocity', name=name, joint=name, kv=WHEEL_KV, forcerange=(-cfg.torque, cfg.torque),
             ctrlrange=(-(MAX_SPEED + MAX_YAW*cfg.track/2)/R, (MAX_SPEED + MAX_YAW*cfg.track/2)/R))
        node(sensors, 'jointpos', name=side+'_encoder', joint=name)
        node(sensors, 'jointvel', name=side+'_rad_s', joint=name)
    for side, sign in SIDES:
        name = side+'_arm'
        pivot = np.array(A2['origins'][name])
        if cfg.arms:
            arm = body(base, name)
            limit = np.radians(A2['shoulder_degrees'])
            node(arm, 'joint', name=name, type='hinge', axis=A2['axes'][name], range=limit, armature=.00003)
            node(drive, 'position', name=name, joint=name, kp=ARM_KP, kv=ARM_KV,
                 forcerange=(-ARM_LIMIT, ARM_LIMIT), ctrlrange=limit)
            for part in ('_upper', '_lower'):
                node(contact, 'pair', geom1='shell', geom2=name+part)
            offset = pivot
        else:
            arm, offset = base, np.zeros(3)
        elbow = np.array([.003, sign*.102, .1968])
        hand = np.array([.004, sign*.138, .241])
        solid(arm, name+'_upper', 'capsule', .007, fromto=(*pivot-offset, *elbow-offset))
        solid(arm, name+'_lower', 'capsule', .010, fromto=(*elbow-offset, *hand-offset))
    if visual:
        if cfg.track != TRACK or cfg.trail != TRAIL:
            raise ValueError('Alternative wheel layouts are physics probes, not A2 artwork')
        visuals(root, links, relative)
    ET.indent(root)
    return ET.tostring(root, encoding='unicode')+'\n', budget


def compile_model(cfg=Config(), obstacles=(), **options):
    xml, budget = build(cfg, obstacles, **options)
    model = mj.MjModel.from_xml_string(xml)
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    np.testing.assert_allclose(model.body_mass.sum(), budget['kg'], atol=1e-10)
    np.testing.assert_allclose(data.subtree_com[1], budget['com_m'], atol=1e-9)
    return model, budget
