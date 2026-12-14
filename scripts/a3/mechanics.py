"""Build the A3 packaging solids (anti-tip 5-point base, Ø50 mm drive, 2-DOF shoulder servos) and emit for Blender."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import sys

import cadquery as cq

import design as d

X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
parts = {}


def add(name, shape, finish, group, role='structure'):
    if name in parts or len(shape.Solids()) != 1 or not shape.isValid():
        raise ValueError(f'Expected one valid solid for {name}')
    parts[name] = dict(shape=shape.Solids()[0], finish=finish, group=group, role=role)


def box(center, dims, fillet=0, edges=None):
    w = cq.Workplane().box(*dims)
    if fillet:
        w = w.edges(edges).fillet(fillet)
    return w.val().translate(center)


def cylinder(center, r, length, axis=Z):
    return cq.Solid.makeCylinder(r, length, cq.Vector(center)-cq.Vector(axis)*(length/2), axis)


def pipe(center, outer, inner, length, axis=Z):
    return cylinder(center, outer, length, axis).cut(cylinder(center, inner, length+2, axis))


def egg(offset):
    rx, rz = d.RX-offset, d.RZ-offset
    start = math.degrees(math.asin((d.FLOOR-d.CZ)/rz))
    meridian = cq.Edge.makeEllipse(rx, rz, (0, 0, d.CZ), (0, -1, 0), X, start, 90)
    p = (0, 0, d.FLOOR)
    w = cq.Wire.assembleEdges([meridian, cq.Edge.makeLine(meridian.endPoint(), p),
                               cq.Edge.makeLine(p, meridian.startPoint())])
    return cq.Solid.revolve(w, [], 360, (0, 0, 0), Z)


def shell():
    outside, inside = egg(0), egg(d.WALL)
    wall = outside.cut(inside)
    front = wall.intersect(box((0, d.SEAM-100.2, 185), (210, 200, 260)))
    back = wall.intersect(box((0, d.SEAM+49.2, 185), (210, 98, 260)))
    front = front.cut(box((0, -80, 143), (43, 32, 23), 6, '|Y'),
                      cylinder((0, -10, 295), 5.5, 24))
    for s, side in d.SIDES:
        c, n = map(cq.Vector, d.eye_frame(s))
        front = front.cut(cylinder(c, d.PORT, 38, n),
                          cylinder((s*85, d.SHOULDER_Y, d.SHOULDER_Z), 7.2, 34, X))
        add('LCD_'+side, cylinder(c-n*6.65, d.LCD_RADIUS, 12, n), 'board', 'Face', 'budget')
        add('OpticSeat_'+side, pipe(c-n*.15, 19.9, 16.08, 1, n), 'ivory', 'Face')
        add('OpticBarrel_'+side, pipe(c-n*7.15, 19.9, 19.3, 13, n), 'ink', 'Face')
        add('OpticStop_'+side, pipe(c-n*14.4, 21.5, 14, 1.5, n), 'brass', 'Face')
        for z in (148, 206):
            x = s*49
            back = back.fuse(cylinder((x, 67, z), 4.5, 33.5, Y).intersect(outside))
            back = back.cut(cylinder((x, 70, z), 1.6, 48, Y), cylinder((x, 79, z), 3.25, 33, Y))
            boss = pipe((x, 40, z), 4.5, 1.25, 20, Y)
            add(f'Latch_{side}_{z}', boss, 'metal', 'Frame')
            add(f'Screw_{side}_{z}', cylinder((x, 63.2, z), 2.8, 1.4, Y), 'metal', 'Hatch')
    for z in (183, 189, 195, 201, 207):
        for s, _ in d.SIDES:
            back = back.cut(box((s*15, 83, z), (24, 25, 2.6), 1.28, '|Y'))
    add('Egg', front, 'sun', 'Shell')
    add('Hatch', back, 'sun', 'Hatch')
    add('Crown_CSI', box((0, -12.0, d.BOW_Z), (25, 11.5, 24)), 'board', 'Face', 'proxy')
    window = cylinder((0, -20, d.BOW_Z), 4.55, 12, Y)
    sleeve = box((0, -12, d.BOW_Z), (27.9, 14.5, 27), 2, '|Y')
    sleeve = sleeve.cut(box((0, -11, d.BOW_Z), (25.5, 14.25, 24.5)), window,
                        cylinder((0, -10, 300), 4.2, 5))
    add('CameraSleeve', sleeve, 'down', 'Bow')
    add('CameraCover', box((0, -4.1, d.BOW_Z), (27.9, 1.3, 27), 2, '|Y'), 'down', 'Bow')
    add('CableStem', pipe((0, -10, 297), 5.2, 4.2, 6), 'honey', 'Bow')
    knot = box((0, -20.8, d.BOW_Z), (12.7, 3.1, 14.5), 3, '|Y').cut(window)
    add('Knot', knot, 'petal', 'Bow')


def electronics():
    sole = pipe((0, 0, 93.5), 59.6, 9, 3)
    for s, side in d.SIDES:
        sole = sole.cut(cylinder((s*34, d.ANKLE_Y, 93), 7.5, 8))
        add('Spine_'+side, box((s*49, 27, 168), (6, 6, 146), .7, '|Z'), 'metal', 'Frame')
        # Shoulder pitch XL330-M288-T servo aligned along lateral X axis inside egg shell.
        add('PitchServo_'+side, box((s*64.5, d.SHOULDER_Y, 178), (26, 20, 34)), 'servo', 'Electrics', 'proxy')
        add('Output_'+side, cylinder((s*86.0, d.SHOULDER_Y, d.SHOULDER_Z), 4, 16, X), 'metal', 'Frame')
        add('Journal_'+side, pipe((s*84.5, d.SHOULDER_Y, d.SHOULDER_Z), 6.85, 4.3, 10, X), 'brass', 'Frame')
        add('ShoulderPlate_'+side, box((s*50, d.SHOULDER_Y, 175), (2, 20, 38)), 'metal', 'Frame')
        add('ShoulderFoot_'+side, box((s*55, d.SHOULDER_Y, 159), (8, 18, 4)), 'metal', 'Frame')
    cradle = box((0, -50, 142), (45, 34, 44)).cut(box((0, -50, 142), (40.5, 36, 40)))
    for s, _ in d.SIDES:
        cradle = cradle.cut(box((s*22, -50, 142), (8, 20, 22), 3, '|X'))
    add('SpeakerCradle', cradle, 'metal', 'Frame')
    add('LoadPlate', sole, 'metal', 'Frame')
    add('ShellSill', pipe((0, 0, 91), 63.6, 54, 2), 'sun', 'Frame')
    for name, z in [('PowerShelf', 131), ('ComputeShelf', 155), ('AudioShelf', 197), ('BusShelf', 216)]:
        tray = box((0, 0, z), (108, 66, 2), 5, '|Z')
        for s, _ in d.SIDES:
            tray = tray.cut(box((s*49, 30, z), (6.5, 12, 6)))
            add(f'Clip_{z}_{s:+}', box((s*49, 20, z-2.5), (6, 8, 3)), 'metal', 'Frame')
        add(name, tray, 'metal', 'Frame')
    for name, bottom, xy, size, color, role in [
        ('Pack_2S', 95, (0, d.PACK_Y), (90, 50, 30), 'cell', 'budget'),
        ('Power', 132, (0, 0), (100, 42, 18), 'cell', 'budget'),
        ('Pi5_with_cooler', 156, (0, d.PI_Y), (85, 56, 28), 'board', 'budget'),
        ('Speaker', 122, (0, -57), (40, 18, 40), 'servo', 'budget'),
        ('Mic_USB', 198, (0, 12), (86, 35, 8), 'board', 'budget'),
        ('U2D2', 198, (0, -20), (48, 18, 14.9), 'servo', 'proxy'),
        ('Pico', 217, (0, 13), (51, 21, 8), 'board', 'budget'),
        ('DRV8874_L', 217, (-31, -14), (15.24, 17.78, 8), 'board', 'budget'),
        ('DRV8874_R', 217, (31, -14), (15.24, 17.78, 8), 'board', 'budget')]:
        add(name, box((*xy, bottom+size[2]/2), size), color, 'Electrics', role)


def skates():
    deck_bot = d.DECK_Z - 1.75  # 52.5 mm
    for s, side in d.SIDES:
        def shoe(name, shape, finish, role='structure'):
            add(name+'_'+side, shape, finish, 'Skates', role)
        x, y = s*d.DRIVE_X, d.DRIVE_Y
        shoe('Drive', pipe((x, y, d.DRIVE_R), d.DRIVE_R, 1.5, d.DRIVE_W, X), 'tire', 'proxy')
        shoe('Gearmotor', box((s*34.5, y, d.DRIVE_R), (32, 10, 12)), 'servo', 'proxy')
        shoe('Axle', cylinder((s*55.6, y, d.DRIVE_R), 1.5, 10, X), 'metal', 'proxy')
        shoe('Ankle', pipe((s*34, d.ANKLE_Y, 74), 11, 8, 36), 'metal')
        deck = box((s*d.DECK_X, d.DECK_Y, d.DECK_Z), (d.DECK_W, d.DECK_LEN, 3.5), 8.0, '|Z')
        deck = deck.cut(cylinder((s*34, d.ANKLE_Y, d.DECK_Z), 7.5, 9))
        shoe('Deck', deck, 'mandarin')
        saddle = box((s*34.5, y, (deck_bot+19.)/2), (30, 15, deck_bot-19.)).cut(box((s*34.5, y, 24), (34, 10, 14)))
        shoe('Saddle', saddle, 'mandarin')
        shoe('Strap', box((s*34.5, y, 17.75), (30, 15, 2.5), 1, '|Z'), 'metal')
        arch = pipe((x, y, d.DRIVE_R), d.DRIVE_R+4.5, d.DRIVE_R+2.5, 14.5, X).intersect(box((x, y-4, 42), (20, 56, 36)))
        shoe('Mudguard', arch, 'mandarin')
        # Front anti-tip low-friction ball caster tucked inside inner skate toe (z_bottom = 5.5 mm).
        fg_z = d.FRONT_GUARD_R + d.FRONT_GUARD_CLEAR
        fg_c = (s*d.FRONT_GUARD_X, d.FRONT_GUARD_Y, fg_z)
        shoe('FrontGuard', cq.Solid.makeSphere(d.FRONT_GUARD_R, fg_c, angleDegrees1=-90), 'metal', 'proxy')
        fg_sock = cylinder((s*d.FRONT_GUARD_X, d.FRONT_GUARD_Y, fg_z+5.89), 12.5, 10.83)
        shoe('FrontSocket', fg_sock.cut(cq.Solid.makeSphere(9.75, fg_c, angleDegrees1=-90)), 'tire', 'budget')
        stay_bot = fg_z + 5.89 + 5.415
        shoe('FrontStay', pipe((s*d.FRONT_GUARD_X, d.FRONT_GUARD_Y, (stay_bot+deck_bot)/2),
                               7.0, 4.0, deck_bot-stay_bot), 'metal')
        for name, center, r in d.rollers(s):
            xx, yy, zz = center
            shoe(name, pipe(center, r, 1.65, 7, X), 'tire', 'visual_only')
            offset = s if name != 'HeelOut' else -s
            shoe(name+'Stub', cylinder((xx+offset*2.5, yy, zz), 1.5, 12, X), 'metal')
            shoe(name+'Fork', box((xx+offset*6.5, yy, (deck_bot+zz-4)/2),
                                  (4, 9, deck_bot+4-zz)).cut(cylinder(center, 1.5, 20, X)), 'mandarin')
    # 1-inch (Ø25.4 mm, Pololu #956) rear follower ball for 3 mm threshold traversability.
    ball = (0, d.BALL_Y, d.BALL_R)
    add('Follower', cq.Solid.makeSphere(d.BALL_R, ball, angleDegrees1=-90), 'metal', 'Skates', 'proxy')
    socket = cylinder((0, d.BALL_Y, 20.0), 16.5, 14.6)
    add('Socket', socket.cut(cq.Solid.makeSphere(13.0, ball, angleDegrees1=-90)), 'tire', 'Skates', 'budget')
    add('TailStay', pipe((0, d.BALL_Y, 37.9), 8.5, 4.5, 21.2), 'metal', 'Skates')
    fork = [(0, 22), (34.5, 14), (34.5, -4), (42.5, -4), (42.5, 13), (28, 26), (28, 52), (9, 73), (0, 73)]
    outline = fork+[(-x, y) for x, y in reversed(fork[1:-1])]
    brace = cq.Workplane('XY', origin=(0, 0, deck_bot-4.)).polyline(outline).close().extrude(4)
    add('TailBridge', brace.edges('|Z').fillet(1.8).val(), 'metal', 'Skates')
    add('TailBallast', box((0, d.BALLAST_Y, d.BALLAST_Z), d.BALLAST_DIMS, 2.0, '|Z'), 'brass', 'Skates')
    caps = []
    for inset in (0, 2):
        curve = cq.Edge.makeEllipse(63.6-inset, 18-inset, (0, 0, 90), (0, -1, 0), X, -90, 0)
        center = (0, 0, 90)
        wire = cq.Wire.assembleEdges([curve, cq.Edge.makeLine(curve.endPoint(), center),
                                      cq.Edge.makeLine(center, curve.startPoint())])
        caps.append(cq.Solid.revolve(wire, [], 360, (0, 0, 0), Z))
    belly = caps[0].cut(caps[1])
    for s, side in d.SIDES:
        belly = belly.cut(cylinder((s*34, d.ANKLE_Y, 79), 25.6, 42))
    add('Belly', belly, 'sun', 'Skates')


def build():
    shell()
    electronics()
    skates()


def bounds(shape):
    b = shape.BoundingBox()
    return ((b.xmin, b.ymin, b.zmin), (b.xmax, b.ymax, b.zmax))


def check():
    shapes = {k: v['shape'] for k, v in parts.items()}
    limits = {k: bounds(s) for k, s in shapes.items()}
    hits, close = [], 0
    for a, b in itertools.combinations(shapes, 2):
        lo, hi = limits[a]
        low, high = limits[b]
        if any(min(hi[i], high[i])-max(lo[i], low[i]) < 1e-5 for i in range(3)):
            continue
        close += 1
        common = shapes[a].intersect(shapes[b]).Volume()
        if common > .001:
            hits.append((a, b, round(common, 4)))
    contacts = sorted(k for k, (lo, hi) in limits.items() if lo[2] < .001)
    if hits or contacts != ['Drive_L', 'Drive_R', 'Follower']:
        raise ValueError(dict(intersections_mm3=hits, ground=contacts))
    gaps = {}
    for s, side in d.SIDES:
        wheel = cylinder((s*d.DRIVE_X, d.DRIVE_Y, d.DRIVE_R), d.DRIVE_R, d.DRIVE_W, X)
        gap, part = min((wheel.distance(shape), key) for key, shape in shapes.items()
                        if key not in ('Drive_'+side, 'Axle_'+side))
        if gap < 1.99:
            raise ValueError(f'Wheel sweep {side}: {gap} to {part}')
        gaps[side] = dict(nearest=part, sweep_mm=round(gap, 3))
    packaged = {k: round(min(v['shape'].distance(shapes[a]) for a in ('Egg', 'Hatch')), 3)
                for k, v in parts.items() if v['group'] in ('Electrics', 'Face') and v['role'] != 'structure'}
    return dict(ground=contacts, swept_cylinders=gaps, shell_clearance_mm=packaged,
                total_pairs=math.comb(len(parts), 2), boolean_pairs=close, intersections_over_001mm3=hits)


def export(folder, verify_only=False):
    folder.mkdir(parents=True, exist_ok=True)
    path = folder/'JoJo_A3_core.step'
    report = folder/'packaging.json'
    if report.exists() or (path.exists() and not verify_only):
        raise FileExistsError('Choose a fresh output directory')
    result = check()
    assembly = cq.Assembly(name='JoJo_A3_mm')
    manifest = {}
    for name, item in parts.items():
        shape = item['shape']
        assembly.add(shape, name=name)
        manifest[name] = dict(group=item['group'], role=item['role'], volume_mm3=shape.Volume(1e-8))
    if not verify_only:
        assembly.export(str(path))
    reloaded = cq.importers.importStep(str(path)).solids().vals()
    if len(reloaded) != len(parts) or not all(s.isValid() for s in reloaded):
        raise ValueError('Invalid STEP round trip')
    pending = [(s.Center(), s.Volume(1e-8), s) for s in reloaded]
    errors, shifts = [], []
    for name, item in parts.items():
        c, v = item['shape'].Center(), manifest[name]['volume_mm3']
        matches = [(i, (pt-c).Length, abs(vol-v)) for i, (pt, vol, _) in enumerate(pending)
                   if (pt-c).Length < .01 and abs(vol-v) < .1]
        if not matches:
            raise ValueError(f'STEP position or volume drift: {name}')
        index, shift, error = min(matches, key=lambda t: t[1]+t[2])
        _, _, loaded = pending.pop(index)
        manifest[name]['bounds_mm'] = bounds(loaded)
        shifts.append(shift)
        errors.append(error)
    if pending or len(reloaded) != len(manifest):
        raise ValueError('Incomplete STEP matching')
    result['max_centroid_drift_mm'] = max(shifts)
    result.update(cadquery=cq.__version__, step_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                  valid_STEP_solids=len(reloaded), max_volume_drift_mm3=max(errors),
                  scope='Layout and part envelopes only. Cosmetic surfaces, cabling, fixation and loads not qualified.')
    print(json.dumps(result, indent=2))
    report.write_text(json.dumps(dict(**result, parts=manifest), indent=2)+'\n')


def emit_mesh():
    payload = {}
    for name, part in parts.items():
        verts, faces = part['shape'].tessellate(.02, .045 if name in ('Egg', 'Hatch') else .12)
        payload[name] = dict(group=part['group'], role=part['role'], finish=part['finish'],
                             vertices=[v.toTuple() for v in verts], triangles=faces)
    json.dump(payload, sys.stdout, separators=(',', ':'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    actions = parser.add_mutually_exclusive_group(required=True)
    actions.add_argument('--mesh', action='store_true')
    actions.add_argument('--check', action='store_true')
    actions.add_argument('--export', type=Path)
    actions.add_argument('--verify-step', type=Path)
    args = parser.parse_args()
    build()
    if args.mesh:
        emit_mesh()
    elif args.export or args.verify_step:
        export(args.export or args.verify_step, verify_only=bool(args.verify_step))
    else:
        print(json.dumps(check(), indent=2))
