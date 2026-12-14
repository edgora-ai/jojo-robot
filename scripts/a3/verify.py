"""Verify evaluated A3 Blender geometry, 3-DOF arm hierarchy, Ø50 mm wheel clearance and anti-tip datums."""
import hashlib
import json
from math import cos, degrees, pi, radians, sin, tan
from pathlib import Path
import sys

import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Vector
from mathutils.bvhtree import BVHTree
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design as d


def check(value, message):
    if not value:
        raise ValueError(message)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def geometry(obj, graph, evaluated=True):
    ob = obj.evaluated_get(graph) if evaluated else obj
    mesh = ob.to_mesh()
    vertices = np.empty(len(mesh.vertices)*3, dtype=np.float32)
    mesh.vertices.foreach_get('co', vertices)
    points = vertices.reshape(-1, 3) @ np.array(ob.matrix_world.to_3x3()).T + np.array(ob.matrix_world.translation)
    mesh.calc_loop_triangles()
    indices = np.empty(len(mesh.loop_triangles)*3, dtype=np.int32)
    mesh.loop_triangles.foreach_get('vertices', indices)
    ob.to_mesh_clear()
    check(np.isfinite(points).all(), 'Nonfinite: '+obj.name)
    return points, indices.reshape(-1, 3)


def merge(data):
    v, f, offset = [], [], 0
    for points, faces in data:
        v.append(points)
        f.append(faces+offset)
        offset += len(points)
    return np.concatenate(v), np.concatenate(f)


def tree(mesh):
    v, f = mesh
    return BVHTree.FromPolygons(v.tolist(), f.tolist(), all_triangles=True)


def bound(mesh):
    p = mesh[0]
    return np.array([p.min(axis=0), p.max(axis=0)])


def disjoint(a, b):
    return np.any(a[1] < b[0]) or np.any(b[1] < a[0])


def check_motion(models, graph):
    record = {}
    for sign, side in d.SIDES:
        c_pitch = bpy.data.objects['CTRL_Pitch_'+side]
        c_yaw = bpy.data.objects['CTRL_Yaw_'+side]
        c_ga = bpy.data.objects['CTRL_GripA_'+side]
        c_gb = bpy.data.objects['CTRL_GripB_'+side]
        arm_cols = [bpy.data.collections[p+side] for p in ('ArmPitch_', 'ArmYaw_', 'ArmGripA_', 'ArmGripB_')]
        all_moving = {o.name for col in arm_cols for o in col.objects}
        fixed = {k: v for k, v in models.items() if k not in all_moving and k != 'Output_'+side
                 and not k.startswith(('Shoulder fairing ', 'Shoulder seat ', 'Bearing '))}
        candidates = {k: tree(m) for k, m in fixed.items() if bound(m)[1][2] > 100 and bound(m)[0][2] < 320}
        probe = bpy.data.objects['Palm '+side]
        before = probe.matrix_world.translation.copy()

        # 1. Pitch sweep (-35..+55 deg every 5 deg)
        pitch_travel = []
        for deg in range(d.PITCH_RANGE[0], d.PITCH_RANGE[1]+1, 5):
            c_pitch.rotation_euler.y = radians(deg)
            bpy.context.view_layer.update()
            g = bpy.context.evaluated_depsgraph_get()
            pitch_travel.append((probe.matrix_world.translation - before).length)
            arm_mesh = merge([geometry(bpy.data.objects[o], g) for o in all_moving])
            bvh = tree(arm_mesh)
            hits = [k for k, cand in candidates.items() if bvh.overlap(cand)]
            check(not hits, f'Pitch {side} at {deg}: {hits}')
        c_pitch.rotation_euler.y = 0

        # 2. Yaw sweep (-20..+55 deg every 5 deg) at neutral & grasp pitch (-25 deg)
        yaw_travel = []
        for p_deg in (0, -25):
            c_pitch.rotation_euler.y = radians(p_deg)
            for deg in range(d.YAW_RANGE[0], d.YAW_RANGE[1]+1, 5):
                c_yaw.rotation_euler.y = radians(deg)
                bpy.context.view_layer.update()
                g = bpy.context.evaluated_depsgraph_get()
                yaw_travel.append((probe.matrix_world.translation - before).length)
                arm_mesh = merge([geometry(bpy.data.objects[o], g) for o in all_moving])
                bvh = tree(arm_mesh)
                hits = [k for k, cand in candidates.items() if bvh.overlap(cand)]
                check(not hits, f'Yaw {side} at pitch={p_deg}, yaw={deg}: {hits}')
        c_pitch.rotation_euler.y = 0
        c_yaw.rotation_euler.y = 0

        # 3. Active 2-finger gripper opening & closing gap check
        gaps = {}
        pad_a = bpy.data.objects['SoftPad_A '+side]
        pad_b = bpy.data.objects['SoftPad_B '+side]
        for label, deg in [('closed', d.GRIP_RANGE[0]), ('neutral', 0), ('open', d.GRIP_RANGE[1])]:
            c_ga.rotation_euler.y = radians(deg)
            c_gb.rotation_euler.y = radians(deg)
            bpy.context.view_layer.update()
            g = bpy.context.evaluated_depsgraph_get()
            ma = geometry(pad_a, g)
            mb = geometry(pad_b, g)
            check(not tree(ma).overlap(tree(mb)), f'Gripper self-hit {side} at {deg}')
            gaps[label] = round(float(np.linalg.norm(ma[0].mean(axis=0) - mb[0].mean(axis=0))), 2)
        c_ga.rotation_euler.y = 0
        c_gb.rotation_euler.y = 0
        bpy.context.view_layer.update()
        check((before - probe.matrix_world.translation).length < .01, 'Pose not restored')
        check(max(pitch_travel) > 65 and max(yaw_travel) > 55, 'Insufficient arm workspace')
        check(gaps['open'] - gaps['closed'] > 15, f'Insufficient gripper stroke: {gaps}')
        record[side] = dict(pitch_range_deg=d.PITCH_RANGE, yaw_range_deg=d.YAW_RANGE,
                            grip_range_deg=d.GRIP_RANGE, max_pitch_travel_mm=round(max(pitch_travel), 2),
                            max_yaw_travel_mm=round(max(yaw_travel), 2), pad_center_distance_mm=gaps)
    return record


def tire(center, r, width):
    n = 144
    axis = np.arange(n)*2*pi/n
    rr = r/cos(pi/n)
    ring = np.column_stack((np.full(n, width/2), rr*np.cos(axis), rr*np.sin(axis)))
    vertices = np.concatenate((ring, ring*[-1, 1, 1]))+np.array(center)
    faces = []
    for i in range(n):
        j = (i+1)%n
        faces.extend([(i, j, j+n), (i, j+n, i+n)])
    for i in range(1, n-1):
        faces.extend([(0, i, i+1), (n, n+i+1, n+i)])
    return vertices, np.array(faces)


def clearance(models):
    result = {}
    for sign, side in d.SIDES:
        name = 'Drive_'+side
        center = (sign*d.DRIVE_X, d.DRIVE_Y, d.DRIVE_R)
        ctrl = bpy.data.objects['Roll_'+side]
        check((ctrl.location-Vector(center)).length < .001, 'Wheel origin '+side)
        check(bpy.data.objects[name].parent == ctrl, 'Drive not linked')
        check(np.max(np.abs(np.diff(bound(models[name]), axis=0)[0]-[d.DRIVE_W, 2*d.DRIVE_R, 2*d.DRIVE_R])) < .09,
              'Drive dimensions')
        m = tire(center, d.DRIVE_R+2, d.DRIVE_W)
        bvh = tree(m)
        collisions = []
        tested = []
        for key, mesh in models.items():
            obj = bpy.data.objects[key]
            if obj.parent == ctrl or key == 'Axle_'+side or disjoint(bound(m), bound(mesh)):
                continue
            tested.append(key)
            v = mesh[0]-center
            inside = (abs(v[:, 0]) <= d.DRIVE_W/2) & (np.hypot(v[:, 1], v[:, 2]) < d.DRIVE_R+2)
            if inside.any() or bvh.overlap(tree(mesh)):
                collisions.append(key)
        check(not collisions, f'Wheel {side} with radial reserve of 2 mm hits {collisions}')
        check('Mudguard_'+side in tested, 'Missing fender test')
        ctrl.rotation_euler.x = radians(55)
        bpy.context.view_layer.update()
        probe = bpy.data.objects[name].matrix_world
        check((probe@Vector(center)-Vector(center)).length < .001 and abs(probe[1][2]+sin(radians(55))) < 1e-5,
              'Drive pivot error')
        ctrl.rotation_euler.x = 0
        bpy.context.view_layer.update()
        result[side] = dict(radial_reserve_mm=2, checked_overlapping_bounds=tested)
    return result


def fittings(models, parts):
    hardware = [k for k, part in parts.items() if part['group'] in ('Face', 'Electrics')
                or k.startswith(('Gearmotor_', 'Journal_', 'Camera', 'CableStem', 'FrontGuard_'))]
    trim = models.keys()-parts.keys()
    limits = {k: bound(m) for k, m in models.items()}
    intersections = []
    tested = 0
    for key in hardware:
        solid = tree(models[key])
        for name in sorted(trim):
            if disjoint(limits[key], limits[name]):
                continue
            tested += 1
            if solid.overlap(tree(models[name])):
                intersections.append((key, name))
    check(not intersections, f'Exterior crosses module or seat: {intersections}')
    return dict(components=hardware, trim_meshes=len(trim), overlapping_bounds_tested=tested,
                surface_intersections=intersections)


def sight(models):
    origin = Vector((0, -18.95, d.BOW_Z))
    aperture = tree(merge([m for k, m in models.items() if bound(m)[1][2] > 285 and not k.startswith('Lens glint')]))
    blocked = []
    for h in range(-33, 34, 3):
        for v in range(-20, 21, 4):
            direction = Vector((tan(radians(h)), -1, tan(radians(v)))).normalized()
            hit, _, _, distance = aperture.ray_cast(origin, direction, 60.)
            if hit is not None:
                blocked.append((h, v, distance))
    check(not blocked, f'Camera opening clipped in {len(blocked)} rays: {blocked[:4]}')
    return dict(origin_mm=list(origin), half_fov_deg=[33, 20], pinhole_rays=23*11, depth_mm=60,
                assumption='Lens proxy front; 40 deg vertical is a test field, not calibrated optics.')


def main():
    diagnostic = not bpy.data.filepath
    if diagnostic:
        bpy.ops.wm.read_factory_settings(use_empty=True)
        import model
        model.build(None)
        folder = d.ROOT/'output/jojo_a3'
    else:
        folder = Path(bpy.data.filepath).parent
    scene = bpy.context.scene
    bpy.context.view_layer.update()
    graph = bpy.context.evaluated_depsgraph_get()
    check(abs(scene.unit_settings.scale_length-.001) < 1e-8, 'Unit mismatch')
    check(scene.get('reference_sha256') == sha(d.ART), 'Art mismatch')
    check(scene.camera.name == 'hero', 'Wrong default camera')
    for name in ('front', 'back', 'side', 'quarter', 'core'):
        check(scene.objects[name].data.type == 'ORTHO', 'Missing inspection camera '+name)
    for _, side in d.SIDES:
        for prefix in ('CTRL_Pitch_', 'CTRL_Yaw_', 'CTRL_GripA_', 'CTRL_GripB_', 'Roll_'):
            ctrl = scene.objects[prefix+side]
            check(ctrl.visible_get() and not ctrl.hide_select, 'Inaccessible control '+ctrl.name)
    packaging = json.loads((folder/'packaging.json').read_text())
    check(sha(folder/'JoJo_A3_core.step') == packaging['step_sha256'], 'STEP mismatch')
    check(packaging['valid_STEP_solids'] == len(packaging['parts']) > 0, 'STEP count mismatch')
    objects = {o.name: o for o in scene.objects if o.type in {'MESH', 'CURVE'} and not o.hide_render
               and o.users_collection[0].name not in ('Stage', 'Booth')}
    models = {k: geometry(o, graph) for k, o in objects.items()}
    drift = {}
    for key, info in packaging['parts'].items():
        ob = objects[key]
        check(ob.get('mechanical_role') == info['role'], 'Wrong role '+key)
        drift[key] = np.max(np.abs(bound(geometry(ob, graph, False))-info['bounds_mm']))
    print('Largest mesh deviation', sorted(drift.items(), key=lambda p: -p[1])[:4], flush=True)
    check(max(drift.values()) < .23, 'STEP / Blender bounding boxes do not match')
    contacts = sorted(k for k, m in models.items() if bound(m)[0][2] < .02)
    check(contacts == packaging['ground'], f'Ground: {contacts}')
    for sign, side in d.SIDES:
        c, n = d.eye_frame(sign)
        pixels = models['Pixels_'+side][0]
        check(np.max(np.abs((pixels-c)@n+.63)) < .001, 'Non-planar pixels')
        fg_z = bound(models['FrontGuard_'+side])[0][2]
        check(abs(fg_z - d.FRONT_GUARD_CLEAR) < .08, f'FrontGuard_{side} clearance {fg_z}')
        for name, _, _ in d.rollers(sign):
            key = name+'_'+side
            check(abs(bound(models[key])[0][2]-d.ROLLER_CLEAR) < .05, key+' clearance mismatch')
        img = bpy.data.images['Eye_'+side+'_240']
        check(img.packed_file and tuple(img.size) == (240, 240), 'Missing eye image')
        if not diagnostic:
            check(img.packed_file.data == (folder/f'eye_{side}.png').read_bytes(), 'Eye file mismatch '+side)
    check(bpy.data.images['Backdrop • bokeh'].packed_file, 'Backdrop not packed')
    bounds = np.array([bound(m) for m in models.values()])
    low, high = bounds[:, 0, :].min(axis=0), bounds[:, 1, :].max(axis=0)
    check(abs(low[2]) < .02 and 350 < high[2] < 365, 'Overall datums')
    layers = ['Petticoat', 'Organza', 'Mist']
    skirts = {k: merge([models[k], models[k+' rolled edge']]) for k in layers}
    belt = tree(models['Waistband'])
    sheets = {k: tree(m) for k, m in skirts.items()}
    overlaps = {}
    for i, a in enumerate(layers):
        check(belt.overlap(sheets[a]), 'Skirt detached at waist: '+a)
        for b in layers[i+1:]:
            overlaps[a+' / '+b] = len(sheets[a].overlap(sheets[b]))
    print('Tulle overlaps including hems (triangle pairs)', overlaps, flush=True)
    check(not any(overlaps.values()), 'Interpenetrating skirt layers')
    report = dict(blender=bpy.app.version_string, source_art=scene['reference_sha256'],
                  step_sha256=packaging['step_sha256'], bounds_mm=[low.tolist(), high.tolist()],
                  size_xyz_mm=(high-low).astype(float).round(3).tolist(), meshes=len(models), matched_step_parts=len(drift),
                  max_mesh_bbox_difference_mm=float(max(drift.values())), ground=contacts, tulle_triangle_contacts=overlaps,
                  lowest_skirt_vertex_mm=float(min(bound(m)[0][2] for m in skirts.values())),
                  hardware_vs_trim=fittings(models, packaging['parts']), wheels=clearance(models),
                  camera=sight(models), arm_3dof_samples=check_motion(models, graph))
    report['scope'] = 'Evaluated geometry and discrete poses only. Dynamics tested separately in sim/a3.'
    if not diagnostic:
        report['blend_sha256'] = sha(Path(bpy.data.filepath))
    print(json.dumps(report, indent=2))
    if not diagnostic and '--read-only' not in sys.argv:
        with (folder/'checks.json').open('x') as f:
            json.dump(report, f, indent=2)
            f.write('\n')


if __name__ == '__main__':
    main()
