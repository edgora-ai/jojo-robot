"""Blender batch export of the A2 visual layer, never used for mass or contacts."""
import hashlib
import json
from collections import defaultdict
from pathlib import Path
import sys

import bpy
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts/a2'))
import design


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rotate(xyz):
    return np.asarray(xyz) @ np.array([[0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]])


def point(xyz):
    return (rotate(xyz) + (design.DRIVE_Y, 0, 0)) * .001


def get_mesh(obj, graph, pivot, screen):
    evaluated = obj.evaluated_get(graph)
    mesh = evaluated.to_mesh()
    try:
        mesh.calc_loop_triangles()
        v = np.empty((len(mesh.vertices), 3), dtype=np.float32)
        n = np.empty_like(v)
        f = np.empty((len(mesh.loop_triangles), 3), dtype=np.int32)
        mesh.vertices.foreach_get('co', v.ravel())
        mesh.vertices.foreach_get('normal', n.ravel())
        mesh.loop_triangles.foreach_get('vertices', f.ravel())
        mat = np.array(evaluated.matrix_world)
        v = point(v @ mat[:3, :3].T + mat[:3, 3]) - pivot
        n = rotate(n @ np.linalg.inv(mat[:3, :3]))
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        if np.linalg.det(mat[:3, :3]) < 0:
            f = f[:, ::-1]
        uv = np.empty((0, 2))
        if obj.name in ('Mist', 'Petticoat', 'Organza'):
            f = np.vstack([f, f[:, ::-1]+len(v)])
            v = np.vstack([v, v])
            n = np.vstack([n, -n])
        if obj.name.startswith(('Sclera_', 'Airbrush_')):
            f, n = f[:, ::-1], -n
        if screen:
            uv = np.empty((len(v), 2))
            for loop in mesh.loops:
                uv[loop.vertex_index] = mesh.uv_layers.active.data[loop.index].uv
            uv[:, 1] = 1-uv[:, 1]
            v = np.vstack([v, v[0] - .00025*n[0]])
            n = np.vstack([n, -n[0]])
            uv = np.vstack([uv, uv[0]])
            f = np.vstack([f, np.column_stack([np.full(len(f), len(v)-1), f[:, 2], f[:, 1]])])
        return v, n, uv, f
    finally:
        evaluated.to_mesh_clear()


def write_mesh(path, pieces):
    vertices, normals, uv, faces = zip(*pieces)
    offsets = np.cumsum([0] + [len(a) for a in vertices[:-1]])
    arrays = [np.concatenate(a).astype('<f4') for a in (vertices, normals, uv)]
    arrays.append(np.concatenate([tri+offset for tri, offset in zip(faces, offsets)]).astype('<i4'))
    if not all(np.isfinite(a).all() for a in arrays):
        raise ValueError(path)
    with path.open('xb') as out:
        np.asarray([len(a) for a in arrays], dtype='<i4').tofile(out)
        for a in arrays:
            a.tofile(out)
    return len(arrays[3])


def color(mat):
    def srgb(c):
        return round(12.92*c if c <= .0031308 else 1.055*c**(1/2.4)-.055, 4)
    alpha = {'Mist': .56, 'Petticoat': .85, 'Organza': .62, 'rouge': .53}.get(mat.name, 1.)
    if mat.name.startswith('Pixels_'):
        return [1., 1., 1., 1.]
    return [srgb(c) for c in mat.diffuse_color[:3]] + [alpha]


def export(folder):
    source = Path(bpy.data.filepath)
    checks = json.loads((source.parent/'checks.json').read_text())
    pack = json.loads((source.parent/'packaging.json').read_text())
    hashes = {name: sha(source.parent/name) for name in (
        source.name, 'JoJo_A2_core.step', 'checks.json', 'packaging.json', 'eye_L.png', 'eye_R.png')}
    if hashes[source.name] != checks['blend_sha256'] or not (
            hashes['JoJo_A2_core.step'] == checks['step_sha256'] == pack['step_sha256']):
        raise ValueError('A2 source and verification reports differ')
    hashes['design.py'] = sha(Path(design.__file__))
    objects = bpy.context.scene.objects
    visible = [ob for ob in objects if ob.type in {'MESH', 'CURVE'} and not ob.hide_render
               and ob.users_collection[0].name not in ('Stage', 'Booth')]
    if len(visible) != checks['meshes'] or pack['ground'] != ['Drive_L', 'Drive_R', 'Follower']:
        raise ValueError('Unexpected A2 revision')
    graph = bpy.context.evaluated_depsgraph_get()
    origins = {'chassis': np.zeros(3)}
    axes, controls = {}, {}
    for sign, label in design.SIDES:
        side = 'left' if sign > 0 else 'right'
        for part, key, axis in [('wheel', 'Roll_', 0), ('arm', 'CTRL_Swing_', 1)]:
            ctrl = objects[key+label]
            name = side+'_'+part
            controls[ctrl.name] = name
            origins[name] = point(ctrl.matrix_world.translation)
            axes[name] = rotate(np.array(ctrl.matrix_world)[:3, axis]).round(8).tolist()
        expected = point((sign*design.DRIVE_X, design.DRIVE_Y, design.DRIVE_R))
        np.testing.assert_allclose(origins[side+'_wheel'], expected, atol=1e-7)
    skirt_radius = 0.
    for ob in visible:
        if ob.users_collection[0].name == 'Tulle':
            v = get_mesh(ob, graph, origins['chassis'], False)[0]
            skirt_radius = max(skirt_radius, float(np.max(np.linalg.norm(v[:, :2], axis=1))))
    counts = {ob: len(ob.evaluated_get(graph).data.polygons) for ob in visible if ob.type == 'MESH'}
    for ob in visible:
        if ob.type == 'CURVE':
            ob.data.bevel_resolution = 0
            for spline in ob.data.splines:
                spline.resolution_u = 1 if len(spline.bezier_points) > 20 else 4
        elif not ob.name.startswith('Pixels_') and counts[ob] > 12:
            ratio = .065
            if ob.name in ('Egg', 'Hatch') or ob.name.startswith('Bodice'):
                ratio = .28
            elif ob.users_collection[0].name == 'Tulle':
                ratio = .09
            mod = ob.modifiers.new('Simulation LOD', 'DECIMATE')
            mod.ratio = min(1., max(ratio, 45/counts[ob]))
    bpy.context.view_layer.update()
    graph = bpy.context.evaluated_depsgraph_get()
    pieces = defaultdict(list)
    for ob in visible:
        link = controls[ob.parent.name] if ob.parent else 'chassis'
        mat = ob.active_material.name
        pieces[link, mat].append(get_mesh(ob, graph, origins[link], mat.startswith('Pixels_')))
    folder.mkdir(parents=True, exist_ok=False)
    assets = []
    for (link, mat), group in sorted(pieces.items()):
        filename = f'{link}_{mat}.msh'
        count = write_mesh(folder/filename, group)
        item = dict(file=filename, link=link, rgba=color(bpy.data.materials[mat]),
                    triangles=count, sha256=sha(folder/filename))
        if mat.startswith('Pixels_'):
            item['texture'] = f'eye_{mat[-1]}.png'
            tex = item['texture']
            (folder/tex).write_bytes((source.parent/tex).read_bytes())
        assets.append(item)
    rollers = {name+'_'+label: dict(center=point(xyz).tolist(), radius=r*.001)
               for sign, label in design.SIDES for name, xyz, r in design.rollers(sign)}
    ballast = pack['parts']['TailBallast']
    manifest = dict(revision='A2', source_sha256=hashes, blender=bpy.app.version_string, source_objects=len(visible),
                    bounds_mm=checks['bounds_mm'], frame='m; +X forward, +Y robot left, +Z up; origin below axle',
                    origins={k: a.round(9).tolist() for k, a in origins.items()}, axes=axes,
                    wheel_radius=design.DRIVE_R*.001, wheel_width=design.DRIVE_W*.001,
                    drive_y_blender_mm=design.DRIVE_Y, roller_clearance_mm=design.ROLLER_CLEAR,
                    ballast_volume_mm3=ballast['volume_mm3'],
                    ballast_center_m=point((0, design.BALLAST_Y, design.BALLAST_Z)).round(9).tolist(),
                    follower=point((0, design.BALL_Y, design.BALL_R)).tolist(),
                    camera=point(checks['camera']['origin_mm']).round(9).tolist(),
                    fovy=2*checks['camera']['half_fov_deg'][1], shoulder_degrees=design.SWING,
                    skirt_radius=skirt_radius, visual_only=rollers, meshes=assets)
    (folder/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    print('A2:', len(visible), 'objects,', len(assets), 'visual meshes,',
          sum(item['triangles'] for item in assets), 'triangles, skirt radius (m)', skirt_radius)


if __name__ == '__main__':
    export(Path(sys.argv[sys.argv.index('--')+1]).resolve())
