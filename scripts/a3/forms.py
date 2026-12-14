"""Blender geometry and material utilities. Mesh positions use the mechanical datums."""
import json
import math
import os
from pathlib import Path
import subprocess

import bmesh
import bpy
from mathutils import Vector

import design as d

scene = bpy.context.scene
collections = {}
materials = {}
TAU = math.tau
X, Y, Z = Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1))


def group(name):
    if name not in collections:
        col = bpy.data.collections.new(name)
        scene.collection.children.link(col)
        collections[name] = col
    return collections[name]


def linear(hexcode):
    rgb = [int(hexcode[i:i+2], 16)/255 for i in range(0, 6, 2)]
    return tuple(c/12.92 if c <= .04045 else ((c+.055)/1.055)**2.4 for c in rgb)+(1.,)


def paint(name, color, rough=.38, metal=0., spec=.35, glow=0., coat=0.):
    m = bpy.data.materials.new(name)
    materials[name] = m
    m.diffuse_color = linear(color)
    m.use_nodes = True
    # Blender localizes the names of newly created nodes using the current user's UI language.
    nodes = {node.type: node for node in m.node_tree.nodes}
    p = nodes['BSDF_PRINCIPLED']
    p.name = 'Principled BSDF'
    nodes['OUTPUT_MATERIAL'].name = 'Material Output'
    p.inputs['Base Color'].default_value = m.diffuse_color
    p.inputs['Metallic'].default_value = metal
    p.inputs['Roughness'].default_value = rough
    p.inputs['Specular IOR Level'].default_value = spec
    p.inputs['Coat Weight'].default_value = coat
    p.inputs['Coat Roughness'].default_value = .22
    p.inputs['Emission Color'].default_value = m.diffuse_color
    p.inputs['Emission Strength'].default_value = glow
    return m


def palette():
    paint('sun', 'FFC223', .42, spec=.22)
    paint('down', 'FFD052', .48)
    paint('honey', 'FCA828', .44)
    paint('primrose', 'FFE48C', .4)
    paint('mandarin', 'FF8A17', .38, coat=.07)
    paint('zest', 'FF9015', .29, coat=.12)
    paint('vermilion', 'F66A08', .33)
    paint('mouth', '5A0B22', .64, spec=.1)
    paint('tongue', 'F64A61', .43)
    paint('liner', '4A1C2C', .44)
    paint('brow', '9D4827', .48)
    paint('ivory', 'FFFAFF', .26, spec=.14, glow=.29)
    paint('ink', '302736', .33, .36)
    paint('tire', '382635', .56)
    paint('silver', 'C6C1C9', .26, .79)
    paint('metal', '817786', .28, .73)
    paint('brass', 'D9935D', .31, .57)
    paint('mesh', '82616F', .4, .48)
    paint('felt', '251726', .8)
    paint('board', '1D9288', .48, .23)
    paint('cell', 'FF9847', .49)
    paint('servo', '414153', .46, .19)
    paint('bodice', 'FF5C9F', .36, spec=.27)
    paint('piping', 'FF93BE', .34)
    paint('rose', 'EB4583', .3)
    paint('petal', 'FC649E', .48).node_tree.nodes['Principled BSDF'].inputs['Sheen Weight'].default_value = .22
    paint('glass', '1C0D28', .13, spec=.5, coat=.29)
    paint('glint', 'FFE2FF', .24, glow=1.25)


def link(g, name, data, mat=None):
    ob = bpy.data.objects.new(name, data)
    group(g).objects.link(ob)
    if mat:
        data.materials.append(materials[mat])
    return ob


def surface(g, name, verts, faces, mat, sub=0, closed=False, merge=False, angle=None):
    data = bpy.data.meshes.new(name)
    data.from_pydata(verts, [], faces)
    if closed or merge:
        bm = bmesh.new()
        bm.from_mesh(data)
        if merge:
            bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=.0002)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
        bm.to_mesh(data)
        bm.free()
    data.update()
    data.polygons.foreach_set('use_smooth', [True]*len(data.polygons))
    if angle:
        data.set_sharp_from_angle(angle=math.radians(angle))
    ob = link(g, name, data, mat)
    if sub:
        mod = ob.modifiers.new('Silhouette', 'SUBSURF')
        mod.levels = mod.render_levels = sub
    return ob


def loft(g, name, rings, mat, sub=1, caps=True, cyclic=False):
    n, k = len(rings[0]), len(rings)
    faces = []
    for j in range(k if cyclic else k-1):
        a, b = j*n, (j+1)%k*n
        for i in range(n):
            ii = (i+1)%n
            faces.append((a+i, a+ii, b+ii, b+i))
    if caps and not cyclic:
        faces.extend([tuple(reversed(range(n))), tuple(range((k-1)*n, k*n))])
    return surface(g, name, [v for row in rings for v in row], faces, mat, sub, closed=caps or cyclic)


def bevel(ob, width):
    if width:
        b = ob.modifiers.new('Edge break', 'BEVEL')
        b.width = width
        b.segments = 4
        ob.modifiers.new('Normals', 'WEIGHTED_NORMAL')
    return ob


def primitive(g, name, pos, mat, op, **args):
    data = bpy.data.meshes.new(name)
    bm = bmesh.new()
    op(bm, **args)
    bm.to_mesh(data)
    bm.free()
    data.update()
    data.polygons.foreach_set('use_smooth', [True]*len(data.polygons))
    o = link(g, name, data, mat)
    o.location = pos
    return o


def ell(g, name, pos, radii, mat, segments=48):
    o = primitive(g, name, pos, mat, bmesh.ops.create_uvsphere, u_segments=segments,
                  v_segments=segments//2, radius=1)
    o.scale = radii
    return o


def block(g, name, pos, dims, mat, fillet=0):
    o = primitive(g, name, pos, mat, bmesh.ops.create_cube, size=1.)
    for v in o.data.vertices:
        v.co = [v.co[i]*dims[i] for i in range(3)]
    return bevel(o, fillet)


def cyl(g, name, pos, radius, length, mat, axis=Z, fillet=.25, n=64):
    o = primitive(g, name, pos, mat, bmesh.ops.create_cone, segments=n, radius1=radius,
                  radius2=radius, depth=length, cap_ends=True)
    o.rotation_euler = Vector(axis).to_track_quat('Z', 'Y').to_euler()
    return bevel(o, fillet)


def rod(g, name, a, b, radius, mat, fillet=.25):
    a, b = Vector(a), Vector(b)
    return cyl(g, name, (a+b)/2, radius, (a-b).length, mat, b-a, fillet)


def link_block(g, name, a, b, width, depth, mat, fillet=1):
    a, b = Vector(a), Vector(b)
    ob = block(g, name, (a+b)/2, (width, depth, (a-b).length), mat, fillet)
    ob.rotation_euler = (b-a).to_track_quat('Z', 'Y').to_euler()
    return ob


def cord(g, name, pts, r, mat, cyclic=False, radii=None):
    data = bpy.data.curves.new(name, 'CURVE')
    data.dimensions = '3D'
    data.resolution_u = 4 if len(pts) > 30 else 12
    data.bevel_depth, data.bevel_resolution, data.use_fill_caps = r, 3, True
    spline = data.splines.new('BEZIER')
    spline.bezier_points.add(len(pts)-1)
    for i, (bp, p) in enumerate(zip(spline.bezier_points, pts)):
        bp.co = p
        bp.handle_left_type = bp.handle_right_type = 'AUTO'
        if radii is not None:
            bp.radius = radii[i]
    spline.use_cyclic_u = cyclic
    return link(g, name, data, mat)


def control(name, center, objects, axis, normal=None):
    ob = link('Controls', name, None)
    ob.location, ob.empty_display_size = center, 10
    if normal is not None:
        frame = link('Controls', name+' datum', None)
        frame.location = center
        frame.rotation_euler = Vector(normal).to_track_quat('Y', 'Z').to_euler()
        frame.lock_location = frame.lock_rotation = frame.lock_scale = (True, True, True)
        frame.hide_select = True
        ob.parent, ob.location = frame, (0, 0, 0)
    ob.lock_location = ob.lock_scale = (True, True, True)
    ob.lock_rotation = tuple(i != axis for i in range(3))
    bpy.context.view_layer.update()
    for child in objects:
        child.parent = ob
        child.matrix_parent_inverse = ob.matrix_world.inverted()
    return ob


def cad():
    script = Path(__file__).with_name('mechanics.py')
    python = os.environ.get('JOJO_CAD_PYTHON', str(d.ROOT/'.venv-cad/bin/python'))
    proc = subprocess.run([python, '-B', str(script), '--mesh'], check=True, stdout=subprocess.PIPE,
                          env={k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'PYTHONHOME')})
    for name, info in json.loads(proc.stdout).items():
        ob = surface(info['group'], name, info['vertices'], info['triangles'], info['finish'], merge=True, angle=34)
        ob['mechanical_role'] = info['role']
        if name.startswith(('Drive_', 'Toe_', 'HeelIn_', 'HeelOut_')):
            bevel(ob, .7)
        elif name.startswith(('Deck_', 'Mudguard_', 'Strap_')):
            bevel(ob, .55)
        elif info['role'] in ('proxy', 'budget') and info['group'] == 'Electrics':
            bevel(ob, .55)
    for ob in (bpy.data.objects['Egg'], bpy.data.objects['Hatch']):
        data = ob.data
        normals = []
        for loop in data.loops:
            x, y, z = data.vertices[loop.vertex_index].co
            n = Vector((x/d.RX**2, y/d.RX**2, (z-d.CZ)/d.RZ**2)).normalized()
            normals.append(n if loop.normal.dot(n) > .97 else loop.normal.copy())
        data.normals_split_custom_set(normals)
