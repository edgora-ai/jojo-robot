"""Pair of planar round displays, sockets, airbrushed face, bill and camera bow."""
from math import cos, sin, pi, sqrt
import bpy
import numpy as np
from mathutils import Vector

import design as d
from forms import TAU, Y, Z, block, cord, cyl, ell, loft, materials, paint, surface


def artwork(sign, side, out):
    z, x = np.mgrid[-119.5:120:1, -119.5:120:1]/120
    u, v = (x+sign*(.211-.082*z))/.958, (z-.038)/.94
    r = np.hypot(u, v)
    white = np.array([255., 250., 255.])
    gradient = np.clip(.51-v*.82, 0., 1.)**3
    rgb = np.array([37., 16., 27.])+gradient[..., None]*np.array([42., 23., 19.])
    rgb += np.exp(-((r-.94)/.06)**2)[..., None]*np.array([14., 6., 14.])
    rgb += np.exp(-((u-.66*sign)**2/.024+(v-.1)**2/.14))[..., None]*np.array([38., 10., 59.])
    rgb = np.where((r > 1.)[..., None], white, rgb)
    for cx, cy, size, color, opacity in [(-sign*.435, .435, .226, (255, 255, 253), 1.),
                                           (sign*.47, -.42, .137, (214, 111, 189), .45),
                                           (sign*.61, .31, .065, (227, 129, 255), .48)]:
        a = np.clip((size-np.hypot(u-cx, (v-cy)*1.05))*50+.5, 0., 1.)[..., None]*opacity
        rgb = (1-a)*rgb+a*np.array(color)
    rgba = np.ones((240, 240, 4), dtype=np.float32)
    rgba[:, :, :3] = rgb/255
    img = bpy.data.images.new('Eye_'+side+'_240', width=240, height=240, alpha=True)
    img.pixels.foreach_set(rgba.ravel())
    img.update()
    if out:
        img.filepath_raw = str(out/f'eye_{side}.png')
        img.file_format = 'PNG'
        img.save()
    img.pack()
    m = paint('Pixels_'+side, '411C33', .31, spec=.055)
    tree = m.node_tree
    tex = tree.nodes.new('ShaderNodeTexImage')
    tex.image = img
    tex.extension = 'EXTEND'
    p = tree.nodes['Principled BSDF']
    tree.links.new(tex.outputs[0], p.inputs['Base Color'])
    tree.links.new(tex.outputs[0], p.inputs['Emission Color'])
    p.inputs['Emission Strength'].default_value = .45
    return m.name


def eye(s, side, out):
    center, normal = map(Vector, d.eye_frame(s))
    across = Z.cross(normal).normalized()
    up = normal.cross(across)

    def pt(x, z, h):
        return center+x*across+z*up+h*normal

    angles = [TAU*i/128 for i in range(128)]
    v = [pt(0, 0, -.63)]+[pt(16.04*cos(t), 16.04*sin(t), -.63) for t in angles]
    ob = surface('Expression', 'Pixels_'+side, v, [(0, 1+i, 1+(i+1)%128) for i in range(128)], artwork(s, side, out))
    uv = ob.data.uv_layers.new()
    for loop in ob.data.loops:
        p = v[loop.vertex_index]-center
        uv.data[loop.index].uv = (.5+.5*p.dot(across)/d.ACTIVE, .5+.5*p.dot(up)/d.ACTIVE)
    rings = [[pt(r*cos(t), r*sin(t), h) for t in angles]
             for r, h in [(16.04, -.6), (16.04, .41), (16.07, .61), (16.4, 1.), (17.5, 1.4),
                          (19.9, .95), (19.93, .39)]]
    loft('Expression', 'Sclera_'+side, rings, 'ivory', caps=False)
    # Terminate the skirt of the liner on the curved shell, not inside the LCD barrel.
    rings = [[] for _ in range(10)]
    scale = Vector((1/d.RX, 1/d.RX, 1/d.RZ))
    n = normal*scale
    for t in angles:
        w = (.5+.5*sin(t))**1.9
        outer = 20.47+1.8*w
        inner = 19.94-1.43*w
        p = (pt(outer*cos(t), outer*sin(t), 0)-d.CZ*Z)*scale
        a, b, c = n.length_squared, p.dot(n), p.length_squared-1
        shell = (sqrt(b*b-a*c)-b)/a
        profile = [(inner, .91), (inner, 1.3), (inner+.24, 1.55), (outer-.31, 1.46),
                   (outer, .72), (outer, shell+.22), (outer-.08, shell+.08),
                   (20.02, shell+.52), (20.02, .46), (19.83, .56)]
        for ring, (r, h) in zip(rings, profile):
            ring.append(pt(r*cos(t), r*sin(t), h))
    loft('Expression', 'Eyeliner_'+side, rings, 'liner', cyclic=True)
    for k in range(2):
        t = .12+k*.33
        x, z = s*20.8*cos(t), 20.8*sin(t)
        pts = [pt(x+s*dx, z+dz, h) for dx, dz, h in [(0, 0, 1.55), (2.3, .3, 1.23), (5.5, 1.4, .55), (7.2, 3.3, 0.)]]
        cord('Expression', f'Lash_{side}_{k}', pts, 1.72, 'liner', radii=(.88, 1., .72, .08))
    points = []
    for x, z in [(28, 268), (31, 268.6), (36, 268), (40, 266.3), (43, 264)]:
        points.append((s*x, d.front(x, z)-.52, z))
    cord('Expression', 'Brow_'+side, points, 1.52, 'brow', radii=(.38, 1., .94, .71, .16))


def rouge():
    m = paint('rouge', 'FF6388', .51, spec=.1)
    n, links = m.node_tree.nodes, m.node_tree.links
    weight = n.new('ShaderNodeAttribute')
    weight.attribute_name = 'Blush'
    mix = n.new('ShaderNodeMixShader')
    links.new(weight.outputs['Fac'], mix.inputs[0])
    links.new(n.new('ShaderNodeBsdfTransparent').outputs[0], mix.inputs[1])
    links.new(n['Principled BSDF'].outputs[0], mix.inputs[2])
    links.new(mix.outputs[0], n['Material Output'].inputs[0])
    for s, side in d.SIDES:
        rings = []
        for j in range(31):
            row = []
            for i in range(96):
                t, r = TAU*i/96, max(.001, j/30)
                x, z = s*50+14.8*r*cos(t), 208+11.4*r*sin(t)
                row.append((x, d.front(x, z)-.074, z))
            rings.append(row)
        ob = loft('Expression', 'Airbrush_'+side, rings, 'rouge', 0, caps=False)
        a = ob.data.attributes.new('Blush', 'FLOAT', 'POINT')
        for i, val in enumerate(a.data):
            val.value = .82*(1-((i//96)/30)**4)**2.3
        ob.visible_shadow = False


def bill():
    # Closed transverse sections run back into the seat at the face, including the smile corners.
    z0 = 221.8
    profiles = [
        ('Upper', 'zest', [(-1.1, 12.9), (1., 14.8), (5., 14.3), (10., 11.7), (16., 7.1),
                           (18.5, 4.2), (18.5, 2.3), (17., .65), (12.5, .05), (5., 1.), (-1., 1.)]),
        ('Smile', 'mouth', [(-.9, 4.), (5., 3.), (8., 2.), (8.8, -2), (7., -10), (4., -14), (-.9, -14.)]),
        ('Lower', 'vermilion', [(-1., -9.7), (5., -11.6), (11., -10.6), (14., -9.4), (14.9, -10.4),
                                (14.1, -12.7), (10.7, -16.1), (7.6, -18.4), (3., -18.1), (-1., -14.)])]
    for name, mat, section in profiles:
        rings = []
        for i in range(61):
            u = sin((i/30-1)*pi/2)
            x = (16.9 if name == 'Smile' else 17.7)*u
            tip = sqrt(max(.003, 1-u**14))
            row = []
            for depth, height in section:
                a = (1-u*u)**1.31
                if name == 'Upper' and height > 0:
                    a = (1-u*u)**1.84
                z = z0+height*(.168*tip+.832*a)+2.18*u*u
                relief = depth*(1-.77*u*u)*tip+3.5*u*u
                row.append((x, d.front(x, z)-relief, z))
            rings.append(row)
        loft('Expression', 'Bill_'+name, rings, mat, 2)
    ell('Expression', 'Coral tongue', (0, -95.45, z0-10.33), (6.1, 3.9, 2.19), 'tongue')


def bez(points, t):
    a, b, c, e = points
    return a*(1-t)**3+b*(3*t*(1-t)**2)+c*(3*t*t*(1-t))+e*t**3


def feather(name, control, width, depth, finish, grooves):
    pts = list(map(Vector, control))
    rows, veins = [], [[] for _ in grooves]
    for i in range(35):
        t = .001+.998*i/34
        point = bez(pts, t)
        tangent = (bez(pts, t+.001)-bez(pts, t-.001)).normalized()
        lateral = tangent.cross(Y).normalized()
        outward = tangent.cross(lateral).normalized()
        bulge = sin(pi*t)**.65*(1-.34*t)
        rows.append([point+bulge*(lateral*width*cos(a*TAU/16)+outward*depth*sin(a*TAU/16)) for a in range(16)])
        if 1 < i < 34:
            for strand, offset in zip(veins, grooves):
                strand.append(point+bulge*(offset*width*lateral+.97*depth*sqrt(1-offset*offset)*outward))
    loft('Plume', name, rows, finish, 1)
    for j, strand in enumerate(veins):
        cord('Plume', f'{name} · barb {j}', strand, .19, 'primrose',
             radii=[sin(pi*(i+.1)/len(strand))**.55 for i in range(len(strand))])


def crest():
    for i, (tip, start, mid, width, depth) in enumerate([
        ((17, 7, 356), (-17, 4, 334), (0, 5, 355), 7.7, 5),
        ((28, 6, 352), (-6, 8, 352), (17, 8, 362), 7.2, 5.9),
        ((47, 5, 340), (2, 7, 354), (36, 7, 355), 10.3, 6.6),
        ((54, 4, 317), (8, 2, 349), (55, 1, 350), 9.2, 6),
        ((57, 3, 303), (29, 1, 343), (39, 3, 290), 8.9, 6.3),
        ((-9, -2, 342), (-8, 3, 319), (-14, -1, 330), 5., 4),
        ((39, -3, 349), (-3, -4, 346), (22, -2, 357), 7.5, 4.2),
        ((48, -4, 334), (1, -4, 346), (39, -3, 354), 8., 4),
        ((51, -4, 312), (11, -7, 346), (44, -5, 338), 8., 4.5),
        ((55, -3, 299), (12, -8, 335), (36, -3, 295), 5.6, 3.2),
        ((22, -6, 354), (-10, -4, 342), (12, -6, 352), 4.2, 3.4),
        ((49, 1, 308), (4, 7, 361), (50, 3, 318), 9.8, 5.2),
        ((43, -7, 320), (3, 3, 356), (46, -5, 327), 5.4, 4.1),
        ((10, 2, 357), (-17, 7, 332), (-7, 6, 350), 4.2, 4.2)]):
        root = (start[0], max(4.5, start[1]), start[2])
        feather(f'Plume {i+1:02}', [(0, 3.9, 299.7), root, mid, tip], width, depth,
                'down' if i not in (3, 5, 9, 11) else 'honey', (-.67, -.35, .05, .43))
    for i in range(8):
        x = (i-3.5)*3.29
        feather(f'Crown fringe {i}', [(x, -20.9, 321.1+.4*cos(i)), (x*.92-1, -24.5, 328+1.7*sin(i)),
                                      (x*.84+2, -16, 336), (x+10, -3, 338+2*sin(i))],
                3.85, 1.6, 'down', (-.24, .28))
    for s, side in d.SIDES:
        rows = []
        for j in range(35):
            t = j/34
            x = 5.12+20.7*t
            h = (5.45+8.25*sin(t*pi*.59)**1.8)*sqrt(max(.0001, 1-t**9))
            row = []
            for i in range(48):
                a = TAU*i/48
                tuck = 1-.55*(1-t)**1.6*cos(a*3)**8
                depth = (3.24+3.91*sin(pi*t))*(1-.19*t)*sqrt(max(.0002, 1-t**8))*tuck
                sweep = 4.6*max(0, (t-.49)/.51)**1.7
                row.append((s*(x-.85*sin(a)*sin(a)*t), -19.34-depth*(1-cos(a))+sweep,
                            d.BOW_Z+h*sin(a)+.84*t-s*1.34*t))
            rows.append(row)
        loft('Bow', 'Silk loop '+side, rows, 'petal', 2)
    cord('Bow', 'Lens trim', [(4.68*cos(t*TAU/48), -22.35, d.BOW_Z+4.68*sin(t*TAU/48)) for t in range(48)], .4, 'rose', True)
    cyl('Bow', 'Lens seat', (0, -17.84, d.BOW_Z), 4.47, .16, 'ink', Y, .04)
    ell('Bow', 'Camera glass', (0, -18.33, d.BOW_Z), (3.82, .50, 3.82), 'glass')
    ell('Bow', 'Lens glint', (-.94, -18.8, d.BOW_Z+.76), (.58, .11, .58), 'glint', 20)
    for i, (end, width) in enumerate([((-14, -31, 294), 3.3), ((-11, -34, 290), 3.6),
                                      ((-6, -39, 285.9), 3.7), ((-2, -38, 286.8), 3.65),
                                      ((1.9, -36, 290.5), 3.5), ((5.9, -33, 293), 3.1),
                                      ((8.8, -31, 294.8), 2.9)]):
        x = (i-3)*3.52
        feather(f'Curl {i}', [(x, -20, 305.3), (x*.57+1, -25.6, 307),
                              (x*1.1-7, -34.6, 299+.64*i), end], width, 2.5, 'down', (-.42, .18))


def build(out):
    for s, side in d.SIDES:
        eye(s, side, out)
    rouge()
    bill()
    crest()
