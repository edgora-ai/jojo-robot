"""Fitted dress panels, acoustic grille and three separately editable tulle layers."""
from math import asin, atan2, cos, pi, sin, sqrt
import bpy
from mathutils import Vector

import design as d
from forms import TAU, Y, cord, cyl, loft, paint, surface


def neckline(a):
    t = max(0, (abs(sin(a))-.22)/.78)
    h = 160+33*t**.9
    if cos(a) < 0:
        h = 181+12*sin(a)**2
    return h


def panel(rear):
    group = 'Hatch' if rear else 'Bodice'
    verts, faces = [], []
    for j in range(41):
        z0 = min(154.6, 120+j*1.73)
        cut = d.SEAM+(.2 if rear else -.2)
        row = []
        for i in range(145):
            a = 0.
            z = z0
            # Parameterise the seam in Y so it coincides with the real removable cover.
            for _ in range(5):
                r = d.radius(z)+.72
                edge = pi/2+asin(cut/r)
                if rear:
                    a = edge+(TAU-2*edge)*i/144
                else:
                    port = asin(21.6/r)
                    if abs(i-72) <= 16:
                        a = (i-72)*port/16
                    else:
                        a = (1 if i > 72 else -1)*(port+(abs(i-72)-16)*(edge-port)/56)
                top = neckline(a)
                if not rear and cos(a) > 0:
                    dx = r*sin(abs(a)-pi/2+d.SHOULDER_ANGLE*pi/180)
                    if abs(dx) < 10:
                        top = min(top, d.SHOULDER_Z-sqrt(100-dx*dx))
                if j > 20:
                    z = 154.6+(top-154.6)*(j-20)/20
            row.append((r*sin(a), -r*cos(a), z))
            if i and j and (rear or not (7 <= j <= 20 and 56 < i <= 88)):
                q = j*145+i
                faces.append((q-146, q-145, q, q-1))
        verts.extend(row)
    ob = surface(group, 'Bodice rear' if rear else 'Bodice front', verts, faces, 'bodice')
    so = ob.modifiers.new('Facing', 'SOLIDIFY')
    so.thickness = .55
    if rear:
        for s, side in d.SIDES:
            tool = cyl('Hole tools', 'Driver clearance '+side, (s*49, 69, 148), 3.45, 32, 'ink', Y, 0)
            tool.hide_render = True
            tool.hide_set(True)
            hole = ob.modifiers.new('Lower hatch access '+side, 'BOOLEAN')
            hole.operation, hole.object = 'DIFFERENCE', tool
    cord(group, 'Folded edge', row, .66, 'piping')


def audio():
    def project(x, z, lift=1.62):
        return (x, d.front(x, z)-lift, z)

    def rim(t, scale, lift):
        u, v = cos(t), sin(t)
        r = scale/(abs(u)**4+abs(v)**4)**.25
        return project(24.6*r*u*(1+.105*r*v), 141.4+16.6*r*v, lift)

    v, f, boundary = [], [], []
    cols, rows = 14, 7
    w, h = 2.96, 2.86
    for row in range(rows):
        for col in range(cols):
            x, z = (col-6.5)*w, 143+(row-3)*h
            start = len(v)
            for i in range(16):
                a = TAU*i/16
                q = .5/max(abs(sin(a)), abs(cos(a)))
                xx, zz = x+w*q*cos(a), z+h*q*sin(a)
                v.append(project(xx, zz))
                if abs(abs(xx)-cols*w/2) < 1e-5 or abs(abs(zz-143)-rows*h/2) < 1e-5:
                    boundary.append((atan2((zz-143)/10, xx/20), start+i))
            if abs(x) > 18 and abs(z-143) > 7:
                f.append(tuple(range(start, start+16)))
                continue
            for i in range(16):
                a = TAU*i/16
                v.append(project(x+.24*(-1)**row+.79*cos(a), z+.79*sin(a)))
            for i in range(16):
                a, b = start+i, start+(i+1)%16
                f.append((a, b, b+16, a+16))
    edges = {round(t, 5): i for t, i in boundary}
    angles = sorted(edges)
    previous = [edges[t] for t in angles]
    for step in range(1, 7):
        new = []
        for t in angles:
            p = Vector(v[edges[t]]).lerp(Vector(rim(t, 1., 1.62)), step/6)
            new.append(len(v))
            v.append(project(p.x, p.z))
        for i in range(len(new)):
            f.append((previous[i-1], new[i-1], new[i], previous[i]))
        previous = new
    o = surface('Bodice', 'Perforated acoustic grille', v, f, 'mesh', merge=True)
    so = o.modifiers.new('Perforated sheet', 'SOLIDIFY')
    so.thickness = .62
    o['holes'] = cols*rows-4
    for name, scale, lift, radius, mat in [('Gasket', 1.015, 1.46, 1.23, 'ink'), ('Roundover', 1., 2.15, .8, 'metal')]:
        cord('Bodice', name, [rim(TAU*i/112, scale, lift) for i in range(112)], radius, mat, True)
    rings = [[rim(TAU*i/96, r, .44) for i in range(96)] for r in (.0001, .25, .55, .85, 1)]
    loft('Bodice', 'Acoustic cloth', rings, 'felt', 0, caps=False)


def gauze(name, shade, transmission):
    mat = paint(name, shade, .61, spec=.23)
    nodes, links = mat.node_tree.nodes, mat.node_tree.links
    p = nodes['Principled BSDF']
    p.inputs['Sheen Weight'].default_value = .34
    tex = nodes.new('ShaderNodeTexCoord')
    warp = nodes.new('ShaderNodeMath')
    warp.operation = 'MULTIPLY'
    for i, axis in enumerate(('X', 'Y')):
        wave = nodes.new('ShaderNodeTexWave')
        wave.wave_type, wave.bands_direction = 'BANDS', axis
        wave.inputs['Scale'].default_value = (153, 20)[i]
        links.new(tex.outputs['UV'], wave.inputs['Vector'])
        links.new(wave.outputs['Fac'], warp.inputs[i])
    bump = nodes.new('ShaderNodeBump')
    bump.inputs['Strength'].default_value = .21
    bump.inputs['Distance'].default_value = .085
    links.new(warp.outputs[0], bump.inputs['Height'])
    links.new(bump.outputs[0], p.inputs['Normal'])
    mix = nodes.new('ShaderNodeMixShader')
    holes = nodes.new('ShaderNodeMath')
    holes.operation = 'MULTIPLY_ADD'
    holes.inputs[1].default_value = .59
    holes.inputs[2].default_value = transmission-.16
    links.new(warp.outputs[0], holes.inputs[0])
    links.new(holes.outputs[0], mix.inputs[0])
    links.new(p.outputs[0], mix.inputs[1])
    links.new(nodes.new('ShaderNodeBsdfTransparent').outputs[0], mix.inputs[2])
    links.new(mix.outputs[0], nodes['Material Output'].inputs[0])
    return name


def tutu():
    n, steps = 384, 45
    for layer, (name, end, shade, transmission) in enumerate([
            ('Petticoat', 41, 'ED559E', .44), ('Organza', 45, 'FF66B0', .51), ('Mist', 44, 'FF89C6', .65)]):
        rows = []
        for j in range(end+1):
            t = j/steps
            row = []
            for i in range(n):
                a = TAU*i/n
                phi = 9*a+.41*sin(3*a-.1)+.24*sin(5*a+.2)-3.17+.63*t
                fold = sin(phi)+.13*sin(2*phi+.25)+.15*sin(17*a-.4)
                gather = sin(34*a+.94*sin(7*a)+.33)+.43*sin(51*a+.35)
                fullness = (1+.11*sin(5*a-.7)+.15*cos(3*a))
                # A shared radial grid and a positive gap keep the three gauze sheets ordered.
                r = 79.95+71.05*t**1.05+4.85*t*fold+2.1*sin(3*a)*t
                gap = 1.95+t*(5.75+4.7*cos(phi+.3)+sin(15*a))
                lift = (1-cos(a))*20+7*sin(a)**2-5.4*(.5+.5*cos(a))**3
                z = (117.6+(layer-1)*gap+(lift-32.5)*t**1.37+14.9*t**1.32*fold*fullness
                     +gather*(5.41*sin(pi*t)**.67+.55*(1-t))+2.2*sin(pi*t))
                row.append((r*sin(a), -r*cos(a), z))
            rows.append(row)
        ob = loft('Tulle', name, rows, gauze(name, shade, transmission), 1, caps=False)
        uv = ob.data.uv_layers.new()
        for poly in ob.data.polygons:
            for li in poly.loop_indices:
                idx = ob.data.loops[li].vertex_index
                u = (idx % n)/n
                if not idx % n and poly.index % n == n-1:
                    u = 1.
                uv.data[li].uv = (u, (idx//n)/steps)
        cord('Tulle', name+' rolled edge', rows[-1][::2], .29, name, True)
    belt = []
    for r, z in [(77.8, 115.7), (78, 114.3), (80.5, 114.3), (82., 115.4), (83.3, 125.8),
                 (83.1, 126.9), (81.5, 127.1), (81.1, 125.7), (79.3, 120.)]:
        belt.append([(r*sin(TAU*i/128), -r*cos(TAU*i/128), z) for i in range(128)])
    loft('Tulle', 'Waistband', belt, 'rose', 2, cyclic=True)


def build():
    panel(False)
    panel(True)
    audio()
    tutu()
