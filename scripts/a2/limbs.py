"""Rigid shoulder assemblies and the split skate fairings."""
from math import cos, sin, radians
import bpy
from mathutils import Vector

import design as d
from forms import TAU, X, Y, Z, block, control, cyl, ell, group, link_block, loft, rod


def collar(g, name, p, u, v, inner, outer, length, edge, mat):
    axis = u.cross(v)
    profile = [(inner, -length/2), (inner+edge, -length/2), (outer-edge, -length/2),
               (outer, -length/2+edge), (outer, length/2-edge), (outer-edge, length/2),
               (inner+edge, length/2), (inner, length/2), (inner, 0)]
    rings = [[p+axis*h+r*(u*cos(t*TAU/64)+v*sin(t*TAU/64)) for t in range(64)] for r, h in profile]
    loft(g, name, rings, mat, 2, cyclic=True)


def arm(s, side):
    g = 'Arm_'+side
    out, tang = map(Vector, d.shoulder(s))
    a = out*96+Z*d.SHOULDER_Z
    elbow = Vector((s*102, -39, 196.8))
    wrist = Vector((s*122, -40, 222.1))
    rings = []
    for r, depth in [(18.2, 85.5), (19.4, 87.1), (19., 89.6), (16., 91.4),
                     (12.5, 92), (11.3, 92), (8., 90.8), (7.8, 86)]:
        rings.append([out*depth+Z*d.SHOULDER_Z+r*(cos(t*TAU/80)*tang+sin(t*TAU/80)*Z) for t in range(80)])
    loft('Mounts', 'Shoulder fairing '+side, rings, 'sun', 2, cyclic=True)
    collar('Mounts', 'Shoulder seat '+side, a-out*3, tang, Z, 7.05, 11.45, 2.9, .54, 'ink')
    collar('Mounts', 'Bearing '+side, a-out*1.05, tang, Z, 4.35, 9.85, .96, .16, 'metal')
    cyl(g, 'Pivot '+side, a+out*1.96, 8.4, 3.92, 'ink', out, .67)
    cyl(g, 'Rotor '+side, a+out*3.93, 6.88, .87, 'silver', out, .28)
    cyl(g, 'Pivot socket '+side, a+out*4.45, 2.23, .62, 'ink', out, .16, 6)
    u = (elbow-a).normalized()
    rod(g, 'Humerus '+side, a+u*4.75, elbow, 5.4, 'ink')
    rod(g, 'Titanium stem '+side, a+u*7, elbow-u*4, 6.24, 'metal', .83)
    rod(g, 'Cuff '+side, elbow-u*9.6, elbow-u*8.1, 6.37, 'silver')
    cyl(g, 'Elbow '+side, elbow, 7.26, 13.2, 'ink', Y, 1.1)
    for k in [-1, 1]:
        cyl(g, 'Elbow cap '+side, elbow+k*6.91*Y, 5.91, 1.4, 'metal', Y, .36)
        cyl(g, 'Knuckle '+side, elbow+k*7.62*Y, 2.28, .78, 'ink', Y, .18, 6)
    axis = (wrist-elbow).normalized()
    lateral = Vector((s*axis.z, 0, -s*axis.x)).normalized()
    rod(g, 'Forearm member '+side, elbow+axis*4, wrist+axis*5, 4.42, 'ink')
    link_block(g, 'Satin bracer '+side, elbow+axis*5.9, wrist-axis*1.3, 14.3, 14.45, 'silver', 3.4)
    rod(g, 'Sleeve seal '+side, elbow+axis*5.85, elbow+axis*7.3, 6.66, 'metal', .35)
    rod(g, 'Sleeve tip '+side, wrist-axis*2.4, wrist-axis*1.1, 6.51, 'metal', .33)
    rod(g, 'Wrist band '+side, wrist+axis*.1, wrist+axis*2.35, 5.04, 'silver', .46)
    c = wrist+axis*7.4
    link_block(g, 'Palm '+side, c-axis*4.4, c+axis*4.4, 15.2, 10.3, 'metal', 1.88)
    for f in (-1, 1):
        start = c+lateral*f*5.21+axis*1.65
        mid = start+lateral*f*3.57+axis*7.31
        end = mid-lateral*f*1.62+axis*7.71
        link_block(g, 'Finger '+side, start-axis, mid+axis, 5.86, 8.17, 'silver', 1.44)
        link_block(g, 'Rounded end '+side, mid-axis, end+axis, 5.12, 7.22, 'silver', 1.75)
        cyl(g, 'Stud '+side, mid-4.08*Y, 1.79, 1.34, 'metal', Y, .3)
        link_block(g, 'Soft liner '+side, mid-lateral*f*2.37, end-lateral*f*2.2, 1.73, 6.4, 'ink', .79)
    ctrl = control('CTRL_Swing_'+side, a, list(group(g).objects), 1, out)
    limit = ctrl.constraints.new('LIMIT_ROTATION')
    limit.use_limit_y, limit.owner_space = True, 'LOCAL'
    limit.min_y, limit.max_y = map(radians, d.SWING)


def boot(s, side):
    g = 'Shoes'
    x = s*34
    dy = d.DRIVE_Y - (-22.)
    rows = []
    for z, rad in [(58.6, 11.32), (58.6, 13.1), (59.3, 16.4), (63.2, 20.2), (70, 23.5),
                   (78, 24.9), (86, 24.9), (89.9, 23.5), (89.9, 11.32), (88, 11.32), (60, 11.32)]:
        rows.append([(x+rad*sin(a*TAU/96), d.ANKLE_Y-rad*cos(a*TAU/96), z) for a in range(96)])
    loft(g, 'Thigh '+side, rows, 'honey', 2, cyclic=True)
    collar(g, 'Ankle band '+side, Vector((x, d.ANKLE_Y, 53.1)), X, Y, 11.16, 13.9, 3.6, .62, 'metal')
    collar(g, 'Ankle lip '+side, Vector((x, d.ANKLE_Y, 58.1)), X, Y, 11.16, 12.6, 1.05, .2, 'brass')
    # The toes sit in front of the motor cradle; the outboard toe is the wheel arch.
    block(g, 'Instep '+side, (s*32.5, -4.8+dy, 36), (25.2, 18.55, 17.8), 'mandarin', 6.3)
    cap = []
    for z, width, length, shift, exp in [(42.8, 20.9, 34.6, 0, 5), (44, 22.4, 36.4, 0, 5),
                                          (47, 22.2, 36.5, 0, 5), (49.3, 21.2, 35.5, 0, 5),
                                          (51.1, 17, 26, 3, 3), (52.1, 13.5, 14, 7, 2)]:
        row = []
        for i in range(80):
            t = i*TAU/80
            k = (abs(sin(t))**exp+abs(cos(t))**exp)**(-1/exp)
            row.append((s*(36.5-2.5*shift/7+width*k*sin(t)), d.DECK_Y+shift-length*k*cos(t), z))
        cap.append(row)
    loft(g, 'Spat '+side, cap, 'mandarin', 2, caps=False)
    for i, (xx, reach, drop) in enumerate([(22.1, 0, 0), (38, 2.2, 2.1)]):
        toe = []
        for y, z, w, h in [(-30, 44, 5, 2.1), (-38, 44.8, 8, 5.1), (-46, 42, 9.3, 8.5),
                          (-51, 37.9, 9.6, 10), (-55, 35.1, 8.6, 7.4), (-58, 33.5, 6.1, 4), (-59, 33, 2.1, .95)]:
            t = (-30-y)/29
            toe.append([(s*(xx+(1-i)*3.2*(1-t)+w*sin(a*TAU/48)), y+dy-t*reach,
                         z-t*drop+h*cos(a*TAU/48)) for a in range(48)])
        loft(g, f'Toe lobe {side}{i}', toe, 'mandarin', 2)
    brow = []
    for j in range(25):
        t = j/24
        theta = -.073+t*1.83
        row = []
        for i in range(40):
            a = TAU*i/40
            taper = 1-.82*(1-t)**20
            depth = 2.45+3.68*(1-t)**2
            r = 22.95+depth*(1+taper*cos(a))
            bow = theta+.085*(1-t)**7*sin(a)**2
            row.append((s*(53.85+8.13*taper*sin(a)), d.DRIVE_Y-r*cos(bow), d.DRIVE_R+r*sin(bow)))
        brow.append(row)
    loft(g, 'Outer toe '+side, brow, 'mandarin', 2)
    ell(g, 'Heel pad '+side, (x, 2., 37.25), (17.2, 9.3, 7.7), 'mandarin')
    for name, center, radius in [('Drive', (s*d.DRIVE_X, d.DRIVE_Y, d.DRIVE_R), d.DRIVE_R), *d.rollers(s)]:
        axis = X*s*(1 if name in ('Drive', 'HeelOut') else -1)
        c = Vector(center)
        wheel = [bpy.data.objects[name+'_'+side]]
        for label, r, inset, depth, mat in [('Recess', .728, 3.81, .62, 'ink'), ('Hub', .594, 4.38, .52, 'metal'),
                                           ('Core', .41, 4.88, .48, 'ink'), ('Cap', .182, 5.4, .56, 'brass')]:
            wheel.append(cyl(g, name+' '+label+' '+side, c+axis*inset, radius*r, depth, mat, X, .18))
        if name == 'Drive':
            control('Roll_'+side, c, wheel, 0)


def build():
    for s, side in d.SIDES:
        arm(s, side)
        boot(s, side)
