"""Articulated 3-DOF arms (shoulder pitch, shoulder yaw, active 2-finger soft gripper) and A3 Ø50 mm skate fairings."""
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
    g_p, g_y = 'ArmPitch_'+side, 'ArmYaw_'+side
    g_a, g_b = 'ArmGripA_'+side, 'ArmGripB_'+side
    out = Vector((s, 0., 0.))
    tang = Vector((0., -1., 0.))  # forward
    p_mount = Vector((s*84.9, d.SHOULDER_Y, d.SHOULDER_Z))
    p_pitch = Vector((s*d.PITCH_X, d.SHOULDER_Y, d.SHOULDER_Z))
    p_yaw = Vector((s*d.YAW_X, d.SHOULDER_Y, d.SHOULDER_Z))
    elbow = Vector((s*124., -46., 199.))
    wrist = Vector((s*132., -82., 224.))

    # Fixed shoulder fairing seated on the egg shell along lateral X axis.
    rings = []
    for r, depth in [(18.0, 81.5), (19.2, 83.2), (18.8, 86.0), (15.8, 88.2),
                     (12.4, 89.2), (11.2, 89.2), (8.0, 87.8), (7.8, 83.0)]:
        rings.append([Vector((s*depth, d.SHOULDER_Y, d.SHOULDER_Z))
                      + r*(cos(t*TAU/80)*tang + sin(t*TAU/80)*Z) for t in range(80)])
    loft('Mounts', 'Shoulder fairing '+side, rings, 'sun', 2, cyclic=True)
    collar('Mounts', 'Shoulder seat '+side, p_pitch - out*4.0, tang, Z, 7.05, 11.45, 2.9, .54, 'ink')
    collar('Mounts', 'Bearing '+side, p_pitch - out*2.05, tang, Z, 4.35, 9.85, .96, .16, 'metal')

    # Link 1 (Pitch): rotates around lateral X axis; houses compact XL330 yaw clevis.
    cyl(g_p, 'Pivot '+side, p_pitch + out*1.2, 8.4, 3.8, 'ink', out, .65)
    cyl(g_p, 'Rotor '+side, p_pitch + out*3.5, 6.9, 1.0, 'silver', out, .28)
    block(g_p, 'YawClevis '+side, (p_pitch + p_yaw)/2 + out*1.0, (16.0, 17.5, 18.0), 'servo', 2.4)
    cyl(g_p, 'YawBossTop '+side, p_yaw + Z*9.5, 6.2, 2.6, 'metal', Z, .35)
    cyl(g_p, 'YawBossBot '+side, p_yaw - Z*9.5, 6.2, 2.6, 'metal', Z, .35)

    # Link 2 (Yaw): rotates around vertical Z axis; upper arm + forearm + gripper housing + palm.
    cyl(g_y, 'YawHub '+side, p_yaw, 7.4, 15.6, 'ink', Z, .8)
    u1 = (elbow - p_yaw).normalized()
    rod(g_y, 'Humerus '+side, p_yaw + u1*4.5, elbow, 5.4, 'ink')
    rod(g_y, 'Titanium stem '+side, p_yaw + u1*6.5, elbow - u1*3.5, 6.2, 'metal', .8)
    rod(g_y, 'Cuff '+side, elbow - u1*8.5, elbow - u1*7.0, 6.4, 'silver')
    cyl(g_y, 'Elbow '+side, elbow, 7.2, 13.2, 'ink', X, 1.1)
    for k in (-1, 1):
        cyl(g_y, 'Elbow cap '+side, elbow + k*6.9*X, 5.8, 1.4, 'metal', X, .35)
        cyl(g_y, 'Knuckle '+side, elbow + k*7.6*X, 2.2, .78, 'ink', X, .18, 6)
    axis = (wrist - elbow).normalized()
    lateral = axis.cross(Z).normalized()  # horizontal opening axis between the 2 fingers
    grip_normal = lateral.cross(axis).normalized()  # hinge axis of the two opposing fingers
    rod(g_y, 'Forearm member '+side, elbow + axis*4., wrist + axis*5., 4.6, 'ink')
    link_block(g_y, 'Satin bracer '+side, elbow + axis*5.5, wrist - axis*1.5, 15.2, 15.0, 'silver', 3.2)
    rod(g_y, 'Sleeve seal '+side, elbow + axis*5.4, elbow + axis*6.9, 6.8, 'metal', .35)
    rod(g_y, 'Sleeve tip '+side, wrist - axis*2.4, wrist - axis*1.0, 6.6, 'metal', .33)
    rod(g_y, 'Wrist band '+side, wrist + axis*.1, wrist + axis*2.4, 5.2, 'silver', .46)
    palm_c = wrist + axis*7.4
    link_block(g_y, 'Palm '+side, palm_c - axis*4.5, palm_c + axis*4.5, 22.0, 11.2, 'metal', 1.9)

    # Link 3A & 3B (Active 2-finger soft-lined compliant gripper).
    grip_ctrls = []
    for f, fg, suffix in ((1, g_a, 'A'), (-1, g_b, 'B')):
        piv = palm_c + lateral*f*9.8 + axis*3.0
        mid = piv + lateral*f*4.0 + axis*11.5
        end = mid - lateral*f*2.6 + axis*12.5
        cyl(fg, f'FingerPin_{suffix} '+side, piv, 2.4, 11.4, 'metal', grip_normal, .25)
        link_block(fg, f'Finger_{suffix} '+side, piv, mid + axis*1.2, 5.6, 8.6, 'silver', 1.4)
        link_block(fg, f'FingerTip_{suffix} '+side, mid - axis*.5, end + axis*.8, 5.0, 7.6, 'silver', 1.6)
        # Soft silicone inner grip pad facing object between jaws
        pad_a = piv + axis*5.0 - lateral*f*0.6
        pad_b = end - axis*1.0 - lateral*f*2.2
        link_block(fg, f'SoftPad_{suffix} '+side, pad_a, pad_b, 2.8, 7.6, 'ink', .8)
        # Positive local Y rotation on GripA/GripB opens both fingers symmetrically!
        hinge_axis = grip_normal * (-f)
        gc = control(f'CTRL_Grip{suffix}_{side}', piv, list(group(fg).objects), 1, hinge_axis)
        lim = gc.constraints.new('LIMIT_ROTATION')
        lim.use_limit_y, lim.owner_space = True, 'LOCAL'
        lim.min_y, lim.max_y = map(radians, d.GRIP_RANGE)
        grip_ctrls.append(gc)

    # Assemble hierarchical rig: CTRL_Pitch -> CTRL_Yaw -> (CTRL_GripA, CTRL_GripB).
    # Pitch axis: local Y aligned with robot +Y (= +X in Blender for right-handed forward pitch: wait, +X in Blender!).
    # Using normal = (1, 0, 0) sets local Y along +X in Blender (robot +Y); positive pitch raises arms forward-up!
    yaw_axis = Vector((0., 0., -s))  # positive yaw sweeps BOTH left & right arms INWARD toward chest!
    ctrl_yaw = control('CTRL_Yaw_'+side, p_yaw, list(group(g_y).objects), 1, yaw_axis)
    lim_y = ctrl_yaw.constraints.new('LIMIT_ROTATION')
    lim_y.use_limit_y, lim_y.owner_space = True, 'LOCAL'
    lim_y.min_y, lim_y.max_y = map(radians, d.YAW_RANGE)

    for gc in grip_ctrls:
        datum = gc.parent
        datum.parent = ctrl_yaw
        datum.matrix_parent_inverse = ctrl_yaw.matrix_world.inverted()

    pitch_axis = Vector((-1., 0., 0.))  # positive rotation raises forward arm UP (+Z)!
    ctrl_pitch = control('CTRL_Pitch_'+side, p_pitch, list(group(g_p).objects), 1, pitch_axis)
    lim_p = ctrl_pitch.constraints.new('LIMIT_ROTATION')
    lim_p.use_limit_y, lim_p.owner_space = True, 'LOCAL'
    lim_p.min_y, lim_p.max_y = map(radians, d.PITCH_RANGE)

    yaw_datum = ctrl_yaw.parent
    yaw_datum.parent = ctrl_pitch
    yaw_datum.matrix_parent_inverse = ctrl_pitch.matrix_world.inverted()


def boot(s, side):
    g = 'Shoes'
    x = s*34
    dz = d.DECK_Z - 46.25  # +8.0 mm vertical lift for Ø50 mm drive wheels
    dy = d.DRIVE_Y - (-22.)  # -6.0 mm forward shift
    rows = []
    for z, rad in [(62.0, 11.32), (62.0, 13.1), (62.8, 16.4), (66.5, 20.2), (72.5, 23.5),
                   (79.5, 24.9), (86.5, 24.9), (89.9, 23.5), (89.9, 11.32), (88, 11.32), (63.5, 11.32)]:
        rows.append([(x+rad*sin(a*TAU/96), d.ANKLE_Y-rad*cos(a*TAU/96), z) for a in range(96)])
    loft(g, 'Thigh '+side, rows, 'honey', 2, cyclic=True)
    collar(g, 'Ankle band '+side, Vector((x, d.ANKLE_Y, 58.0)), X, Y, 11.16, 13.9, 3.2, .55, 'metal')
    collar(g, 'Ankle lip '+side, Vector((x, d.ANKLE_Y, 61.6)), X, Y, 11.16, 12.6, 1.0, .18, 'brass')
    # Boot shell wraps cleanly over Deck (X=18..52, Y=-78..+19, Z=52.5..56.0) and Ø50 mm wheel arch.
    block(g, 'Instep '+side, (s*34.5, -5.0+dy, 42.5), (24.0, 20.0, 19.0), 'mandarin', 6.0)
    cap = []
    for z, width, length, shift, exp in [(51.2, 18.0, 49.0, 0, 5), (52.6, 19.2, 50.5, 0, 5),
                                          (55.4, 19.0, 50.6, 0, 5), (57.6, 18.0, 49.0, 0, 5),
                                          (59.4, 15.0, 38.0, 4, 3), (60.4, 12.0, 22.0, 9, 2)]:
        row = []
        for i in range(80):
            t = i*TAU/80
            k = (abs(sin(t))**exp+abs(cos(t))**exp)**(-1/exp)
            row.append((s*(d.DECK_X - 1.5*shift/9 + width*k*sin(t)), d.DECK_Y + shift - length*k*cos(t), z))
        cap.append(row)
    loft(g, 'Spat '+side, cap, 'mandarin', 2, caps=False)
    for i, (xx, reach, drop) in enumerate([(22.5, 0, 0), (37.5, 2.2, 2.1)]):
        toe = []
        for y, z, w, h in [(-60, 52.5, 5, 2.1), (-68, 53.2, 7.6, 5.1), (-76, 50.5, 8.8, 8.2),
                          (-82, 46.5, 9.0, 9.5), (-86, 43.8, 8.0, 7.0), (-89, 42.0, 5.8, 3.8), (-90, 41.5, 2.0, .9)]:
            t = (-60-y)/30
            toe.append([(s*(xx+(1-i)*2.8*(1-t)+w*sin(a*TAU/48)), y-t*reach,
                         z-t*drop+h*cos(a*TAU/48)) for a in range(48)])
        loft(g, f'Toe lobe {side}{i}', toe, 'mandarin', 2)
    # Outboard arch follows the Ø50 mm drive wheel (DRIVE_R = 25, Mudguard outer = 29.5).
    brow = []
    for j in range(25):
        t = j/24
        theta = -.073+t*1.83
        row = []
        for i in range(40):
            a = TAU*i/40
            taper = 1-.82*(1-t)**20
            depth = 2.45+3.68*(1-t)**2
            r = (d.DRIVE_R + 3.0) + depth*(1+taper*cos(a))
            bow = theta+.085*(1-t)**7*sin(a)**2
            row.append((s*(d.DRIVE_X + 8.6*taper*sin(a)), d.DRIVE_Y-r*cos(bow), d.DRIVE_R+r*sin(bow)))
        brow.append(row)
    loft(g, 'Outer toe '+side, brow, 'mandarin', 2)
    ell(g, 'Heel pad '+side, (x, 6., 45.25), (16.5, 9.0, 7.5), 'mandarin')
    for name, center, radius in [('Drive', (s*d.DRIVE_X, d.DRIVE_Y, d.DRIVE_R), d.DRIVE_R), *d.rollers(s)]:
        axis = X*s*(1 if name in ('Drive', 'HeelOut') else -1)
        c = Vector(center)
        wheel = [bpy.data.objects[name+'_'+side]]
        half_w = d.DRIVE_W/2 if name == 'Drive' else 3.5
        for label, r, inset, depth, mat in [('Recess', .728, half_w+.31, .62, 'ink'),
                                           ('Hub', .594, half_w+.88, .52, 'metal'),
                                           ('Core', .41, half_w+1.38, .48, 'ink'),
                                           ('Cap', .182, half_w+1.90, .56, 'brass')]:
            wheel.append(cyl(g, name+' '+label+' '+side, c+axis*inset, radius*r, depth, mat, X, .18))
        if name == 'Drive':
            control('Roll_'+side, c, wheel, 0)


def build():
    for s, side in d.SIDES:
        arm(s, side)
        boot(s, side)
