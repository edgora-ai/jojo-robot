"""Camera presets and live telemetry shared by the A3 GLFW viewer and recordings."""
from functools import lru_cache
import math
from pathlib import Path

import mujoco as mj
from PIL import Image, ImageDraw, ImageFont

from .model import A3, GUARD
from .tasks import DURATION, heading


VIEWS = ('follow', 'room', 'bow')
CYAN, YELLOW, RED, ROSE = '#60ebd6', '#ffd26a', '#ff8d7e', '#f27999'
INK, MUTED, RULE = '#f5f8fd', '#a6b7ca', '#294254'
CJK = next((path for path in ('/System/Library/Fonts/Hiragino Sans GB.ttc',
                             '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                             'C:/Windows/Fonts/msyh.ttc') if Path(path).is_file()), None)


@lru_cache(maxsize=12)
def font(size):
    return ImageFont.truetype(CJK, size) if CJK else ImageFont.load_default(size=size)


def camera(e, mode='follow', azimuth=145., elevation=-24., distance=.73):
    cam = mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    if mode == 'bow':
        cam.type = mj.mjtCamera.mjCAMERA_FIXED
        cam.fixedcamid = e.model.camera('bow').id
    elif mode == 'room':
        cam.lookat[:] = (0, 0, .04)
        cam.azimuth, cam.elevation, cam.distance = 90., -89.9, 3.4
    else:
        cam.lookat[:] = (*e.data.qpos[:2], .178)
        cam.azimuth, cam.elevation, cam.distance = azimuth, elevation, distance
    return cam


def options(proxies=False):
    opt = mj.MjvOption()
    opt.geomgroup[2], opt.geomgroup[3] = not proxies, proxies
    opt.flags[mj.mjtVisFlag.mjVIS_RANGEFINDER] = proxies
    opt.flags[mj.mjtVisFlag.mjVIS_CONTACTPOINT] = proxies
    return opt


def floor_plan(draw, e, yaw):
    def point(x, y):
        return 99+73*x, 207-73*y

    draw.rectangle((21, 129, 177, 285), fill='#192f42', outline=RULE)
    for box in e.task.obstacles:
        a = point(box.x-box.half_x, box.y+box.half_y)
        b = point(box.x+box.half_x, box.y-box.half_y)
        draw.rectangle((a, b), fill='#dd885c' if box.name in ('cabinet', 'sill', 'block') else '#537185')
    if e.policy.route:
        route = [point(*e.policy.start[:2]), *(point(*xy) for xy in e.policy.route)]
        draw.line(route, fill='#5ca69f', width=2)
        for p in route[1:]:
            draw.circle(p, 3, fill=CYAN)
    x, y = point(*e.data.qpos[:2])
    draw.circle((x, y), GUARD*73, outline=YELLOW, width=1)
    draw.circle((x, y), 4, fill=YELLOW)
    draw.line((x, y, x+17*math.cos(yaw), y-17*math.sin(yaw)), fill=YELLOW, width=2)


def support_plot(draw, e, yaw):
    d = e.data
    dx, dy = d.subtree_com[1, :2]-d.xpos[1, :2]
    dx += e.grade*d.subtree_com[1, 2]
    c, s = math.cos(yaw), math.sin(yaw)
    x, y = c*dx+s*dy, -s*dx+c*dy
    lg = A3['front_guards']['left_guard']['center']
    rg = A3['front_guards']['right_guard']['center']
    # Fit 5-point pentagon (front +44 mm, rear -92 mm -> 136 mm span) cleanly in y=[346..428] (82 px).
    scale = 76. / (1000*(e.cfg.trail + lg[0]))
    axle_y = 348 + 1000*lg[0]*scale
    def pt(px, py):
        return 99 - py*1000*scale, axle_y - px*1000*scale
    hull = [pt(0, -e.cfg.track/2), pt(rg[0], rg[1]), pt(lg[0], lg[1]), pt(0, e.cfg.track/2), pt(-e.cfg.trail, 0)]
    draw.polygon(hull, fill='#142d3b', outline='#7a4457', width=1)
    tri = [pt(0, e.cfg.track/2), pt(0, -e.cfg.track/2), pt(-e.cfg.trail, 0)]
    draw.polygon(tri, fill='#183b45', outline='#4c8f93', width=2)
    for p_xy, load in zip(tri, e.normal):
        draw.circle(p_xy, 4, fill=CYAN if load >= .01 else RED)
    for p_xy, load in zip([pt(lg[0], lg[1]), pt(rg[0], rg[1])], e.guard_normal):
        draw.circle(p_xy, 4, fill=ROSE if load >= .01 else '#55697a')
    draw.circle(pt(x, y), 4, fill=YELLOW)


def panel(e, view, *, paused=False, proxies=False, movie=False):
    img = Image.new('RGB', (320, 720), '#0e202f')
    draw = ImageDraw.Draw(img)

    def label(x, y, value, size=14, color=INK, right=False):
        draw.text((x, y), value, fill=color, font=font(size), anchor='rt' if right else 'lt')

    def tr(zh, en):
        return zh if CJK else en

    d, p = e.data, e.policy
    yaw = heading(d.qpos)
    status = 'PAUSE' if paused else 'LIVE'
    failures = []
    if e.done:
        failures = e.result()['failures']
        status = 'STOP' if failures else 'END'
    label(20, 19, 'JoJo  /  A3', 24, YELLOW)
    label(300, 25, 'REPLAY' if movie else status, 14, RED if failures else CYAN, True)
    task = e.task
    detail = {'push': f'{task.push_n:g} N', 'slope': f'{task.slope_deg:g} deg',
              'threshold': f'{task.threshold_mm:g} mm', 'brake': f'{task.delay_ms} ms',
              'grasp': f'{e.cfg.payload_kg*1000:.0f} g'}.get(task.name, '')
    label(20, 56, f'{task.name.upper()}  {detail}  /  {p.stage}' if p.stage != task.name else
          f'{task.name.upper()}  {detail}', 16)
    label(300, 56, f'{d.time:05.2f} s', 16, INK, True)
    draw.rectangle((20, 85, 300, 87), fill=RULE)
    draw.rectangle((20, 85, 20+280*min(1., d.time/DURATION[e.task.name]), 87), fill=CYAN)
    label(20, 101, tr('已知地图   /   2 m', 'Map   /   2 m'), 14, MUTED)
    label(300, 101, 'PROXIES' if proxies else view.upper(), 14, CYAN, True)
    floor_plan(draw, e, yaw)
    for i, (key, value) in enumerate([
        (tr('速度', 'Speed'), f'{math.hypot(*d.qvel[:2]):.3f} m/s'),
        (tr('航向', 'Heading'), f'{math.degrees(yaw):+.1f} deg'),
        (tr('物块抬升', 'Cube lift') if e.cube_start else tr('最小净距', 'Min gap'),
         f'{e.max_cube_lift*1000:.1f} mm' if e.cube_start else (f'{1000*e.min_gap:.1f} mm' if math.isfinite(e.min_gap) else '--'))
    ]):
        label(197, 130+55*i, key, 13, MUTED)
        label(197, 151+55*i, value, 16)
    draw.line((20, 302, 300, 302), fill=RULE)
    label(20, 316, tr('五点防倾 / 重心', '5-pt Guard / CoM'), 14, MUTED)
    margin = f'{e.min_margin*1000:.1f} mm' if math.isfinite(e.min_margin) else '--'
    label(300, 316, tr('余量 ', 'Min ')+margin, 14, RED if e.min_margin < .005 else CYAN, True)
    support_plot(draw, e, yaw)
    for i, (name, force) in enumerate(zip(tr('左右后防', 'LRBG'), (*e.normal, sum(e.guard_normal)))):
        label(197, 342+22*i, name, 13, MUTED)
        col = ROSE if (i == 3 and force >= .01) else (RED if (i < 3 and force < .01) else INK)
        label(300, 342+22*i, f'{force:.2f} N', 14, col, True)
    label(20, 440, tr('最大倾角', 'Peak tilt'), 14, MUTED)
    label(300, 440, f'{max(e.max_pitch, e.max_roll):.3f} deg', 15, INK, True)
    label(20, 466, tr('轮力矩 L / R', 'Torque L / R'), 14, MUTED)
    label(300, 466, '%+.1f  /  %+.1f mNm' % tuple(1000*d.actuator_force[:2]), 14, INK, True)
    draw.line((20, 495, 300, 495), fill=RULE)
    if failures:
        label(20, 510, failures[0], 14, RED)
    else:
        label(20, 510, tr('A3 抓握双臂  /  五点防倾 50mm 轮', 'A3 3-DOF arms  /  5-pt anti-tip'), 14, YELLOW)
    if view == 'bow':
        ranges = [d.sensor(s+'_range').data[0] for s in ('left', 'right')]
        text = tr('鞋前测距 L / R    ', 'Toe range L / R    ')
        text += '  /  '.join(f'{r:.2f} m' if r >= 0 else '--' for r in ranges)
    else:
        text = tr('1.85 kg · 80 mNm · 前防倾 3.4 mm', '1.85 kg · 80 mNm · 3.4 mm front guard')
    label(20, 536, text, 13, MUTED)
    if movie:
        rows = [tr('真摩擦柔垫夹爪抓举 50 g 方块', 'Real friction soft-jaw 50 g grasp') if e.cube_start else tr('绕柜导航 + 2-DOF 双臂挥动', 'Room route + 2-DOF expressive wave'),
                tr('零伪焊固定 / 力限 0.08 Nm', 'No fake weld / 0.08 Nm jaw limit') if e.cube_start else tr('三个路径点 / 非视觉导航', '3 waypoints / no SLAM'),
                tr('右臂俯仰/偏航 ', 'R Pitch/Yaw ') + (f'{math.degrees(d.qpos[13]):+.0f}/{math.degrees(d.qpos[14]):+.0f}°' if e.cfg.arms else '--'),
                'MuJoCo   /   2 ms   /   50 Hz']
    else:
        rows = [tr('1 演示   2 手动   3 制动   4 抓50g', '1 Demo   2 WASD   3 Brake   4 Grasp'),
                tr('5 4N推力  6 7°坡  7 3mm坎  8 挥臂', '5 4N Push 6 7°Slp 7 3mmSill 8 Wave'),
                tr('V 视角   C 碰撞体   拖动 / 滚轮', 'V View   C Proxies   Drag / scroll'),
                tr('空格 暂停     R 复位     Esc 退出', 'Space Pause    R Reset    Esc Exit')]
    for i, text in enumerate(rows):
        label(20, 578+33*i, text, 14, INK if not i else MUTED)
    return img
