"""Make review sheets from the saved renders and measured A3 geometry."""
import argparse
from functools import lru_cache
import hashlib
import json
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

import design as d

PAPER, INK, MUTED = '#FAF8F5', '#282138', '#645D71'
ROSE, TEAL, RULE = '#BA3265', '#076963', '#DED9D4'


@lru_cache(None)
def font(size, bold):
    return ImageFont.truetype('/System/Library/Fonts/Hiragino Sans GB.ttc', size, index=2 if bold else 0)


def text(draw, xy, label, size, color=INK, bold=False, anchor='lm'):
    draw.text(xy, label, font=font(size, bold), fill=color, anchor=anchor)


def photo(sheet, path, x, y, size):
    with Image.open(path) as im:
        if im.width != im.height:
            raise ValueError(f'Expected square render: {path}')
        scaled = im.convert('RGBA').resize((size, size), Image.Resampling.LANCZOS)
    sheet.paste(scaled, (x, y), scaled)


def save(sheet, path):
    with path.open('xb') as f:
        sheet.save(f, 'PNG')
    with Image.open(path) as img:
        img.verify()


def comparison(folder, checks):
    image = Image.new('RGB', (2520, 1820), PAPER)
    draw = ImageDraw.Draw(image)
    text(draw, (60, 77), 'JoJo   /   A3      交互双臂 + 五点防倾底盘', 56, bold=True)
    width, depth, height = checks['size_xyz_mm']
    text(draw, (2460, 86), f'宽 {width:.1f}    深 {depth:.1f}    高 {height:.1f} mm', 32, MUTED, anchor='rm')
    for i, (src, title, detail) in enumerate([
            (d.ROOT/'output/jojo_a2/hero.png', 'A2  稳定底盘', '单轴摆臂 · 轴后 93 · 150 g 配重'),
            (d.ART, '原始效果图', '造型参考，非尺寸图'),
            (folder/'hero.png', 'A3  抓握防倾版', '3-DOF 柔垫夹爪 · 50 mm 轮 · 防倾球')]):
        x = 60+810*i
        photo(image, src, x, 149, 780)
        text(draw, (x, 974), title, 38, ROSE if i == 2 else INK, True)
        text(draw, (x+780, 975), detail, 26, MUTED, anchor='rm')
    draw.line((60, 1036, 2460, 1036), RULE, 2)
    for i, (view, title) in enumerate([('front', '正面'), ('side', '侧面'), ('back', '背面'),
                                       ('quarter', '斜前方'), ('core', '内部与五点底盘')]):
        x = 60+i*486
        photo(image, folder/f'{view}.png', x, 1070, 456)
        text(draw, (x+228, 1568), title, 31, INK, True, 'mm')
    draw.line((60, 1623, 2460, 1623), RULE, 2)
    for i, (title, detail) in enumerate([
            ('3 自由度抓握臂', '肩俯仰 90° + 偏航 75° + 双指柔垫夹爪，可抓 50 g 轻物。'),
            ('五点防倾 + 50 mm 轮', '前防倾球 3.4 mm 离地挡住 4–5 N 推力；可爬 3 mm 门槛。'),
            ('诚实边界', '仍属估值刚体仿真；未完成实机称重、线束与儿童认证。')]):
        x = 60+810*i
        text(draw, (x, 1684), title, 34, TEAL, True)
        text(draw, (x, 1744), detail, 29)
    save(image, folder/'design_board.png')


def layout(folder, checks, cad):
    image = Image.new('RGB', (2200, 1440), PAPER)
    draw = ImageDraw.Draw(image)
    text(draw, (56, 75), 'JoJo   /   A3      五点防倾底盘与双臂布局', 50, bold=True)
    text(draw, (2144, 77), '单位：mm      坐标：-Y 朝前，Z 向上', 29, MUTED, anchor='rm')
    draw.line((56, 137, 2144, 137), RULE, 2)
    photo(image, folder/'core.png', 56, 180, 972)
    text(draw, (56, 1213), f'01    透明外壳   /   {checks["matched_step_parts"]} 个 STEP 实体', 37, TEAL, True)
    text(draw, (56, 1283), '肩俯仰舵机横置壳内，肩偏航与柔垫夹爪外置；电池后移。', 30)
    text(draw, (56, 1336), '后桥配 220 g C360 黄铜块与 25.4 mm 大后球。', 30)
    text(draw, (1102, 203), '02    俯视轮位   /   三主支撑 + 双前防倾球', 37, TEAL, True)
    text(draw, (1102, 263), '绿：平地三主支撑；红棕：3.4 mm 离地前防倾球；灰：8 mm 装饰轮。', 26, MUTED)
    bounds = {name: part['bounds_mm'] for name, part in cad['parts'].items()}
    scale = 4.0

    def point(x, y):
        return (1620+x*scale, 745+y*scale)

    def center(name):
        lo, hi = bounds[name]
        return [(a+b)/2 for a, b in zip(lo, hi)]

    def plan(name, fill, radius):
        lo, hi = bounds[name]
        draw.rounded_rectangle([point(*lo[:2]), point(*hi[:2])], radius, fill=fill)

    for side in ('L', 'R'):
        plan('Deck_'+side, '#F6E5C9', 36)
    plan('TailBallast', '#D9935D', 12)
    ball = center('Follower')
    r = (bounds['Follower'][1][0]-bounds['Follower'][0][0])/2
    draw.ellipse([point(-r, ball[1]-r), point(r, ball[1]+r)], fill=TEAL)
    for side in ('L', 'R'):
        fg = center('FrontGuard_'+side)
        fr = (bounds['FrontGuard_'+side][1][0]-bounds['FrontGuard_'+side][0][0])/2
        draw.ellipse([point(fg[0]-fr, fg[1]-fr), point(fg[0]+fr, fg[1]+fr)], fill=ROSE)
    for name, part in cad['parts'].items():
        if part['role'] == 'visual_only':
            plan(name, '#A39CAE', 10)
        if name.startswith('Drive_'):
            plan(name, TEAL, 12)
    # Draw outer 5-point anti-tip envelope (dashed rose) and primary 3-point triangle (dashed teal)
    fl, fr_c = point(*center('FrontGuard_L')[:2]), point(*center('FrontGuard_R')[:2])
    dl, dr, rr = [point(*center(name)[:2]) for name in ('Drive_L', 'Drive_R', 'Follower')]
    for a, b in [(fl, fr_c), (fr_c, dr), (dr, rr), (rr, dl), (dl, fl)]:
        for j in range(18):
            draw.line([tuple(x+(y-x)*(j+t)/18 for x, y in zip(a, b)) for t in (0, .55)], ROSE, 3)
    for a, b in [(dl, dr), (dr, rr), (rr, dl)]:
        for j in range(20):
            draw.line([tuple(x+(y-x)*(j+t)/20 for x, y in zip(a, b)) for t in (0, .55)], TEAL, 3)
    for x, y in (dl, dr, rr):
        draw.ellipse((x-9, y-9, x+9, y+9), 'white', TEAL, 3)
    left, right = center('Drive_L'), center('Drive_R')
    track = right[0]-left[0]
    text(draw, (1620, 345), f'驱动轮距 {track:.0f}  ·  直径 {2*d.DRIVE_R:.0f}×{d.DRIVE_W:.0f} mm', 29, TEAL, True, 'mm')
    draw.line((dl[0], 382, dr[0], 382), TEAL, 2)
    for x, _ in (dl, dr):
        draw.line((x, 370, x, 394), TEAL, 3)
    draw.rounded_rectangle((1462, 697, 1778, 743), 10, fill=PAPER, outline=RULE, width=1)
    text(draw, (1620, 720), f'轴后 {ball[1]-left[1]:.0f}  /  前防倾 +42', 26, TEAL, True, 'mm')
    text(draw, (1620, 1090), f'后球直径 {2*r:.1f}    ·    黄铜配重 220 g', 28, TEAL, True, 'mm')
    draw.line((1102, 1152, 2144, 1152), RULE, 2)
    sweep = min(gap['sweep_mm'] for gap in cad['swept_cylinders'].values())
    text(draw, (1102, 1213), f'驱动轮最小扫掠间隙 {sweep:.1f} mm · 前防倾球离地 {d.FRONT_GUARD_CLEAR:.1f} mm', 30, TEAL, True)
    text(draw, (1102, 1283), f'后四装饰轮离地 {d.ROLLER_CLEAR:.1f} mm；动力学抗推与抓握见 sim/a3 报告。', 29)
    text(draw, (1102, 1336), '未计布料变形、真实称重、线束及制造公差。', 29)
    save(image, folder/'layout.png')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('out', type=Path)
    folder = parser.parse_args().out
    checks = json.loads((folder/'checks.json').read_text())
    cad = json.loads((folder/'packaging.json').read_text())
    for file, key in [(d.ART, 'source_art'), (folder/'JoJo_A3.blend', 'blend_sha256'),
                      (folder/'JoJo_A3_core.step', 'step_sha256')]:
        if hashlib.sha256(file.read_bytes()).hexdigest() != checks[key]:
            raise ValueError(f'Checks refer to a different file: {file}')
    if cad['step_sha256'] != checks['step_sha256'] or cad['ground'] != ['Drive_L', 'Drive_R', 'Follower']:
        raise ValueError('Layout expects the verified A3 wheel arrangement')
    comparison(folder, checks)
    layout(folder, checks, cad)


if __name__ == '__main__':
    main()
