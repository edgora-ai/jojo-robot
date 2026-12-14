"""Make review sheets from the saved renders and measured A2 geometry."""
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
    text(draw, (60, 77), 'JoJo   /   A2      稳定底盘迭代', 58, bold=True)
    width, depth, height = checks['size_xyz_mm']
    text(draw, (2460, 86), f'外观与机构布局评审       宽 {width:.1f}    深 {depth:.1f}    高 {height:.1f} mm', 32, MUTED, anchor='rm')
    for i, (src, title, detail) in enumerate([
            (d.ROOT/'output/jojo_a1/hero.png', 'A1  初版模型', '轴后 65 · 装饰轮离地 3.5'),
            (d.ART, '原始效果图', '造型参考，非尺寸图'),
            (folder/'hero.png', 'A2  稳定迭代', '轴后 93 · 装饰轮离地 8.0 · 150g 配重')]):
        x = 60+810*i
        photo(image, src, x, 149, 780)
        text(draw, (x, 974), title, 38, ROSE if i == 2 else INK, True)
        text(draw, (x+780, 975), detail, 28, MUTED, anchor='rm')
    draw.line((60, 1036, 2460, 1036), RULE, 2)
    for i, (view, title) in enumerate([('front', '正面'), ('side', '侧面'), ('back', '背面'),
                                       ('quarter', '斜前方'), ('core', '内部布局与占位件')]):
        x = 60+i*486
        photo(image, folder/f'{view}.png', x, 1070, 456)
        text(draw, (x+228, 1568), title, 31, INK, True, 'mm')
    draw.line((60, 1623, 2460, 1623), RULE, 2)
    for i, (title, detail) in enumerate([
            ('稳定性升级', '驱动轴前移 14 mm、后桥增配 150 g 黄铜配重。'),
            ('越障与间隙', '六只装饰轮离地抬升至 8 mm，避让 5 mm 门槛。'),
            ('验证边界', '需配合 A2 MuJoCo 回归；仍未作实机安全放行。')]):
        x = 60+810*i
        text(draw, (x, 1684), title, 34, TEAL, True)
        text(draw, (x, 1744), detail, 31)
    save(image, folder/'design_board.png')


def layout(folder, checks, cad):
    image = Image.new('RGB', (2200, 1440), PAPER)
    draw = ImageDraw.Draw(image)
    text(draw, (56, 75), 'JoJo   /   A2      机构与底盘布局', 53, bold=True)
    text(draw, (2144, 77), '单位：mm      坐标：-Y 朝前，Z 向上', 29, MUTED, anchor='rm')
    draw.line((56, 137, 2144, 137), RULE, 2)
    photo(image, folder/'core.png', 56, 180, 972)
    text(draw, (56, 1213), f'01    透明外壳   /   {checks["matched_step_parts"]} 个 STEP 实体', 37, TEAL, True)
    text(draw, (56, 1283), '相机在蝴蝶结中央；两块圆屏分别朝向左右眼窗。', 30)
    text(draw, (56, 1336), '电池在底层，主控与音频板分层布置。色块为尺寸代理。', 30)
    text(draw, (1102, 203), '02    俯视轮位   /   仅三个设计接地点', 37, TEAL, True)
    text(draw, (1102, 263), '图上方为前进方向，虚线连接接地点，不表示抗倾覆已验证。', 27, MUTED)
    bounds = {name: part['bounds_mm'] for name, part in cad['parts'].items()}
    scale = 4.6

    def point(x, y):
        return (1620+x*scale, 735+y*scale)

    def center(name):
        lo, hi = bounds[name]
        return [(a+b)/2 for a, b in zip(lo, hi)]

    def plan(name, fill, radius):
        lo, hi = bounds[name]
        draw.rounded_rectangle([point(*lo[:2]), point(*hi[:2])], radius, fill=fill)

    for side in ('L', 'R'):
        plan('Deck_'+side, '#F6E5C9', 46)
    if 'TailBallast' in bounds:
        plan('TailBallast', '#D9935D', 14)
    ball = center('Follower')
    r = (bounds['Follower'][1][0]-bounds['Follower'][0][0])/2
    draw.ellipse([point(-r, ball[1]-r), point(r, ball[1]+r)], fill=TEAL)
    for name, part in cad['parts'].items():
        if part['role'] == 'visual_only':
            plan(name, '#A39CAE', 12)
        if name.startswith('Drive_'):
            plan(name, TEAL, 12)
    supports = [point(*center(name)[:2]) for name in cad['ground']]
    for a, b in zip(supports, supports[1:]+supports[:1]):
        for j in range(24):
            draw.line([tuple(x+(y-x)*(j+t)/24 for x, y in zip(a, b)) for t in (0, .55)], TEAL, 3)
    for x, y in supports:
        draw.ellipse((x-10, y-10, x+10, y+10), 'white', TEAL, 3)
    left, right = center('Drive_L'), center('Drive_R')
    track = right[0]-left[0]
    text(draw, (1620, 337), f'驱动轮中心距  {track:.0f}', 30, TEAL, True, 'mm')
    draw.line((supports[0][0], 378, supports[1][0], 378), TEAL, 2)
    for x, _ in supports[:2]:
        draw.line((x, 365, x, 390), TEAL, 3)
    text(draw, (1620, 725), f'轴后 {ball[1]-left[1]:.0f}', 28, TEAL, True, 'mm')
    text(draw, (1620, 1088), f'后球轮直径  {2*r:.2f}    ·    后桥黄铜配重 150 g', 28, TEAL, True, 'mm')
    draw.line((1102, 1152, 2144, 1152), RULE, 2)
    wheel_dia = bounds['Drive_L'][1][2]-bounds['Drive_L'][0][2]
    sweep = min(gap['sweep_mm'] for gap in cad['swept_cylinders'].values())
    text(draw, (1102, 1213), f'绿色：直径 {wheel_dia:.0f} 的驱动轮及后球轮    灰色：装饰轮', 32, TEAL, True)
    text(draw, (1102, 1283), f'驱动轮与挡泥板的 CAD 最小间隙为 {sweep:.1f}，装饰轮离地 {bounds["Toe_L"][0][2]:.1f}。', 30)
    text(draw, (1102, 1336), '未计布料变形、实际轮载、线束及制造公差。', 30)
    save(image, folder/'layout.png')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('out', type=Path)
    folder = parser.parse_args().out
    checks = json.loads((folder/'checks.json').read_text())
    cad = json.loads((folder/'packaging.json').read_text())
    for file, key in [(d.ART, 'source_art'), (folder/'JoJo_A2.blend', 'blend_sha256'),
                      (folder/'JoJo_A2_core.step', 'step_sha256')]:
        if hashlib.sha256(file.read_bytes()).hexdigest() != checks[key]:
            raise ValueError(f'Checks refer to a different file: {file}')
    if cad['step_sha256'] != checks['step_sha256'] or cad['ground'] != ['Drive_L', 'Drive_R', 'Follower']:
        raise ValueError('Layout expects the verified A2 wheel arrangement')
    comparison(folder, checks)
    layout(folder, checks, cad)


if __name__ == '__main__':
    main()
