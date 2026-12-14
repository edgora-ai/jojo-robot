"""Run in Blender with factory startup. A build never overwrites an author file."""
import argparse
import hashlib
from pathlib import Path
import sys

import bpy
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design as d


def build(out):
    import forms
    import costume
    import face
    import limbs
    import studio

    forms.palette()
    forms.cad()
    face.build(out)
    costume.build()
    limbs.build()
    studio.setup()
    scene = bpy.context.scene
    scene['revision'] = 'A3 • 3-DOF arms + soft gripper / 5-point anti-tip Ø50 mm drive chassis'
    scene['reference_sha256'] = hashlib.sha256(d.ART.read_bytes()).hexdigest()
    scene['axes'] = '1 unit = 1 mm; -Y forward, Z up. L/R from front.'
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == 'VIEW_3D':
                space = area.spaces.active
                space.clip_end = 15000
                space.clip_start = .1
                space.region_3d.view_distance = 578
                space.region_3d.view_location = (0, 0, 176)
                space.region_3d.view_rotation = Vector((-.16, 1, -.078)).to_track_quat('-Z', 'Y')
                space.region_3d.view_perspective = 'ORTHO'
                space.overlay.show_overlays = False
                space.shading.type = 'MATERIAL'
    if out:
        scene.render.filepath = '//render.png'
        note = bpy.data.texts.new('A3 — 使用说明')
        note.write('JoJo A3 · 1 单位 = 1 mm；-Y 朝前，Z 向上，左右按正视图。\n'
                   '双臂升级：每侧 3 自由度（肩俯仰 −35°..+55°、肩偏航 −20°..+55°、双指柔垫夹爪 −14°..+32°），\n'
                   '可大幅挥手、前伸抓取并搬运 50 g 轻量物件；在 Controls 下操作 CTRL_Pitch / CTRL_Yaw / CTRL_GripA / CTRL_GripB。\n'
                   '底盘升级：Ø50×9 mm 驱动轮（轮距 116 mm）、Ø25.4 mm 后球轮（轴后 92 mm）、\n'
                   '鞋尖内置双前防倾球（离地 5.5 mm）与 220 g 后桥黄铜配重，后四装饰轮离地 8.0 mm。\n'
                   '仅用于外观、机构与动力学仿真评审；尚未完成实机制造、耐久与儿童安全认证。\n')
        bpy.ops.wm.save_as_mainfile(filepath=str(out/'JoJo_A3.blend'), compress=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('action', choices=['study', 'build', 'render'])
    p.add_argument('out', type=Path)
    p.add_argument('--views', nargs='+', default=['hero'])
    p.add_argument('--size', type=int, default=768)
    p.add_argument('--samples', type=int, default=12)
    p.add_argument('--metal', action='store_true')
    args = p.parse_args(sys.argv[sys.argv.index('--')+1:])
    dest = args.out.resolve()
    if args.action == 'render':
        if Path(bpy.data.filepath) != dest/'JoJo_A3.blend':
            raise ValueError('Render the saved authoring file in the specified directory')
    else:
        dest.mkdir(exist_ok=True, parents=True)
        if args.action == 'build' and any((dest/f).exists() for f in ('JoJo_A3.blend', 'eye_L.png', 'eye_R.png')):
            raise FileExistsError('Choose a new directory')
        bpy.ops.wm.read_factory_settings(use_empty=True)
        build(dest if args.action == 'build' else None)
    if args.action != 'build':
        import studio
        for view in args.views:
            studio.render(view, dest/(view+'.png'), args.size, args.samples, args.metal)


if __name__ == '__main__':
    main()
