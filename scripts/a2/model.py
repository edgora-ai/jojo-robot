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
    scene['revision'] = 'A2 • forward-axle stability chassis / 8 mm roller clearance / 150 g rear brass ballast'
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
        note = bpy.data.texts.new('A2 — 使用说明')
        note.write('JoJo A2 · 1 单位 = 1 mm；-Y 朝前，Z 向上，左右按正视图。\n'
                   '相较 A1：驱动轴前移 14 mm、后球轮后移 14 mm（轴后 93 mm）、后桥增配 150 g 黄铜配重、\n'
                   '电池与 Pi5 栈后移、六只装饰轮离地抬升至 8 mm。\n'
                   'F12 渲染舞台。Stage / Show 只在渲染出现，产品检查使用 Booth。\n'
                   '在大纲视图展开 Controls 及 datum，选 CTRL_Swing_L / CTRL_Swing_R（−18° 至 +18°）。\n'
                   '仅用于外观与机构布局评审；仍未涵盖紧固、线束、温升、布料卷入与儿童安全认证。\n')
        bpy.ops.wm.save_as_mainfile(filepath=str(out/'JoJo_A2.blend'), compress=True)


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
        if Path(bpy.data.filepath) != dest/'JoJo_A2.blend':
            raise ValueError('Render the saved authoring file in the specified directory')
    else:
        dest.mkdir(exist_ok=True, parents=True)
        if args.action == 'build' and any((dest/f).exists() for f in ('JoJo_A2.blend', 'eye_L.png', 'eye_R.png')):
            raise FileExistsError('Choose a new directory')
        bpy.ops.wm.read_factory_settings(use_empty=True)
        build(dest if args.action == 'build' else None)
    if args.action != 'build':
        import studio
        for view in args.views:
            studio.render(view, dest/(view+'.png'), args.size, args.samples, args.metal)


if __name__ == '__main__':
    main()
