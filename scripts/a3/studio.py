"""Concert scene and independent, neutral inspection booth."""
from math import cos, sin, radians
import bpy
import numpy as np
from mathutils import Vector

from forms import TAU, X, Y, Z, bevel, block, cord, cyl, ell, group, link, linear, paint, scene, surface


def light(g, name, pos, watts, size, rgb, aim=(0, 0, 180)):
    data = bpy.data.lights.new(name, 'AREA')
    data.energy, data.shape, data.size, data.color = watts, 'DISK', size, rgb
    o = link(g, name, data)
    o.location = pos
    o.rotation_euler = (Vector(aim)-o.location).to_track_quat('-Z', 'Y').to_euler()


def camera(name, yaw, pitch, height, width, perspective=False):
    a, b = radians(yaw), radians(pitch)
    forward = Vector((-sin(a)*cos(b), cos(a)*cos(b), -sin(b)))
    target = Vector((4 if perspective else 0, 0, height))
    data = bpy.data.cameras.new(name)
    o = link('Cameras', name, data)
    o.location = target-forward*1950
    o.rotation_euler = forward.to_track_quat('-Z', 'Y').to_euler()
    data.clip_start, data.clip_end = 1, 12000
    if perspective:
        data.lens = data.sensor_width*1950/width
    else:
        data.type, data.ortho_scale = 'ORTHO', width
    return o


def backdrop(cam):
    # A generated light field, not a photographic plate. It only contributes to camera rays.
    size = 768
    y, x = np.mgrid[0:size, 0:size]/size
    sky = np.zeros((size, size, 3), dtype=np.float32)+(.008, .006, .03)
    sky += (.05*np.exp(-((y-.09)/.19)**2))[..., None]*np.array([.53, .37, .94])
    for px, py, spread, rgb in [(.045, .946, .05, (6, 3.8, 2.6)), (.04, .953, .19, (1.28, .51, .28)),
                                 (.12, .78, .32, (.135, .045, .042)), (.95, .22, .3, (.031, .013, .08))]:
        sky += np.exp(-((x-px)**2+(y-py)**2)/spread**2)[..., None]*np.array(rgb)
    for slope, power, width in [(-.44, .46, .012), (-1.44, .23, .008), (.58, .38, .01)]:
        streak = (y-.952-slope*(x-.045))/(width+.05*x)
        sky += (power*np.exp(-streak**2-((x-.045)/.15)**2))[..., None]*np.array([1., .59, .34])
    rng = np.random.default_rng(817)
    colors = [(1., .08, .42), (.1, .37, 1.), (1., .56, .12), (.56, .13, .8)]
    for _ in range(42):
        px, py, r = rng.uniform(.01, .99), rng.uniform(0., 1.), rng.uniform(.003, .027)
        bokeh = np.hypot(x-px, y-py)/r
        c = np.array(colors[rng.integers(4)])*rng.uniform(.032, .47)
        sky += (np.exp(-bokeh**4*.91)+.32*np.exp(-.45*bokeh**2))[..., None]*c
    rgba = np.ones((size, size, 4), dtype=np.float32)
    rgba[:, :, :3] = np.clip(sky/6., 0., 1.)**(1/2.2)
    image = bpy.data.images.new('Backdrop • bokeh', size, size, alpha=False)
    image.pixels.foreach_set(rgba.ravel())
    image.update()
    image.pack()
    mat = paint('bokeh', '1B102B')
    tree = mat.node_tree
    tex = tree.nodes.new('ShaderNodeTexImage')
    tex.image = image
    emission = tree.nodes.new('ShaderNodeEmission')
    emission.inputs[1].default_value = 6
    tree.links.new(tex.outputs[0], emission.inputs[0])
    tree.links.new(emission.outputs[0], tree.nodes['Material Output'].inputs[0])
    width = 2750*cam.data.sensor_width/cam.data.lens*1.065
    coords = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)]
    panel = surface('Stage', 'Seamless', [((u-.5)*width, (v-.5)*width, 0.) for u, v in coords],
                    [(0, 1, 2, 3)], 'bokeh')
    panel.rotation_euler = cam.rotation_euler
    panel.location = cam.location+cam.rotation_euler.to_matrix()@Vector((0, 0, -2750))
    uv = panel.data.uv_layers.new()
    for i, p in enumerate(coords):
        uv.data[i].uv = p
    panel.visible_diffuse = panel.visible_glossy = panel.visible_shadow = False


def star(name, center, radius, rot, mat):
    v, f = [], []
    for y in (-3, 3):
        for i in range(10):
            r = radius*(.51 if i%2 else 1.)
            a = rot+i*TAU/10
            v.append((r*sin(a), y, r*cos(a)))
    f.extend([tuple(range(9, -1, -1)), tuple(range(10, 20))])
    for i in range(10):
        j = (i+1)%10
        f.append((i, j, j+10, i+10))
    o = surface('Stage', name, v, f, mat, closed=True)
    o.location = center
    bevel(o, 2.62)


def stage(cam):
    paint('orchid', 'D06DAB', .26, .51)
    paint('stage top', 'ECC4E5', .34, .12)
    paint('stage gold', 'FFBA5D', .35, glow=.66)
    paint('stage pink', 'FF61A6', .36, glow=.85)
    paint('lights', 'FFEEE2', .18, glow=5.4)
    paint('rail', '766890', .26, .74)
    paint('floor', '292137', .33, .22)
    backdrop(cam)
    floor = surface('Stage', 'Floor', [(-1100,-1030,-29), (1100,-1030,-29), (1100,345,-29), (-1100,345,-29)],
                    [(0, 1, 2, 3)], 'floor')
    tree = floor.active_material.node_tree
    fade = tree.nodes.new('ShaderNodeMapRange')
    fade.inputs[1].default_value = .75
    fade.inputs[2].default_value = .98
    coord = tree.nodes.new('ShaderNodeSeparateXYZ')
    tree.links.new(tree.nodes.new('ShaderNodeTexCoord').outputs['Generated'], coord.inputs[0])
    tree.links.new(coord.outputs['Y'], fade.inputs[0])
    mix = tree.nodes.new('ShaderNodeMixShader')
    tree.links.new(fade.outputs[0], mix.inputs[0])
    tree.links.new(tree.nodes['Principled BSDF'].outputs[0], mix.inputs[1])
    tree.links.new(tree.nodes.new('ShaderNodeBsdfTransparent').outputs[0], mix.inputs[2])
    tree.links.new(mix.outputs[0], tree.nodes['Material Output'].inputs[0])
    for r, z, h, mat in [(201, -26, 6, 'rail'), (196, -16.5, 17., 'orchid'), (194, -7.4, 3., 'stage pink'),
                          (191, -3.2, 6.4, 'stage top')]:
        cyl('Stage', 'Rostrum', (0, 0, z), r, h, mat, fillet=min(2.7, h*.42), n=224)
    for r, width, mat in [(155, 3., 'lights'), (164., .62, 'orchid'), (191., .89, 'stage pink')]:
        cord('Stage', 'Halo', [(r*sin(i*TAU/144), r*cos(i*TAU/144), -.07) for i in range(144)], width, mat, True)
    paint('marquee', 'FFD6BA', .26, glow=7.2)
    for i in range(15):
        a = (i+.5)*TAU/15
        n = Vector((sin(a), -cos(a), 0))
        cyl('Stage', 'Marquee', n*196-Z*16.6, 6.64, 2.4, 'marquee', n, 1.12, 40)
    star('Encore', (-165, 160, 278), 25, -.26, 'lights')
    star('Cadence', (-209, 147, 168), 20.5, -.17, 'stage pink')
    star('Accent', (152, 114, 158), 15.8, .25, 'stage gold')
    for x, z in [(148, 221), (178, 227)]:
        ell('Stage', 'Note', (x, 159, z), (8.3, 3.1, 6.5), 'stage gold').rotation_euler.y = -.31
        cord('Stage', 'Stem', [(x+6, 159, z), (x+8, 159, z+30)], 2.25, 'stage gold')
    for dz in (0, -6):
        cord('Stage', 'Beam', [(155, 159, 251+dz), (187, 159, 257+dz)], 2.56, 'stage gold')
    light('Show', 'Peach key', (-191, -347, 484), 1830000, 226, (1., .98, .82))
    light('Show', 'Fill', (243, -324, 279), 1064000, 277, (1., .87, .95))
    light('Show', 'Peach rim', (-237, 128, 357), 5320000, 119, (1., .62, .55))
    light('Show', 'Blue rim', (201, 116, 308), 3730000, 120, (.18, .34, 1.))
    light('Show', 'Footlights', (20, -310, 47), 273000, 213, (1., .29, .47), (0, 0, 90))
    light('Show', 'Top light', (35, -98, 564), 717000, 224, (1., .88, .9))


def setup():
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = .001
    scene.unit_settings.length_unit = 'MILLIMETERS'
    scene.render.engine = 'CYCLES'
    scene.cycles.samples = 48
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 5
    scene.cycles.transparent_max_bounces = 12
    scene.cycles.sample_clamp_indirect = 8
    scene.render.image_settings.file_format = 'PNG'
    scene.render.image_settings.color_mode = 'RGB'
    scene.render.resolution_x = scene.render.resolution_y = 1440
    scene.render.resolution_percentage = 100
    scene.view_settings.view_transform = 'AgX'
    scene.view_settings.look = 'AgX - Medium High Contrast'
    comp = bpy.data.node_groups.new('Footlight diffusion', 'CompositorNodeTree')
    scene.compositing_node_group = comp
    comp.interface.new_socket(name='Image', in_out='OUTPUT', socket_type='NodeSocketColor')
    source = comp.nodes.new('CompositorNodeRLayers')
    glow = comp.nodes.new('CompositorNodeGlare')
    glow.inputs['Type'].default_value = 'Fog Glow'
    glow.inputs['Threshold'].default_value = 1.7
    glow.inputs['Strength'].default_value = .63
    glow.inputs['Size'].default_value = .43
    sat = comp.nodes.new('CompositorNodeHueSat')
    sat.inputs['Saturation'].default_value = 1.04
    output = comp.nodes.new('NodeGroupOutput')
    for i, node in enumerate((source, glow, sat, output)):
        node.location = (300*i, 0)
    comp.links.new(source.outputs['Image'], glow.inputs[0])
    comp.links.new(glow.outputs[0], sat.inputs[0])
    comp.links.new(sat.outputs[0], output.inputs[0])
    scene.world = bpy.data.worlds.new('Auditorium')
    scene.world.use_nodes = True
    world = next(n for n in scene.world.node_tree.nodes if n.type == 'BACKGROUND')
    world.inputs[0].default_value = (.57, .58, .82, 1)
    world.inputs[1].default_value = .2
    scene.camera = camera('hero', 10., 4.9, 159., 475.5, True)
    camera('front', 0, 0, 178, 406)
    camera('side', 90, 0, 178, 406)
    camera('back', 180, 0, 178, 406)
    camera('quarter', 41, 8.5, 178, 406)
    camera('core', -30, 12, 156, 369)
    stage(scene.camera)
    paint('porcelain', 'DAD8E1', .73)
    block('Booth', 'White sweep', (0, 0, -4), (7400, 7400, 8), 'porcelain')
    light('Booth', 'Box A', (-270, -382, 455), 2600000, 295, (1, .91, .82))
    light('Booth', 'Box B', (334, -157, 288), 1490000, 252, (.91, .94, 1))
    light('Booth', 'Box C', (54, 295, 378), 2040000, 251, (1, .9, .94))
    group('Booth').hide_render = True
    for g in ('Booth', 'Show', 'Stage', 'Cameras'):
        for obj in group(g).objects:
            obj.hide_set(True)


def render(view, path, size, samples, metal=False):
    if path.exists():
        raise FileExistsError(path)
    if metal:
        prefs = bpy.context.preferences.addons['cycles'].preferences
        prefs.compute_device_type = 'METAL'
        prefs.refresh_devices()
        for device in prefs.devices:
            device.use = device.type == 'METAL'
        if not any(dev.use for dev in prefs.devices):
            raise RuntimeError('No Metal device')
        scene.cycles.device = 'GPU'
    scene.camera = bpy.data.objects[view]
    for name in ('Stage', 'Show'):
        bpy.data.collections[name].hide_render = view != 'hero'
    bpy.data.collections['Booth'].hide_render = view == 'hero'
    bpy.data.objects['White sweep'].hide_render = view in ('front', 'side', 'back')
    scene.render.use_compositing = view == 'hero'
    world = next(n for n in scene.world.node_tree.nodes if n.type == 'BACKGROUND')
    world.inputs[0].default_value = (.57, .58, .82, 1) if view == 'hero' else (.94, .93, 1., 1)
    world.inputs[1].default_value = .2 if view == 'hero' else .77
    scene.view_settings.exposure = 0. if view == 'hero' else -.48
    scene.render.film_transparent = view in ('front', 'side', 'back')
    scene.render.image_settings.color_mode = 'RGBA' if scene.render.film_transparent else 'RGB'
    for name in ('Shell', 'Hatch', 'Expression', 'Bodice', 'Tulle', 'Plume', 'Bow', 'Shoes',
                 'ArmPitch_L', 'ArmPitch_R', 'ArmYaw_L', 'ArmYaw_R',
                 'ArmGripA_L', 'ArmGripA_R', 'ArmGripB_L', 'ArmGripB_R', 'Mounts'):
        if name in bpy.data.collections:
            bpy.data.collections[name].hide_render = view == 'core'
    ghost = []
    if view == 'core':
        material = paint('Translucent envelope', 'FFC345', .47)
        tree = material.node_tree
        mix = tree.nodes.new('ShaderNodeMixShader')
        ramp = tree.nodes.new('ShaderNodeValToRGB')
        ramp.color_ramp.elements[0].position = .28
        ramp.color_ramp.elements[0].color = (.008, .008, .008, 1.)
        ramp.color_ramp.elements[1].color = (.42, .42, .42, 1.)
        tree.links.new(tree.nodes.new('ShaderNodeLayerWeight').outputs['Facing'], ramp.inputs[0])
        tree.links.new(ramp.outputs[0], mix.inputs[0])
        tree.links.new(tree.nodes.new('ShaderNodeBsdfTransparent').outputs[0], mix.inputs[1])
        tree.links.new(tree.nodes['Principled BSDF'].outputs[0], mix.inputs[2])
        tree.links.new(mix.outputs[0], tree.nodes['Material Output'].inputs[0])
        for name in ('Egg', 'Hatch', 'CameraSleeve', 'CableStem'):
            copy = bpy.data.objects[name].copy()
            scene.collection.objects.link(copy)
            copy.material_slots[0].link = 'OBJECT'
            copy.material_slots[0].material = material
            copy.visible_shadow = False
            ghost.append(copy)
    scene.render.resolution_x = scene.render.resolution_y = size
    scene.cycles.samples = samples
    scene.render.filepath = str(path)
    bpy.ops.render.render(write_still=True)
    for obj in ghost:
        bpy.data.objects.remove(obj, do_unlink=True)
