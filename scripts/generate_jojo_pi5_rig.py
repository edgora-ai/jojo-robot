"""
Blender 自动化脚本：JoJo 芭蕾轮滑小鸭 (Raspberry Pi 5 核心)
用途: 在 Blender 的 Scripting 工作区粘贴并运行，一键生成:
  1. 树莓派 5、散热器与安装立柱的真实 1:1 占位体 (Hardware_Dummies)
  2. 2S 18650 电池、电机、舵机、圆形屏幕与扬声器占位体
  3. JoJo 蛋形身体、芭蕾舞裙、轮滑鞋与手臂的基础几何参考模型 (JoJo_Shell)

单位: 毫米 (mm) / 场景缩放比例自动设定
"""

import bpy
import math

def clear_existing_collections():
    """清空以往自动生成的集合"""
    for col_name in ["Hardware_Dummies", "JoJo_Shell"]:
        if col_name in bpy.data.collections:
            col = bpy.data.collections[col_name]
            for obj in col.objects:
                bpy.data.objects.remove(obj, do_unlink=True)
            bpy.data.collections.remove(col)

def setup_scene_units():
    """将 Blender 场景单位调整为毫米 (Metric, Length=Millimeters)"""
    scene = bpy.context.scene
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = 0.001  # 1 Blender Unit = 1 Meter, display in mm
    scene.unit_settings.length_unit = 'MILLIMETERS'

def get_or_create_collection(name):
    """获取或新建图层集合"""
    if name in bpy.data.collections:
        col = bpy.data.collections[name]
    else:
        col = bpy.data.collections.new(name)
        bpy.context.scene.collection.children.link(col)
    return col

def create_colored_material(name, diffuse_color, roughness=0.4, metallic=0.0):
    """创建简单预览材质"""
    mat = bpy.data.materials.get(name)
    if not mat:
        mat = bpy.data.materials.new(name=name)
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        if bsdf:
            bsdf.inputs['Base Color'].default_value = diffuse_color
            bsdf.inputs['Roughness'].default_value = roughness
            bsdf.inputs['Metallic'].default_value = metallic
    return mat

def build_hardware_dummies(col):
    """生成内部电子元器件 1:1 占位体"""
    green_mat = create_colored_material("Mat_PCB_Green", (0.05, 0.4, 0.1, 1.0))
    silver_mat = create_colored_material("Mat_Metal_Silver", (0.7, 0.7, 0.7, 1.0), metallic=0.8)
    blue_mat = create_colored_material("Mat_Battery_Blue", (0.1, 0.3, 0.8, 1.0))
    black_mat = create_colored_material("Mat_Plastic_Black", (0.1, 0.1, 0.1, 1.0))

    # 1. 树莓派 5 (85mm x 56mm x 1.6mm PCB)
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 35))
    pi5_pcb = bpy.context.active_object
    pi5_pcb.name = "Dummy_RaspberryPi_5"
    pi5_pcb.scale = (85, 56, 1.6)
    pi5_pcb.data.materials.append(green_mat)
    col.objects.link(pi5_pcb)
    bpy.context.scene.collection.objects.unlink(pi5_pcb)

    # 树莓派 5 Active Cooler 散热片+风扇占位体 (58x42x22mm)
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 47))
    pi5_cooler = bpy.context.active_object
    pi5_cooler.name = "Dummy_Pi5_ActiveCooler"
    pi5_cooler.scale = (58, 42, 22)
    pi5_cooler.data.materials.append(silver_mat)
    col.objects.link(pi5_cooler)
    bpy.context.scene.collection.objects.unlink(pi5_cooler)

    # 树莓派 4 个 M2.5 安装孔立柱参考 (中心距 58mm x 49mm)
    dx = 58.0 / 2.0
    dy = 49.0 / 2.0
    for i, (sx, sy) in enumerate([(dx, dy), (-dx, dy), (-dx, -dy), (dx, -dy)]):
        bpy.ops.mesh.primitive_cylinder_add(radius=2.5, depth=10, location=(sx, sy, 29))
        pillar = bpy.context.active_object
        pillar.name = f"Mount_Pillar_M2.5_{i+1}"
        pillar.data.materials.append(silver_mat)
        col.objects.link(pillar)
        bpy.context.scene.collection.objects.unlink(pillar)

    # 2. 底层 2S 18650 电池组 (约 68mm x 38mm x 20mm, 位于底盘 Z=10mm)
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 10))
    bat = bpy.context.active_object
    bat.name = "Dummy_Battery_2S_18650"
    bat.scale = (68, 38, 20)
    bat.data.materials.append(blue_mat)
    col.objects.link(bat)
    bpy.context.scene.collection.objects.unlink(bat)

    # 3. 左右两个 N20 减速电机与驱动轮
    for side, x_pos in [("Left", -40), ("Right", 40)]:
        bpy.ops.mesh.primitive_cube_add(size=1.0, location=(x_pos, 0, 5))
        n20 = bpy.context.active_object
        n20.name = f"Dummy_N20_Motor_{side}"
        n20.scale = (12, 26, 10)
        n20.data.materials.append(silver_mat)
        col.objects.link(n20)
        bpy.context.scene.collection.objects.unlink(n20)

        bpy.ops.mesh.primitive_cylinder_add(radius=17, depth=12, location=(x_pos + (6 if x_pos>0 else -6), 0, 5))
        wheel = bpy.context.active_object
        wheel.rotation_euler = (0, math.pi/2, 0)
        wheel.name = f"Dummy_Wheel_{side}"
        wheel.data.materials.append(black_mat)
        col.objects.link(wheel)
        bpy.context.scene.collection.objects.unlink(wheel)

    # 4. 胸腔扬声器 (40mm 腔体小喇叭, 朝向前胸 Y = -42mm, Z = 80mm)
    bpy.ops.mesh.primitive_cylinder_add(radius=20, depth=14, location=(0, -42, 80))
    speaker = bpy.context.active_object
    speaker.rotation_euler = (math.pi/2, 0, 0)
    speaker.name = "Dummy_Speaker_40mm"
    speaker.data.materials.append(black_mat)
    col.objects.link(speaker)
    bpy.context.scene.collection.objects.unlink(speaker)

    # 5. 左右肩部舵机 (MG90S 9g舵机，Z = 105mm, X = ±45mm)
    for side, x_pos in [("Left", -45), ("Right", 45)]:
        bpy.ops.mesh.primitive_cube_add(size=1.0, location=(x_pos, 0, 105))
        servo = bpy.context.active_object
        servo.name = f"Dummy_MG90S_Servo_{side}"
        servo.scale = (12.5, 23, 22.5)
        servo.data.materials.append(black_mat)
        col.objects.link(servo)
        bpy.context.scene.collection.objects.unlink(servo)

    # 6. 两块 1.28 寸圆形屏眼睛 (GC9A01，外径 36mm, Z = 135mm, Y = -36mm)
    for side, x_pos in [("Left", -20), ("Right", 20)]:
        bpy.ops.mesh.primitive_cylinder_add(radius=18, depth=3, location=(x_pos, -36, 135))
        screen = bpy.context.active_object
        screen.rotation_euler = (math.pi/2 - 0.2, 0, 0)
        screen.name = f"Dummy_Round_Display_{side}"
        screen.data.materials.append(black_mat)
        col.objects.link(screen)
        bpy.context.scene.collection.objects.unlink(screen)


def build_jojo_shell_blocking(col):
    """生成 JoJo 外观轮廓基础模型，确保包裹所有硬件"""
    yellow_mat = create_colored_material("Mat_Duck_Yellow", (0.95, 0.78, 0.18, 1.0))
    pink_mat = create_colored_material("Mat_Tutu_Pink", (0.95, 0.5, 0.65, 1.0))
    orange_mat = create_colored_material("Mat_Beak_Orange", (0.95, 0.45, 0.05, 1.0))
    silver_mat = create_colored_material("Mat_Robot_Arm", (0.6, 0.62, 0.65, 1.0), metallic=0.7)

    # 1. 蛋形身体 (UV Sphere 拉伸，下宽上收，高约 160mm)
    bpy.ops.mesh.primitive_uv_sphere_add(segments=48, ring_count=32, radius=55, location=(0, 0, 95))
    egg = bpy.context.active_object
    egg.name = "JoJo_Egg_Body_Base"
    egg.scale = (1.05, 0.95, 1.45)
    egg.data.materials.append(yellow_mat)
    col.objects.link(egg)
    bpy.context.scene.collection.objects.unlink(egg)

    # 2. 芭蕾舞蓬蓬裙 (Tutu Skirt)
    bpy.ops.mesh.primitive_cone_add(vertices=32, radius1=65, radius2=50, depth=25, location=(0, 0, 45))
    skirt = bpy.context.active_object
    skirt.name = "JoJo_Tutu_Skirt"
    skirt.data.materials.append(pink_mat)
    col.objects.link(skirt)
    bpy.context.scene.collection.objects.unlink(skirt)

    # 3. 橘黄色小嘴
    bpy.ops.mesh.primitive_cone_add(vertices=16, radius1=12, radius2=0, depth=16, location=(0, -48, 122))
    beak = bpy.context.active_object
    beak.rotation_euler = (-math.pi/2, 0, 0)
    beak.name = "JoJo_Beak"
    beak.data.materials.append(orange_mat)
    col.objects.link(beak)
    bpy.context.scene.collection.objects.unlink(beak)

    # 4. 粉色蝴蝶结
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, -15, 175))
    bow = bpy.context.active_object
    bow.name = "JoJo_Hair_Bow"
    bow.scale = (28, 12, 14)
    bow.data.materials.append(pink_mat)
    col.objects.link(bow)
    bpy.context.scene.collection.objects.unlink(bow)

    # 5. 机械手臂 (向上举起迎宾姿态)
    for side, x_sign in [("Left", -1), ("Right", 1)]:
        bpy.ops.mesh.primitive_uv_sphere_add(radius=8, location=(x_sign * 54, 0, 105))
        shoulder = bpy.context.active_object
        shoulder.name = f"JoJo_Shoulder_{side}"
        shoulder.data.materials.append(silver_mat)
        col.objects.link(shoulder)
        bpy.context.scene.collection.objects.unlink(shoulder)

        bpy.ops.mesh.primitive_cylinder_add(radius=5, depth=40, location=(x_sign * 68, -10, 130))
        arm = bpy.context.active_object
        arm.rotation_euler = (0.3, x_sign * 0.45, 0)
        arm.name = f"JoJo_Robot_Arm_{side}"
        arm.data.materials.append(silver_mat)
        col.objects.link(arm)
        bpy.context.scene.collection.objects.unlink(arm)


def main():
    print("=== 开始生成 JoJo 机器人 (树莓派 5 核心) 建模骨架 ===")
    clear_existing_collections()
    setup_scene_units()

    hw_col = get_or_create_collection("Hardware_Dummies")
    build_hardware_dummies(hw_col)

    shell_col = get_or_create_collection("JoJo_Shell")
    build_jojo_shell_blocking(shell_col)

    print("=== 生成完毕！各元器件与外壳几何已就绪 ===")

if __name__ == "__main__":
    main()
