# JoJo A1｜芭蕾小鸭

**外观与机械布局候选，不是打印或生产定版。** 以[原始效果图](../../input/cute-3d-jojo.png)的连续蛋形、面部比例和举臂姿态为准。按部件需要的空间重新定尺度，没有把硬件缩进早期 190 mm 模型。中立姿态含纱裙与羽毛、不含舞台，宽 × 深 × 高为 **306.8 × 307.4 × 359.6 mm**；黄色主壳最宽 176 mm。背面、隐藏结构及选型均为设计提案。

- [旧版、原图与 A1 对照](design_board.png) · [舞台主图](hero.png) · [正面](front.png) · [侧面](side.png) · [背面](back.png) · [斜前方](quarter.png)
- [可编辑 Blender 模型](JoJo_A1.blend) · [机械核心 STEP](JoJo_A1_core.step) · [内部透视](core.png) · [机构与接地点](layout.png)
- [STEP 零件与检查记录](packaging.json) · [Blender 独立回读报告](checks.json) · [参数与生成脚本](../../scripts/a1/)

## 造型和结构取舍

- **眼睛与嘴。** 不使用 R1 的 121 × 76 mm 整块平屏。两块独立的 1.28 英寸圆屏分别朝向各自的眼窗；像素在平面上，由立体眼圈过渡到蛋壳。两张 240 × 240 的[左眼](eye_L.png)、[右眼](eye_R.png)已打包，外部 PNG 另供屏幕素材评审。橙色上喙、下喙、嘴腔和舌头是独立几何，嘴部固定。
- **头与手臂。** 固定头颈，蝴蝶结中间为小型 RGB 相机开口，未装 OAK-D 深度模组。每肩一台舵机，轴向外并前偏 22°。肘腕及两指为固定造型，不具备抓取能力。
- **机身。** 前壳和后盖分件，椭球内外半轴相差 3 mm，非恒定法向壁厚；名义分缝 0.4 mm。后盖留检修孔与通风口。电池放底层，电源、计算、音频和总线板分层。胸口是穿孔格栅，三层纱裙及卷边可独立编辑。
- **轮滑鞋。** 两只鞋各容纳一只直径 40、宽 7 mm 的驱动轮。轮距 108 mm，直径 19.05 mm 的球轮在驱动轴后 65 mm；这三个部件接地。其余六只小轮离地 3.5 mm，只作装饰。鞋比原图更厚，从侧后方能看到后桥和球轮。没有收轮或坐下机构。

STEP 只含机械核心和硬件空间，不含纱裙、完整手臂、羽毛、面部装饰、鞋面等 Blender 外观件。`packaging.json` 的 `role` 区分 70 个结构实体、11 个尺寸代理（`proxy`）、11 个预算件（`budget`）和 6 个装饰轮（`visual_only`）。例如相机按 25 × 11.5 × 24 mm、肩部舵机按 26 × 20 × 34 mm 排布；每侧圆屏按直径 38 × 厚 12 mm、电池按 90 × 50 × 30 mm、Pi 5 含散热按 85 × 56 × 28 mm **预留**。尺寸依据见[选型研究](../../docs/07_HARDWARE_BOM_RESEARCH.md)、[R1 设计](../../docs/08_HARDWARE_R1_DESIGN.md)和[原图取舍](../../docs/09_REFERENCE_FIRST_SIM_PLAN.md)，不是已确认的采购清单。

## 如何查看与调整

Blender 5.2 LTS，1 单位 = 1 mm，-Y 朝前、Z 朝上，L/R 从正面看。打开模型后按 F12 渲染舞台，舞台和灯具默认不在编辑视图显示。可在大纲视图隐藏 `Shell`、`Hatch`、`Bodice`、`Tulle` 等集合查看内部。`core.png` 由渲染脚本临时切换透明外壳生成，不是只切换机位。

在大纲视图展开 `Controls` 及相应的 `datum` 父级；选 `CTRL_Swing_L` 或 `CTRL_Swing_R`，在 N 面板调整局部 Y 旋转（−18° 至 +18°）。`Roll_L`、`Roll_R` 绕 X 转动。输入 0° 复位。修改前请另存副本，验证报告绑定到原作者文件的 SHA-256。

## 已检验的范围

1. CadQuery 重新导入 STEP 得到 98 个有效实体，按质心和体积逐件配对。原生实体 4,753 对先筛包围盒，对 121 对做布尔相交，未检出大于 0.001 mm³ 的重叠。驱动轮整圆柱扫掠体至挡泥板最近 2.5 mm，不含同轴轴芯。
2. 独立进程重开 `.blend`，98 件与 STEP 的原始网格包围盒最大差 0.0513 mm。检查 27 个模块及其座件和 260 个外观对象，233 对包围盒重叠候选未检出表面相交。三层裙面含卷边两两相交计数均为 0，最低点离地 58.54 mm。加上鞋面后两侧驱动轮径向外扩 2 mm 的检查通过。
3. 每肩以 1° 步长各检查 37 个姿态，与范围内的固定件未检出表面相交（不含自身输出轴）。相机代理前方 60 mm 内，水平 ±33°、垂直 ±20° 共 253 条针孔采样射线未受遮挡。垂直范围是假设，不是光学校准。

**鞋面不是独立加工件。** 在上述报告以外，另查了两侧 Blender 鞋部。鞋面和鞋趾造型与底板（`Deck`）、挡泥板（`Mudguard`）及前轮叉（`ToeFork`）有局部相交。它们不占用驱动轮的 2 mm 径向预留空间，但要做实物，仍需切分鞋罩，留出装配间隙并设计固定点。

表面检查不能排除一个实体完全包住另一个，离散姿态也不能证明连续运动无碰撞。仍须核对实物板形、排线弯曲空间、固定件与工具通道、负载和重心、转弯稳定性、温升、布料卷入及儿童接触安全。没有做动力学仿真或实机测试。`studies/` 是造型过程记录，含已废弃的中间报告，不作验收依据。

## 复核与重建

在项目根目录执行。环境：项目 `.venv-cad`（Python 3.12、CadQuery 2.8、Pillow）及 Blender 5.2 内置 Python。`--metal` 仅适用于支持 Metal 的设备，CPU 渲染时删掉。图板脚本使用 macOS 冬青黑体和项目中的旧版主图。

```sh
B=/Applications/Blender.app/Contents/MacOS/Blender
P=.venv-cad/bin/python
A=scripts/a1
$P -B "$A/mechanics.py" --check
"$B" -b output/jojo_a1/JoJo_A1.blend --python-exit-code 1 -P "$A/verify.py" -- --read-only
```

完整重建必须选不存在的输出目录；下例不会改写本交付。可用 `JOJO_CAD_PYTHON` 指定另一个已安装 CadQuery 的 Python。

```sh
(
  set -e
  B=/Applications/Blender.app/Contents/MacOS/Blender
  P=.venv-cad/bin/python
  A=scripts/a1
  OUT=output/jojo_a1_rebuild
  mkdir "$OUT" || exit 1
  "$P" -B "$A/mechanics.py" --export "$OUT"
  "$B" -b --factory-startup --python-exit-code 1 -P "$A/model.py" -- build "$OUT"
  "$B" -b "$OUT/JoJo_A1.blend" --python-exit-code 1 -P "$A/verify.py"
  "$B" -b "$OUT/JoJo_A1.blend" --python-exit-code 1 -P "$A/model.py" -- render "$OUT" --views hero --size 1536 --samples 64 --metal
  "$B" -b "$OUT/JoJo_A1.blend" --python-exit-code 1 -P "$A/model.py" -- render "$OUT" --views front side back quarter core --size 1152 --samples 32 --metal
  "$P" -B "$A/board.py" "$OUT"
)
```
