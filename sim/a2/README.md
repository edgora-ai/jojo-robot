# JoJo A2 · 稳定底盘 MuJoCo 仿真

在 macOS 上双击 [JoJo_A2.command](../JoJo_A2.command)，或在项目根目录运行 `sim/JoJo_A2.command`。本目录为针对 A1 仿真暴露的倾覆、坡道蠕动与装饰轮刮坎问题建立的独立迭代版本；A1 基线保留在 [sim/](../) 不动。

[观看 A2 3 倍速演示](results/demo.mp4) · [A1 vs A2 测试与失效对比](results/REPORT.md) · [173 次试验原始指标](results/report.json) · [A2 分件质量与惯量](mass.json) · [A2 CAD 与视觉审阅](../../output/jojo_a2/README.md)

![JoJo A2 仿真画面，右侧为路径、缩放后的三点支撑图与重心投影](results/demo.png)

## 相对 A1 的工程迭代

- **支撑多边形与质心**：驱动轴前移 14 mm、后球轮后移 14 mm（轮距 108 mm、轴后 **93 mm**）；电池后移 10 mm、Pi 5 后移 8 mm；金属后桥下增配一块 46.15 × 24 × 16 mm 实心 C360 黄铜配重（CAD 体积约 17,667 mm³ ≈ **150 g**）。整机估值 1.65 kg，质心移至 `(−32.42, 0, 123.89)` mm，静态支撑余量由 14.5 mm 增至 **30.4 mm**。因轴前移，相对驱动轴的裙摆保守半径同步增至 **192 mm**（A1 为 178 mm）。
- **装饰轮间隙**：六只不承重装饰轮的离地间隙由 3.5 mm 抬升至 **8.0 mm**，跨越 5 mm 门槛不再先撞装饰轮。
- **控制与力矩**：加入基于轮编码器的**通电位置保持**（`HOLD_KP=6.0, HOLD_KI=2.0`，仅在静止阶段且轮速低于 0.35 rad/s 后锁存；可用 `--no-hold` 关闭对照，**不等于断电机械驻车**）。名义轮侧力矩按 `docs/07_HARDWARE_BOM_RESEARCH.md` 中 Pololu #5193 最大效率连续点设为 **0.040 N·m**（`0.41 kg·cm`），并在回归中保留 0.020 N·m 对照。

## 常用命令

共用已挂载的 `sim/.venv`（遵循 [sim/README.md](../README.md) 的外置盘核验规则）：

```sh
PY=sim/.venv/bin/python
"$PY" -B -m sim.a2 view demo
"$PY" -B -m sim.a2 run push --push-n 2.0
"$PY" -B -m sim.a2 run slope --slope-deg 7
"$PY" -B -m sim.a2 run slope --slope-deg 3 --no-hold
"$PY" -B -m sim.a2 run threshold --threshold-mm 2
"$PY" -B -m unittest -v sim.a2.test_a2 sim.test_sim
```

[jojo.xml](jojo.xml) 与相邻 [assets](assets/) 可独立加载于 `mujoco.MjModel.from_xml_path`。从 A2 Blender 作者文件重新提取视觉网格：`blender -b output/jojo_a2/JoJo_A2.blend --python-exit-code 1 -P sim/export_a2.py -- "$RUNS/a2-visuals"`。
