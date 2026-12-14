# JoJo A3 · 交互抓握双臂 + 五点防倾底盘 MuJoCo 仿真

在 macOS 上双击 [JoJo_A3.command](../JoJo_A3.command)，或在项目根目录运行 `sim/JoJo_A3.command`（默认启动 **50 g 真实摩擦抓举搬运** 任务；按 `1` 切回房间绕柜 + 双臂挥动演示，按 `5` 看 4 N 高位前推防倾，按 `6` 看 7° 下坡通电驻车，按 `7` 看 3 mm 门槛爬越）。A1 与 A2 基线分别保留在 [sim/](../) 与 [sim/a2/](../a2/) 不动。

[观看 50 g 抓举搬运录像](results/grasp.mp4) · [观看房间演示录像](results/demo.mp4) · [A1 → A2 → A3 完整对比报告](results/REPORT.md) · [逐回合原始指标](results/report.json) · [A3 质量与惯量](mass.json) · [A3 CAD 与外观审阅](../../output/jojo_a3/README.md)

![JoJo A3 真实摩擦柔垫夹爪抓举 50 g 方块画面](results/grasp.png)

## 相对 A2 的核心升级

- **每臂 3 自由度 + 主动柔垫夹爪**：肩俯仰（−35°..+55°）、肩偏航（−20°..+55°）与双指对称柔垫夹爪（−14°..+32°，限矩 ±0.08 N·m），支持真实摩擦接触抓取、抬升并移动搬运 50 g 轻量方块（零伪焊、无外挂吸附）。
- **五点防倾 + 50 mm 驱动轮 + 25.4 mm 大后球**：驱动轴前移至 `DRIVE_Y=-36 mm`、轮距 116 mm、轴后距 100 mm、后桥配 220 g C360 黄铜块；鞋尖内置双前防倾缓冲球（离地 3.4 mm），平地不拖地，遇 **4–5 N** 推力时在 **6.0°–7.2°** 倾角内兜住并自动回正。驱动轮升级为 Ø50×9 mm + Pololu #5195（298:1 HPCB，名义连续限矩 80 mN·m），可全项通过 **2 mm** 直角门槛，并可翻越 **3 mm** 直角门槛（下坎刚性落差时后球存在 64 ms 瞬时离地）。

## 常用命令

```sh
PY=sim/.venv/bin/python
"$PY" -B -m sim.a3 view grasp
"$PY" -B -m sim.a3 run grasp --payload-g 50
"$PY" -B -m sim.a3 run push --push-n 4.0
"$PY" -B -m sim.a3 run slope --slope-deg 7
"$PY" -B -m sim.a3 run threshold --threshold-mm 3
"$PY" -B -m unittest -v sim.a3.test_a3 sim.a2.test_a2 sim.test_sim
```

[jojo.xml](jojo.xml) 与相邻 [assets](assets/) 可独立加载于 `mujoco.MjModel.from_xml_path`（12 刚体、11 关节、10 执行器：2 驱动轮 + 左右各 4 臂/指关节）。
