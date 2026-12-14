# JoJo A1 · MuJoCo 动力学仿真

在 macOS 上双击 [JoJo.command](JoJo.command)，或在项目根目录运行 `sim/JoJo.command`。默认演示 50 秒：JoJo 在 2 × 2 m 房间内转向，经三个已知路径点绕过柜子，停车后挥动双臂。结束后画面保留，按 `R` 重跑。**这是状态反馈下的刚体仿真，不是用摄像头自主找路，也不是实机安全证明。**

[观看 3 倍速演示](results/demo.mp4) · [本次测试与失败工况](results/REPORT.md) · [165 次试验指标](results/report.json) · [分件质量与惯量](mass.json)

![仿真画面，右侧为路径、三点载荷和重心投影](results/demo.png)

## 操作

| 按键 | 功能 |
|---|---|
| `1` / `2` | 房间演示 / 手动驾驶。在手动模式用 `WASD` 或方向键，松开后减速。 |
| `3` / `4` | 100 ms 控制延迟制动 / 双臂挥动三个周期。 |
| `5` / `6` / `7` | 1 N 高位前推 / 3° 等效下坡驻车 / 5 mm 门槛。可观察失败，不要把仿真停帧误作实机保护。 |
| `8` / `9` / `0` | 原地旋转一圈 / 到点（种子 7）/ 静置。 |
| `V` | 跟随、俯视房间、蝴蝶结摄像头依次切换。镜头视图显示理想鞋前测距，`--` 表示未命中。 |
| `C` | 切换外观与碰撞代理、接触点及测距射线。镜头视图只显示外观。 |
| 鼠标拖动 / 滚轮 | 切回跟随视角并旋转 / 缩放。 |
| 空格 / `R` / `Esc` | 暂停或继续 / 当前场景复位 / 退出。 |

小地图向右是世界 +X、向上是 +Y。黄色圆是 **178 mm 半径**的裙摆保守包络，青线是预定路线，不是实测轨迹。支撑图则始终以机体前方朝上，黄色点为沿重力投影的重心，三个顶点按左驱动轮、右驱动轮、后支撑的瞬时法向载荷着色；红色表示不足 0.01 N。图中的最小余量和最大倾角是本回合历史极值。`STOP` 可在画面和终端查看失败原因。`map_stop` 是根据已知地图预判接近障碍后减速，允许倒车脱离。

## 环境

- 本机已配置独立的 `sim/.venv`，链接到已登记的外置 APFS 开发卷。启动器会先检查本机挂载状态。缺盘时停止，**不要删链接、创建同名环境或回退到 CAD 环境**。在终端运行本机命令前也可用 `python3 -B "$HOME/.local/share/agent-storage/move_verified_storage.py" check-mount` 核验。
- 在另一台电脑或全新副本中，用 CPython 3.12 创建独立环境。仅当 `sim/.venv` 既不存在也不是链接时执行：

```sh
test ! -e sim/.venv && test ! -L sim/.venv && \
  python3.12 -m venv sim/.venv && \
  sim/.venv/bin/python -m pip install -r sim/requirements.txt
```

本次为 Apple Silicon、Python 3.12.11、MuJoCo 3.4.0。无窗口的 `run`、`suite` 和 `check` 不用显示器；`view` 需要 GLFW 桌面 OpenGL，`movie` 还需要可用的 MuJoCo 渲染上下文和带 libx264 的 `ffmpeg`。运行不需要 Blender、CadQuery、ROS、网络或实体机器人。窗口直接使用主线程，无需 `mjpython`。

## 命令行

从项目根目录运行，所有示例均使用同一物理引擎。`view` 和 `run` 默认是 `demo`。除 `manual` 仅限窗口，所有任务均可用两种入口。`run` 打印 JSON；试验达标返回 0，未达标返回 1，输入错误或目录已存在返回 2。

```sh
PY=sim/.venv/bin/python
"$PY" -B -m sim view manual
"$PY" -B -m sim run forward
"$PY" -B -m sim run goto --step-ms 1 --seed 7
"$PY" -B -m sim run brake --delay-ms 100
"$PY" -B -m sim view push --push-n 1
"$PY" -B -m sim view slope --slope-deg 7
"$PY" -B -m sim run threshold --threshold-mm 2
"$PY" -B -m sim run brake --delay-ms 100 --mass-kg 2 --com-mm -10 0 180 \
  --friction 0.3 --follower-mu 0.02 --torque-nm 0.010
"$PY" -B -m unittest -v sim.test_sim
```

其他任务名：`idle`、`left_only`、`right_only`、`both`、`reverse`、`left`、`right`、`spin`、`wave`、`duet`。`--step-ms` 为 1 或 2；控制延迟必须是物理步长的整数倍。`--com-mm X Y Z` 指整机零姿态重心，原点为驱动轴中点的地面投影，前正后负、左正右负、上正下负。该选项会移动固定质量预算并重算惯量，**不会移动外壳或证明电池能装在该位置**。窗口数字键更换任务但沿用启动时的质量、力矩、摩擦与步长。

### 保存、复查与导出

`RUNS` 指向已准备好的可写试验根目录；每个输出子目录必须是**未使用的新名字**。本机将大文件放在验盘通过、登记过的 SSD 任务目录下，缺盘时不要执行写入。完整回归约产生 36 MiB 压缩记录。`suite` 返回码只判定名义配置与时间步对照，不把工程探针归到通过组。

```sh
: "${RUNS:?请先设置已核验的试验根目录}"
PY=sim/.venv/bin/python
"$PY" -B -m sim run brake --delay-ms 50 --out "$RUNS/brake-test"
"$PY" -B -m sim suite "$RUNS/regression"
"$PY" -B -m sim check "$RUNS/regression"
"$PY" -B -m sim export "$RUNS/standalone"
"$PY" -B -m sim movie "$RUNS/recording"
```

- `run --out` 写 `trace.jsonl.gz` 与 `result.json`。`suite` 写 `report.json` 和按 `nominal / half_step / sweep / stress` 分组的逐回合 `*.jsonl.gz`。`check` 对批次逐个复算 SHA-256、时间线、帧数、配置、初末位姿、最后载荷和汇总；它不是重跑物理。重新求解请用 `suite` 新目录。
- [jojo.xml](jojo.xml) 与相邻 [assets](assets/) 可直接复制到一起，用 `mujoco.MjModel.from_xml_path` 独立加载。XML 是平地、自由基座、两个轮轴和两个活动肩轴；直接打开没有 Python 导航控制。`export` 另存该组合和 `mass.json`。`movie` 输出 1280 × 720 的 `demo.mp4`、`demo.png` 与同一回合 `demo.json`。
- 运行时不再读取原始作者文件。如需从核验过的 A1 重新提取外观，使用 Blender 5.2 后台模式：`blender -b output/jojo_a1/JoJo_A1.blend --python-exit-code 1 -P sim/export_a1.py -- "$RUNS/new-visuals"`。输出仅供核对，不会自动替换当前仿真资产。

## 机械与控制接口

[几何清单](assets/manifest.json) 保存 A1 来源哈希、毫米包围盒、关节原点/轴、显示屏贴图与逐网格校验值。Blender 的正视图左右标签与机器人自身左右相反，导出时换侧；点坐标变换为 `(-y_blender - 22, x_blender, z_blender) / 1000`，仿真使用 m、kg、s、rad、N、N·m。外观减面为 47 个网格，均无接触且不贡献第二份质量。

- [model.py](model.py) 构造 MJCF、惯量及传感器。基座与世界间只有自由关节，无焊接、无主动扶正。两个圆柱动力轮和固定于基座的低切向摩擦球承担地面载荷。球不是带轴承的滚动球轮。六个装饰轮名义离地 3.5 mm，仅做低位球形间隙检查。裙摆不承重，平面障碍检查保留裙摆外包络；低门槛单独检查。机壳、喙、手臂、鞋为简化碰撞体，保留 MuJoCo 同刚体/相邻父子过滤，对活动臂与壳体显式启用接触。没有完整布料或精细自碰验证。
- [tasks.py](tasks.py) 每 20 ms 更新命令 `v, w`。轮速为 `(v − w b/2)/r` 和 `(v + w b/2)/r`，每轮有独立力矩上限。`goto` 在空场使用无噪声的位姿和目标；`demo` 使用已知柜体计算路径点。制动用真值裙摆间距，不用相机或测距触发。肩部每侧仅一轴，非表达任务将双臂质量并入基座。没有活动头、抓取、收轮或学习策略。
- [engine.py](engine.py) 的 `Experiment(Task('forward')).advance()` 推进一个控制周期或到终止事件。`state()` 给当前状态；`run(record=回调)` 记录初始状态和每个控制周期的结果；`result()` 在回合结束后给指标。可在 `Task('manual')` 下设置 `e.policy.manual = (v, w)`，单位为 m/s、rad/s。只在 `reset` 设置基座初态，后续由 `mj_step` 积分。`push` 是明确注入的外力试验。
- [suite.py](suite.py) 的压缩日志首行包含任务、参数、重力、质量预算、控制顺序和传感器偏移/维度。中间每行有 `t`、阶段、路径点、`qpos`（xyz、wxyz、左右轮角、可选左右肩角）、`qvel`（线速度、基座局部角速度、关节速度）、`com`、`goal_local`、`sensors`、`command`、延迟前 `requested`、实际 `ctrl`、瞬时 `torque`、左/右/后 `normal_N`、`gap_m` 和外加广义力 `external`。末行是 `result`。力矩峰值和饱和以积分步实际使用的力矩统计；位姿、投影、载荷在积分后重新求解。50 Hz 抽样不等于物理步全量，不能只用日志帧推回每个 1–2 ms 瞬态。

更改机身、轮位、时间步、控制器或质量假设后，应重新生成对应的独立模型、重跑基线并另存报告，不能沿用旧成绩。
