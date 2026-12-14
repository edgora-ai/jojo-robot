# JoJo-Robot (芭蕾轮滑鸭机器人) 🩰🦆

> **An Open-Source Embodied AI Companion Robot Powered by Raspberry Pi 5 & Mobile Manipulation**  
> 专为女儿打造的高互动性、有温度的智能陪伴伙伴，同时也是打通**移动操作（Mobile Manipulation）**全链路的具身智能开源实验平台。

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)
[![Platform](https://img.shields.io/badge/Platform-Raspberry%20Pi%205-red.svg)](https://www.raspberrypi.com/products/raspberry-pi-5/)
[![3D Modeling](https://img.shields.io/badge/3D%20Tool-Blender%204.x-orange.svg)](https://www.blender.org/)
[![Python](https://img.shields.io/badge/Python-3.12-brightgreen.svg)](https://www.python.org/)

---

## 🎨 灵感与原画设计

### 最新工程建模与 MuJoCo 物理仿真（A1 → A2 → A3，2026-12-14）

项目已形成三代并存、可独立复现的 CAD + Blender 外观 + MuJoCo 动力学仿真体系（A1 / A2 / A3 联合单测 32/32 通过；仿真当前采用估值参数与真值状态反馈，尚未放行实机）：

- **JoJo A3（当前主推 · 3 自由度抓握双臂 + 五点防倾 Ø50 轮底盘）**
  - 外观与机械核心（99 个 STEP 实体 0 干涉、3-DOF 全行程 0 碰撞）：[A2/原图/A3 对比展板](output/jojo_a3/design_board.png) · [五点防倾底盘布局](output/jojo_a3/layout.png) · [建模说明](output/jojo_a3/README.md) · [Blender 文件](output/jojo_a3/JoJo_A3.blend) · [STEP 核心](output/jojo_a3/JoJo_A3_core.step)
  - MuJoCo 仿真（173 回合 / 95,553 帧独立核验；真实摩擦抓举 50–150 g、4–5 N 推力前防倾兜底、3°/7° 下坡通电驻车、2 mm 门槛全项通过 / 3 mm 翻越）：[50 g 真实抓举录像](sim/a3/results/grasp.mp4) · [房间导航演示录像](sim/a3/results/demo.mp4) · [A1→A2→A3 对比报告](sim/a3/results/REPORT.md) · [使用说明与一键启动](sim/a3/README.md)
- **JoJo A2（稳定性升级基线 · 轴后 93 mm + 150 g 黄铜配重 + 通电保持）**：[对比展板](output/jojo_a2/design_board.png) · [建模说明](output/jojo_a2/README.md) · [A1→A2 仿真对比报告](sim/a2/results/REPORT.md) · [仿真说明](sim/a2/README.md)
- **JoJo A1（连续蛋形工程化基线与 MuJoCo 仿真基准）**：[对比展板](output/jojo_a1/design_board.png) · [建模说明](output/jojo_a1/README.md) · [A1 基线仿真报告](sim/results/REPORT.md) · [仿真说明](sim/README.md)

<div align="center">
  <img src="output/jojo_a3/design_board.png" alt="JoJo A2 / 原图 / A3 对比展板" width="760" />
  <p><em>最新 JoJo A3（3 自由度柔垫抓握双臂 + 五点防倾 Ø50 轮底盘）与 A2 及原始效果图对比</em></p>
</div>

项目的核心外观源自女儿亲手创作的原画：一只身穿粉色芭蕾舞裙（Tutu）、脚踩双轮滑鞋、拥有科技感银灰色机械手臂和胸前发声格栅的呆萌小黄鸭。

<div align="center">
  <img src="assets/cute-3d-jojo.png" alt="JoJo 原画设计图" width="450" style="border-radius: 12px; box-shadow: 0 4px 12px rgba(0,0,0,0.15);" />
  <p><em>图 1：女儿定制的“芭蕾轮滑小鸭 JoJo”设计原画</em></p>
</div>

---

## 🌟 核心亮点与工程特色

1. **原画神还原与巧妙工程融合：**
   - **双脚轮滑鞋：** 转化为**两轮差速驱动底盘**，结合后置万向球轮，支持前进、巡航与**“芭蕾原地转圈”**；
   - **银灰色机械手：** 左右肩部内置 9g 金属齿舵机，支持 0~120° 抬举，实现迎宾挥手、举手要抱抱与递糖果；
   - **胸前椭圆网格：** 内部严丝合缝嵌入 40mm 腔体小扬声器与全向麦克风，形成天然的发音与拾音腔；
   - **芭蕾蓬蓬裙（Tutu）：** 成为天然的结构裙摆，优雅遮蔽所有内部机械底板、电线与电机螺丝。

2. **树莓派 5 强劲边缘中枢：**
   - 搭载四核 Cortex-A76 @ 2.4GHz 处理器，兼具本地轻量视觉（YOLOv8 / OpenCV 人脸检测）与云端多模态大模型调度；
   - 严格采用**“主控计算”与“动力电机”双路 DC-DC 隔离稳压供电**（5V 5A + 5V 3A），杜绝舵机启停电磁干扰与死机。

3. **灵动眼神与多模态情感表达：**
   - 眼部嵌入两块 **1.28寸 GC9A01 240×240 高清圆形 IPS 彩屏**，支持高光大瞳孔、开怀弯月笑眼、爱心眼、眩晕眼等生动动画；
   - 头顶蝴蝶结内藏针孔广角摄像头，实现平视女儿、人脸识别与涂鸦画作理解。

4. **双轨演进（亲子陪伴 + 具身智能）：**
   - **短期（对女儿）：** 做出真正看得见（识图）、听得懂（自然对话）、有情绪（眨眼撒娇）、能跳舞的家庭萌宠；
   - **长期（对开发者）：** 对标 Hugging Face **LeRobot** 与 Mobile ALOHA 范式，沉淀移动导航、示教模仿学习与手眼标定硬核技术。

---

## 📂 项目工程目录导航

```
jojo-robot/
├── README.md                      # 项目主文档与导航指南
├── LICENSE                        # Apache 2.0 开源协议
├── assets/
│   └── cute-3d-jojo.png           # 女儿的手绘原画设计图
├── docs/                          # 核心技术文档体系
│   ├── 01_PROJECT_GOALS.md        # 项目使命与双轨目标规划
│   ├── 02_SYSTEM_ARCHITECTURE.md  # 系统架构、电气隔离与引脚定义
│   ├── 03_BLENDER_MODELING_SPEC.md# Blender 3D 建模手册与分件规范
│   ├── 04_IMPLEMENTATION_PLAN.md  # 四阶段研发里程碑与实施甘特图
│   ├── 05_BOM_AND_SUPPLIES.md     # 详细 BOM 采购清单与器件选型
│   └── 06_MICRODUCK_DEEP_DIVE.md  # Hugging Face Microduck 深度技术剖析
├── scripts/                       # 自动化辅助工具
│   ├── generate_jojo_pi5_rig.py   # Blender 自动化生成 1:1 硬件骨架脚本
│   └── setup_pi5_env.sh           # 树莓派 5 边缘环境一键初始化 Shell 脚本
└── software/                      # 机器人边缘控制程序
    ├── README.md                  # 软件架构与模块设计
    └── requirements.txt           # Python 核心运行依赖
```

---

## 🚀 快速上手起步指南

### 1. 在 Blender 中一键生成硬件与外壳骨架
1. 打开电脑上的 **Blender**（推荐 4.x 版本）；
2. 切换至顶部的 **`Scripting`（脚本工作区）**；
3. 打开或复制本地脚本：[`scripts/generate_jojo_pi5_rig.py`](scripts/generate_jojo_pi5_rig.py)；
4. 点击右上角 **`▶ Run Script`**，即可一键生成 1:1 精确尺寸的树莓派 5、电机、舵机、电池占位体与 JoJo 外壳轮廓。

### 2. 树莓派 5 边缘软件环境一键安装
在树莓派 5（Raspberry Pi OS 64-bit）上打开终端，运行：
```bash
sudo bash scripts/setup_pi5_env.sh
```
脚本将自动启用 I2C、SPI 硬件总线，并配置好专属 Python 虚拟环境及全部驱动库。

---

## 🛠️ 研发实施四步法

| 阶段 | 核心任务 | 里程碑交付物 |
| :--- | :--- | :--- |
| **阶段一：虚拟原型与 3D 打印** | 运行 Blender 脚本，完成布尔开孔，分件切片打印 | 完整无隙的外壳初样，热熔螺母安装就绪 |
| **阶段二：台架电气与驱动打通** | 双路稳压电源焊接，电机差速调速，舵机与圆屏测试 | 桌面台架通过 Python 脚本实现多外设协同 |
| **阶段三：整机总装与陪伴 AI 交付** | 走线封装，**与女儿共同完成丙烯涂装**，上线多模态语音对话 | **JoJo 1.0 实体诞生！完成看画与跳舞陪伴** |
| **阶段四：具身智能硬核演进** | 接入 ROS 2 节点通信，跑通手眼协调与 LeRobot 模仿学习 | 具备语义抓取能力的具身移动操作平台 |

---

## 📄 许可证 (License)

本项目遵循 [Apache License 2.0](LICENSE) 开源协议。欢迎所有人 fork、修改、为孩子制作专属的实体 AI 机器人伙伴！
