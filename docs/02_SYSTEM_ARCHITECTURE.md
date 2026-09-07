# 02. 系统架构与技术拓扑 (System Architecture)

JoJo 机器人采用经典的**端-边-云协同（Cloud-Edge-Device Collaborative）**具身智能架构，既兼顾了边缘端的低延迟动作响应与安全防护，又利用了云端超大规模多模态大模型的认知与幽默对话能力。

---

## 一、 系统总体架构拓扑

```mermaid
graph TD
    subgraph 云端认知大脑 [Cloud Multi-Modal AI Engine]
        VLM[视觉大语言模型: GPT-4o / Qwen-VL / Claude]
        LLM[角色扮演智能体 Agent: 淘气有爱的鸭鸭伴侣]
        TTS[拟人化情感语音合成: CosyVoice / Edge-TTS]
        STT[高精度流式语音识别: FunASR / Whisper API]
    end

    subgraph 树莓派 5 边缘中枢 [Edge Compute: Raspberry Pi 5]
        CoreOS[Raspberry Pi OS 64-bit Bookworm]
        VisionSvc[本地视觉服务: OpenCV / 人脸追踪 / 目标捕获]
        AudioSvc[音频流中继: 离线唤醒词 / VAD静音检测]
        ActionEngine[动作编排引擎: 芭蕾动作库 / 逆运动学]
        StateFSM[状态机: 睡眠/倾听/跳舞/巡游/观察]
    end

    subgraph 物理执行机构 [Physical Actuators & Sensors]
        Camera[广角摄像头 (粉色蝴蝶结内)]
        MicSpk[USB全向麦克风 + 3W腔体喇叭 (胸前格栅内)]
        Eyes[2 × 1.28寸 GC9A01 圆形彩屏 (眼睛动画)]
        Servos[左右肩部 MG90S 舵机 (机械手臂挥舞)]
        Motors[左右 N20 减速马达 (底盘轮滑鞋直驱)]
        Touch[头顶电容式触摸传感器 (摸头互动)]
    end

    %% 信号与数据流连接
    Camera -->|MIPI CSI / USB 视频流| VisionSvc
    MicSpk -->|USB / I2S 音频流| AudioSvc
    Touch -->|GPIO 中断信号| StateFSM

    VisionSvc -->|特征抓拍 / 压缩传输| VLM
    AudioSvc -->|音频切片流| STT
    STT --> LLM
    VLM --> LLM
    LLM --> TTS
    TTS -->|流式音频返回| AudioSvc
    LLM -->|语义意图与动作标签| ActionEngine

    ActionEngine -->|I2C 控制指令| Servos
    ActionEngine -->|GPIO / PWM 速度控制| Motors
    StateFSM -->|SPI 图像绘制指令| Eyes
```

---

## 二、 供电与电气隔离设计（极重要防烧机制）

树莓派 5 性能强劲，满载峰值电流可达 4A~5A。如果在同一个电源通路上直接连接大扭矩舵机或电机，马达启停瞬间产生的**反向电动势（BEMF）**与**电压跌落（Brownout）**会直接导致树莓派 5 崩溃重启甚至损坏元器件。

因此，本项目采用**“主控计算”与“动力机构”双路独立稳压**方案：

```mermaid
flowchart LR
    Battery[2S 锂电池组 7.4V ~ 8.4V<br>2节 18650 / 21700] --> MainSwitch[带指示灯船型开关]
    MainSwitch --> Fuse[自恢复保险丝 5A]

    Fuse --> Buck1[DC-DC 高性能降压模块 A<br>5V / 5A 输出 (MP2315 / XL4015)]
    Fuse --> Buck2[DC-DC 高性能降压模块 B<br>5V / 3A 输出 (LM2596 / MP1584)]

    Buck1 -->|Type-C 专用供电线| Pi5[树莓派 5 主控板<br>专用计算电源]
    Buck2 -->|大电流接线端子| Driver[TB6612 电机驱动板 + PCA9685 舵机板<br>动力专用电源]

    Pi5 -.->|共同参考地线 GND 必须相连| Driver
```

### 电气规范要点
1. **共地连接（Common Ground）：** 树莓派的 GND 必须与电机驱动板、舵机驱动板的 GND 紧密连在一起，确保 I2C / PWM 控制信号具有相同的参考零电位。
2. **滤波电容：** 在动力电机的电源输入端并联一颗 $470\,\mu\text{F} \sim 1000\,\mu\text{F}$ 的低阻抗电解电容，用于吸收瞬间浪涌电流。
3. **低压保护：** 2S 电池组配备带有过充/过放/短路保护的 BMS 保护板，电压低于 $6.0\,\text{V}$ 时自动切断输出，保护锂电池寿命。

---

## 三、 硬件引脚分配表（Pinout Mapping）

树莓派 5 的 40-Pin GPIO 引脚分配清晰规划如下：

| 功能模块 | 对应外设 | 树莓派 5 接口 / 引脚编号 | 通信协议 | 作用说明 |
| :--- | :--- | :--- | :--- | :--- |
| **视觉输入** | 广角摄像头模块 | CAM/DISP0 (22-pin mini CSI) | 4-lane MIPI | 实时人脸与图画识别采集 |
| **眼睛表情** | 2 × 1.28寸圆形屏幕 | GPIO 10 (MOSI), 11 (SCLK), 8/7 (CS) | 高速硬件 SPI | 渲染眨眼、爱心瞳孔动画 |
| **手臂舵机** | PCA9685 16路PWM板 | GPIO 2 (SDA), GPIO 3 (SCL) | I2C (0x40) | 驱动左肩、右肩 MG90S 舵机 |
| **底盘驱动** | TB6612FNG 驱动板 | GPIO 17, 27 (左轮方向), GPIO 22 (PWM)<br>GPIO 23, 24 (右轮方向), GPIO 25 (PWM) | GPIO + 硬件定时器 PWM | 控制左/右轮滑鞋前进、后退与转向 |
| **头部触控** | TTP223 电容触摸板 | GPIO 4 (带下拉电阻中断) | 数字电平 GPIO | 感知摸头动作，触发撒娇 |
| **语音收发** | USB免驱声卡模块 | USB 2.0 端口 | USB Audio Class | 驱动胸口 3W 扬声器与麦克风 |

---

## 四、 软件分层与事件响应流

软件系统采用 Python 3.12 异步事件循环（`asyncio`）构建，解耦为 4 个核心服务进程：

1. **`Sensory Service`（感知服务）：**
   - 监听触摸引脚电平中断；
   - 维持麦克风实时音频缓冲区，执行 VAD（Voice Activity Detection）端点检测；
   - 开启后台 OpenCV 线程检测孩子人脸位置（计算人脸在画面中的偏移偏差 $\Delta x, \Delta y$）。
2. **`Interaction & Agent Service`（认知与对话服务）：**
   - 状态机管理（待机、聆听、思考、跳舞、撒娇）；
   - 与大模型 WebSocket 建立持久流式连接，发送语音片段与相机静态截图；
   - 解析大模型返回的结构化标签，例如：`[ACTION: BALLET_SPIN] [EMOTION: HAPPY] 好的呀，看我给你转个圈！`。
3. **`Motion Controller`（运动控制服务）：**
   - 接收动作标签，调用预设的动作轨迹生成器（Trajectory Interpolation）；
   - 使用 S 曲线加减速算法平滑控制两轮轮速，杜绝启停骤停造成的机身晃动；
   - 协调两只手臂的摆动周期与音乐节拍同步。
4. **`Expression Renderer`（表情渲染服务）：**
   - 基于 Pygame / Pillow 在后台连续向两块 SPI 屏幕刷写 30 FPS 的可爱瞳孔动态动画。
