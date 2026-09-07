# JoJo Robot - 机器人软件中枢 (Software Runtime)

本目录包含 JoJo 芭蕾轮滑机器人在树莓派 5 边缘端运行的软件模块。

## 模块结构规划

- `drivers/`：底层驱动封装（TB6612 电机差速控制、PCA9685 舵机 PWM 控制、GC9A01 双圆屏 SPI 表情刷写）
- `sensors/`：感知采集模块（USB/CSI 摄像头抓拍、USB 麦克风录音与 VAD 静音检测、触摸电平中断）
- `ai_agent/`：端云多模态交互模块（大模型对话、视觉识画、拟人化角色扮演 Prompt、TTS 语音播报）
- `motion/`：芭蕾动作编排库（原地旋转跳舞、挥手打招呼、双手拥抱、循迹巡游）
- `main.py`：主服务入口（基于 `asyncio` 的事件总线与状态机）
