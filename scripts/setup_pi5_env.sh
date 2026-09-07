#!/usr/bin/env bash
# JoJo Robot - 树莓派 5 边缘软件与驱动环境一键初始化脚本
# 适用系统: Raspberry Pi OS 64-bit (Debian Bookworm)

set -e

echo "=========================================================="
echo "    JoJo Robot - Raspberry Pi 5 基础环境自动化安装程序"
echo "=========================================================="

# 1. 检查 root / sudo 权限
if [ "$EUID" -ne 0 ]; then
  echo "[!] 请使用 sudo 权限运行此脚本: sudo bash scripts/setup_pi5_env.sh"
  exit 1
fi

REAL_USER=${SUDO_USER:-$USER}
REAL_HOME=$(getent passwd "$REAL_USER" | cut -d: -f6)

echo "[+] 正在更新软件源与安装系统基础工具..."
apt update && apt upgrade -y
apt install -y \
    python3-pip \
    python3-venv \
    python3-dev \
    i2c-tools \
    libcamera-dev \
    libcamera-tools \
    portaudio19-dev \
    libatlas-base-dev \
    git \
    build-essential \
    libasound2-dev

echo "[+] 正在启用树莓派硬件总线 (I2C, SPI)..."
raspi-config nonint do_i2c 0
raspi-config nonint do_spi 0

echo "[+] 正在为用户 $REAL_USER 配置硬件访问权限 (i2c, gpio, audio, video)..."
usermod -aG i2c,gpio,audio,video "$REAL_USER"

echo "[+] 正在创建 Python 专用虚拟环境 (venv)..."
VENV_DIR="$REAL_HOME/jojo_env"
if [ ! -d "$VENV_DIR" ]; then
    sudo -u "$REAL_USER" python3 -m venv "$VENV_DIR"
fi

echo "[+] 正在安装 Python 机器人控制与多模态核心依赖包..."
sudo -u "$REAL_USER" "$VENV_DIR/bin/pip" install --upgrade pip
sudo -u "$REAL_USER" "$VENV_DIR/bin/pip" install \
    adafruit-circuitpython-pca9685 \
    adafruit-circuitpython-motor \
    adafruit-circuitpython-framebuf \
    Pillow \
    pygame \
    websockets \
    requests \
    numpy \
    pyaudio \
    opencv-python-headless

echo "=========================================================="
echo " [√] 树莓派 5 环境初始化成功！"
echo " 激活虚拟环境命令: source ~/jojo_env/bin/activate"
echo " 检测 I2C 总线连接命令: i2cdetect -y 1"
echo "=========================================================="
