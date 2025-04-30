
# CyberGear Motor Python Control Demo (CyberGear 电机Python控制示例)

## Overview (概述)

This demo provides a multi-threaded Python script to control and log multiple CyberGear motors via CAN bus. It provide closed-loop sine wave and step response tests, automatically saves plots of target and sensor data for each motor when control task is finished.

本示例提供了一个多线程 Python 脚本，用于通过 CAN 总线控制和记录多个 CyberGear 电机。它提供闭环正弦波和阶跃响应测试，并在测试结束后自动保存每个电机的目标和传感器数据图方便PD调参参考。

**Motivation and Hardware Setup (动机和硬件准备):**

Due to limited official support from Xiaomi, this project aims to provide a quick and easy way to validate CyberGear motor control directly on a PC. To enable rapid prototyping and code validation, this repository utilizes a YourCee USB-CAN-V3 converter. This setup allows developers to modify and test code on their PC without the need for STM32-based development boards with a dedicated CAN transceiver. 

The YourCee converter encapsulates serial commands with AT commands, enabling CAN control of Xiaomi CyberGear motors via a virtual serial port CAN tool. The demo primarily focuses on motion control mode (MIT), decoding the motor's actual angle, angular velocity, torque, and temperature from the motor's feedback frame information.

由于小米官方支持较少，本项目旨在提供一种直接在 PC 上快速简便地验证CyberGear 电机控制的方法。为了实现快速原型设计和代码验证，本仓库使用基于 YourCee 的 USB-CAN-V3 转换器。这种设置允许开发者在他们的 PC 上修改和测试代码，而无需使用基于 STM32 的开发板（需要真正的 CAN 收发器）。

YourCee 转换器通过 AT 指令封装串口指令，从而可以通过虚拟串口 CAN 工具实现对小米 CyberGear 电机的 CAN 控制。示例项目主要以运控模式 (MIT) 为主，从电机反馈的帧信息解码电机实际的角度、角速度、扭矩和温度。

---

## Quick Start (快速开始)

### 1. Prepare Environment (环境准备)

#### Requirements (依赖)

- Python 3.9
- numpy
- matplotlib
- pyserial

#### Install with Conda (Recommended) (推荐使用 Conda 安装)

**Windows:**

Run the `setup_cybergear_env.bat` 

双击 `setup_cybergear_env.bat`运行环境配置脚本

```bat
@echo off
conda create -y -n cybergear_env python=3.9 numpy matplotlib pyserial
echo To activate the environment, run: conda activate cybergear_env
pause
```

**Linux:**

Run ```bash setup_cybergear_env.sh``` in terminal

终端中运行```bash setup_cybergear_env.sh``` 

```bash
#!/bin/bash
conda create -y -n cybergear_env python=3.9 numpy matplotlib pyserial
echo "To activate the environment, run: conda activate cybergear_env"
```

#### Or install with pip (或使用 pip 安装):

```bash
pip install -r requirements.txt
```

`requirements.txt`:

```
numpy
matplotlib
pyserial
```

---

### 2. Run the Demo (运行示例)

1.  Connect your CyberGear motors and CAN adapter. (连接 CyberGear 电机和 CAN 适配器。)
    *   Ensure the YourCee USB-CAN-V3 converter is properly connected and configured. (确保 YourCee USB-CAN-V3 转换器已正确连接和配置。)
2.  Ensure that the motor's power supply is within the specifications outlined in the manual. Insufficient power can cause malfunctions during rapid direction changes or when the motor stops abruptly. (确保电机的供电在说明书要求的范围内。电源功率太小会在电机过快反向或停止的时候发生故障。)
3.  Edit `serial_port_name` in `Demo.py` to match your COM port (e.g., "COM5" or "/dev/ttyUSB0"). (修改 `Demo.py` 中的 `serial_port_name`，设置为你的串口号（如 "COM5" 或 "/dev/ttyUSB0"）。)
4.  Activate the environment: (`激活环境:`)
    -   `conda activate cybergear_env`
5.  Run the script: (`运行脚本:`)

    ```bash
    python Demo.py
    ```
6.  After execution, plots will be saved in the `plots` directory. (运行结束后，所有图片会自动保存在 `plots` 文件夹。)

**7.  Tune the `k_p`, `k_d` according to step response and tracking metrics in plots. (根据plot曲线追踪性能和阶跃响应调整pd参数 `k_p`, `k_d`)**

---

### 3. Run with customized traj (运行自定义的电机轨迹)
Coming soon...

