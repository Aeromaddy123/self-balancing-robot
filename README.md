# 🤖 Self-Balancing Autonomous Robot

> Two-wheeled inverted pendulum robot with 4 intelligent operating modes — built on a custom 2-layer PCB with Arduino Nano + Raspberry Pi 4 architecture.

![Platform](https://img.shields.io/badge/Platform-Arduino%20Nano%20%2B%20RPi%204-blue)
![Control](https://img.shields.io/badge/Control-LQR%20State--Feedback-green)
![Status](https://img.shields.io/badge/Status-Active-brightgreen)

---

## 📌 Overview

Industrial environments demand compact, intelligent robots capable of operating autonomously in tight spaces. This robot solves that — balancing on two wheels using a high-speed LQR control loop while simultaneously running autonomous navigation, human-following, and AI vision modes.

**Arduino Nano** handles the real-time stability loop and motor control (sub-10ms correction cycle).
**Raspberry Pi 4** acts as the high-level brain for vision, navigation, and AI inference.
Everything runs on a **custom-designed 2-layer PCB**.

---

## 🎯 Operating Modes

| Mode | Description |
|------|-------------|
| 🕹️ **Manual** | Wi-Fi control via laptop — <50ms command latency |
| 🧍 **Human-Following** | MediaPipe person detection at 15fps, 0.5–2m follow distance |
| 🗺️ **Autonomous Navigation** | LiDAR SLAM (12m range), point-to-point navigation via ROS2 |
| 🤖 **AI Intelligence** | GPT/Edge LLM interprets camera feed, issues navigation commands |

---

## ⚡ Key Specs

| Parameter | Value |
|-----------|-------|
| Balance correction latency | Sub-10ms |
| LQR control loop | High-speed (Arduino Nano) |
| Human tracking | 15fps (MediaPipe) |
| LiDAR range | 12m |
| Wi-Fi command latency | <50ms |
| PCB | Custom 2-layer |
| Chassis | 3D-printed PLA |

---

## 🏗️ System Architecture

```
┌─────────────────────────────────────────────┐
│              RASPBERRY PI 4                  │
│  ┌──────────┐ ┌──────────┐ ┌─────────────┐  │
│  │ MediaPipe│ │  ROS2    │ │  Edge LLM   │  │
│  │ (Vision) │ │  (SLAM)  │ │  (AI Mode)  │  │
│  └────┬─────┘ └────┬─────┘ └──────┬──────┘  │
│       └────────────┴──────────────┘          │
│                    │ Serial (UART)            │
└────────────────────┼─────────────────────────┘
                     │
┌────────────────────┼─────────────────────────┐
│              ARDUINO NANO                     │
│  ┌──────────────────────────────────────┐    │
│  │    LQR State-Feedback Controller     │    │
│  │    IMU (MPU6050) + Encoder Fusion    │    │
│  │    Motor Driver (L298N / DRV8833)    │    │
│  └──────────────────────────────────────┘    │
│               Custom 2-Layer PCB             │
└──────────────────────────────────────────────┘
```

---

## 🔧 Hardware Components

| Component | Part | Purpose |
|-----------|------|---------|
| Microcontroller | Arduino Nano | Real-time LQR + motor control |
| SBC | Raspberry Pi 4 (4GB) | High-level AI + navigation |
| IMU | MPU6050 | Tilt angle + angular velocity |
| LiDAR | RPLiDAR A1/A2 | 360° environment mapping |
| Motor Driver | DRV8833 / L298N | DC motor control |
| Motors | N20 / JGA25-370 DC Motors | Wheel actuation |
| Camera | RPi Camera V2 | Vision pipeline |
| PCB | Custom 2-layer (KiCAD) | Clean integration |
| Chassis | 3D-printed PLA | Lightweight structure |
| Battery | 3S LiPo (11.1V) | Power supply |

---

## 📁 Repository Structure

```
self-balancing-robot/
├── firmware/
│   ├── arduino/
│   │   ├── lqr_controller.ino      # Main LQR balance controller
│   │   ├── motor_control.ino       # Motor PWM + direction control
│   │   └── imu_reader.ino          # MPU6050 data acquisition
│   └── rpi/
│       ├── main.py                 # Main orchestrator
│       ├── human_follower.py       # MediaPipe human tracking
│       ├── lidar_nav.py            # ROS2 LiDAR navigation
│       └── ai_controller.py        # Edge LLM vision control
├── pcb/
│   └── schematic_overview.md       # PCB design notes
├── cad/
│   └── chassis_assembly.md         # 3D print files info
├── docs/
│   └── system_design.md            # Full system documentation
└── README.md
```

---

## 💻 Software Setup

### Arduino
```bash
# Flash the LQR controller to Arduino Nano
# Open lqr_controller.ino in Arduino IDE
# Select: Tools > Board > Arduino Nano
# Select: Tools > Processor > ATmega328P
# Upload
```

### Raspberry Pi
```bash
# Install dependencies
pip3 install mediapipe opencv-python numpy RPi.GPIO pyserial

# ROS2 (Humble)
sudo apt install ros-humble-nav2-bringup ros-humble-slam-toolbox

# Run main controller
python3 firmware/rpi/main.py --mode manual
python3 firmware/rpi/main.py --mode follow
python3 firmware/rpi/main.py --mode navigate
python3 firmware/rpi/main.py --mode ai
```

---

## 📜 License
MIT License — Free to use, modify, and distribute.

---

*Built by [AEROMADDY](https://aeromaddy123.github.io) — Kishan Chhari*
