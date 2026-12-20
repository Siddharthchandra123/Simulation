cat << 'EOF' > ~/ros2_ws/src/adaptive_rover_sim/README.md
<div align="center">

# Adaptive Rover

**Autonomous Martian Rover Simulation & Navigation Stack**

[![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-FF6F00?logo=gazebo&logoColor=white)](https://gazebosim.org/)
[![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![YOLO](https://img.shields.io/badge/Vision-Ultralytics_YOLO11-00FFFF?logo=yolo&logoColor=black)](https://docs.ultralytics.com/)
[![Ubuntu](https://img.shields.io/badge/OS-Ubuntu_24.04_(WSL2)-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

A modular robotics simulation and autonomy platform built on **ROS 2 Jazzy** and **Gazebo Harmonic**. Adaptive Rover replicates planetary surface physics (`-3.71 m/s²` gravity) to develop, benchmark, and validate SLAM, sensor fusion, computer vision, and autonomous navigation prior to physical **ESP32-S3** hardware deployment.

[Architecture](#-system-architecture) • [Quick Start](#-quick-start) • [Controls](#-control-center) • [ROS 2 Interface](#-ros-2-interface) • [Roadmap](#-engineering-roadmap)

</div>

---

## Key Capabilities

- **Martian Physics Environment (`world.sdf`)**  
  Custom Gazebo Harmonic test world configured with Martian gravity (`-3.71 m/s²`), linear atmospheric fog, warm directional solar lighting, high-friction regolith (`μ = 1.5`), and primitive collision boulders for fast, deterministic physics on WSL2.
- **4-Wheel Differential Drive Platform (`adaptive_rover.urdf.xml`)**  
  Tuned wheel radius (`0.10 m`) for obstacle clearance, lowered center of mass for tip stability, and integrated **LiDAR**, **RGB Camera**, and **IMU** sensor plugins.
- **Real-Time Vision & Telemetry Control Center (`vision_detect_trace.py`)**  
  OpenCV HUD featuring live **YOLO11** object detection, LiDAR sector distance telemetry, a dynamic 2D odometry path trace, instant **Manual / Auto** switching, and a single-key **physical + software reset** (`R`).
- **Autonomy & Localization Stack (Phase 1)**  
  Pre-configured for **`robot_localization` (EKF)** sensor fusion (`/odom` + `/imu`), **`slam_toolbox`** 2D occupancy-grid mapping, and **Nav2** path planning.

---

## System Architecture

```text
┌─────────────────────────────────────────────────────────────────────────┐
│                    Gazebo Harmonic (rover_world)                        │
│   Mars Gravity (-3.71 m/s²)  •  Regolith Plane  •  Boulder Obstacles    │
│                                                                         │
│   [DiffDrive 4WD]    [2D LiDAR]    [RGB Camera]    [IMU]    [Sim Clock] │
└──────────┬───────────────┬──────────────┬────────────┬───────────┬──────┘
           │               │              │            │           │
           ▼               ▼              ▼            ▼           ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                          ros_gz_bridge                                  │
│   /cmd_vel  /odom      /scan     /camera/image_raw  /imu      /clock    │
└──────────┬───────────────┬──────────────┬────────────┬───────────┬──────┘
           │               │              │            │           │
           ▼               ▼              ▼            ▼           ▼
┌─────────────────────┐  ┌──────────────────────────┐  ┌──────────────────┐
│ vision_detect_trace │  │   robot_localization     │  │   slam_toolbox   │
│  • YOLO11 Detection │  │   EKF (/odom + /imu)     │  │  • 2D Mapping    │
│  • Manual / Auto    │  │   → /odometry/filtered   │  │  → /map          │
│  • Sim + HUD Reset  │  └──────────────────────────┘  └──────────────────┘
└─────────────────────┘
