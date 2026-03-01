# Phase 2: ROS 2 Internals

> **Month 3 | 5 Weeks | The Robotics Middleware**  
> **Goal:** Master ROS 2 from the inside out — not just how to use it, but how it actually works.

---

## Why ROS 2 Exists

Every robot has the same problems:
- Sensors produce data → multiple algorithms need it
- Algorithms compute results → actuators need them
- Everything runs in parallel → needs synchronization
- Hardware changes → software shouldn't need rewriting
- Different teams build different parts → need a standard interface

**ROS 2 solves all of these** with a message-passing middleware.

---

## ROS 2 Architecture

```
┌──────────────────────────────────────────────────────────┐
│  YOUR ROBOT APPLICATION                                  │
│                                                          │
│  ┌─────────┐  ┌──────────┐  ┌───────────┐  ┌────────┐ │
│  │ Camera  │  │ Object   │  │ Path      │  │ Motor  │ │
│  │ Node    │  │ Detector │  │ Planner   │  │ Driver │ │
│  └────┬────┘  └────┬─────┘  └─────┬─────┘  └───┬────┘ │
│       │            │              │              │      │
│  ─────┴────────────┴──────────────┴──────────────┴───── │
│                    ROS 2 MIDDLEWARE                       │
│  ┌──────────────────────────────────────────────────┐   │
│  │  RCL (ROS Client Library)                         │   │
│  │  ┌─────────────────────────────────────────────┐  │   │
│  │  │  RMW (ROS Middleware Interface)              │  │   │
│  │  │  ┌───────────────────────────────────────┐   │  │   │
│  │  │  │  DDS (Data Distribution Service)      │   │  │   │
│  │  │  │  • Fast DDS (default)                 │   │  │   │
│  │  │  │  • Cyclone DDS (recommended for RT)   │   │  │   │
│  │  │  │  • Connext DDS (commercial)           │   │  │   │
│  │  │  └───────────────────────────────────────┘   │  │   │
│  │  └─────────────────────────────────────────────┘  │   │
│  └──────────────────────────────────────────────────┘   │
└──────────────────────────────────────────────────────────┘
```

---

## Weekly Plan

| Week | Topic | You Will Build |
|------|-------|---------------|
| 1 | ROS 2 Foundations | Custom message types, services, actions |
| 2 | DDS & Quality of Service | QoS-aware sensor pipeline |
| 3 | Executors & Callbacks | Custom executor with RT support |
| 4 | Component Architecture & Zero-Copy | Composable nodes, zero-copy pipeline |
| 5 | Project | Full perception pipeline with GPU |

---

## Sections

| # | Section | What You'll Learn |
|---|---------|-------------------|
| 01 | [ROS 2 Foundations](01-ros2-foundations/) | Nodes, topics, services, actions, lifecycle |
| 02 | [DDS Deep Dive](02-dds-deep-dive/) | Discovery, QoS policies, serialization |
| 03 | [Executors & Callbacks](03-executors-callbacks/) | SingleThreaded, MultiThreaded, custom executors |
| 04 | [Component Architecture](04-component-architecture/) | Composable nodes, intra-process communication |
| 05 | [Zero-Copy Transport](05-zero-copy-transport/) | Loaned messages, shared memory transport |
| -- | [Project](projects/) | Real-time perception pipeline |

---

## Prerequisites

- Phase 1 completed (Linux fundamentals, RT concepts)
- Ubuntu 22.04 or 24.04
- ROS 2 Humble or Jazzy installed

### Quick ROS 2 Install

```bash
# Ubuntu 22.04 — ROS 2 Humble
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install ros-humble-desktop ros-dev-tools
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## What You'll Build By End of Phase 2

A complete ROS 2 perception pipeline:
- Camera node publishing 30fps images via zero-copy
- GPU-accelerated object detection node
- Custom QoS profiles for real-time reliability
- Lifecycle management for clean startup/shutdown
- Latency monitoring and profiling
