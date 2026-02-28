# AMD Robotics Mastery — From Zero to Systems Architect

> **A 6-month, hands-on learning project to master GPU-accelerated robotics systems engineering.**

This is not a collection of tutorials. This is a **complete engineering curriculum** that takes you from "what is Linux?" to "I can build an AMD-accelerated autonomous robot from scratch."

Every concept has **working code**, every section has **exercises**, and every phase ends with a **real project**.

---

## Who This Is For

- You are a fresher or early-career engineer
- You want to work at the intersection of **Linux + GPU + Robotics**
- You want to understand systems **deeply**, not just use frameworks
- You want to support AMD hardware in robotics (ROCm, HIP, amdgpu)

---

## The Robotics Systems Stack

Before you start, understand what you're learning:

```
┌──────────────────────────────────────┐
│  APPLICATION LAYER                   │
│  Navigation, SLAM, Object Detection  │  ← Phase 4-5
├──────────────────────────────────────┤
│  ROS 2 MIDDLEWARE                    │
│  DDS, Nodes, Executors, QoS         │  ← Phase 2
├──────────────────────────────────────┤
│  GPU ACCELERATION                    │
│  ROCm, HIP, ONNX Runtime, MIGraphX  │  ← Phase 3
├──────────────────────────────────────┤
│  LINUX KERNEL                        │
│  Scheduler, Drivers, DMA, IRQ       │  ← Phase 1
├──────────────────────────────────────┤
│  HARDWARE                            │
│  AMD CPU/GPU, Cameras, Sensors      │  ← Phase 5
└──────────────────────────────────────┘
```

You will learn **every layer**.

---

## The 6-Month Plan

### Phase 1 — Linux Kernel & Real-Time Systems (Month 1–2)
**Goal:** Understand the OS that runs every robot.

| Week | Topic | You Will Build |
|------|-------|----------------|
| 1 | Linux fundamentals (processes, files, syscalls) | System monitor tool |
| 2 | Process scheduling (CFS, RT, priorities) | Scheduler benchmark |
| 3 | Kernel modules (loadable code in kernel space) | Custom /proc device |
| 4 | Device drivers (char devices, I/O) | Virtual sensor driver |
| 5 | Real-time Linux (PREEMPT_RT, latency) | RT latency profiler |
| 6 | Memory systems (DMA, NUMA, allocators) | Memory bandwidth tester |
| 7-8 | **PROJECT:** Build a real-time sensor data pipeline | Complete RT pipeline |

📁 **[Start Phase 1 →](phase1-linux-kernel-rt/)**

---

### Phase 2 — ROS 2 Deep Internals (Month 3)
**Goal:** Master the middleware that connects every robot component.

| Week | Topic | You Will Build |
|------|-------|----------------|
| 9 | ROS 2 foundations (workspace, packages, colcon) | First ROS 2 package |
| 10 | Nodes, Topics, Services, Actions | Multi-node robot system |
| 11 | DDS deep dive (QoS, discovery, reliability) | Custom QoS profiler |
| 12 | Executors and callbacks (single/multi-threaded) | Custom executor |
| 13 | Zero-copy transport and intra-process comms | Zero-copy image pipeline |

📁 **[Start Phase 2 →](phase2-ros2-internals/)**

---

### Phase 3 — GPU-Accelerated Robotics Pipeline (Month 4)
**Goal:** Make robots see and think using AMD GPUs.

| Week | Topic | You Will Build |
|------|-------|----------------|
| 14 | GPU architecture fundamentals | GPU memory benchmark |
| 15 | ROCm + HIP programming basics | Image processing kernel |
| 16 | Camera → ROS → GPU pipeline | Live camera pipeline |
| 17 | ONNX Runtime + MIGraphX inference | Object detection node |
| 18 | Optimization (profiling, memory, PCIe) | Optimized perception stack |

📁 **[Start Phase 3 →](phase3-gpu-robotics-pipeline/)**

---

### Phase 4 — Robotics Algorithms from Scratch (Month 5)
**Goal:** Implement the math that makes robots move and see.

| Week | Topic | You Will Build |
|------|-------|----------------|
| 19 | Control theory (PID, state space) | PID motor controller |
| 20 | Kalman filters (KF, EKF, UKF) | Sensor fusion tracker |
| 21 | Path planning (A*, RRT, D*) | Path planner visualizer |
| 22 | SLAM fundamentals | Simple 2D SLAM |
| 23 | Sensor fusion (IMU + camera + LiDAR) | Multi-sensor fusion node |

📁 **[Start Phase 4 →](phase4-robotics-algorithms/)**

---

### Phase 5 — Build a Complete Robot Stack (Month 6)
**Goal:** Integrate everything into a working autonomous system.

| Week | Topic | You Will Build |
|------|-------|----------------|
| 24 | Hardware integration (cameras, motors, sensors) | Hardware abstraction layer |
| 25 | Navigation stack (Nav2, costmaps, planners) | Autonomous navigation |
| 26 | GPU-accelerated perception (real-time detection) | AMD perception pipeline |
| 27 | System integration and testing | Integrated robot system |
| 28 | Deployment (Docker, systemd, Yocto) | Production deployment |

📁 **[Start Phase 5 →](phase5-full-robot-stack/)**

---

## How to Use This Repository

### 1. Read the theory first
Each section starts with clear explanations. Read them carefully.

### 2. Type every code example
Don't copy-paste. Typing builds muscle memory and understanding.

### 3. Do every exercise
Exercises are where real learning happens. Don't skip them.

### 4. Build the projects
Each phase ends with a project. This is where you prove you learned.

### 5. Track your progress
Use [PROGRESS.md](PROGRESS.md) to check off what you've completed.

---

## Prerequisites

### Hardware
- A Linux machine (Ubuntu 22.04 or 24.04 recommended)
- AMD GPU with ROCm support (RX 6000/7000 series or Instinct) — *or use CPU mode*
- USB webcam (any will work)
- 16GB+ RAM recommended

### Software
- Ubuntu 22.04 LTS or 24.04 LTS
- Python 3.10+
- GCC / G++ (build-essential)
- Git

### Knowledge
- Basic programming in any language (Python or C preferred)
- Basic command line usage
- Willingness to go deep

**No prior Linux kernel, ROS, or GPU knowledge required.**

---

## Technologies You Will Learn

| Category | Technologies |
|----------|-------------|
| **OS** | Linux kernel, systemd, PREEMPT_RT, Yocto |
| **Languages** | C, C++, Python, HIP (CUDA-like) |
| **Robotics** | ROS 2 (Humble/Iron/Jazzy), Nav2, MoveIt2 |
| **GPU** | ROCm, HIP, MIGraphX, rocBLAS |
| **ML/AI** | ONNX Runtime, OpenCV, PyTorch |
| **Networking** | DDS, CAN bus, SPI, I2C, V4L2 |
| **DevOps** | Docker, systemd, colcon, CMake |
| **Math** | Linear algebra, probability, control theory |

---

## AMD's Role in Robotics

AMD can dominate robotics if these layers work well:

```
┌─────────────────────────────────────────┐
│  Application: SLAM, Navigation, AI     │
├─────────────────────────────────────────┤
│  ML Runtime: ONNX RT + MIGraphX        │  ← AMD optimizes here
├─────────────────────────────────────────┤
│  GPU Compute: ROCm / HIP              │  ← AMD owns this
├─────────────────────────────────────────┤
│  Vision: OpenCV HIP backend            │  ← AMD contributes here
├─────────────────────────────────────────┤
│  Driver: amdgpu kernel module          │  ← AMD maintains this
├─────────────────────────────────────────┤
│  Hardware: Ryzen Embedded / Instinct   │  ← AMD designs this
└─────────────────────────────────────────┘
```

By completing this curriculum, you will understand every layer.

---

## Author

**Sudheer Ibrahim Daniel Devu** ([SID-Devu](https://github.com/SID-Devu))

## License

MIT — See [LICENSE](LICENSE)
