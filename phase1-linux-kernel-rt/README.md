# Phase 1 — Linux Kernel & Real-Time Systems

> **Duration:** Month 1–2 (8 weeks)
> **Goal:** Understand the operating system that runs every robot on Earth.

---

## Why This Matters for Robotics

Every robot runs Linux. Not Windows. Not macOS. **Linux.**

Why?
- Open source (you can modify the kernel for your robot)
- Real-time capable (PREEMPT_RT)
- Driver support for every sensor and actuator
- Runs on everything from Raspberry Pi to AMD EPYC servers

If you don't understand Linux at the kernel level, you will always be limited to surface-level robotics.

---

## What You Will Learn

```
Week 1:  Linux Fundamentals        → How the OS actually works
Week 2:  Process Scheduling        → How CPU time is shared
Week 3:  Kernel Modules            → Writing code that runs IN the kernel
Week 4:  Device Drivers            → Making hardware talk to software
Week 5:  Real-Time Linux           → Making Linux deterministic
Week 6:  Memory Systems            → DMA, NUMA, allocation
Week 7-8: PROJECT                  → Real-time sensor data pipeline
```

---

## Prerequisites

You need:
- Ubuntu 22.04 or 24.04 (native install or VM with 4+ cores, 8GB+ RAM)
- `build-essential` installed: `sudo apt install build-essential`
- Basic C knowledge (if-else, loops, functions, pointers)
- A terminal you're comfortable with

If you've never written C before, spend 2-3 days on [Learn C](https://www.learn-c.org/) first.

---

## Sections

| # | Section | Directory |
|---|---------|-----------|
| 1 | [Linux Fundamentals](01-linux-fundamentals/) | `01-linux-fundamentals/` |
| 2 | [Process Scheduling](02-process-scheduling/) | `02-process-scheduling/` |
| 3 | [Kernel Modules](03-kernel-modules/) | `03-kernel-modules/` |
| 4 | [Device Drivers](04-device-drivers/) | `04-device-drivers/` |
| 5 | [Real-Time Linux](05-realtime-linux/) | `05-realtime-linux/` |
| 6 | [Memory Systems](06-memory-systems/) | `06-memory-systems/` |
| P | [Phase 1 Project](projects/) | `projects/` |

---

## How AMD Fits Into This Phase

AMD's `amdgpu` is a **Linux kernel driver**. It is one of the largest drivers in the kernel (~500K lines of code).

When a robot uses an AMD GPU for perception:
1. The camera driver captures a frame (V4L2 → kernel)
2. The frame is copied to GPU memory (DMA → PCIe → amdgpu)
3. The GPU runs inference (ROCm → HIP → amdgpu)
4. Results come back to CPU (PCIe → DMA → user space)

Every step involves kernel subsystems you'll learn in this phase.

```
Camera          CPU              GPU
  │               │                │
  │  V4L2 ioctl   │                │
  │──────────────>│                │
  │               │  DMA transfer  │
  │               │───────────────>│
  │               │                │ HIP kernel
  │               │                │ executes
  │               │  DMA transfer  │
  │               │<───────────────│
  │               │                │
  │  Result to    │                │
  │  ROS node     │                │
```

Understanding this flow is what makes you a **systems engineer**, not just a framework user.

---

## Start Here

👉 **[01 – Linux Fundamentals](01-linux-fundamentals/)**
