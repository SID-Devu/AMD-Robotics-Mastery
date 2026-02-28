# Phase 4 — Robotics Algorithms

> **Month 5 | The Math That Makes Robots Think**

---

## Overview

```
┌────────────────────────────────────────────────────┐
│                ROBOT INTELLIGENCE                   │
│                                                     │
│  Sensors → Estimation → Planning → Control → Motors │
│                                                     │
│  ┌──────────┐  ┌──────────┐  ┌──────────┐         │
│  │ Kalman   │  │ Path     │  │ PID      │         │
│  │ Filter   │  │ Planning │  │ Control  │         │
│  │          │  │ A*, RRT  │  │          │         │
│  └──────────┘  └──────────┘  └──────────┘         │
│                                                     │
│  ┌──────────┐  ┌──────────┐                        │
│  │ SLAM     │  │ Sensor   │                        │
│  │          │  │ Fusion   │                        │
│  └──────────┘  └──────────┘                        │
└────────────────────────────────────────────────────┘
```

## Weekly Plan

| Week | Topic | Key Skills |
|------|-------|-----------|
| 1 | Control Theory | PID controller, tuning, stability |
| 2 | Kalman Filters | State estimation, prediction |
| 3 | Path Planning | A*, RRT, Dijkstra, graph search |
| 4 | SLAM & Sensor Fusion | Mapping, localization, multi-sensor |

## Sections

1. **[Control Theory](01-control-theory/)** — PID controllers, tuning, real-time control
2. **[Kalman Filters](02-kalman-filters/)** — State estimation, sensor noise filtering
3. **[Path Planning](03-path-planning/)** — A*, RRT, graph-based planning
4. **[SLAM Basics](04-slam-basics/)** — Simultaneous Localization and Mapping
5. **[Sensor Fusion](05-sensor-fusion/)** — Combining multiple sensors
6. **[Projects](projects/)** — Autonomous navigation system

## Prerequisites

- Phase 1-3 completed
- Basic linear algebra (matrices, vectors)
- Python with numpy, matplotlib
- ROS 2 (from Phase 2)
