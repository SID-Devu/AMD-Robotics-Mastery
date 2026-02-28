# Phase 5 — Full Robot Stack

> **Month 6 | Build, Deploy, and Ship a Complete Robot**

---

## Overview

```
┌──────────────────────────────────────────────────────────┐
│                   PRODUCTION ROBOT STACK                  │
│                                                           │
│  ┌─────────┐  ┌─────────┐  ┌─────────┐  ┌──────────┐  │
│  │Hardware │→ │ Nav2    │→ │ GPU     │→ │ Deploy   │  │
│  │ Setup   │  │ Navig.  │  │ Percept │  │ Docker/  │  │
│  │GPIO/CAN │  │ Stack   │  │ Stack   │  │ systemd  │  │
│  └─────────┘  └─────────┘  └─────────┘  └──────────┘  │
└──────────────────────────────────────────────────────────┘
```

## Weekly Plan

| Week | Topic | Key Skills |
|------|-------|-----------|
| 1 | Hardware Integration | GPIO, SPI, I2C, CAN bus |
| 2 | Navigation Stack | Nav2, costmaps, behavior trees |
| 3 | GPU Perception | Detection + tracking pipeline |
| 4 | Integration + Deploy | Docker, systemd, testing |

## Sections

1. **[Hardware Integration](01-hardware-integration/)** — Interfacing with real hardware
2. **[Navigation](02-navigation/)** — Nav2 navigation stack
3. **[GPU Perception](03-perception/)** — Real-time GPU vision pipeline
4. **[System Integration](04-integration/)** — Connecting all components
5. **[Deployment](05-deployment/)** — Docker, systemd, production readiness
6. **[Projects](projects/)** — Complete autonomous robot

## Prerequisites

- Phases 1-4 completed
- ROS 2 Humble installed
- ROCm installed (for GPU perception)
- Docker installed
