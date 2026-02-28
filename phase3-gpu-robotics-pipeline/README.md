# Phase 3: GPU Robotics Pipeline

> **Month 4 | Duration: 4 weeks + project week**  
> **Goal:** Master GPU programming with AMD ROCm/HIP and build GPU-accelerated robotics pipelines.

---

## Why GPU for Robotics?

```
CPU vs GPU Architecture:

CPU (Few powerful cores):                GPU (Thousands of small cores):
┌──────────────────────┐                ┌──────────────────────────────┐
│ Core 0  │  Core 1    │                │ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ │
│ (ALU)   │  (ALU)     │                │ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ │
│ Cache   │  Cache     │                │ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ │
├─────────┼────────────┤                │ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ │
│ Core 2  │  Core 3    │                │ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ │
│ (ALU)   │  (ALU)     │                │ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ │
│ Cache   │  Cache     │                │    (each ■ = 1 compute unit) │
└──────────────────────┘                └──────────────────────────────┘
  Great for sequential                    Great for parallel
  Complex branching                       Simple operations on many data
  Low latency, single task                High throughput, many tasks

Robotics workloads:
  Image processing:    921,600 pixels → each pixel independent    → GPU!
  Point cloud:         100,000 points → each point independent    → GPU!
  Neural network:      Millions of multiply-add ops in parallel   → GPU!
  Control loop:        Sequential, complex logic, low latency     → CPU
  State machine:       Sequential, complex branching              → CPU
```

---

## What You'll Learn

| Week | Topic | You Will Build |
|------|-------|----------------|
| 1 | [GPU Fundamentals](01-gpu-fundamentals/) | Vector operations, memory management on GPU |
| 2 | [HIP Kernel Programming](02-hip-kernels/) | Image processing kernels, matrix operations |
| 3 | [Camera Pipeline](03-camera-pipeline/) | GPU-accelerated camera capture and processing |
| 4 | [ONNX Inference](04-onnx-inference/) | Object detection with MIGraphX / ONNX Runtime |
| 5 | [Optimization](05-optimization/) | Profile and optimize GPU code to maximum perf |
| Project | [GPU Perception System](projects/) | Complete GPU-accelerated robot perception |

---

## Prerequisites

| Requirement | Details |
|-------------|---------|
| ROCm | v5.x or v6.x installed |
| AMD GPU | Any ROCm-supported GPU (MI100/MI210/MI250/MI300, or consumer RX 7000) |
| HIP SDK | Included with ROCm |
| MIGraphX | `apt install migraphx` |
| OpenCV | With HIP backend or standard |

### Verify ROCm Installation

```bash
# Check ROCm version
cat /opt/rocm/.info/version

# List GPUs
rocminfo | grep "Marketing Name"

# Check HIP compiler
hipcc --version

# Run a quick test
hipDeviceProp_t prop;
```

---

## AMD GPU Architecture Overview

```
AMD CDNA/RDNA GPU Architecture:

┌──────────────────────────────────────────────────────────┐
│                      GPU Die                              │
│                                                           │
│  ┌─────────────┐  ┌─────────────┐  ┌─────────────┐      │
│  │ Compute Unit │  │ Compute Unit │  │ Compute Unit │ ... │
│  │ (CU)        │  │ (CU)        │  │ (CU)        │      │
│  │             │  │             │  │             │      │
│  │ 64 stream   │  │ 64 stream   │  │ 64 stream   │      │
│  │ processors  │  │ processors  │  │ processors  │      │
│  │             │  │             │  │             │      │
│  │ 64KB LDS    │  │ 64KB LDS    │  │ 64KB LDS    │      │
│  │ (shared mem)│  │ (shared mem)│  │ (shared mem)│      │
│  │             │  │             │  │             │      │
│  │ 16KB L1     │  │ 16KB L1     │  │ 16KB L1     │      │
│  └─────────────┘  └─────────────┘  └─────────────┘      │
│                                                           │
│  ┌───────────────────────────────────────────────────┐   │
│  │                   L2 Cache (shared)                │   │
│  └───────────────────────────────────────────────────┘   │
│                                                           │
│  ┌───────────────────────────────────────────────────┐   │
│  │              Global Memory (VRAM) = HBM/GDDR      │   │
│  │              MI100: 32 GB HBM2                     │   │
│  │              MI250: 128 GB HBM2e                   │   │
│  │              MI300X: 192 GB HBM3                   │   │
│  └───────────────────────────────────────────────────┘   │
│                                                           │
│  Memory Bandwidth: MI300X = 5.3 TB/s                     │
│  Compare: CPU DDR5 = ~100 GB/s (53x slower!)            │
└──────────────────────────────────────────────────────────┘
```

### HIP Execution Model

```
CPU                          GPU
┌──────┐    hipLaunchKernel  ┌──────────────────────────┐
│      │ ──────────────────→ │     Grid                  │
│      │                     │ ┌────────┐ ┌────────┐    │
│      │                     │ │Block(0)│ │Block(1)│... │
│      │                     │ │        │ │        │    │
│      │                     │ │t0 t1 ..│ │t0 t1 ..│   │
│      │                     │ │t64 t65 │ │t64 t65 │   │
│      │                     │ └────────┘ └────────┘    │
│      │ ←────────────────── │                          │
│      │    hipDeviceSynch   └──────────────────────────┘
└──────┘
                             Grid → Blocks → Threads
                             Block = group of threads (max 1024)
                             Threads in a block share LDS memory
                             Wavefront = 64 threads (AMD)
                                       (= warp in NVIDIA = 32)
```

---

## Sections

1. **[GPU Fundamentals](01-gpu-fundamentals/)** — Memory model, kernel launch, device management
2. **[HIP Kernel Programming](02-hip-kernels/)** — Write image processing and robotics kernels
3. **[Camera Pipeline](03-camera-pipeline/)** — GPU-accelerated V4L2 camera pipeline
4. **[ONNX Inference](04-onnx-inference/)** — Run neural networks on AMD GPU
5. **[Optimization](05-optimization/)** — Profiling with rocprof, memory coalescing, occupancy
6. **[Projects](projects/)** — Complete GPU perception system

---

## End-of-Phase Goals

By the end of Phase 3, you should be able to:

- [ ] Write HIP kernels for image processing (resize, filter, color convert)
- [ ] Manage GPU memory (allocate, transfer, pin, map)
- [ ] Use streams for asynchronous GPU operations
- [ ] Run ONNX models on AMD GPU with MIGraphX
- [ ] Profile GPU code with rocprof and understand bottlenecks
- [ ] Build a complete GPU-accelerated camera-to-detection pipeline
- [ ] Explain: wavefront, occupancy, memory coalescing, LDS
