# Progress Tracker

Check off topics as you complete them. Be honest — only check when you can explain the concept to someone else.

---

## Phase 1 — Linux Kernel & Real-Time Systems

### 01 – Linux Fundamentals
- [ ] Understand user space vs kernel space
- [ ] Can explain what a system call is
- [ ] Built the system monitor tool
- [ ] Completed all exercises

### 02 – Process Scheduling
- [ ] Understand CFS scheduler
- [ ] Understand RT scheduling (FIFO, RR)
- [ ] Built the scheduler benchmark
- [ ] Completed all exercises

### 03 – Kernel Modules
- [ ] Wrote and loaded a basic kernel module
- [ ] Created a /proc entry
- [ ] Built the custom character device
- [ ] Completed all exercises

### 04 – Device Drivers
- [ ] Understand char device model
- [ ] Wrote a virtual sensor driver
- [ ] Understand ioctl and sysfs
- [ ] Completed all exercises

### 05 – Real-Time Linux
- [ ] Applied PREEMPT_RT patch
- [ ] Measured latency with cyclictest
- [ ] Configured CPU isolation
- [ ] Built the RT latency profiler
- [ ] Completed all exercises

### 06 – Memory Systems
- [ ] Understand virtual memory / paging
- [ ] Understand DMA and its role
- [ ] Understand NUMA topology
- [ ] Built the memory bandwidth tester
- [ ] Completed all exercises

### Phase 1 Project
- [ ] Built the real-time sensor data pipeline
- [ ] Pipeline achieves < 1ms jitter
- [ ] Wrote documentation

---

## Phase 2 — ROS 2 Deep Internals

### 01 – ROS 2 Foundations
- [ ] Installed ROS 2 from source
- [ ] Created first workspace and package
- [ ] Understand colcon build system
- [ ] Completed all exercises

### 02 – Nodes and Communication
- [ ] Built publisher/subscriber in C++ and Python
- [ ] Implemented services and actions
- [ ] Understand topic discovery
- [ ] Completed all exercises

### 03 – DDS Deep Dive
- [ ] Understand DDS architecture
- [ ] Configured QoS policies
- [ ] Tested reliability vs best-effort
- [ ] Built QoS profiler
- [ ] Completed all exercises

### 04 – Executors and Callbacks
- [ ] Understand single-threaded executor
- [ ] Understand multi-threaded executor
- [ ] Built custom executor
- [ ] Completed all exercises

### 05 – Zero-Copy Transport
- [ ] Understand shared memory transport
- [ ] Implemented intra-process communication
- [ ] Built zero-copy image pipeline
- [ ] Measured latency improvement
- [ ] Completed all exercises

### Phase 2 Project
- [ ] Built multi-node perception system
- [ ] Uses zero-copy for image transport
- [ ] Custom QoS profiles configured
- [ ] Wrote documentation

---

## Phase 3 — GPU-Accelerated Robotics Pipeline

### 01 – GPU Fundamentals
- [ ] Understand GPU vs CPU architecture
- [ ] Understand warps/wavefronts, threads, blocks
- [ ] Understand memory hierarchy
- [ ] Built GPU memory benchmark
- [ ] Completed all exercises

### 02 – ROCm + HIP Basics
- [ ] Installed ROCm successfully
- [ ] Wrote first HIP kernel
- [ ] Understand memory management (hipMalloc, hipMemcpy)
- [ ] Built image processing kernel
- [ ] Completed all exercises

### 03 – Camera Pipeline
- [ ] Built V4L2 camera capture
- [ ] Integrated with ROS 2 image transport
- [ ] GPU-accelerated image preprocessing
- [ ] Completed all exercises

### 04 – Inference Pipeline
- [ ] ONNX Runtime with ROCm backend
- [ ] Built object detection node
- [ ] Measured inference latency
- [ ] Completed all exercises

### 05 – Optimization
- [ ] Profiled with rocprof
- [ ] Optimized memory transfers
- [ ] Measured PCIe bandwidth
- [ ] Built optimized perception stack
- [ ] Completed all exercises

### Phase 3 Project
- [ ] Camera → GPU → Detection → ROS pipeline working
- [ ] Achieves real-time frame rate
- [ ] Profiling report completed
- [ ] Wrote documentation

---

## Phase 4 — Robotics Algorithms

### 01 – Control Theory
- [ ] Implemented PID controller
- [ ] Tuned PID parameters
- [ ] Understand state-space control
- [ ] Built motor controller simulation
- [ ] Completed all exercises

### 02 – Kalman Filters
- [ ] Implemented basic Kalman filter
- [ ] Implemented Extended Kalman Filter
- [ ] Built sensor fusion tracker
- [ ] Completed all exercises

### 03 – Path Planning
- [ ] Implemented A* algorithm
- [ ] Implemented RRT
- [ ] Built path planner visualizer
- [ ] Completed all exercises

### 04 – SLAM
- [ ] Understand SLAM problem formulation
- [ ] Implemented 2D landmark SLAM
- [ ] Understand graph-based SLAM
- [ ] Completed all exercises

### 05 – Sensor Fusion
- [ ] Fused IMU + camera data
- [ ] Implemented complementary filter
- [ ] Built multi-sensor fusion node
- [ ] Completed all exercises

### Phase 4 Project
- [ ] All algorithms implemented from scratch
- [ ] Visualization working
- [ ] Performance benchmarked
- [ ] Wrote documentation

---

## Phase 5 — Full Robot Stack

### 01 – Hardware Integration
- [ ] Camera driver working
- [ ] Motor control interface built
- [ ] Sensor abstraction layer complete
- [ ] Completed all exercises

### 02 – Navigation Stack
- [ ] Nav2 configured and running
- [ ] Costmaps generated
- [ ] Autonomous waypoint following
- [ ] Completed all exercises

### 03 – Perception Pipeline
- [ ] Real-time object detection running
- [ ] Depth estimation integrated
- [ ] GPU-accelerated obstacle detection
- [ ] Completed all exercises

### 04 – System Integration
- [ ] All nodes communicating
- [ ] End-to-end pipeline tested
- [ ] Error handling implemented
- [ ] Completed all exercises

### 05 – Deployment
- [ ] Dockerized deployment
- [ ] systemd service configured
- [ ] Production monitoring
- [ ] Completed all exercises

### Phase 5 Project
- [ ] Complete autonomous robot demonstrated
- [ ] GPU-accelerated perception working
- [ ] Documentation complete
- [ ] Demo video recorded

---

## Final Assessment

- [ ] Can explain the full robotics stack (hardware → kernel → middleware → application)
- [ ] Can diagnose scheduling jitter on Linux
- [ ] Can write and load kernel modules
- [ ] Can build ROS 2 packages from scratch
- [ ] Can write HIP GPU kernels
- [ ] Can implement Kalman filters and PID controllers
- [ ] Can deploy a robotics system to production
- [ ] Can explain AMD's role in the robotics stack

**If all checked → You are a GPU-Accelerated Robotics Systems Architect.**
