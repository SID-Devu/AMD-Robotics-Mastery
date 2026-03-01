# Resources & Cheatsheets

Quick reference materials to support your learning journey.

---

## Cheatsheets

### Linux Commands for Robotics

```bash
# ---- Process Management ----
ps aux                          # List all processes
top -H                          # Show threads
htop                            # Interactive process viewer
taskset -c 0-3 ./program        # Pin to CPU cores
chrt -f 90 ./program            # Run with RT priority
nice -n -20 ./program           # High priority
renice -n -10 -p <PID>          # Change priority

# ---- Kernel & Modules ----
uname -r                        # Kernel version
lsmod                           # List loaded modules
modinfo <module>                # Module details
sudo insmod module.ko           # Load module
sudo rmmod module               # Unload module
dmesg | tail -20                # Kernel messages
cat /proc/cpuinfo               # CPU info
cat /proc/meminfo               # Memory info

# ---- Hardware ----
lspci                           # PCI devices
lsusb                           # USB devices
ls /dev/video*                  # Camera devices
ls /dev/ttyUSB*                 # Serial devices
i2cdetect -y 1                  # Scan I2C bus
cat /sys/class/thermal/thermal_zone0/temp  # CPU temp

# ---- Network ----
ip addr                         # Network interfaces
ss -tlnp                        # Open ports
ping <ip>                       # Test connectivity
```

### ROS 2 CLI Cheatsheet

```bash
# ---- Workspace ----
colcon build                              # Build all packages
colcon build --packages-select <pkg>      # Build one package
colcon test                               # Run tests
source install/setup.bash                 # Source workspace

# ---- Nodes ----
ros2 node list                            # List active nodes
ros2 node info /node_name                 # Node details

# ---- Topics ----
ros2 topic list                           # List topics
ros2 topic echo /topic                    # Subscribe
ros2 topic pub /topic std_msgs/msg/String "data: 'hello'"
ros2 topic hz /topic                      # Publish rate
ros2 topic bw /topic                      # Bandwidth
ros2 topic info /topic -v                 # Type + QoS

# ---- Services ----
ros2 service list                         # List services
ros2 service call /srv std_srvs/srv/Trigger   # Call service

# ---- Parameters ----
ros2 param list /node                     # List params
ros2 param get /node param_name           # Get value
ros2 param set /node param_name value     # Set value

# ---- Launch ----
ros2 launch <pkg> <launch.py>             # Launch
ros2 launch <pkg> <launch.py> param:=val  # With args

# ---- Bags ----
ros2 bag record -a                        # Record all
ros2 bag record /scan /odom /camera/image # Selected
ros2 bag play rosbag2_*                   # Play back
ros2 bag info rosbag2_*                   # Bag info
```

### HIP/ROCm Cheatsheet

```cpp
// ---- Device Management ----
hipGetDeviceCount(&count);              // Number of GPUs
hipSetDevice(0);                        // Select GPU
hipGetDeviceProperties(&prop, 0);       // GPU properties

// ---- Memory ----
hipMalloc(&d_ptr, size);                // Allocate GPU
hipFree(d_ptr);                         // Free GPU
hipMemcpy(dst, src, size, hipMemcpyHostToDevice);
hipMemcpy(dst, src, size, hipMemcpyDeviceToHost);
hipMemset(d_ptr, 0, size);             // Zero memory

// ---- Kernel Launch ----
kernel<<<grid, block, shared, stream>>>(args);
// grid  = dim3(blocksX, blocksY, blocksZ)
// block = dim3(threadsX, threadsY, threadsZ)
// Max threads per block: 1024

// ---- Synchronization ----
hipDeviceSynchronize();                 // Wait for GPU
hipStreamSynchronize(stream);           // Wait for stream
__syncthreads();                        // In-kernel barrier

// ---- Streams ----
hipStreamCreate(&stream);              // Create stream
hipStreamDestroy(stream);              // Destroy stream

// ---- Error Handling ----
hipError_t err = hipGetLastError();
printf("%s\n", hipGetErrorString(err));
```

```bash
# ---- ROCm Tools ----
rocm-smi                          # GPU status
rocm-smi --showtemp               # Temperature
rocm-smi --showuse                # Utilization
rocm-smi --showmemuse             # Memory usage

rocprof --stats app               # Profile application
rocprof --hip-trace app           # HIP API trace
rocprof --hsa-trace app           # HSA trace
omniperf analyze -p results/      # Analysis
```

---

## Recommended Learning Path

```
Week  1-2:  Phase 1 — Linux Kernel Fundamentals
Week  3-4:  Phase 1 — Real-Time Systems & Drivers
Week  5-8:  Phase 2 — ROS 2 Internals
Week  9-12: Phase 3 — GPU Programming (ROCm/HIP)
Week 13-16: Phase 4 — Robotics Algorithms
Week 17-20: Phase 5 — Full Robot Stack
Week 21-24: Capstone Project + Portfolio
```

---

## Recommended Books

| Topic | Book | Author |
|-------|------|--------|
| Linux Kernel | Linux Kernel Development (3rd ed) | Robert Love |
| Device Drivers | Linux Device Drivers (3rd ed) | Corbet, Rubini |
| ROS 2 | ROS 2 Documentation | docs.ros.org |
| GPU Programming | HIP Programming Guide | AMD |
| Robotics | Probabilistic Robotics | Thrun, Burgard |
| Control | Modern Control Engineering | Ogata |
| SLAM | SLAM for Dummies | Riisgaard, Blas |
| Computer Vision | Learning OpenCV 4 | Bradski, Kaehler |

---

## Useful Links

- **ROCm Docs**: https://rocm.docs.amd.com/
- **HIP API**: https://rocm.docs.amd.com/projects/HIP/
- **ROS 2 Docs**: https://docs.ros.org/en/humble/
- **Nav2 Docs**: https://docs.nav2.org/
- **MIGraphX**: https://rocm.docs.amd.com/projects/AMDMIGraphX/
- **Gazebo**: https://gazebosim.org/
- **TurtleBot**: https://www.turtlebot.com/
