# 05 – Zero-Copy Transport

> **Week 4-5 | Estimated time: 10-12 hours**  
> **Goal:** Achieve true zero-copy message passing using shared memory (iceoryx) and loaned messages.

---

## The Copy Problem

```
Standard DDS path (one image, 640×480 RGB = 921,600 bytes):

Publisher                              Subscriber
┌──────────┐                           ┌──────────┐
│          │                           │          │
│ Image    │ ── COPY 1 ──→ serialize   │          │
│ (user    │                  │        │          │
│  memory) │                  ▼        │          │
│          │              DDS buffer   │          │
│          │ ── COPY 2 ──→ network/SHM │          │
│          │                  │        │          │
│          │                  ▼        │          │
│          │              DDS buffer   │          │
│          │                  │        │          │
│          │ ── COPY 3 ──→ deserialize │          │
│          │                  │        │  Image   │
│          │                  └────────│→(user    │
│          │                           │  memory) │
└──────────┘                           └──────────┘

3 copies × 921,600 bytes = 2.7 MB of memory copies per frame!
At 30 fps = 81 MB/s of pure waste
```

---

## Zero-Copy with Shared Memory

### iceoryx: Eclipse iceoryx Shared Memory Transport

```
Publisher                    Shared Memory               Subscriber
┌──────────┐           ┌───────────────────┐           ┌──────────┐
│          │           │                   │           │          │
│  Write   │ ── ptr ──→│  ┌─────────────┐ │── ptr ──→ │  Read    │
│  directly│           │  │  Image Data  │ │           │ directly │
│  into    │           │  │  921,600 B   │ │           │ from     │
│  shared  │           │  │              │ │           │ shared   │
│  memory  │           │  └─────────────┘ │           │ memory   │
│          │           │                   │           │          │
└──────────┘           └───────────────────┘           └──────────┘

0 copies! Publisher writes directly to shared memory.
Subscriber reads directly from shared memory.
Only a pointer (8 bytes) is transferred.
```

### Install iceoryx

```bash
# Ubuntu
sudo apt install ros-humble-rmw-iceoryx2-cpp

# Or build from source
cd ~/ros2_ws/src
git clone https://github.com/eclipse-iceoryx/iceoryx.git
cd iceoryx
cmake -Bbuild -DCMAKE_INSTALL_PREFIX=/opt/iceoryx
cmake --build build
sudo cmake --install build

# Start iceoryx RouDi daemon (memory manager)
iox-roudi &
```

### Use iceoryx as RMW

```bash
export RMW_IMPLEMENTATION=rmw_iceoryx2_cpp

# Now all ROS 2 communication uses shared memory!
ros2 run robotics_mastery sensor_publisher
```

---

## Loaned Messages API

Even without iceoryx, ROS 2 supports **loaned messages** where the
middleware provides pre-allocated memory.

### `zero_copy_publisher.cpp`

```cpp
/*
 * zero_copy_publisher.cpp — Publish camera frames with zero copies
 *
 * Uses the loaned message API:
 * 1. Borrow memory from the middleware
 * 2. Write directly into it
 * 3. Return it (middleware sends without copying)
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <chrono>

using namespace std::chrono_literals;

class ZeroCopyPublisher : public rclcpp::Node
{
public:
    explicit ZeroCopyPublisher(const rclcpp::NodeOptions &options)
        : Node("zero_copy_publisher", options), frame_count_(0)
    {
        // Check if loaned messages are supported
        pub_ = create_publisher<sensor_msgs::msg::Image>(
            "camera/image_raw", 10);

        RCLCPP_INFO(get_logger(), "Loaned messages supported: %s",
                     pub_->can_loan_messages() ? "YES" : "NO");

        timer_ = create_wall_timer(33ms, [this]() { capture_frame(); });
    }

private:
    void capture_frame()
    {
        auto start = std::chrono::steady_clock::now();

        if (pub_->can_loan_messages()) {
            // ── ZERO-COPY PATH ──
            // Borrow message from middleware's shared memory pool
            auto loaned = pub_->borrow_loaned_message();
            auto &msg = loaned.get();

            msg.header.stamp = now();
            msg.header.frame_id = "camera_optical";
            msg.width = 640;
            msg.height = 480;
            msg.encoding = "rgb8";
            msg.step = 640 * 3;

            // Write directly into loaned memory
            // In real code: DMA from camera straight to this buffer
            msg.data.resize(640 * 480 * 3);
            fill_test_pattern(msg.data.data(), msg.data.size());

            // Return to middleware — no copy!
            pub_->publish(std::move(loaned));
        } else {
            // ── FALLBACK: Standard path ──
            auto msg = std::make_unique<sensor_msgs::msg::Image>();
            msg->header.stamp = now();
            msg->header.frame_id = "camera_optical";
            msg->width = 640;
            msg->height = 480;
            msg->encoding = "rgb8";
            msg->step = 640 * 3;
            msg->data.resize(640 * 480 * 3);
            fill_test_pattern(msg->data.data(), msg->data.size());

            pub_->publish(std::move(msg));
        }

        frame_count_++;
        if (frame_count_ % 30 == 0) {
            auto elapsed = std::chrono::steady_clock::now() - start;
            RCLCPP_INFO(get_logger(), "Frame %zu, publish time: %ld μs",
                frame_count_,
                std::chrono::duration_cast<
                    std::chrono::microseconds>(elapsed).count());
        }
    }

    void fill_test_pattern(uint8_t *data, size_t size)
    {
        // Gradient test pattern
        for (size_t i = 0; i < size; i += 3) {
            data[i]   = (i / 3) % 256;        // R
            data[i+1] = ((i / 3) / 640) % 256; // G
            data[i+2] = frame_count_ % 256;     // B
        }
    }

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    size_t frame_count_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto options = rclcpp::NodeOptions()
        .use_intra_process_comms(true);
    rclcpp::spin(std::make_shared<ZeroCopyPublisher>(options));
    rclcpp::shutdown();
    return 0;
}
```

---

## GPU Zero-Copy: Camera → GPU → Display

The ultimate robotics pipeline: the image data never touches CPU memory.

```
Camera Hardware
      │
      ▼ (DMA)
┌──────────────────────────────────────────────┐
│ Shared Memory Buffer (pinned/mapped)          │
│                                               │
│  Camera DMA writes here                       │
│  GPU reads directly from here                 │
│                                               │
│  hipHostMalloc(ptr, size,                     │
│      hipHostMallocMapped);                    │
│  // This memory is accessible by both         │
│  // CPU and GPU without copies                │
│                                               │
│  hipHostGetDevicePointer(&d_ptr, ptr, 0);     │
│  // Get GPU-visible pointer                   │
│  // Launch kernel directly on this memory     │
│                                               │
└──────────────────────────────────────────────┘
      │
      ▼ (GPU kernel)
┌──────────────┐
│ HIP Kernel   │
│ - Resize     │
│ - Normalize  │
│ - Inference  │
└──────────────┘
      │
      ▼ (DMA or display)
   Result
```

### `gpu_zero_copy_concept.cpp`

```cpp
/*
 * gpu_zero_copy_concept.cpp — Concept: Zero-copy GPU pipeline
 *
 * NOTE: This requires ROCm/HIP. We'll implement for real in Phase 3.
 * This shows the CONCEPT of how GPU zero-copy works with ROS 2.
 */

#include <cstdio>
#include <cstdlib>
#include <cstring>

// Pseudocode (actual HIP code in Phase 3):

/*
void zero_copy_pipeline() {
    // 1. Allocate pinned (page-locked) memory
    //    This memory is accessible by both CPU and GPU
    uint8_t *shared_buffer;
    hipHostMalloc(&shared_buffer, WIDTH * HEIGHT * 3,
                  hipHostMallocMapped);

    // 2. Camera DMA writes directly to shared_buffer
    //    No CPU copy needed!
    camera_start_capture(shared_buffer);

    // 3. Get GPU pointer to same physical memory
    uint8_t *gpu_buffer;
    hipHostGetDevicePointer(&gpu_buffer, shared_buffer, 0);

    // 4. Launch GPU kernel directly on the data
    //    The data is already in GPU-accessible memory!
    preprocess_kernel<<<grid, block>>>(gpu_buffer, output,
                                        WIDTH, HEIGHT);

    // 5. Run inference on GPU
    run_inference(output, detections);

    // Total copies: ZERO
    // Camera → GPU was done through shared memory mapping
}
*/

int main()
{
    printf("GPU zero-copy concept.\n");
    printf("Full implementation in Phase 3: GPU Robotics Pipeline\n");
    printf("\n");
    printf("Key APIs:\n");
    printf("  hipHostMalloc()         - Allocate pinned memory\n");
    printf("  hipHostGetDevicePointer - Get GPU pointer\n");
    printf("  hipMemcpyAsync()        - Async GPU transfer\n");
    printf("  hipStreamSynchronize()  - Wait for completion\n");
    return 0;
}
```

---

## Zero-Copy Performance Benchmark

### `transport_benchmark.py`

```python
#!/usr/bin/env python3
"""
transport_benchmark.py — Compare ROS 2 transport mechanisms

Measures latency for:
1. Standard DDS (inter-process)
2. Intra-process communication
3. Shared memory (iceoryx)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Header
import time
import numpy as np
from dataclasses import dataclass, field


@dataclass
class BenchmarkResults:
    """Store transport benchmark results."""
    name: str
    latencies_us: list = field(default_factory=list)

    @property
    def avg_us(self) -> float:
        return np.mean(self.latencies_us) if self.latencies_us else 0

    @property
    def p99_us(self) -> float:
        return np.percentile(self.latencies_us, 99) if self.latencies_us else 0

    @property
    def max_us(self) -> float:
        return max(self.latencies_us) if self.latencies_us else 0

    def report(self) -> str:
        return (
            f"{self.name}:\n"
            f"  Samples: {len(self.latencies_us)}\n"
            f"  Average: {self.avg_us:.1f} μs\n"
            f"  P99:     {self.p99_us:.1f} μs\n"
            f"  Max:     {self.max_us:.1f} μs\n"
        )


class LatencyMeasurer(Node):
    """Measure pub→sub latency by embedding timestamps."""

    def __init__(self, name: str = "latency_measurer"):
        super().__init__(name)

        self.results = BenchmarkResults(name="transport")
        self.warmup = 100  # Skip first N for cache warming
        self.total_target = 1100  # Total to collect
        self.count = 0

        # Image parameters
        self.width = 640
        self.height = 480

        self.publisher = self.create_publisher(Image, 'benchmark_image', 10)
        self.subscription = self.create_subscription(
            Image, 'benchmark_image', self.callback, 10)

        # Publish at 30 Hz
        self.timer = self.create_timer(1.0 / 30, self.publish_image)

        self.get_logger().info(f"Benchmark started ({self.width}x{self.height})")

    def publish_image(self):
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.width = self.width
        msg.height = self.height
        msg.encoding = 'rgb8'
        msg.step = self.width * 3
        msg.data = bytes(self.width * self.height * 3)
        self.publisher.publish(msg)

    def callback(self, msg: Image):
        now = self.get_clock().now()
        pub_time = rclpy.time.Time.from_msg(msg.header.stamp)
        latency_ns = (now - pub_time).nanoseconds
        latency_us = latency_ns / 1000

        self.count += 1

        if self.count > self.warmup:
            self.results.latencies_us.append(latency_us)

        if self.count >= self.total_target:
            self.get_logger().info(f"\n{self.results.report()}")
            raise SystemExit(0)

        if self.count % 100 == 0:
            self.get_logger().info(
                f"  Progress: {self.count}/{self.total_target}")


def main():
    rclpy.init()
    node = LatencyMeasurer()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

---

## Exercises

### Exercise 1: Benchmark All Transports
Run `transport_benchmark.py` with different RMW implementations:
```bash
# Standard DDS
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
python3 transport_benchmark.py

# With iceoryx
export RMW_IMPLEMENTATION=rmw_iceoryx2_cpp
python3 transport_benchmark.py

# Compare results
```

### Exercise 2: Image Size Impact
Modify the benchmark to test different image sizes:
- 320×240 (QVGA)
- 640×480 (VGA)
- 1280×720 (HD)
- 1920×1080 (Full HD)
Plot latency vs. image size for each transport.

### Exercise 3: Multi-Subscriber Zero-Copy
Create a publisher with 5 subscribers:
1. With inter-process: 5 copies are made
2. With intra-process: pointer sharing
3. Measure total CPU usage and memory

### Exercise 4: Design a Camera Pipeline
Design (on paper, then implement) a zero-copy camera pipeline for a robot:
1. Camera driver captures frame (DMA → shared buffer)
2. Preprocessing node (resize, normalize)
3. Object detection node
4. Tracking node
5. Visualization node

Draw the memory flow diagram. How many copies occur?
- Standard DDS?
- Intra-process?
- Shared memory?

---

## What's Next

Apply everything from Phase 2 in a capstone project:

👉 **[Projects — Real-Time Perception Pipeline](../projects/)**
