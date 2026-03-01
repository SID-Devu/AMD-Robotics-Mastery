# Phase 2 Project: Real-Time Multi-Sensor Pipeline

> **Week 5 | Estimated time: 15-20 hours**  
> **Goal:** Build a complete ROS 2 perception pipeline using everything from Phase 2.

---

## Project Overview

Build a real-time multi-sensor pipeline that processes camera, LiDAR, and IMU data with appropriate QoS, threading, and zero-copy optimizations.

```
┌─────────────────────────────────────────────────────────────────────┐
│                  Component Container (one process)                   │
│                                                                      │
│  ┌──────────┐   ┌──────────┐   ┌──────────┐   ┌──────────────────┐ │
│  │ Camera   │──→│ Detector │──→│ Tracker  │──→│ Decision Maker   │ │
│  │ Driver   │   │          │   │          │   │ (fuses all data)  │ │
│  └──────────┘   └──────────┘   └──────────┘   └────────────┬─────┘ │
│                                                      ▲      │       │
│  ┌──────────┐   ┌──────────┐                         │      ▼       │
│  │ LiDAR    │──→│ Filter   │─────────────────────────┘ ┌────────┐  │
│  │ Driver   │   │          │                            │cmd_vel │  │
│  └──────────┘   └──────────┘                            └────────┘  │
│                                                      ▲              │
│  ┌──────────┐   ┌──────────┐                         │              │
│  │ IMU      │──→│ Estimator│─────────────────────────┘              │
│  │ Driver   │   │          │                                        │
│  └──────────┘   └──────────┘                                        │
│                                                                      │
│  Callback Groups:                                                    │
│    [Sensors]  = Reentrant (parallel sensor input)                   │
│    [Pipeline] = MutuallyExclusive (sequential processing)           │
│    [Control]  = MutuallyExclusive (critical section)                │
│                                                                      │
│  QoS:                                                                │
│    Camera:  BestEffort, Volatile, depth=1                           │
│    LiDAR:   BestEffort, Volatile, depth=5                           │
│    IMU:     BestEffort, Volatile, depth=10                          │
│    cmd_vel: Reliable, Volatile, deadline=100ms                      │
│    Status:  Reliable, TransientLocal, depth=1                       │
└─────────────────────────────────────────────────────────────────────┘
```

---

## Part 1: Simulated Sensor Drivers

### `camera_driver_component.cpp`

```cpp
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cmath>

namespace robotics_mastery {

class CameraDriverComponent : public rclcpp::Node
{
public:
    explicit CameraDriverComponent(const rclcpp::NodeOptions &options)
        : Node("camera_driver", options), frame_(0)
    {
        declare_parameter("fps", 30);
        declare_parameter("width", 640);
        declare_parameter("height", 480);

        int fps = get_parameter("fps").as_int();
        width_ = get_parameter("width").as_int();
        height_ = get_parameter("height").as_int();

        // BestEffort for camera — dropping frames is OK
        auto qos = rclcpp::QoS(1).best_effort();
        pub_ = create_publisher<sensor_msgs::msg::Image>(
            "camera/image_raw", qos);

        auto period = std::chrono::milliseconds(1000 / fps);
        timer_ = create_wall_timer(period, [this]() {
            auto msg = std::make_unique<sensor_msgs::msg::Image>();
            msg->header.stamp = now();
            msg->header.frame_id = "camera_optical";
            msg->width = width_;
            msg->height = height_;
            msg->encoding = "rgb8";
            msg->step = width_ * 3;
            msg->data.resize(width_ * height_ * 3);

            // Simulate scene with a moving object
            int cx = (width_ / 2) + (100 * std::sin(frame_ * 0.05));
            int cy = height_ / 2;
            for (int y = cy - 20; y < cy + 20 && y < height_; y++) {
                for (int x = cx - 20; x < cx + 20 && x < width_; x++) {
                    if (x >= 0 && y >= 0) {
                        int idx = (y * width_ + x) * 3;
                        msg->data[idx] = 255;      // Red object
                        msg->data[idx+1] = 0;
                        msg->data[idx+2] = 0;
                    }
                }
            }

            pub_->publish(std::move(msg));
            frame_++;
        });

        RCLCPP_INFO(get_logger(), "Camera driver: %dx%d @ %d fps",
                     width_, height_, fps);
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    int width_, height_;
    uint32_t frame_;
};

}  // namespace robotics_mastery

RCLCPP_COMPONENTS_REGISTER_NODE(robotics_mastery::CameraDriverComponent)
```

### `imu_driver_component.cpp`

```cpp
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <cmath>
#include <random>

namespace robotics_mastery {

class IMUDriverComponent : public rclcpp::Node
{
public:
    explicit IMUDriverComponent(const rclcpp::NodeOptions &options)
        : Node("imu_driver", options),
          gen_(42), noise_(0.0, 0.01), t_(0.0)
    {
        declare_parameter("rate_hz", 200);
        int rate = get_parameter("rate_hz").as_int();

        auto qos = rclcpp::QoS(10).best_effort();
        pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", qos);

        double dt = 1.0 / rate;
        timer_ = create_wall_timer(
            std::chrono::microseconds(1000000 / rate), [this, dt]() {
                auto msg = sensor_msgs::msg::Imu();
                msg.header.stamp = now();
                msg.header.frame_id = "imu_link";

                // Simulated motion: gentle turn
                msg.angular_velocity.z = 0.1 * std::sin(t_ * 0.3) + noise_(gen_);
                msg.linear_acceleration.x = 0.2 * std::cos(t_ * 0.1) + noise_(gen_);
                msg.linear_acceleration.y = noise_(gen_);
                msg.linear_acceleration.z = 9.81 + noise_(gen_);

                pub_->publish(msg);
                t_ += dt;
            });

        RCLCPP_INFO(get_logger(), "IMU driver: %d Hz", rate);
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::mt19937 gen_;
    std::normal_distribution<double> noise_;
    double t_;
};

}  // namespace robotics_mastery

RCLCPP_COMPONENTS_REGISTER_NODE(robotics_mastery::IMUDriverComponent)
```

---

## Part 2: Processing Nodes

### `detector_component.cpp`

```cpp
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>

namespace robotics_mastery {

class DetectorComponent : public rclcpp::Node
{
public:
    explicit DetectorComponent(const rclcpp::NodeOptions &options)
        : Node("detector", options), detections_(0)
    {
        // Subscribe to camera (same QoS as publisher)
        auto sub_qos = rclcpp::QoS(1).best_effort();
        image_sub_ = create_subscription<sensor_msgs::msg::Image>(
            "camera/image_raw", sub_qos,
            std::bind(&DetectorComponent::detect, this,
                      std::placeholders::_1));

        // Publish detections (reliable — we don't want to lose these)
        det_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(
            "detections", rclcpp::QoS(10).reliable());

        RCLCPP_INFO(get_logger(), "Detector ready (simulated red-blob)");
    }

private:
    void detect(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        // Simple "red blob" detector
        // Find center of mass of red pixels
        double sum_x = 0, sum_y = 0;
        int red_count = 0;

        for (uint32_t y = 0; y < msg->height; y++) {
            for (uint32_t x = 0; x < msg->width; x++) {
                int idx = (y * msg->width + x) * 3;
                if (msg->data[idx] > 200 &&       // R high
                    msg->data[idx+1] < 50 &&       // G low
                    msg->data[idx+2] < 50) {       // B low
                    sum_x += x;
                    sum_y += y;
                    red_count++;
                }
            }
        }

        if (red_count > 10) {
            auto det = geometry_msgs::msg::PointStamped();
            det.header = msg->header;
            det.point.x = sum_x / red_count;
            det.point.y = sum_y / red_count;
            det.point.z = red_count;  // Size
            det_pub_->publish(det);
            detections_++;

            if (detections_ % 30 == 0) {
                RCLCPP_INFO(get_logger(),
                    "Detection #%zu at (%.0f, %.0f) size=%d",
                    detections_, det.point.x, det.point.y, red_count);
            }
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr det_pub_;
    size_t detections_;
};

}  // namespace robotics_mastery

RCLCPP_COMPONENTS_REGISTER_NODE(robotics_mastery::DetectorComponent)
```

---

## Part 3: Decision Maker (Fusion Node)

### `decision_maker_component.cpp`

```cpp
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <mutex>

namespace robotics_mastery {

class DecisionMakerComponent : public rclcpp::Node
{
public:
    explicit DecisionMakerComponent(const rclcpp::NodeOptions &options)
        : Node("decision_maker", options),
          target_x_(0), target_y_(0), heading_(0)
    {
        // Subscribe to detections
        det_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
            "detections", 10,
            [this](geometry_msgs::msg::PointStamped::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(state_mutex_);
                target_x_ = msg->point.x;
                target_y_ = msg->point.y;
                has_target_ = true;
            });

        // Subscribe to IMU for heading
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "imu/data", rclcpp::QoS(10).best_effort(),
            [this](sensor_msgs::msg::Imu::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(state_mutex_);
                heading_ += msg->angular_velocity.z * 0.005;
            });

        // Output: velocity commands
        auto cmd_qos = rclcpp::QoS(10)
            .reliable()
            .deadline(std::chrono::milliseconds(100));
        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
            "cmd_vel", cmd_qos);

        // Status output
        auto status_qos = rclcpp::QoS(1)
            .reliable()
            .transient_local();
        status_pub_ = create_publisher<std_msgs::msg::String>(
            "robot/status", status_qos);

        // 20 Hz control loop
        control_timer_ = create_wall_timer(
            std::chrono::milliseconds(50), [this]() { control_loop(); });

        RCLCPP_INFO(get_logger(), "Decision maker ready");
    }

private:
    void control_loop()
    {
        std::lock_guard<std::mutex> lock(state_mutex_);

        auto cmd = geometry_msgs::msg::Twist();
        auto status = std_msgs::msg::String();

        if (has_target_) {
            // Simple visual servoing: center the target
            double img_center_x = 320.0;  // 640/2
            double error_x = target_x_ - img_center_x;

            // P-controller
            cmd.angular.z = -0.002 * error_x;
            cmd.linear.x = 0.3;  // Move forward

            status.data = "TRACKING";
        } else {
            // No target: rotate to search
            cmd.angular.z = 0.3;
            cmd.linear.x = 0.0;

            status.data = "SEARCHING";
        }

        cmd_pub_->publish(cmd);
        status_pub_->publish(status);
        has_target_ = false;  // Require fresh detection each cycle
    }

    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr det_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    std::mutex state_mutex_;
    double target_x_, target_y_;
    double heading_;
    bool has_target_ = false;
};

}  // namespace robotics_mastery

RCLCPP_COMPONENTS_REGISTER_NODE(robotics_mastery::DecisionMakerComponent)
```

---

## Part 4: Launch File

### `pipeline.launch.py`

```python
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    """Launch the complete perception pipeline as components."""

    container = ComposableNodeContainer(
        name='perception_pipeline',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',  # Multi-threaded
        composable_node_descriptions=[
            # Camera driver
            ComposableNode(
                package='robotics_mastery',
                plugin='robotics_mastery::CameraDriverComponent',
                name='camera',
                parameters=[{
                    'fps': 30,
                    'width': 640,
                    'height': 480,
                }],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            # IMU driver
            ComposableNode(
                package='robotics_mastery',
                plugin='robotics_mastery::IMUDriverComponent',
                name='imu',
                parameters=[{'rate_hz': 200}],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            # Object detector
            ComposableNode(
                package='robotics_mastery',
                plugin='robotics_mastery::DetectorComponent',
                name='detector',
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            # Decision maker
            ComposableNode(
                package='robotics_mastery',
                plugin='robotics_mastery::DecisionMakerComponent',
                name='decision_maker',
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
        output='screen',
    )

    return LaunchDescription([container])
```

---

## Part 5: Performance Analysis

After running the pipeline, analyze it:

```bash
# Launch the pipeline
ros2 launch robotics_mastery pipeline.launch.py

# In other terminals:
ros2 topic hz /camera/image_raw     # Should be ~30 Hz
ros2 topic hz /detections            # Should be ~30 Hz
ros2 topic hz /cmd_vel               # Should be 20 Hz
ros2 topic hz /imu/data              # Should be 200 Hz

# Check latency
ros2 topic delay /detections         # Camera→Detector latency
ros2 topic bw /camera/image_raw      # Bandwidth

# Inspect QoS
ros2 topic info /cmd_vel -v          # Shows QoS policies

# Monitor for missed deadlines
ros2 run rqt_console rqt_console
```

---

## Project Extensions

1. **Add a LiDAR driver** and fuse LiDAR range data with vision detections
2. **Implement lifecycle management** — ordered startup/shutdown
3. **Add recording** — use `ros2 bag` to record and replay the pipeline
4. **Benchmark intra-process off vs on** — measure latency difference
5. **Port detector to Python** — compare performance of C++ vs Python component

---

## Checklist

- [ ] All components compile and load
- [ ] Pipeline runs with intra-process communication
- [ ] Camera publishes at configured FPS
- [ ] Detector finds red objects in simulated images
- [ ] Decision maker produces cmd_vel commands
- [ ] QoS policies are correct for each topic
- [ ] Can explain: when to use BestEffort vs Reliable
- [ ] Can explain: when to use intra-process vs separate processes
- [ ] Measured end-to-end latency from camera to cmd_vel

---

## What's Next

Phase 3: Let's bring the GPU into the picture!

👉 **[Phase 3 — GPU Robotics Pipeline](../../phase3-gpu-robotics-pipeline/)**
