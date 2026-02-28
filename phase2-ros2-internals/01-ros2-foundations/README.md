# 01 – ROS 2 Foundations

> **Week 1 | Estimated time: 15-20 hours**  
> **Goal:** Build ROS 2 nodes from scratch. Understand the pub/sub model, services, actions, and lifecycle.

---

## The ROS 2 Communication Model

```
         TOPICS (pub/sub — many to many)
   ┌─────────────────────────────────────────┐
   │                                         │
   │  Camera ──/image──→ Detector            │
   │  Camera ──/image──→ Recorder            │
   │  Camera ──/image──→ Display             │
   │                                         │
   │  LiDAR ──/scan──→ SLAM                  │
   │  LiDAR ──/scan──→ Safety                │
   │                                         │
   │         SERVICES (request/response)      │
   │  Client ──/set_mode──→ Controller       │
   │  Client ──/calibrate──→ Sensor          │
   │                                         │
   │         ACTIONS (long-running tasks)     │
   │  Client ──/navigate──→ Navigator        │
   │     ← feedback (progress %)             │
   │     ← result (final pose)               │
   └─────────────────────────────────────────┘
```

- **Topic**: Continuous data stream (sensor data, commands)
- **Service**: One-shot request/response (configure, query)
- **Action**: Long-running task with feedback (navigate, calibrate)

---

## Workspace Setup

```bash
# Create our workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws

# Create the learning package
cd src
ros2 pkg create --build-type ament_cmake robotics_mastery \
    --dependencies rclcpp std_msgs sensor_msgs geometry_msgs
cd ..

# Build
colcon build --symlink-install
source install/setup.bash
```

---

## 1. Your First Custom Publisher and Subscriber

### Understanding What Happens Inside

When you call `publisher->publish(msg)`:
```
1. Your code calls publish()
2. RCL serializes the message (CDR format)
3. RMW passes to DDS layer
4. DDS checks QoS policies
5. DDS sends via UDP multicast (or shared memory)
6. Receiving DDS deserializes
7. RMW passes to RCL
8. Executor triggers your callback
```

### `sensor_publisher.cpp`

```cpp
/*
 * sensor_publisher.cpp — Publish simulated IMU data
 *
 * This demonstrates:
 *   - Creating a node with a timer
 *   - Publishing messages on a topic
 *   - Using ROS 2 message types
 *   - Proper lifecycle (constructor/destructor)
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <chrono>
#include <cmath>

using namespace std::chrono_literals;

class SensorPublisher : public rclcpp::Node
{
public:
    SensorPublisher()
        : Node("sensor_publisher"), count_(0)
    {
        // Declare parameters (configurable at runtime)
        this->declare_parameter("publish_rate", 100);  // Hz
        this->declare_parameter("sensor_name", "imu_0");

        int rate = this->get_parameter("publish_rate").as_int();
        sensor_name_ = this->get_parameter("sensor_name").as_string();

        // Create publisher with queue depth 10
        publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(
            "sensor_data", 10);

        // Create timer
        auto period = std::chrono::milliseconds(1000 / rate);
        timer_ = this->create_wall_timer(
            period, std::bind(&SensorPublisher::timer_callback, this));

        RCLCPP_INFO(this->get_logger(),
                     "Sensor publisher started: %s at %d Hz",
                     sensor_name_.c_str(), rate);
    }

private:
    void timer_callback()
    {
        auto msg = sensor_msgs::msg::Imu();

        // Header with timestamp
        msg.header.stamp = this->now();
        msg.header.frame_id = sensor_name_;

        // Simulated accelerometer (gravity + sine wave)
        double t = count_ * 0.01;
        msg.linear_acceleration.x = 0.1 * std::sin(t);
        msg.linear_acceleration.y = 0.1 * std::cos(t);
        msg.linear_acceleration.z = 9.81;  // Gravity

        // Simulated gyroscope
        msg.angular_velocity.x = 0.01 * std::sin(t * 0.5);
        msg.angular_velocity.y = 0.01 * std::cos(t * 0.5);
        msg.angular_velocity.z = 0.0;

        publisher_->publish(msg);
        count_++;

        if (count_ % 100 == 0) {
            RCLCPP_DEBUG(this->get_logger(), "Published %lu samples", count_);
        }
    }

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::string sensor_name_;
    size_t count_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorPublisher>());
    rclcpp::shutdown();
    return 0;
}
```

### `sensor_subscriber.cpp`

```cpp
/*
 * sensor_subscriber.cpp — Subscribe and process IMU data
 *
 * Demonstrates:
 *   - Subscribing to topics
 *   - Processing messages in callbacks
 *   - Measuring latency (publish time vs receive time)
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <cmath>

class SensorSubscriber : public rclcpp::Node
{
public:
    SensorSubscriber()
        : Node("sensor_subscriber"),
          samples_received_(0),
          max_latency_us_(0),
          sum_latency_us_(0)
    {
        subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "sensor_data", 10,
            std::bind(&SensorSubscriber::imu_callback, this,
                      std::placeholders::_1));

        // Report statistics every second
        stats_timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&SensorSubscriber::stats_callback, this));

        RCLCPP_INFO(this->get_logger(), "Sensor subscriber started");
    }

private:
    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        samples_received_++;

        // Calculate end-to-end latency
        auto now = this->now();
        auto msg_time = rclcpp::Time(msg->header.stamp);
        auto latency = (now - msg_time).nanoseconds() / 1000;  // microseconds

        if (latency > max_latency_us_)
            max_latency_us_ = latency;
        sum_latency_us_ += latency;

        // Process the data: compute magnitude
        double accel_mag = std::sqrt(
            msg->linear_acceleration.x * msg->linear_acceleration.x +
            msg->linear_acceleration.y * msg->linear_acceleration.y +
            msg->linear_acceleration.z * msg->linear_acceleration.z);

        // Detect anomaly (significant deviation from gravity)
        if (std::abs(accel_mag - 9.81) > 1.0) {
            RCLCPP_WARN(this->get_logger(),
                        "Anomaly: |accel| = %.2f m/s² (expected ~9.81)",
                        accel_mag);
        }
    }

    void stats_callback()
    {
        if (samples_received_ == 0) return;

        double avg_latency = static_cast<double>(sum_latency_us_) /
                             samples_received_;

        RCLCPP_INFO(this->get_logger(),
                     "Stats: %lu samples | Avg latency: %.1f μs | "
                     "Max latency: %ld μs",
                     samples_received_, avg_latency, max_latency_us_);

        // Reset for next interval
        samples_received_ = 0;
        max_latency_us_ = 0;
        sum_latency_us_ = 0;
    }

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr stats_timer_;
    size_t samples_received_;
    int64_t max_latency_us_;
    int64_t sum_latency_us_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorSubscriber>());
    rclcpp::shutdown();
    return 0;
}
```

---

## 2. Custom Message Types

ROS 2 messages are defined in `.msg` files and auto-generate C++/Python code.

### `msg/RobotState.msg`

```
# RobotState.msg — Custom message for robot telemetry
# This generates C++ and Python classes automatically

# Header with timestamp
std_msgs/Header header

# Position (meters)
float64 x
float64 y
float64 z

# Orientation (quaternion)
float64 qx
float64 qy
float64 qz
float64 qw

# Velocity (m/s)
float64 vx
float64 vy
float64 vz

# Battery
float32 battery_percent
float32 battery_voltage

# Status
uint8 STATUS_IDLE = 0
uint8 STATUS_MOVING = 1
uint8 STATUS_ERROR = 2
uint8 STATUS_CHARGING = 3
uint8 status

# Sensor health
bool imu_ok
bool camera_ok
bool lidar_ok
bool motor_ok
```

### `srv/SetMode.srv`

```
# SetMode.srv — Service to change robot operating mode
# Separated by ---: request above, response below

# Request
string mode    # "autonomous", "manual", "standby"
bool force     # Override safety checks

---

# Response
bool success
string message
string previous_mode
```

---

## 3. Services — Request/Response

### `robot_controller.cpp`

```cpp
/*
 * robot_controller.cpp — Service server example
 *
 * Provides a service to set the robot's operating mode.
 * Services are for one-shot interactions, not continuous data.
 */

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_msgs/msg/string.hpp>

class RobotController : public rclcpp::Node
{
public:
    RobotController()
        : Node("robot_controller"), enabled_(false)
    {
        // Service server
        enable_service_ = this->create_service<std_srvs::srv::SetBool>(
            "enable_motors",
            std::bind(&RobotController::handle_enable, this,
                      std::placeholders::_1, std::placeholders::_2));

        // Status publisher
        status_pub_ = this->create_publisher<std_msgs::msg::String>(
            "robot_status", 10);

        status_timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&RobotController::publish_status, this));

        RCLCPP_INFO(this->get_logger(), "Robot controller ready");
    }

private:
    void handle_enable(
        const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
        std::shared_ptr<std_srvs::srv::SetBool::Response> response)
    {
        enabled_ = request->data;

        response->success = true;
        response->message = enabled_ ?
            "Motors enabled — robot is active" :
            "Motors disabled — robot is safe";

        RCLCPP_INFO(this->get_logger(), "Motors %s",
                     enabled_ ? "ENABLED" : "DISABLED");
    }

    void publish_status()
    {
        auto msg = std_msgs::msg::String();
        msg.data = enabled_ ? "ACTIVE" : "STANDBY";
        status_pub_->publish(msg);
    }

    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::TimerBase::SharedPtr status_timer_;
    bool enabled_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotController>());
    rclcpp::shutdown();
    return 0;
}
```

---

## 4. Lifecycle Nodes

Lifecycle nodes have managed state transitions:

```
        ┌──────────────────────────────────────┐
        │                                      │
   configure()    activate()     deactivate()  │
┌────┐ ──→ ┌──────────┐ ──→ ┌────────┐ ──→ ┌──┴───────┐
│    │      │          │     │        │     │          │
│ Un │      │Inactive  │     │Active  │     │Inactive  │
│conf│      │(ready)   │     │(running│     │(paused)  │
│    │      │          │     │        │     │          │
└────┘      └──────────┘     └────────┘     └──────────┘
                │                                │
          cleanup()                       shutdown()
                │                                │
                ▼                                ▼
           ┌──────────┐                    ┌──────────┐
           │Unconfigur│                    │Finalized │
           └──────────┘                    └──────────┘
```

### `lifecycle_camera.cpp`

```cpp
/*
 * lifecycle_camera.cpp — Camera node with lifecycle management
 *
 * Lifecycle nodes let you control startup/shutdown order.
 * Critical for robots: start sensors before controllers,
 * shut down actuators before sensors.
 */

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class LifecycleCamera : public rclcpp_lifecycle::LifecycleNode
{
public:
    LifecycleCamera()
        : LifecycleNode("lifecycle_camera"), frame_count_(0)
    {
        RCLCPP_INFO(get_logger(), "Node created (unconfigured)");
    }

    // Called when transitioning to 'Inactive' state
    CallbackReturn on_configure(const rclcpp_lifecycle::State &)
    {
        RCLCPP_INFO(get_logger(), "Configuring...");

        // Declare and read parameters
        this->declare_parameter("fps", 30);
        this->declare_parameter("width", 640);
        this->declare_parameter("height", 480);

        fps_ = this->get_parameter("fps").as_int();
        width_ = this->get_parameter("width").as_int();
        height_ = this->get_parameter("height").as_int();

        // Create publisher (but don't activate yet)
        image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
            "camera/image_raw", 10);

        RCLCPP_INFO(get_logger(),
                     "Configured: %dx%d @ %d fps", width_, height_, fps_);
        return CallbackReturn::SUCCESS;
    }

    // Called when transitioning to 'Active' state
    CallbackReturn on_activate(const rclcpp_lifecycle::State &)
    {
        RCLCPP_INFO(get_logger(), "Activating — starting camera capture");

        // In a real driver: open camera device, configure, start streaming
        // Here: start a timer to simulate frames

        auto period = std::chrono::milliseconds(1000 / fps_);
        timer_ = this->create_wall_timer(
            period, std::bind(&LifecycleCamera::capture_frame, this));

        frame_count_ = 0;
        return CallbackReturn::SUCCESS;
    }

    // Called when transitioning back to 'Inactive'
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &)
    {
        RCLCPP_INFO(get_logger(), "Deactivating — stopping capture");
        timer_.reset();
        RCLCPP_INFO(get_logger(), "Captured %zu frames", frame_count_);
        return CallbackReturn::SUCCESS;
    }

    // Called when transitioning to 'Unconfigured'
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State &)
    {
        RCLCPP_INFO(get_logger(), "Cleaning up");
        image_pub_.reset();
        return CallbackReturn::SUCCESS;
    }

    // Called when shutting down
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State &)
    {
        RCLCPP_INFO(get_logger(), "Shutting down");
        timer_.reset();
        image_pub_.reset();
        return CallbackReturn::SUCCESS;
    }

private:
    void capture_frame()
    {
        if (!image_pub_->is_activated()) return;

        auto msg = std::make_unique<sensor_msgs::msg::Image>();
        msg->header.stamp = this->now();
        msg->header.frame_id = "camera_link";
        msg->width = width_;
        msg->height = height_;
        msg->encoding = "rgb8";
        msg->step = width_ * 3;
        msg->data.resize(width_ * height_ * 3, 128);  // Gray image

        image_pub_->publish(std::move(msg));
        frame_count_++;
    }

    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr
        image_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    int fps_, width_, height_;
    size_t frame_count_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LifecycleCamera>()->get_node_base_interface());
    rclcpp::shutdown();
    return 0;
}
```

```bash
# Control lifecycle from command line:
ros2 lifecycle set /lifecycle_camera configure
ros2 lifecycle set /lifecycle_camera activate
ros2 lifecycle set /lifecycle_camera deactivate
ros2 lifecycle set /lifecycle_camera shutdown
```

---

## Exercises

### Exercise 1: Build and Run
```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash

# Terminal 1: Start publisher
ros2 run robotics_mastery sensor_publisher --ros-args -p publish_rate:=50

# Terminal 2: Start subscriber
ros2 run robotics_mastery sensor_subscriber

# Terminal 3: Inspect
ros2 topic list
ros2 topic info /sensor_data
ros2 topic hz /sensor_data
ros2 topic echo /sensor_data --once
```

### Exercise 2: ROS 2 Inspection Tools
```bash
# See all nodes
ros2 node list

# See node details
ros2 node info /sensor_publisher

# See topic statistics
ros2 topic bw /sensor_data
ros2 topic delay /sensor_data

# Record and replay
ros2 bag record /sensor_data -o my_bag
ros2 bag play my_bag
```

### Exercise 3: Write a Sensor Fusion Node
Create a node that:
1. Subscribes to 3 IMU topics
2. Averages their readings (simple fusion)
3. Publishes the fused result
4. Services: reset calibration, get statistics

### Exercise 4: Python Version
Rewrite the publisher/subscriber in Python (`rclpy`) and compare:
- Lines of code
- Startup time
- Latency
- When to use Python vs C++ (answer: Python for prototyping, C++ for production)

---

## What's Next

Now let's go deeper into how DDS works under the hood:

👉 **[02 – DDS Deep Dive](../02-dds-deep-dive/)**
