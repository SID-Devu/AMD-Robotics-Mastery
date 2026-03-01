# 02 – DDS Deep Dive

> **Week 2 | Estimated time: 12-15 hours**  
> **Goal:** Understand the middleware that powers ROS 2. Master QoS policies for reliable robotics.

---

## What Is DDS?

DDS = **Data Distribution Service**. It's the middleware between your ROS 2 nodes.

```
Your Node          ROS 2 Layers             Network
┌─────────┐     ┌──────────────┐
│  rclcpp  │ ──→│   RCL (C)    │
│  rclpy   │     ├──────────────┤
│          │     │   RMW        │ ← ROS Middleware Interface
│          │     ├──────────────┤
│          │     │   DDS Impl   │ ← CycloneDDS / FastDDS
│          │     │  ┌────────┐  │
│          │     │  │ RTPS   │  │ ← Wire protocol
│          │     │  └────────┘  │
└─────────┘     └──────┬───────┘
                       │
                 ┌─────▼─────┐
                 │  UDP/SHM  │  ← Transport
                 └───────────┘
```

### DDS Implementations for ROS 2

| Implementation | Default? | Strengths | Use Case |
|----------------|----------|-----------|----------|
| **CycloneDDS** | Galactic, Humble+ (default) | Lightweight, low latency | Real-time robotics |
| **FastDDS** | Foxy (was default) | Feature-rich, well documented | Alternative choice |
| **Connext** | Never default | Commercial, certified | Safety-critical |

```bash
# Check which DDS implementation is active
echo $RMW_IMPLEMENTATION

# Switch implementations
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# or
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

---

## Discovery: How Nodes Find Each Other

DDS uses **automatic discovery** — no central broker (unlike MQTT or ZeroMQ).

```
                    DISCOVERY PROTOCOL (SPDP + SEDP)
    
    Node A starts              Node B starts
        │                          │
        ├─── multicast ──────────→ │   (Simple Participant
        │ ←── multicast ───────── ┤    Discovery Protocol)
        │                          │
        │    "I exist!"            │
        │    "I exist too!"        │
        │                          │
        ├── endpoint info ───────→ │   (Simple Endpoint
        │ ←── endpoint info ────── ┤    Discovery Protocol)
        │                          │
        │  "I publish /scan"       │
        │  "I subscribe to /scan"  │
        │                          │
        ├═══ matched! Data flows ══┤
        │                          │
```

### ROS 2 Domain ID

```bash
# Nodes on the same domain can discover each other
export ROS_DOMAIN_ID=42

# Different domains are completely isolated
# Robot 1: ROS_DOMAIN_ID=1
# Robot 2: ROS_DOMAIN_ID=2
# They cannot see each other
```

---

## QoS Policies — The Heart of DDS

QoS = **Quality of Service**. These policies control *how* data is delivered.

### The Critical QoS Policies

```
┌──────────────────────────────────────────────────────────────┐
│ RELIABILITY                                                   │
│ ┌──────────┐   ┌──────────┐                                  │
│ │BEST_EFFORT│   │ RELIABLE │                                  │
│ │  "Fire    │   │ "Guarantee│                                 │
│ │   and     │   │  delivery │                                 │
│ │  forget"  │   │  (retries)│                                 │
│ └──────────┘   └──────────┘                                  │
│ Use: camera    Use: commands                                  │
├──────────────────────────────────────────────────────────────┤
│ DURABILITY                                                    │
│ ┌──────────┐   ┌──────────┐                                  │
│ │ VOLATILE  │   │TRANSIENT │                                  │
│ │  "Only    │   │ LOCAL    │                                  │
│ │  while    │   │ "Late    │                                  │
│ │  online"  │   │  joiners │                                  │
│ │           │   │  get last │                                 │
│ │           │   │    N"     │                                 │
│ └──────────┘   └──────────┘                                  │
│ Use: /scan      Use: /map                                     │
├──────────────────────────────────────────────────────────────┤
│ HISTORY                                                       │
│ ┌──────────┐   ┌──────────┐                                  │
│ │KEEP_LAST │   │ KEEP_ALL │                                  │
│ │ depth=N  │   │ (bounded  │                                 │
│ │          │   │  by memory)│                                 │
│ └──────────┘   └──────────┘                                  │
├──────────────────────────────────────────────────────────────┤
│ DEADLINE                                                      │
│ "Publisher MUST publish within this period"                    │
│ If violated → callback triggered                              │
│ Use: safety heartbeat must arrive every 100ms                 │
├──────────────────────────────────────────────────────────────┤
│ LIVELINESS                                                    │
│ "Is the remote node still alive?"                             │
│ AUTOMATIC — DDS checks heartbeat                              │
│ MANUAL — Must assert manually                                 │
│ Use: detect node crashes                                      │
└──────────────────────────────────────────────────────────────┘
```

### QoS Compatibility Rules

```
Publisher         Subscriber        Result
───────────────   ───────────────   ──────────────
RELIABLE          RELIABLE          ✅ Works
RELIABLE          BEST_EFFORT       ✅ Works (sub gets reliable)
BEST_EFFORT       BEST_EFFORT       ✅ Works
BEST_EFFORT       RELIABLE          ❌ INCOMPATIBLE (no match!)
TRANSIENT_LOCAL   TRANSIENT_LOCAL   ✅ Works
TRANSIENT_LOCAL   VOLATILE          ✅ Works
VOLATILE          TRANSIENT_LOCAL   ❌ INCOMPATIBLE
```

**Rule:** Publisher must be **≥** subscriber in QoS strictness.

---

## Coding QoS in C++

### `qos_demo.cpp`

```cpp
/*
 * qos_demo.cpp — Demonstrate QoS policies for different robot subsystems
 *
 * This creates publishers with different QoS profiles, showing how
 * to choose the right profile for each data type.
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

class QoSDemo : public rclcpp::Node
{
public:
    QoSDemo() : Node("qos_demo")
    {
        // ── Camera: Best-effort, keep last 1 ──
        // Rationale: Frames are large, we always want the latest,
        // and dropping a frame is acceptable
        auto camera_qos = rclcpp::QoS(1)
            .reliability(rclcpp::ReliabilityPolicy::BestEffort)
            .durability(rclcpp::DurabilityPolicy::Volatile)
            .history(rclcpp::HistoryPolicy::KeepLast);

        camera_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
            "camera/image_raw", camera_qos);

        // ── LiDAR: Best-effort, keep last 5 ──
        // Rationale: Scans are large but we may need a few recent ones
        auto lidar_qos = rclcpp::QoS(5)
            .best_effort();

        lidar_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
            "scan", lidar_qos);

        // ── Motor commands: Reliable, keep last 10 ──
        // Rationale: Motor commands MUST be delivered
        auto cmd_qos = rclcpp::QoS(10)
            .reliable();

        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "cmd_vel", cmd_qos);

        // ── Map: Reliable + Transient Local ──
        // Rationale: Map updates are rare but critical.
        // Late subscribers should get the last map.
        auto map_qos = rclcpp::QoS(1)
            .reliability(rclcpp::ReliabilityPolicy::Reliable)
            .durability(rclcpp::DurabilityPolicy::TransientLocal);

        status_pub_ = this->create_publisher<std_msgs::msg::String>(
            "robot_status", map_qos);

        // ── Deadline QoS: Safety heartbeat ──
        // Must arrive every 200ms or something is wrong
        auto safety_qos = rclcpp::QoS(1)
            .reliable()
            .deadline(200ms);

        safety_pub_ = this->create_publisher<std_msgs::msg::String>(
            "safety/heartbeat", safety_qos);

        // Timers
        timer_ = this->create_wall_timer(
            100ms, std::bind(&QoSDemo::publish_all, this));

        RCLCPP_INFO(get_logger(), "QoS demo started with 5 publishers");
    }

private:
    void publish_all()
    {
        // Publish safety heartbeat
        auto safety_msg = std_msgs::msg::String();
        safety_msg.data = "ALIVE";
        safety_pub_->publish(safety_msg);

        // Publish status
        auto status_msg = std_msgs::msg::String();
        status_msg.data = "RUNNING";
        status_pub_->publish(status_msg);

        // Simulate camera frame (small for demo)
        auto img = sensor_msgs::msg::Image();
        img.header.stamp = this->now();
        img.width = 64;
        img.height = 48;
        img.encoding = "rgb8";
        img.step = 64 * 3;
        img.data.resize(64 * 48 * 3);
        camera_pub_->publish(img);

        RCLCPP_DEBUG(get_logger(), "Published all topics");
    }

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr camera_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr lidar_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr safety_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<QoSDemo>());
    rclcpp::shutdown();
    return 0;
}
```

---

## QoS Profiles for Robotics — Cheat Sheet

| Data Type | Reliability | Durability | History | Depth | Deadline |
|-----------|------------|------------|---------|-------|----------|
| Camera | Best-effort | Volatile | Keep last | 1 | — |
| LiDAR | Best-effort | Volatile | Keep last | 5 | — |
| IMU | Best-effort | Volatile | Keep last | 10 | — |
| cmd_vel | Reliable | Volatile | Keep last | 10 | 100ms |
| Map | Reliable | Transient local | Keep last | 1 | — |
| TF | Reliable | Volatile | Keep last | 100 | — |
| Diagnostics | Reliable | Transient local | Keep last | 1 | — |
| Safety/E-stop | Reliable | Volatile | Keep last | 1 | 50ms |
| Parameter events | Reliable | Transient local | Keep all | — | — |

---

## DDS Tuning

### CycloneDDS Configuration

```xml
<?xml version="1.0" encoding="UTF-8" ?>
<!-- cyclonedds.xml — CycloneDDS configuration for robotics -->
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <!-- Use shared memory for same-machine communication -->
      <AllowMulticast>true</AllowMulticast>
      <MaxMessageSize>65500</MaxMessageSize>
    </General>

    <Internal>
      <!-- Increase receive buffer for camera data -->
      <SocketReceiveBufferSize min="10MB" />

      <!-- Reduce discovery overhead -->
      <MinimumSocketReceiveBufferSize>1MB</MinimumSocketReceiveBufferSize>
    </Internal>

    <Tracing>
      <!-- Enable for debugging DDS issues -->
      <Verbosity>warning</Verbosity>
      <OutputFile>/tmp/cyclonedds.log</OutputFile>
    </Tracing>
  </Domain>
</CycloneDDS>
```

```bash
# Use the config file
export CYCLONEDDS_URI=file://$(pwd)/cyclonedds.xml
```

---

## Serialization: CDR Format

DDS uses **CDR** (Common Data Representation) for serializing messages.

```
Message: RobotState { x=1.5, y=2.3, status=1 }

CDR Serialization:
┌────────────┬────────────┬────────────┬─────────┐
│ float64 x  │ float64 y  │ ...        │ uint8   │
│ 8 bytes    │ 8 bytes    │            │ 1 byte  │
│ 1.5        │ 2.3        │            │ 1       │
└────────────┴────────────┴────────────┴─────────┘

Properties:
- Platform independent (handles endianness)
- Aligned (fields aligned to their natural size)
- Efficient (no field names, schema-based)
- Type-safe (publisher and subscriber must agree on type)
```

---

## Exercises

### Exercise 1: QoS Mismatch Detection
```bash
# Start a RELIABLE publisher
ros2 topic pub /test std_msgs/msg/String "{data: hello}" --qos-reliability reliable

# Start a BEST_EFFORT subscriber
ros2 topic echo /test --qos-reliability best_effort

# Now try the incompatible combination:
ros2 topic pub /test std_msgs/msg/String "{data: hello}" --qos-reliability best_effort
ros2 topic echo /test --qos-reliability reliable
# Observe: subscriber gets nothing! QoS mismatch!
```

### Exercise 2: Deadline Monitoring
Write a node that:
1. Publishes a heartbeat every 100ms
2. Subscribes with a `deadline` QoS of 200ms
3. Implements `deadline_callback` to log when deadlines are missed
4. Test by adding random `sleep()` to the publisher

### Exercise 3: Late Joiner
1. Start a publisher with `transient_local` durability
2. Publish 5 messages
3. Start a subscriber — it should receive the last message
4. Repeat with `volatile` — subscriber gets nothing from before it started

### Exercise 4: DDS Implementation Comparison
Run the same publisher/subscriber with both CycloneDDS and FastDDS. Measure:
- Discovery time (how fast nodes find each other)
- Message latency
- CPU usage
- Memory usage

```bash
# Test with CycloneDDS
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run robotics_mastery sensor_publisher &
ros2 run robotics_mastery sensor_subscriber

# Test with FastDDS
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# Repeat...
```

---

## What's Next

Now that you understand topics and QoS, let's learn how ROS 2 actually processes callbacks:

👉 **[03 – Executors & Callbacks](../03-executors-callbacks/)**
