# 04 – Component Architecture

> **Week 4 | Estimated time: 10-12 hours**  
> **Goal:** Master composable nodes and intra-process communication for zero-overhead pipelines.

---

## Why Components?

```
Traditional (separate processes):
┌──────────┐     UDP      ┌──────────┐     UDP      ┌──────────┐
│ Camera   │ ────────────→│ Detector │ ────────────→│ Tracker  │
│ Process  │  serialize   │ Process  │  serialize   │ Process  │
└──────────┘  deserialize └──────────┘  deserialize └──────────┘

Cost per hop: ~200-500 μs (serialize + transmit + deserialize)
For a 640x480 RGB image: 921,600 bytes serialized TWICE

Components (same process):
┌──────────────────────────────────────────────────────────────┐
│ Component Container (single process)                          │
│                                                               │
│ ┌──────────┐  shared_ptr  ┌──────────┐  shared_ptr ┌───────┐│
│ │ Camera   │ ────────────→│ Detector │ ───────────→│Tracker││
│ │Component │  zero copy!  │Component │  zero copy! │Comp.  ││
│ └──────────┘              └──────────┘             └───────┘│
│                                                               │
│ Cost per hop: ~1-5 μs (pointer passing, no copies)           │
└──────────────────────────────────────────────────────────────┘
```

**Result: 100x faster** message passing within the same process.

---

## Creating a Component

Components are regular nodes that inherit from `rclcpp::Node` — but they are
loaded dynamically into a container, not compiled into a standalone executable.

### `perception_component.cpp`

```cpp
/*
 * perception_component.cpp — Composable perception node
 *
 * This node can be:
 * 1. Loaded into a component container (zero-copy intra-process)
 * 2. Run as a standalone executable (if you add main())
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace robotics_mastery
{

class PerceptionComponent : public rclcpp::Node
{
public:
    // Constructor takes NodeOptions — required for components
    explicit PerceptionComponent(
        const rclcpp::NodeOptions &options)
        : Node("perception", options),
          frames_processed_(0)
    {
        // Parameters
        declare_parameter("model_name", "yolov8n");
        declare_parameter("confidence_threshold", 0.5);

        model_name_ = get_parameter("model_name").as_string();
        confidence_ = get_parameter("confidence_threshold").as_double();

        // Subscribe to camera images
        image_sub_ = create_subscription<sensor_msgs::msg::Image>(
            "camera/image_raw",
            rclcpp::SensorDataQoS(),
            std::bind(&PerceptionComponent::image_callback, this,
                      std::placeholders::_1));

        // Publish detections
        detection_pub_ = create_publisher<std_msgs::msg::String>(
            "detections", 10);

        RCLCPP_INFO(get_logger(),
                     "Perception component loaded: model=%s, conf=%.2f",
                     model_name_.c_str(), confidence_);
    }

private:
    void image_callback(
        const sensor_msgs::msg::Image::SharedPtr msg)
    {
        // Check if this is zero-copy (intra-process)
        // The use_count tells us if the message is shared
        RCLCPP_DEBUG(get_logger(),
                      "Image %ux%u received (encoding: %s)",
                      msg->width, msg->height,
                      msg->encoding.c_str());

        // Simulate object detection
        auto det = std_msgs::msg::String();
        det.data = "person:0.95@[100,200,300,400]";
        detection_pub_->publish(det);

        frames_processed_++;
        if (frames_processed_ % 30 == 0) {
            RCLCPP_INFO(get_logger(),
                         "Processed %zu frames", frames_processed_);
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr detection_pub_;
    std::string model_name_;
    double confidence_;
    size_t frames_processed_;
};

}  // namespace robotics_mastery

// Register as a composable node
RCLCPP_COMPONENTS_REGISTER_NODE(robotics_mastery::PerceptionComponent)
```

### CMakeLists.txt for Components

```cmake
# Add the component as a shared library
add_library(perception_component SHARED
    src/perception_component.cpp)
target_compile_definitions(perception_component
    PRIVATE "COMPOSITION_BUILDING_DLL")
ament_target_dependencies(perception_component
    rclcpp rclcpp_components sensor_msgs std_msgs)

# Register the component with the component index
rclcpp_components_register_nodes(perception_component
    "robotics_mastery::PerceptionComponent")

# Install
install(TARGETS perception_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)
```

---

## Loading Components

### From Command Line

```bash
# Start the component container
ros2 run rclcpp_components component_container

# Load components (in another terminal)
ros2 component load /ComponentManager \
    robotics_mastery perception_component \
    robotics_mastery::PerceptionComponent

# List loaded components
ros2 component list

# Unload a component
ros2 component unload /ComponentManager 1
```

### From Launch File

```python
# launch/perception_pipeline.launch.py

from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    container = ComposableNodeContainer(
        name='perception_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',  # Multi-threaded!
        composable_node_descriptions=[
            ComposableNode(
                package='robotics_mastery',
                plugin='robotics_mastery::CameraComponent',
                name='camera',
                parameters=[{
                    'fps': 30,
                    'width': 640,
                    'height': 480,
                }],
                extra_arguments=[{
                    'use_intra_process_comms': True  # Zero copy!
                }]
            ),
            ComposableNode(
                package='robotics_mastery',
                plugin='robotics_mastery::PerceptionComponent',
                name='detector',
                parameters=[{
                    'model_name': 'yolov8n',
                    'confidence_threshold': 0.5,
                }],
                extra_arguments=[{
                    'use_intra_process_comms': True
                }]
            ),
            ComposableNode(
                package='robotics_mastery',
                plugin='robotics_mastery::TrackerComponent',
                name='tracker',
                extra_arguments=[{
                    'use_intra_process_comms': True
                }]
            ),
        ],
        output='screen',
    )

    return LaunchDescription([container])
```

---

## Intra-Process Communication Deep Dive

```
When use_intra_process_comms=True:

Publisher:
    auto msg = std::make_unique<Image>();  // unique_ptr!
    // Fill msg...
    publisher->publish(std::move(msg));    // move, not copy

    ┌──────────────────────────────────┐
    │ IntraProcessManager              │
    │                                   │
    │ 1. Check: any intra-process subs? │
    │ 2. If only 1 sub: move unique_ptr │
    │    (zero copy, zero overhead!)    │
    │ 3. If N subs: shared_ptr          │
    │    (one copy, shared ownership)   │
    │ 4. If also inter-process subs:    │
    │    shared_ptr + serialize for DDS │
    └──────────────────────────────────┘

Subscriber callback receives:
    void callback(Image::UniquePtr msg)   // Exclusive ownership
    // or
    void callback(Image::SharedPtr msg)   // Shared ownership (read-only!)
```

### `intra_process_pipeline.cpp`

```cpp
/*
 * intra_process_pipeline.cpp — Complete zero-copy pipeline
 *
 * Camera → Processor → Publisher
 * All components in one process, zero copies between them.
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <memory>

using namespace std::chrono_literals;

// ── Stage 1: Camera (produces images) ──
class CameraStage : public rclcpp::Node
{
public:
    explicit CameraStage(const rclcpp::NodeOptions &options)
        : Node("camera_stage", options), frame_(0)
    {
        pub_ = create_publisher<sensor_msgs::msg::Image>("raw_image", 10);
        timer_ = create_wall_timer(33ms, [this]() {
            // Create message with unique_ptr (zero-copy ready)
            auto msg = std::make_unique<sensor_msgs::msg::Image>();
            msg->header.stamp = now();
            msg->header.frame_id = "camera";
            msg->width = 640;
            msg->height = 480;
            msg->encoding = "rgb8";
            msg->step = 640 * 3;
            msg->data.resize(640 * 480 * 3);

            // Simulate camera data
            for (size_t i = 0; i < msg->data.size(); i += 3) {
                msg->data[i] = frame_ % 256;      // R
                msg->data[i+1] = 128;               // G
                msg->data[i+2] = 255 - frame_ % 256; // B
            }

            // MOVE the message — no copy!
            pub_->publish(std::move(msg));
            frame_++;
        });
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    uint32_t frame_;
};

// ── Stage 2: Processor (transforms images) ──
class ProcessorStage : public rclcpp::Node
{
public:
    explicit ProcessorStage(const rclcpp::NodeOptions &options)
        : Node("processor_stage", options)
    {
        pub_ = create_publisher<sensor_msgs::msg::Image>(
            "processed_image", 10);

        // Accept UniquePtr for zero-copy
        sub_ = create_subscription<sensor_msgs::msg::Image>(
            "raw_image", 10,
            [this](sensor_msgs::msg::Image::UniquePtr msg) {
                auto start = std::chrono::steady_clock::now();

                // Process in-place (we own this memory!)
                for (size_t i = 0; i < msg->data.size(); i += 3) {
                    // Convert to grayscale
                    uint8_t gray = static_cast<uint8_t>(
                        0.299 * msg->data[i] +
                        0.587 * msg->data[i+1] +
                        0.114 * msg->data[i+2]);
                    msg->data[i] = gray;
                    msg->data[i+1] = gray;
                    msg->data[i+2] = gray;
                }
                msg->encoding = "rgb8";  // Still RGB, just gray values

                auto elapsed = std::chrono::steady_clock::now() - start;
                RCLCPP_DEBUG(get_logger(), "Processed in %ld μs",
                    std::chrono::duration_cast<
                        std::chrono::microseconds>(elapsed).count());

                // Move again — still zero copy!
                pub_->publish(std::move(msg));
            });
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};

// ── Stage 3: Output (receives processed images) ──
class OutputStage : public rclcpp::Node
{
public:
    explicit OutputStage(const rclcpp::NodeOptions &options)
        : Node("output_stage", options), count_(0)
    {
        sub_ = create_subscription<sensor_msgs::msg::Image>(
            "processed_image", 10,
            [this](sensor_msgs::msg::Image::UniquePtr msg) {
                count_++;

                // Measure end-to-end latency
                auto now_time = now();
                auto msg_time = rclcpp::Time(msg->header.stamp);
                auto latency = (now_time - msg_time).nanoseconds() / 1000;

                if (count_ % 30 == 0) {
                    RCLCPP_INFO(get_logger(),
                        "Frame %zu: %ux%u, e2e latency: %ld μs",
                        count_, msg->width, msg->height, latency);
                }
            });
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
    size_t count_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // Enable intra-process communication
    auto options = rclcpp::NodeOptions()
        .use_intra_process_comms(true);

    auto camera = std::make_shared<CameraStage>(options);
    auto processor = std::make_shared<ProcessorStage>(options);
    auto output = std::make_shared<OutputStage>(options);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(camera);
    executor.add_node(processor);
    executor.add_node(output);

    RCLCPP_INFO(camera->get_logger(),
        "Pipeline started with intra-process zero-copy");

    executor.spin();
    rclcpp::shutdown();
    return 0;
}
```

---

## Performance Comparison

```
Test: 640x480 RGB image, 30 fps

                    │ Separate Processes │ Components (DDS) │ Components (IPC) │
────────────────────┼────────────────────┼──────────────────┼──────────────────┤
Latency per hop     │ ~400 μs            │ ~200 μs          │ ~3 μs            │
Copies per hop      │ 2 (ser + deser)    │ 2                │ 0                │
Memory overhead     │ 3 × 900KB          │ 3 × 900KB        │ 1 × 900KB        │
CPU (3-stage pipe)  │ 15%                │ 10%              │ 3%               │
```

---

## Exercises

### Exercise 1: Build a 3-Stage Pipeline
Create components: Camera → EdgeDetector → Display
- Use `use_intra_process_comms: true`
- Measure latency with and without intra-process
- Verify zero copies using memory profiling

### Exercise 2: Dynamic Loading
1. Start an empty component container
2. Load components dynamically via `ros2 component load`
3. Unload and replace components without stopping the container
4. Useful for: hot-swapping algorithms on a running robot

### Exercise 3: Mixed Communication
Create a pipeline where:
- Camera → Detector uses intra-process (same container)
- Detector → Tracker uses inter-process (separate container)
- Compare latency at each hop

---

## What's Next

The pinnacle of ROS 2 performance — shared memory transport:

👉 **[05 – Zero-Copy Transport](../05-zero-copy-transport/)**
