# 03 – Executors & Callbacks

> **Week 3 | Estimated time: 12-15 hours**  
> **Goal:** Understand how ROS 2 dispatches callbacks. Build a real-time-safe executor.

---

## How ROS 2 Processes Your Code

When you call `rclcpp::spin(node)`, here's what actually happens:

```
┌─────────────── Executor Loop ────────────────────┐
│                                                    │
│  while (running) {                                 │
│      1. Wait for work (topic, timer, service)      │
│      2. Check all callback groups                  │
│      3. Take the next ready callback               │
│      4. Execute it                                 │
│      5. Repeat                                     │
│  }                                                 │
│                                                    │
└────────────────────────────────────────────────────┘
```

**Key insight:** Callbacks are NOT interrupt-driven. They are polled by the executor.

---

## Executor Types

### SingleThreadedExecutor (Default)

```
Thread 0:  ──[Timer]──[Sub A]──[Timer]──[Sub B]──[Service]──[Timer]──→
                                                                time →

- One callback at a time
- Simple, predictable
- If one callback takes 50ms, nothing else runs for 50ms
- Good for: simple nodes, prototyping
```

### MultiThreadedExecutor

```
Thread 0:  ──[Timer]──[Timer]──[Timer]──[Timer]──→
Thread 1:  ──[Sub A]──[Sub A]──[Sub A]──[Sub A]──→
Thread 2:  ──[Sub B]──[Sub B]──────────[Sub B]───→
Thread 3:  ──[Service]────────[Service]───────────→

- Multiple callbacks run in parallel
- Must handle thread safety yourself
- Good for: high throughput nodes (perception pipeline)
```

---

## Callback Groups

Callback groups control which callbacks can run simultaneously in a `MultiThreadedExecutor`.

```cpp
// MutuallyExclusive: callbacks in this group NEVER run in parallel
auto exclusive_group = create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);

// Reentrant: callbacks in this group CAN run in parallel
auto reentrant_group = create_callback_group(
    rclcpp::CallbackGroupType::Reentrant);
```

### When to Use What

```
┌───────────────────┬──────────────────────────────────┐
│ MutuallyExclusive │ Shared state (e.g., robot pose)  │
│                   │ Hardware access (e.g., serial)   │
│                   │ State machine transitions        │
├───────────────────┼──────────────────────────────────┤
│ Reentrant         │ Independent sensor processing    │
│                   │ Parallel image/lidar callbacks   │
│                   │ Stateless transformations        │
└───────────────────┴──────────────────────────────────┘
```

---

## `executor_demo.cpp`

```cpp
/*
 * executor_demo.cpp — Multi-threaded executor with callback groups
 *
 * This demonstrates the critical concept of threading in ROS 2.
 * Wrong callback groups = race conditions = hard-to-debug crashes.
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <mutex>
#include <chrono>
#include <thread>

using namespace std::chrono_literals;

class RobotPerception : public rclcpp::Node
{
public:
    RobotPerception()
        : Node("robot_perception"),
          running_(true),
          x_(0.0), y_(0.0), theta_(0.0)
    {
        // ── Callback Group 1: Sensor inputs (reentrant) ──
        // IMU and camera callbacks can run in parallel because
        // they process independent data
        sensor_group_ = create_callback_group(
            rclcpp::CallbackGroupType::Reentrant);

        auto sensor_opts = rclcpp::SubscriptionOptions();
        sensor_opts.callback_group = sensor_group_;

        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "imu", 10,
            std::bind(&RobotPerception::imu_callback, this,
                      std::placeholders::_1),
            sensor_opts);

        image_sub_ = create_subscription<sensor_msgs::msg::Image>(
            "camera/image_raw", rclcpp::SensorDataQoS(),
            std::bind(&RobotPerception::image_callback, this,
                      std::placeholders::_1),
            sensor_opts);

        // ── Callback Group 2: State updates (exclusive) ──
        // Timer and service modify shared state, so they must
        // NOT run at the same time
        state_group_ = create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);

        auto timer_opts = rclcpp::SubscriptionOptions();

        control_timer_ = create_wall_timer(
            50ms,
            std::bind(&RobotPerception::control_loop, this),
            state_group_);

        // ── Command publisher ──
        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
            "cmd_vel", 10);

        // ── Enable/disable service ──
        enable_srv_ = create_service<std_srvs::srv::SetBool>(
            "enable_control",
            std::bind(&RobotPerception::enable_callback, this,
                      std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            state_group_);

        RCLCPP_INFO(get_logger(),
                     "Robot perception node started with "
                     "2 callback groups");
    }

private:
    // ── Sensor callbacks (reentrant group) ──

    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        // Can run in parallel with image_callback
        // Uses its own local variables, no shared state issues

        double accel_z = msg->linear_acceleration.z;
        double gyro_z = msg->angular_velocity.z;

        // Update pose estimate (simple dead reckoning)
        std::lock_guard<std::mutex> lock(pose_mutex_);
        theta_ += gyro_z * 0.01;  // dt = 10ms

        RCLCPP_DEBUG(get_logger(),
                      "[IMU] accel_z=%.2f gyro_z=%.4f theta=%.4f",
                      accel_z, gyro_z, theta_);
    }

    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        // Simulate heavy processing (100ms)
        auto start = std::chrono::steady_clock::now();

        // In real code: run object detection, lane detection, etc.
        size_t pixel_sum = 0;
        for (size_t i = 0; i < msg->data.size(); i += 100) {
            pixel_sum += msg->data[i];
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            elapsed).count();

        RCLCPP_DEBUG(get_logger(),
                      "[Camera] Processed %ux%u in %ldms (checksum=%zu)",
                      msg->width, msg->height, ms, pixel_sum);
    }

    // ── State callbacks (exclusive group) ──

    void control_loop()
    {
        if (!running_) return;

        // Safe to read pose without mutex here because
        // this is in MutuallyExclusive group with enable_callback
        // — but we still need mutex for IMU updates
        double current_theta;
        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            current_theta = theta_;
        }

        // Simple go-forward-and-turn controller
        auto cmd = geometry_msgs::msg::Twist();
        cmd.linear.x = 0.5;  // 0.5 m/s forward
        cmd.angular.z = -0.1 * current_theta;  // P-controller on heading

        cmd_pub_->publish(cmd);
    }

    void enable_callback(
        const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
        std::shared_ptr<std_srvs::srv::SetBool::Response> res)
    {
        // Safe: in same exclusive group as control_loop
        running_ = req->data;
        res->success = true;
        res->message = running_ ? "Control enabled" : "Control disabled";

        if (!running_) {
            // Send stop command
            auto stop = geometry_msgs::msg::Twist();
            cmd_pub_->publish(stop);
        }

        RCLCPP_INFO(get_logger(), "Control %s",
                     running_ ? "ENABLED" : "DISABLED");
    }

    // Callback groups
    rclcpp::CallbackGroup::SharedPtr sensor_group_;
    rclcpp::CallbackGroup::SharedPtr state_group_;

    // Subscriptions
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;

    // Publishers
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;

    // Timer
    rclcpp::TimerBase::SharedPtr control_timer_;

    // Service
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;

    // Shared state (protected by mutex)
    std::mutex pose_mutex_;
    bool running_;
    double x_, y_, theta_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<RobotPerception>();

    // Use MultiThreadedExecutor with 4 threads
    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);

    RCLCPP_INFO(node->get_logger(),
                 "Starting MultiThreadedExecutor with 4 threads");

    executor.spin();
    rclcpp::shutdown();
    return 0;
}
```

---

## Custom Executor: Real-Time Priority

The default executors don't set thread priorities. For robotics, we want
the control loop to run at high priority.

### `rt_executor.cpp`

```cpp
/*
 * rt_executor.cpp — Custom executor with real-time thread scheduling
 *
 * Why: Default ROS 2 executors treat all callbacks equally.
 * In robotics, control loops (50Hz) must have priority over
 * logging (1Hz) or visualization (10Hz).
 *
 * This executor assigns RT priorities to different callback groups.
 */

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <pthread.h>
#include <sched.h>

using namespace std::chrono_literals;

class RTExecutorNode : public rclcpp::Node
{
public:
    RTExecutorNode() : Node("rt_executor_node")
    {
        // High-priority control group
        control_group_ = create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);

        // Low-priority logging group
        logging_group_ = create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);

        // 1kHz control loop (high priority)
        control_timer_ = create_wall_timer(
            1ms,
            [this]() {
                auto now = std::chrono::steady_clock::now();
                if (last_control_.time_since_epoch().count() > 0) {
                    auto dt = std::chrono::duration_cast<
                        std::chrono::microseconds>(
                            now - last_control_).count();
                    if (dt > 1500) {  // >1.5ms = jitter warning
                        RCLCPP_WARN(get_logger(),
                                     "Control jitter: %ld μs", dt);
                    }
                }
                last_control_ = now;

                auto msg = std_msgs::msg::Float64();
                msg.data = 42.0;
                control_pub_->publish(msg);
            },
            control_group_);

        // 1Hz logging (low priority)
        log_timer_ = create_wall_timer(
            1s,
            [this]() {
                RCLCPP_INFO(get_logger(), "Status: running");
                // Simulate slow operation
                std::this_thread::sleep_for(10ms);
            },
            logging_group_);

        control_pub_ = create_publisher<std_msgs::msg::Float64>(
            "control_output", 10);
    }

    rclcpp::CallbackGroup::SharedPtr control_group_;
    rclcpp::CallbackGroup::SharedPtr logging_group_;

private:
    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::TimerBase::SharedPtr log_timer_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr control_pub_;
    std::chrono::steady_clock::time_point last_control_;
};


// Set thread priority after executor starts
void set_thread_priority(int priority)
{
#ifdef __linux__
    struct sched_param param;
    param.sched_priority = priority;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) != 0) {
        perror("Failed to set RT priority (need sudo or capabilities)");
    }
#else
    (void)priority;
#endif
}


int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<RTExecutorNode>();

    // Strategy: Two single-threaded executors in separate threads
    // Thread 1 (high priority): control callbacks
    // Thread 2 (low priority): logging callbacks

    rclcpp::executors::SingleThreadedExecutor control_executor;
    rclcpp::executors::SingleThreadedExecutor logging_executor;

    control_executor.add_callback_group(
        node->control_group_, node->get_node_base_interface());
    logging_executor.add_callback_group(
        node->logging_group_, node->get_node_base_interface());

    // High-priority control thread
    auto control_thread = std::thread([&]() {
        set_thread_priority(80);
        control_executor.spin();
    });

    // Low-priority logging thread
    auto logging_thread = std::thread([&]() {
        set_thread_priority(20);
        logging_executor.spin();
    });

    RCLCPP_INFO(node->get_logger(),
                 "RT executor running: control@80, logging@20");

    control_thread.join();
    logging_thread.join();

    rclcpp::shutdown();
    return 0;
}
```

---

## Executor Internals: The Wait Set

```
Deep inside the executor:

┌─── rcl_wait_set ───────────────────────────────┐
│                                                  │
│  Subscriptions:  [sub1, sub2, null, sub3]       │
│  Timers:         [timer1, null, timer2]         │
│  Services:       [srv1]                         │
│  Clients:        []                             │
│  Guard conditions: [gc1]                        │
│                                                  │
│  rcl_wait(&wait_set, timeout)                   │
│     → blocks until something is ready           │
│     → returns which entries are ready            │
│                                                  │
│  Underneath: epoll() / kqueue() / poll()        │
│     → OS-level I/O multiplexing                 │
│                                                  │
└──────────────────────────────────────────────────┘
```

---

## Exercises

### Exercise 1: Callback Timing Benchmark
Create a node with a 1kHz timer. Measure:
- Average callback period
- Maximum jitter
- Compare SingleThreadedExecutor vs MultiThreadedExecutor
- Add a slow callback (50ms sleep) and see the impact

### Exercise 2: Race Condition Demonstration
1. Create two subscription callbacks that read/write the same variable
2. Put them in a Reentrant group (unsafe!)
3. Observe corrupted data
4. Fix with MutuallyExclusive group or mutex
5. Understand the tradeoff (safety vs parallelism)

### Exercise 3: Priority Inversion Demo
1. Create 3 callback groups with different priorities
2. Make the low-priority callback hold a mutex for 100ms
3. Make the high-priority callback try to acquire the same mutex
4. Observe: high-priority callback is blocked by low-priority one
5. Solution: use lock-free data structures (from Phase 1!)

### Exercise 4: Multi-Robot Executor
Build a system that manages 3 simulated robots:
- Each robot has its own namespace
- Each robot has sensor + control callbacks
- Use a single MultiThreadedExecutor
- Compare with 3 separate processes

---

## What's Next

Understanding component architecture for composing nodes efficiently:

👉 **[04 – Component Architecture](../04-component-architecture/)**
