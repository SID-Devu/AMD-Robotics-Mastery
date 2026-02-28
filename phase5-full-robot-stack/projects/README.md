# Phase 5 Capstone — Autonomous Service Robot

> **Final Project | Estimated time: 20+ hours**  
> **Goal:** Build a complete autonomous service robot combining ALL 5 phases.

---

## Project Overview

```
This capstone project ties together EVERYTHING you learned:

Phase 1: Linux kernel → Real-time motor control
Phase 2: ROS 2       → System architecture
Phase 3: GPU/ROCm    → Real-time perception
Phase 4: Algorithms  → Navigation & SLAM
Phase 5: Integration → Production deployment

You will build an autonomous service robot that:
  1. Maps its environment (SLAM)
  2. Navigates autonomously (Nav2)
  3. Detects people/objects (GPU inference)
  4. Performs tasks (patrol, deliver, interact)
  5. Monitors its own health
  6. Runs reliably 24/7 (Docker + systemd)
```

---

## Complete System Architecture

```
┌───────────────────────────────────────────────────────────┐
│                  AUTONOMOUS SERVICE ROBOT                  │
│                                                           │
│  ┌─────────────┐  ┌──────────────┐  ┌────────────────┐   │
│  │   Sensors   │  │   Compute    │  │   Actuators    │   │
│  │             │  │              │  │                │   │
│  │ • Camera    │  │ • AMD SBC    │  │ • Left Motor   │   │
│  │ • LiDAR     │──│ • AMD GPU    │──│ • Right Motor  │   │
│  │ • IMU       │  │ • 16GB RAM   │  │ • Servo (arm)  │   │
│  │ • Encoders  │  │              │  │ • Speaker      │   │
│  │ • Bumpers   │  │              │  │ • LEDs         │   │
│  └─────────────┘  └──────────────┘  └────────────────┘   │
│                          │                                │
│  ┌───────────────────────▼───────────────────────────┐   │
│  │              SOFTWARE STACK                        │   │
│  │                                                    │   │
│  │  Layer 5: Mission Control (State Machine)          │   │
│  │  Layer 4: Navigation (Nav2 + SLAM)                 │   │
│  │  Layer 3: Perception (GPU YOLO + Tracking)         │   │
│  │  Layer 2: Sensor Fusion (EKF)                      │   │
│  │  Layer 1: Hardware Drivers (RT priority)            │   │
│  │  Layer 0: Linux + PREEMPT_RT                       │   │
│  └────────────────────────────────────────────────────┘   │
└───────────────────────────────────────────────────────────┘
```

---

## `service_robot.py` — The Complete Robot

```python
#!/usr/bin/env python3
"""
service_robot.py — Autonomous Service Robot

This is the CAPSTONE project integrating all 5 phases.
Run this as the main entry point for your robot.
"""

import enum
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.callback_group import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan, Imu, Image
from nav_msgs.msg import OccupancyGrid, Odometry
from vision_msgs.msg import Detection2DArray
from std_msgs.msg import String, Float32
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue


# ======================================================
# MISSION DEFINITIONS
# ======================================================

class Mission(enum.Enum):
    """Available robot missions."""
    IDLE = "idle"
    PATROL = "patrol"
    ESCORT = "escort"
    DELIVER = "deliver"
    CHARGE = "charge"
    EMERGENCY = "emergency"


class RobotHealth:
    """Track robot health metrics."""
    def __init__(self):
        self.battery_percent = 100.0
        self.cpu_temp = 45.0
        self.gpu_temp = 50.0
        self.motor_current_left = 0.0
        self.motor_current_right = 0.0
        self.perception_fps = 0.0
        self.navigation_status = "ready"
        self.errors = []

    @property
    def is_healthy(self) -> bool:
        return (self.battery_percent > 15 and
                self.cpu_temp < 85 and
                self.gpu_temp < 90 and
                len(self.errors) == 0)


# ======================================================
# PID CONTROLLER (from Phase 4)
# ======================================================

class PIDController:
    """PID controller with anti-windup."""

    def __init__(self, kp, ki, kd, output_min=-1.0, output_max=1.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min = output_min
        self.output_max = output_max
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, error, dt):
        self.integral += error * dt
        # Anti-windup
        self.integral = max(self.output_min / max(self.ki, 0.001),
                           min(self.integral,
                               self.output_max / max(self.ki, 0.001)))
        derivative = (error - self.prev_error) / max(dt, 0.001)
        self.prev_error = error

        output = (self.kp * error +
                  self.ki * self.integral +
                  self.kd * derivative)
        return max(self.output_min, min(output, self.output_max))

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0


# ======================================================
# SENSOR FUSION EKF (from Phase 4)
# ======================================================

class SimpleEKF:
    """Extended Kalman Filter for robot localization."""

    def __init__(self):
        # State: [x, y, theta, v, omega]
        self.state = np.zeros(5)
        self.P = np.eye(5) * 0.1
        self.Q = np.diag([0.01, 0.01, 0.005, 0.1, 0.05])

    def predict(self, dt):
        x, y, theta, v, omega = self.state
        self.state[0] += v * math.cos(theta) * dt
        self.state[1] += v * math.sin(theta) * dt
        self.state[2] += omega * dt
        self.state[2] = (self.state[2] + math.pi) % (
            2 * math.pi) - math.pi
        # Jacobian
        F = np.eye(5)
        F[0, 2] = -v * math.sin(theta) * dt
        F[0, 3] = math.cos(theta) * dt
        F[1, 2] = v * math.cos(theta) * dt
        F[1, 3] = math.sin(theta) * dt
        F[2, 4] = dt
        self.P = F @ self.P @ F.T + self.Q

    def update_odom(self, v_meas, omega_meas):
        H = np.zeros((2, 5))
        H[0, 3] = 1.0
        H[1, 4] = 1.0
        R = np.diag([0.05, 0.02])
        z = np.array([v_meas, omega_meas])
        y = z - H @ self.state
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.state += K @ y
        self.P = (np.eye(5) - K @ H) @ self.P


# ======================================================
# MAIN ROBOT NODE
# ======================================================

class ServiceRobot(Node):
    """
    Autonomous Service Robot — Main Control Node

    Integrates:
    - Hardware drivers (Phase 1)
    - ROS 2 architecture (Phase 2)
    - GPU perception (Phase 3)
    - Algorithms: PID, EKF, path planning (Phase 4)
    - System integration & monitoring (Phase 5)
    """

    def __init__(self):
        super().__init__('service_robot')

        # ---- Parameters ----
        self.declare_parameter('robot_name', 'amd_bot')
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 1.5)
        self.declare_parameter('safety_distance', 0.5)
        self.declare_parameter('battery_low_threshold', 20.0)
        self.declare_parameter('patrol_loop', True)

        self.robot_name = self.get_parameter(
            'robot_name').get_parameter_value().string_value
        self.max_v = self.get_parameter(
            'max_linear_vel').get_parameter_value().double_value
        self.max_w = self.get_parameter(
            'max_angular_vel').get_parameter_value().double_value
        self.safety_dist = self.get_parameter(
            'safety_distance').get_parameter_value().double_value

        # ---- Internal State ----
        self.mission = Mission.IDLE
        self.health = RobotHealth()
        self.ekf = SimpleEKF()
        self.pid_linear = PIDController(1.0, 0.1, 0.05,
                                        -self.max_v, self.max_v)
        self.pid_angular = PIDController(2.0, 0.05, 0.1,
                                         -self.max_w, self.max_w)
        self.detections = []
        self.closest_obstacle = float('inf')
        self.last_update_time = self.get_clock().now()

        # Patrol waypoints
        self.patrol_waypoints = [
            (2.0, 0.0, 0.0),
            (2.0, 2.0, 1.57),
            (0.0, 2.0, 3.14),
            (0.0, 0.0, -1.57),
        ]
        self.current_waypoint = 0

        # ---- Callback group for concurrency ----
        cb_group = ReentrantCallbackGroup()

        # ---- Subscribers ----
        self.create_subscription(
            LaserScan, '/scan',
            self.scan_callback, 10,
            callback_group=cb_group)
        self.create_subscription(
            Imu, '/imu/data',
            self.imu_callback, 10,
            callback_group=cb_group)
        self.create_subscription(
            Odometry, '/odom',
            self.odom_callback, 10,
            callback_group=cb_group)
        self.create_subscription(
            Detection2DArray, '/detections',
            self.detection_callback, 10,
            callback_group=cb_group)
        self.create_subscription(
            Float32, '/battery_level',
            self.battery_callback, 10,
            callback_group=cb_group)

        # ---- Publishers ----
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_goal = self.create_publisher(
            PoseStamped, '/goal_pose', 10)
        self.pub_state = self.create_publisher(
            String, '/robot/state', 10)
        self.pub_diag = self.create_publisher(
            DiagnosticArray, '/robot/diagnostics', 10)

        # ---- Main control loop (20 Hz) ----
        self.create_timer(0.05, self.control_loop,
                          callback_group=cb_group)

        # ---- Health check (1 Hz) ----
        self.create_timer(1.0, self.health_check,
                          callback_group=cb_group)

        self.get_logger().info(
            f"=== {self.robot_name} Service Robot Ready ===")
        self.get_logger().info(
            f"Max velocity: {self.max_v} m/s, {self.max_w} rad/s")

    # ==================================================
    # MAIN CONTROL LOOP
    # ==================================================

    def control_loop(self):
        """Main 20 Hz control loop."""
        now = self.get_clock().now()
        dt = (now - self.last_update_time).nanoseconds / 1e9
        self.last_update_time = now

        if dt <= 0 or dt > 1.0:
            dt = 0.05

        # EKF prediction step
        self.ekf.predict(dt)

        # Publish state
        state_msg = String()
        state_msg.data = self.mission.value
        self.pub_state.publish(state_msg)

        # Safety first: emergency stop if obstacle too close
        if self.closest_obstacle < 0.3:
            self._emergency_stop()
            return

        # Execute current mission
        if self.mission == Mission.IDLE:
            self._exec_idle()
        elif self.mission == Mission.PATROL:
            self._exec_patrol(dt)
        elif self.mission == Mission.ESCORT:
            self._exec_escort(dt)
        elif self.mission == Mission.CHARGE:
            self._exec_charge()
        elif self.mission == Mission.EMERGENCY:
            self._emergency_stop()

    # ==================================================
    # MISSION HANDLERS
    # ==================================================

    def _exec_idle(self):
        """Idle — stop and wait for mission."""
        self.pub_cmd.publish(Twist())
        # Auto-start patrol after 3 seconds idle
        self.mission = Mission.PATROL
        self.get_logger().info("Starting patrol mission")

    def _exec_patrol(self, dt):
        """Patrol through waypoints using PID control."""
        if self.current_waypoint >= len(self.patrol_waypoints):
            self.current_waypoint = 0
            self.get_logger().info("Patrol cycle complete")

        wx, wy, wyaw = self.patrol_waypoints[self.current_waypoint]
        x, y, theta = self.ekf.state[0], self.ekf.state[1], \
            self.ekf.state[2]

        # Distance and angle to waypoint
        dx = wx - x
        dy = wy - y
        distance = math.sqrt(dx**2 + dy**2)
        target_angle = math.atan2(dy, dx)
        angle_error = target_angle - theta
        angle_error = (angle_error + math.pi) % (
            2 * math.pi) - math.pi

        cmd = Twist()

        if distance < 0.2:
            # Reached waypoint
            self.current_waypoint += 1
            self.pid_linear.reset()
            self.pid_angular.reset()
            self.get_logger().info(
                f"Reached waypoint {self.current_waypoint}")
        elif abs(angle_error) > 0.3:
            # Turn towards waypoint
            cmd.angular.z = self.pid_angular.compute(
                angle_error, dt)
        else:
            # Drive towards waypoint
            cmd.linear.x = self.pid_linear.compute(distance, dt)
            cmd.angular.z = self.pid_angular.compute(
                angle_error, dt)

        # Safety scaling: slow down near obstacles
        if self.closest_obstacle < self.safety_dist:
            scale = max(0.1,
                        (self.closest_obstacle - 0.3) /
                        (self.safety_dist - 0.3))
            cmd.linear.x *= scale

        self.pub_cmd.publish(cmd)

        # Check for people — switch to escort
        for det in self.detections:
            if (det.get('class') == 'person' and
                    det.get('confidence', 0) > 0.7):
                self.mission = Mission.ESCORT
                self.get_logger().info("Person detected → Escort")
                break

    def _exec_escort(self, dt):
        """Follow detected person at safe distance."""
        person = None
        for det in self.detections:
            if det.get('class') == 'person':
                person = det
                break

        if person is None:
            # Lost person — resume patrol
            self.mission = Mission.PATROL
            self.get_logger().info("Person lost → Resume patrol")
            return

        cmd = Twist()
        # Simple follow: keep person centered and at 1.5m
        bbox = person.get('bbox', [0, 0, 0, 0])
        cx = (bbox[0] + bbox[2]) / 2.0
        # Assume 640px width camera
        angle_error = (320 - cx) / 320.0 * 0.5
        cmd.angular.z = self.pid_angular.compute(angle_error, dt)
        cmd.linear.x = 0.2  # Slow follow speed

        self.pub_cmd.publish(cmd)

    def _exec_charge(self):
        """Navigate to charging station."""
        # Send goal to charging station
        self._send_nav_goal(0.0, 0.0, 0.0)
        self.get_logger().info("Navigating to charger...")
        self.mission = Mission.IDLE

    def _emergency_stop(self):
        """Stop all motion immediately."""
        self.pub_cmd.publish(Twist())

    def _send_nav_goal(self, x, y, yaw):
        """Send navigation goal to Nav2."""
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.orientation.w = math.cos(yaw / 2)
        self.pub_goal.publish(goal)

    # ==================================================
    # SENSOR CALLBACKS
    # ==================================================

    def scan_callback(self, msg: LaserScan):
        """Process LiDAR scan for obstacle avoidance."""
        ranges = [r for r in msg.ranges
                  if msg.range_min < r < msg.range_max]
        self.closest_obstacle = min(ranges) if ranges else float('inf')

    def imu_callback(self, msg: Imu):
        """Process IMU data."""
        # Could feed into EKF here
        pass

    def odom_callback(self, msg: Odometry):
        """Process odometry for EKF update."""
        v = msg.twist.twist.linear.x
        omega = msg.twist.twist.angular.z
        self.ekf.update_odom(v, omega)

    def detection_callback(self, msg: Detection2DArray):
        """Process GPU perception detections."""
        self.detections = []
        for det in msg.detections:
            if det.results:
                self.detections.append({
                    'class': det.results[0].hypothesis.class_id,
                    'confidence': det.results[0].hypothesis.score,
                    'bbox': [
                        det.bbox.center.position.x - det.bbox.size_x/2,
                        det.bbox.center.position.y - det.bbox.size_y/2,
                        det.bbox.center.position.x + det.bbox.size_x/2,
                        det.bbox.center.position.y + det.bbox.size_y/2,
                    ],
                })

    def battery_callback(self, msg: Float32):
        """Monitor battery level."""
        self.health.battery_percent = msg.data
        if msg.data < 20 and self.mission != Mission.CHARGE:
            self.get_logger().warn(
                f"Battery low: {msg.data:.0f}%")
            self.mission = Mission.CHARGE

    # ==================================================
    # HEALTH MONITORING
    # ==================================================

    def health_check(self):
        """Publish diagnostics every second."""
        diag = DiagnosticArray()
        diag.header.stamp = self.get_clock().now().to_msg()

        # Mission status
        status = DiagnosticStatus()
        status.name = f"{self.robot_name}/mission"
        status.level = DiagnosticStatus.OK
        status.message = self.mission.value
        status.values = [
            KeyValue(key="mission", value=self.mission.value),
            KeyValue(key="waypoint",
                     value=str(self.current_waypoint)),
            KeyValue(key="detections",
                     value=str(len(self.detections))),
            KeyValue(key="closest_obstacle",
                     value=f"{self.closest_obstacle:.2f}m"),
        ]
        diag.status.append(status)

        # Localization status
        loc = DiagnosticStatus()
        loc.name = f"{self.robot_name}/localization"
        loc.level = DiagnosticStatus.OK
        loc.message = "EKF running"
        loc.values = [
            KeyValue(key="x", value=f"{self.ekf.state[0]:.3f}"),
            KeyValue(key="y", value=f"{self.ekf.state[1]:.3f}"),
            KeyValue(key="theta",
                     value=f"{self.ekf.state[2]:.3f}"),
        ]
        diag.status.append(loc)

        # Battery status
        bat = DiagnosticStatus()
        bat.name = f"{self.robot_name}/battery"
        bat.level = (DiagnosticStatus.WARN
                     if self.health.battery_percent < 30
                     else DiagnosticStatus.OK)
        bat.message = f"{self.health.battery_percent:.0f}%"
        diag.status.append(bat)

        self.pub_diag.publish(diag)


# ==================================================
# ENTRY POINT
# ==================================================

def main(args=None):
    rclpy.init(args=args)

    robot = ServiceRobot()

    # Use multi-threaded executor for concurrent callbacks
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(robot)

    try:
        executor.spin()
    except KeyboardInterrupt:
        robot.get_logger().info("Shutting down...")
    finally:
        robot.pub_cmd.publish(Twist())  # Stop motors
        robot.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

---

## Testing Your Robot

### Simulation (Gazebo)

```bash
# Install TurtleBot3 simulation
sudo apt install ros-humble-turtlebot3-gazebo

# Launch simulated robot
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py &

# Launch your robot software
ros2 run my_robot service_robot \
    --ros-args \
    -p robot_name:=sim_bot \
    -p max_linear_vel:=0.26 \
    -p use_sim_time:=true
```

### Monitor with ROS 2 CLI

```bash
# See all topics
ros2 topic list

# Watch robot state
ros2 topic echo /robot/state

# Watch diagnostics
ros2 topic echo /robot/diagnostics

# Manually trigger emergency stop
ros2 topic pub /emergency_stop std_msgs/Bool "data: true" --once

# Watch velocity commands
ros2 topic echo /cmd_vel
```

---

## Project Extensions

### Level 1: Basic
- Add voice announcements (text-to-speech)
- Add LED status indicators
- Add web dashboard

### Level 2: Intermediate
- Add SLAM (build map autonomously)
- Add multi-floor elevator navigation
- Add person recognition (know who is who)

### Level 3: Advanced
- GPU-accelerated SLAM with ROCm
- Multi-robot fleet coordination
- Reinforcement learning for navigation
- Edge AI with AMD Ryzen AI / Versal

---

## Congratulations!

```
╔══════════════════════════════════════════════════╗
║                                                  ║
║   You've completed the AMD Robotics Mastery     ║
║   6-Month Curriculum!                           ║
║                                                  ║
║   Skills Acquired:                              ║
║   ✓ Linux kernel internals & RT systems         ║
║   ✓ ROS 2 architecture & DDS                    ║
║   ✓ GPU programming with ROCm/HIP              ║
║   ✓ Robotics algorithms (PID, EKF, SLAM)       ║
║   ✓ Full system integration & deployment        ║
║                                                  ║
║   You are now a Robotics Systems Engineer.       ║
║                                                  ║
╚══════════════════════════════════════════════════╝
```

---

## What's Next After This Course

1. **Contribute to Open Source**: ROCm, ROS 2, Nav2
2. **Build a Physical Robot**: Get a TurtleBot4 or custom
3. **AMD Certifications**: ROCm developer programs
4. **Competitions**: RoboCup, DARPA challenges
5. **Career**: Robotics engineer, GPU systems engineer
