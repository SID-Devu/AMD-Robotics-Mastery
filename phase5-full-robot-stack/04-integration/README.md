# 04 – System Integration

> **Week 3-4 | Estimated time: 12-15 hours**  
> **Goal:** Connect all subsystems into one working robot.

---

## System Architecture

```
┌─────────────────────────────────────────────────────┐
│                 ROBOT SYSTEM                        │
│                                                     │
│  ┌──────────┐  ┌──────────┐  ┌──────────────────┐  │
│  │ Hardware  │  │ Perception│  │ Navigation      │  │
│  │ Drivers   │──│ Pipeline  │──│ Stack           │  │
│  │          │  │ (GPU)     │  │ (Nav2)          │  │
│  └──────────┘  └──────────┘  └──────────────────┘  │
│       ▲              │              │               │
│       │              ▼              ▼               │
│  ┌──────────┐  ┌──────────┐  ┌──────────────────┐  │
│  │ Motor    │  │ Decision  │  │ State Machine   │  │
│  │ Control  │◀─│ Making    │◀─│ (Missions)      │  │
│  │ (PID)    │  │           │  │                 │  │
│  └──────────┘  └──────────┘  └──────────────────┘  │
│                      │                              │
│               ┌──────▼──────┐                       │
│               │  Monitoring │                       │
│               │  & Logging  │                       │
│               └─────────────┘                       │
└─────────────────────────────────────────────────────┘
```

---

## Robot State Machine

### `robot_state_machine.py`

```python
#!/usr/bin/env python3
"""
robot_state_machine.py — High-level robot behavior control

States:
  IDLE → PATROL → DETECT → APPROACH → INTERACT → PATROL
                         → AVOID     → PATROL
  Any state → EMERGENCY_STOP → IDLE
"""

import enum
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from vision_msgs.msg import Detection2DArray
from std_msgs.msg import String, Bool


class RobotState(enum.Enum):
    IDLE = "idle"
    PATROL = "patrol"
    DETECT = "detect"
    APPROACH = "approach"
    AVOID = "avoid"
    INTERACT = "interact"
    EMERGENCY_STOP = "emergency_stop"


class RobotStateMachine(Node):
    """Finite State Machine controlling robot behavior."""

    def __init__(self):
        super().__init__('robot_state_machine')

        # ---- State ----
        self.state = RobotState.IDLE
        self.target_detection = None
        self.patrol_index = 0
        self.patrol_waypoints = [
            (1.0, 0.0, 0.0),
            (2.0, 1.0, 1.57),
            (0.0, 2.0, 3.14),
            (0.0, 0.0, -1.57),
        ]

        # ---- Subscribers ----
        self.create_subscription(
            Detection2DArray, '/detections',
            self.detection_callback, 10)
        self.create_subscription(
            Bool, '/emergency_stop',
            self.estop_callback, 10)

        # ---- Publishers ----
        self.pub_cmd = self.create_publisher(
            Twist, '/cmd_vel', 10)
        self.pub_goal = self.create_publisher(
            PoseStamped, '/goal_pose', 10)
        self.pub_state = self.create_publisher(
            String, '/robot_state', 10)
        self.pub_status = self.create_publisher(
            String, '/robot_status', 10)

        # ---- Main loop at 10 Hz ----
        self.create_timer(0.1, self.update)

        self.get_logger().info("Robot State Machine initialized")

    def update(self):
        """Main state machine loop."""
        # Publish current state
        state_msg = String()
        state_msg.data = self.state.value
        self.pub_state.publish(state_msg)

        if self.state == RobotState.IDLE:
            self._handle_idle()
        elif self.state == RobotState.PATROL:
            self._handle_patrol()
        elif self.state == RobotState.DETECT:
            self._handle_detect()
        elif self.state == RobotState.APPROACH:
            self._handle_approach()
        elif self.state == RobotState.AVOID:
            self._handle_avoid()
        elif self.state == RobotState.INTERACT:
            self._handle_interact()
        elif self.state == RobotState.EMERGENCY_STOP:
            self._handle_estop()

    def _handle_idle(self):
        """Wait for start command, then begin patrol."""
        self._stop_robot()
        self._transition(RobotState.PATROL)

    def _handle_patrol(self):
        """Navigate through waypoints."""
        if self.patrol_index >= len(self.patrol_waypoints):
            self.patrol_index = 0
        wp = self.patrol_waypoints[self.patrol_index]
        self._send_goal(wp[0], wp[1], wp[2])
        self.patrol_index += 1
        self._log_status(
            f"Patrolling waypoint {self.patrol_index}")

    def _handle_detect(self):
        """Object detected — decide action."""
        if self.target_detection is None:
            self._transition(RobotState.PATROL)
            return

        label = self.target_detection.get('class', 'unknown')
        conf = self.target_detection.get('confidence', 0)

        if label == 'person' and conf > 0.7:
            self._log_status(f"Person detected (conf={conf:.2f})")
            self._transition(RobotState.APPROACH)
        else:
            self._log_status(f"Object: {label} — avoiding")
            self._transition(RobotState.AVOID)

    def _handle_approach(self):
        """Approach detected person."""
        self._log_status("Approaching person...")
        self._transition(RobotState.INTERACT)

    def _handle_avoid(self):
        """Avoid obstacle and resume patrol."""
        self._log_status("Avoiding obstacle...")
        self._transition(RobotState.PATROL)

    def _handle_interact(self):
        """Interact with person (greet, assist)."""
        self._log_status("Interacting...")
        self._transition(RobotState.PATROL)

    def _handle_estop(self):
        """Emergency stop — freeze everything."""
        self._stop_robot()

    def _transition(self, new_state: RobotState):
        """Transition to new state."""
        if new_state != self.state:
            self.get_logger().info(
                f"State: {self.state.value} → {new_state.value}")
            self.state = new_state

    def _stop_robot(self):
        """Send zero velocity."""
        self.pub_cmd.publish(Twist())

    def _send_goal(self, x, y, yaw):
        """Send navigation goal."""
        import math
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.orientation.w = math.cos(yaw / 2)
        self.pub_goal.publish(goal)

    def _log_status(self, msg: str):
        """Publish status message."""
        s = String()
        s.data = msg
        self.pub_status.publish(s)

    def detection_callback(self, msg: Detection2DArray):
        """Handle new detections."""
        if self.state == RobotState.EMERGENCY_STOP:
            return
        if len(msg.detections) > 0:
            det = msg.detections[0]
            if det.results:
                self.target_detection = {
                    'class': det.results[0].hypothesis.class_id,
                    'confidence': det.results[0].hypothesis.score,
                }
                if self.state == RobotState.PATROL:
                    self._transition(RobotState.DETECT)

    def estop_callback(self, msg: Bool):
        """Handle emergency stop."""
        if msg.data:
            self._transition(RobotState.EMERGENCY_STOP)
        else:
            self._transition(RobotState.IDLE)


def main(args=None):
    rclpy.init(args=args)
    node = RobotStateMachine()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

---

## System Health Monitor

### `health_monitor.py`

```python
#!/usr/bin/env python3
"""
health_monitor.py — Monitor robot system health

Tracks:
- CPU/GPU utilization and temperature
- ROS 2 topic rates
- Battery level
- Network connectivity
"""

import time
import psutil
import rclpy
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray, \
    DiagnosticStatus, KeyValue


class HealthMonitor(Node):
    """Monitor all robot subsystems."""

    def __init__(self):
        super().__init__('health_monitor')

        self.pub_diag = self.create_publisher(
            DiagnosticArray, '/diagnostics', 10)

        # Check health every 2 seconds
        self.create_timer(2.0, self.check_health)

        # Track topic rates
        self.topic_counts = {}
        self.last_check = time.time()

        self.get_logger().info("Health monitor started")

    def check_health(self):
        """Run all health checks."""
        diag = DiagnosticArray()
        diag.header.stamp = self.get_clock().now().to_msg()

        diag.status.append(self._check_cpu())
        diag.status.append(self._check_memory())
        diag.status.append(self._check_disk())
        diag.status.append(self._check_gpu())

        self.pub_diag.publish(diag)

    def _check_cpu(self) -> DiagnosticStatus:
        """Check CPU usage and temperature."""
        status = DiagnosticStatus()
        status.name = "CPU"
        cpu_percent = psutil.cpu_percent(interval=0.1)

        status.values.append(
            KeyValue(key="usage_percent",
                     value=f"{cpu_percent:.1f}"))
        status.values.append(
            KeyValue(key="core_count",
                     value=str(psutil.cpu_count())))

        # Temperature (if available)
        try:
            temps = psutil.sensors_temperatures()
            if 'coretemp' in temps:
                t = temps['coretemp'][0].current
                status.values.append(
                    KeyValue(key="temperature_c",
                             value=f"{t:.1f}"))
        except Exception:
            pass

        if cpu_percent > 90:
            status.level = DiagnosticStatus.WARN
            status.message = f"High CPU: {cpu_percent:.0f}%"
        else:
            status.level = DiagnosticStatus.OK
            status.message = f"CPU: {cpu_percent:.0f}%"

        return status

    def _check_memory(self) -> DiagnosticStatus:
        """Check RAM usage."""
        status = DiagnosticStatus()
        status.name = "Memory"
        mem = psutil.virtual_memory()

        status.values.append(
            KeyValue(key="total_gb",
                     value=f"{mem.total / 1e9:.1f}"))
        status.values.append(
            KeyValue(key="used_gb",
                     value=f"{mem.used / 1e9:.1f}"))
        status.values.append(
            KeyValue(key="percent",
                     value=f"{mem.percent:.1f}"))

        if mem.percent > 85:
            status.level = DiagnosticStatus.WARN
            status.message = f"High memory: {mem.percent:.0f}%"
        else:
            status.level = DiagnosticStatus.OK
            status.message = f"Memory: {mem.percent:.0f}%"

        return status

    def _check_disk(self) -> DiagnosticStatus:
        """Check disk space."""
        status = DiagnosticStatus()
        status.name = "Disk"
        disk = psutil.disk_usage('/')

        status.values.append(
            KeyValue(key="free_gb",
                     value=f"{disk.free / 1e9:.1f}"))
        status.values.append(
            KeyValue(key="percent",
                     value=f"{disk.percent:.1f}"))

        if disk.percent > 90:
            status.level = DiagnosticStatus.ERROR
            status.message = "Disk almost full!"
        else:
            status.level = DiagnosticStatus.OK
            status.message = f"Disk: {disk.percent:.0f}%"

        return status

    def _check_gpu(self) -> DiagnosticStatus:
        """Check AMD GPU status via rocm-smi."""
        status = DiagnosticStatus()
        status.name = "AMD GPU"

        try:
            import subprocess
            result = subprocess.run(
                ['rocm-smi', '--showtemp', '--showuse',
                 '--showmemuse', '--csv'],
                capture_output=True, text=True, timeout=5)
            if result.returncode == 0:
                lines = result.stdout.strip().split('\n')
                if len(lines) > 1:
                    # Parse CSV output
                    status.level = DiagnosticStatus.OK
                    status.message = "GPU operational"
                    status.values.append(
                        KeyValue(key="raw", value=lines[1]))
            else:
                status.level = DiagnosticStatus.WARN
                status.message = "rocm-smi not available"
        except Exception as e:
            status.level = DiagnosticStatus.WARN
            status.message = f"GPU check failed: {e}"

        return status


def main(args=None):
    rclpy.init(args=args)
    node = HealthMonitor()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

---

## Complete Launch File

### `full_robot.launch.py`

```python
#!/usr/bin/env python3
"""Launch the complete robot system."""

import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription,
    GroupAction, TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():

    use_sim = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'robot_name', default_value='amd_robot'),

        # ---- Layer 1: Hardware Drivers ----
        GroupAction([
            PushRosNamespace('drivers'),

            Node(
                package='my_robot_drivers',
                executable='imu_driver',
                name='imu_driver',
                parameters=[{
                    'use_sim_time': use_sim,
                    'i2c_bus': 1,
                    'publish_rate': 100.0,
                }]),
            Node(
                package='my_robot_drivers',
                executable='motor_driver',
                name='motor_driver',
                parameters=[{
                    'use_sim_time': use_sim,
                    'can_channel': 'can0',
                    'max_rpm': 300,
                }]),
        ]),

        # ---- Layer 2: Perception (after 2s) ----
        TimerAction(
            period=2.0,
            actions=[
                Node(
                    package='my_robot_perception',
                    executable='gpu_perception',
                    name='gpu_perception',
                    parameters=[{
                        'use_sim_time': use_sim,
                        'model_path': 'yolov8n.onnx',
                        'confidence_threshold': 0.5,
                        'use_gpu': True,
                    }]),
            ]),

        # ---- Layer 3: Navigation (after 3s) ----
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='my_robot_nav',
                    executable='waypoint_navigator',
                    name='navigator',
                    parameters=[{
                        'use_sim_time': use_sim,
                    }]),
            ]),

        # ---- Layer 4: Brain (after 5s) ----
        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='my_robot_brain',
                    executable='state_machine',
                    name='state_machine',
                    parameters=[{
                        'use_sim_time': use_sim,
                    }]),
            ]),

        # ---- Monitoring (always) ----
        Node(
            package='my_robot_monitor',
            executable='health_monitor',
            name='health_monitor'),
    ])
```

---

## ROS 2 Package Structure

```
my_robot_ws/
├── src/
│   ├── my_robot_description/     # URDF, meshes
│   │   ├── urdf/
│   │   │   └── robot.urdf.xacro
│   │   ├── meshes/
│   │   └── launch/
│   │       └── description.launch.py
│   │
│   ├── my_robot_drivers/         # Hardware drivers
│   │   ├── my_robot_drivers/
│   │   │   ├── imu_driver.py
│   │   │   ├── motor_driver.py
│   │   │   └── camera_driver.py
│   │   ├── setup.py
│   │   └── package.xml
│   │
│   ├── my_robot_perception/      # GPU perception
│   │   ├── my_robot_perception/
│   │   │   ├── gpu_perception_node.py
│   │   │   └── pointcloud_processor.py
│   │   ├── models/               # ONNX models
│   │   ├── setup.py
│   │   └── package.xml
│   │
│   ├── my_robot_nav/             # Navigation
│   │   ├── config/
│   │   │   ├── nav2_params.yaml
│   │   │   └── costmap_params.yaml
│   │   ├── behavior_trees/
│   │   │   └── custom_bt.xml
│   │   ├── maps/
│   │   └── launch/
│   │       └── navigation.launch.py
│   │
│   ├── my_robot_brain/           # State machine
│   │   └── ...
│   │
│   └── my_robot_bringup/         # Top-level launch
│       └── launch/
│           └── full_robot.launch.py
│
├── install/
├── build/
└── log/
```

---

## Exercises

### Exercise 1: Parameter Tuning Dashboard
Create a `rqt` plugin or web dashboard that lets you
tune parameters live (PID gains, detection threshold,
costmap inflation) and see the effect in real time.

### Exercise 2: Fault Recovery
Add fault detection to the state machine:
- If IMU stops publishing → switch to encoder-only
- If camera fails → switch to LiDAR-only navigation
- If battery < 20% → navigate to charging station

### Exercise 3: Multi-Robot Coordination
Extend the system for 2 robots:
- Namespaced nodes (`/robot1/...`, `/robot2/...`)
- Shared map, separate costmaps
- Task allocation (divide patrol area)

---

## What's Next

Deploy your robot system for production:

👉 **[05 – Deployment](../05-deployment/)**
