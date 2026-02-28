# 02 – Navigation with Nav2

> **Week 2 | Estimated time: 12-15 hours**  
> **Goal:** Set up and customize the ROS 2 Navigation2 stack.

---

## Nav2 Architecture

```
                  ┌─────────────────────────────┐
                  │       Behavior Tree          │
                  │   (bt_navigator)             │
                  └──────┬──────────┬────────────┘
                         │          │
            ┌────────────▼──┐  ┌───▼────────────┐
            │   Planner     │  │   Controller    │
            │  (NavFn/      │  │  (DWB/          │
            │   Smac/       │  │   TEB/          │
            │   ThetaStar)  │  │   MPPI)         │
            └───────┬───────┘  └───────┬─────────┘
                    │                  │
            ┌───────▼──────────────────▼─────────┐
            │          Costmap 2D                 │
            │  ┌──────────┐  ┌──────────────┐    │
            │  │ Global   │  │ Local        │    │
            │  │ Costmap  │  │ Costmap      │    │
            │  └──────────┘  └──────────────┘    │
            └──────────┬────────────┬────────────┘
                       │            │
            ┌──────────▼──┐  ┌─────▼────────────┐
            │    Map       │  │   Sensors        │
            │  (SLAM/      │  │  (LiDAR/Camera/  │
            │   static)    │  │   Depth)         │
            └──────────────┘  └──────────────────┘
```

---

## Costmaps — How Robots See Obstacles

```
A costmap is a 2D grid where each cell has a "cost":

  0   = Free space
  1-252 = Increasing danger (proximity to obstacles)
  253 = Inscribed (robot WILL collide)
  254 = Lethal (obstacle detected)
  255 = Unknown

    0  0  0  0  0  0  0
    0  0  0  0  0  0  0
    0  0 100 253 254 253 100    ← Obstacle at (4,2)
    0  0  0 100 253 100  0     ← Inflation radius
    0  0  0  0 100  0  0
```

### `costmap_params.yaml`

```yaml
# Global Costmap — Full environment map
global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 1.0        # Hz — how often to update
      publish_frequency: 1.0       # Hz — how often to publish
      global_frame: map
      robot_base_frame: base_link
      use_sim_time: true
      robot_radius: 0.22           # meters — footprint circle
      resolution: 0.05             # meters/cell (5cm grid)
      track_unknown_space: true
      
      # What this costmap can see
      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
      
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_subscribe_transient_local: true   # Wait for map
        
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: true
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: true
          marking: true
          data_type: "LaserScan"
          raytrace_max_range: 3.0
          raytrace_min_range: 0.0
          obstacle_max_range: 2.5
          obstacle_min_range: 0.0
          
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0     # How fast cost decreases
        inflation_radius: 0.55       # meters — safety bubble

# Local Costmap — Rolling window around robot
local_costmap:
  local_costmap:
    ros__parameters:
      update_frequency: 5.0         # Faster than global!
      publish_frequency: 2.0
      global_frame: odom
      robot_base_frame: base_link
      use_sim_time: true
      rolling_window: true
      width: 3                      # 3m x 3m window
      height: 3
      resolution: 0.05
      robot_radius: 0.22
      plugins: ["voxel_layer", "inflation_layer"]
      
      voxel_layer:
        plugin: "nav2_costmap_2d::VoxelLayer"
        enabled: true
        publish_voxel_map: true
        origin_z: 0.0
        z_resolution: 0.05
        z_voxels: 16
        max_obstacle_height: 2.0
        mark_threshold: 0
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: true
          marking: true
          
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.55
```

---

## Path Planners

### Planner Comparison

```
┌────────────┬──────────┬───────────┬──────────────┐
│  Planner   │  Speed   │  Quality  │  Best For    │
├────────────┼──────────┼───────────┼──────────────┤
│  NavFn     │  Fast    │  Good     │  Simple maps │
│  SmacHybrid│  Medium  │  Excellent│  Ackermann   │
│  Smac2D    │  Fast    │  Good     │  Diff drive  │
│  ThetaStar │  Fast    │  Smooth   │  Any-angle   │
└────────────┴──────────┴───────────┴──────────────┘
```

### `planner_params.yaml`

```yaml
planner_server:
  ros__parameters:
    expected_planner_frequency: 20.0
    use_sim_time: true
    planner_plugins: ["GridBased"]

    GridBased:
      plugin: "nav2_smac_planner/SmacPlannerHybrid"
      tolerance: 0.25               # Goal tolerance (meters)
      downsample_costmap: false
      downsampling_factor: 1
      allow_unknown: true
      max_iterations: 1000000
      max_on_approach_iterations: 1000
      max_planning_time: 5.0
      motion_model_for_search: "DUBIN"  # or "REEDS_SHEPP"
      angle_quantization_bins: 72       # 360/72 = 5° resolution
      analytic_expansion_ratio: 3.5
      minimum_turning_radius: 0.40      # meters
      reverse_penalty: 2.0
      change_penalty: 0.0
      non_free_space_weight: 1.22
      cost_penalty: 2.0
      retrospective_penalty: 0.015
      lookup_table_size: 20.0
```

---

## Controllers — Following the Path

### `controller_params.yaml`

```yaml
controller_server:
  ros__parameters:
    use_sim_time: true
    controller_frequency: 20.0
    min_x_velocity_threshold: 0.001
    min_y_velocity_threshold: 0.5
    min_theta_velocity_threshold: 0.001
    progress_checker_plugin: "progress_checker"
    goal_checker_plugins: ["general_goal_checker"]
    controller_plugins: ["FollowPath"]

    # Check if robot is making progress
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.5    # Must move 0.5m...
      movement_time_allowance: 10.0    # ...within 10 seconds

    # Check if robot reached goal
    general_goal_checker:
      stateful: true
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.25
      yaw_goal_tolerance: 0.25

    # DWB Controller (Dynamic Window)
    FollowPath:
      plugin: "dwb_core::DWBLocalPlanner"
      debug_trajectory_details: true
      min_vel_x: 0.0
      min_vel_y: 0.0
      max_vel_x: 0.26        # m/s — TurtleBot3 max
      max_vel_y: 0.0         # Diff drive can't move sideways
      max_vel_theta: 1.0     # rad/s
      min_speed_xy: 0.0
      max_speed_xy: 0.26
      min_speed_theta: 0.0
      acc_lim_x: 2.5         # m/s²
      acc_lim_y: 0.0
      acc_lim_theta: 3.2     # rad/s²
      decel_lim_x: -2.5
      decel_lim_y: 0.0
      decel_lim_theta: -3.2
      vx_samples: 20         # Velocity samples to evaluate
      vy_samples: 5
      vtheta_samples: 20
      sim_time: 1.7          # seconds to simulate forward
      linear_granularity: 0.05
      angular_granularity: 0.025
      transform_tolerance: 0.2
      xy_goal_tolerance: 0.25
      critics: ["RotateToGoal", "Oscillation", "BaseObstacle",
                "GoalAlign", "PathAlign", "PathDist", "GoalDist"]
      BaseObstacle.scale: 0.02
      PathAlign.scale: 32.0
      GoalAlign.scale: 24.0
      PathDist.scale: 32.0
      GoalDist.scale: 24.0
      RotateToGoal.scale: 32.0
```

---

## Behavior Trees — Decision Making

```
Behavior Tree = How the robot decides what to do

  Root
   └─ PipelineSequence
       ├─ RateController(1Hz)
       │   └─ ComputePathToPose
       ├─ FollowPath
       └─ RecoveryFallback
           ├─ GoalUpdated → replan
           ├─ ClearCostmap
           ├─ Spin
           └─ Wait
```

### `custom_bt.xml`

```xml
<!--
  Custom Behavior Tree for our robot
  Navigate with obstacle recovery
-->
<root main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <RecoveryNode number_of_retries="6" name="NavigateRecovery">
      <PipelineSequence name="NavigateWithReplanning">
        
        <!-- Re-plan every 1 second -->
        <RateController hz="1.0">
          <ComputePathToPose goal="{goal}" 
                             path="{path}" 
                             planner_id="GridBased"/>
        </RateController>
        
        <!-- Follow the computed path -->
        <FollowPath path="{path}" 
                    controller_id="FollowPath"/>
                    
      </PipelineSequence>
      
      <!-- Recovery behaviors when stuck -->
      <SequenceStar name="RecoveryActions">
        <ClearEntireCostmap name="ClearGlobalCostmap"
                           service_name="/global_costmap/clear_entirely_global_costmap"/>
        <ClearEntireCostmap name="ClearLocalCostmap"
                           service_name="/local_costmap/clear_entirely_local_costmap"/>
        <Spin spin_dist="1.57"/>  <!-- Turn 90° -->
        <Wait wait_duration="5"/>
        <BackUp backup_dist="0.30" backup_speed="0.05"/>
      </SequenceStar>
      
    </RecoveryNode>
  </BehaviorTree>
</root>
```

---

## Waypoint Navigation

### `waypoint_navigator.py`

```python
#!/usr/bin/env python3
"""
waypoint_navigator.py — Navigate through a sequence of waypoints

Uses Nav2 SimpleCommander API for easy navigation.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import (
    BasicNavigator, TaskResult)
import math


def create_pose(navigator, x, y, yaw):
    """Create a PoseStamped from x, y, yaw."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    rclpy.init()
    navigator = BasicNavigator()

    # ---- Set initial pose ----
    initial_pose = create_pose(navigator, 0.0, 0.0, 0.0)
    navigator.setInitialPose(initial_pose)

    # Wait for Nav2 to fully activate
    navigator.waitUntilNav2Active()

    # ---- Define patrol waypoints ----
    waypoints = [
        create_pose(navigator, 1.5, 0.0, 0.0),     # Forward
        create_pose(navigator, 1.5, 1.5, 1.57),     # Turn left
        create_pose(navigator, 0.0, 1.5, 3.14),     # Back
        create_pose(navigator, 0.0, 0.0, -1.57),    # Return
    ]

    # ---- Navigate through waypoints ----
    print(f"Starting patrol with {len(waypoints)} waypoints...")
    navigator.followWaypoints(waypoints)

    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback:
            current = feedback.current_waypoint
            print(f"  Heading to waypoint {current + 1}/"
                  f"{len(waypoints)}")

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print("Patrol complete!")
    elif result == TaskResult.CANCELED:
        print("Patrol canceled.")
    elif result == TaskResult.FAILED:
        print("Patrol failed!")

    navigator.lifecycleShutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

---

## Complete Launch File

### `navigation.launch.py`

```python
#!/usr/bin/env python3
"""Launch Nav2 stack with custom parameters."""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    nav2_dir = get_package_share_directory('nav2_bringup')
    params_file = os.path.join(
        get_package_share_directory('my_robot_nav'),
        'config', 'nav2_params.yaml')
    map_file = os.path.join(
        get_package_share_directory('my_robot_nav'),
        'maps', 'my_map.yaml')
    bt_xml = os.path.join(
        get_package_share_directory('my_robot_nav'),
        'behavior_trees', 'custom_bt.xml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_dir, 'launch',
                             'bringup_launch.py')),
            launch_arguments={
                'map': map_file,
                'params_file': params_file,
                'default_bt_xml_filename': bt_xml,
                'use_sim_time':
                    LaunchConfiguration('use_sim_time'),
            }.items()
        ),
    ])
```

---

## Exercises

### Exercise 1: Costmap Tuning
Run Nav2 in simulation and tune the inflation radius
so the robot navigates through a narrow doorway (0.8m wide).

### Exercise 2: Custom Recovery
Create a custom recovery behavior that:
1. Backs up 0.3m
2. Turns 180°
3. Tries a new path
4. If still stuck, calls for help (publishes status)

### Exercise 3: Multi-Floor Navigation
Implement a waypoint navigator that:
- Uses an elevator to switch floors
- Loads different maps per floor
- Maintains a queue of cross-floor goals

---

## What's Next

Add GPU-accelerated perception:

👉 **[03 – Perception](../03-perception/)**
