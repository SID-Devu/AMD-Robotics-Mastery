# 04 – SLAM Basics

> **Week 3-4 | Estimated time: 12-15 hours**  
> **Goal:** Simultaneously build a map and localize the robot within it.

---

## The Chicken-and-Egg Problem

```
To localize: You need a map
To build a map: You need to know where you are

SLAM solves BOTH at the same time!

SLAM = Simultaneous Localization And Mapping
```

---

## How SLAM Works

```
                     ┌──────────┐
  Odometry ────────→ │          │ ──→ Robot Pose (x, y, θ)
                     │   SLAM   │
  LiDAR/Camera ───→ │          │ ──→ Map
                     └──────────┘

Key steps:
  1. Robot moves → predict new pose (odometry)
  2. Robot scans → observe landmarks
  3. Match observations to map → correct pose
  4. Add new observations to map
  5. Repeat!
```

---

## Grid-based SLAM

### `simple_slam.py`

```python
#!/usr/bin/env python3
"""
simple_slam.py — Occupancy Grid SLAM

This is the simplest form of SLAM:
- 2D occupancy grid map
- LiDAR scanner (simulated)
- Odometry for motion
- Scan matching for correction

This teaches the core concepts before moving to
production SLAM (GMapping, Cartographer, RTAB-Map).
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import time


class OccupancyGrid:
    """
    2D Occupancy Grid Map.

    Each cell stores a log-odds probability of being occupied.
    log-odds > 0 → likely occupied
    log-odds < 0 → likely free
    log-odds = 0 → unknown
    """

    def __init__(self, width: float, height: float, resolution: float):
        """
        Args:
            width: Map width in meters
            height: Map height in meters
            resolution: Cell size in meters
        """
        self.resolution = resolution
        self.width = width
        self.height = height
        self.cols = int(width / resolution)
        self.rows = int(height / resolution)

        # Log-odds grid (0 = unknown)
        self.grid = np.zeros((self.rows, self.cols), dtype=np.float32)

        # Log-odds parameters
        self.l_occ = 0.9    # Update when occupied
        self.l_free = -0.7  # Update when free
        self.l_max = 5.0    # Clamp to prevent over-confidence
        self.l_min = -5.0

        # Origin: bottom-left corner of map
        self.origin_x = -width / 2
        self.origin_y = -height / 2

    def world_to_grid(self, x: float, y: float) -> tuple:
        """Convert world coordinates to grid indices."""
        col = int((x - self.origin_x) / self.resolution)
        row = int((y - self.origin_y) / self.resolution)
        return row, col

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.rows and 0 <= col < self.cols

    def update_ray(self, robot_x: float, robot_y: float,
                    hit_x: float, hit_y: float, hit: bool):
        """
        Update grid along a ray from robot to hit point.

        Uses Bresenham's line algorithm to find cells along ray.
        Free cells along the ray, occupied at the endpoint.
        """
        r0, c0 = self.world_to_grid(robot_x, robot_y)
        r1, c1 = self.world_to_grid(hit_x, hit_y)

        # Bresenham's line: trace ray from robot to endpoint
        cells = self._bresenham(r0, c0, r1, c1)

        # All cells except last are FREE (ray passed through)
        for r, c in cells[:-1]:
            if self.in_bounds(r, c):
                self.grid[r, c] = max(self.l_min,
                                       self.grid[r, c] + self.l_free)

        # Last cell is OCCUPIED (ray hit something)
        if hit and self.in_bounds(r1, c1):
            self.grid[r1, c1] = min(self.l_max,
                                     self.grid[r1, c1] + self.l_occ)

    def _bresenham(self, r0, c0, r1, c1):
        """Bresenham's line algorithm — returns cells along line."""
        cells = []
        dr = abs(r1 - r0)
        dc = abs(c1 - c0)
        sr = 1 if r0 < r1 else -1
        sc = 1 if c0 < c1 else -1
        err = dr - dc

        while True:
            cells.append((r0, c0))
            if r0 == r1 and c0 == c1:
                break
            e2 = 2 * err
            if e2 > -dc:
                err -= dc
                r0 += sr
            if e2 < dr:
                err += dr
                c0 += sc

        return cells

    def get_probability_map(self) -> np.ndarray:
        """Convert log-odds to probability [0, 1]."""
        return 1.0 / (1.0 + np.exp(-self.grid))


class LiDARSimulator:
    """Simulate a 2D LiDAR scanner."""

    def __init__(self, num_beams: int = 360, max_range: float = 10.0,
                 noise: float = 0.05):
        self.num_beams = num_beams
        self.max_range = max_range
        self.noise = noise
        self.angles = np.linspace(0, 2*np.pi, num_beams, endpoint=False)

    def scan(self, robot_x: float, robot_y: float, robot_theta: float,
             walls: list) -> list:
        """
        Simulate LiDAR scan.

        Args:
            robot_x, robot_y, robot_theta: Robot pose
            walls: list of (x1, y1, x2, y2) line segments

        Returns:
            list of (angle, distance, hit) tuples
        """
        readings = []

        for angle in self.angles:
            world_angle = robot_theta + angle
            min_dist = self.max_range
            hit = False

            # Check intersection with each wall
            for x1, y1, x2, y2 in walls:
                dist = self._ray_segment_intersection(
                    robot_x, robot_y, world_angle,
                    x1, y1, x2, y2)
                if dist is not None and dist < min_dist:
                    min_dist = dist
                    hit = True

            # Add noise
            if hit:
                min_dist += np.random.normal(0, self.noise)
                min_dist = max(0.1, min_dist)

            readings.append((angle, min_dist, hit))

        return readings

    def _ray_segment_intersection(self, ox, oy, angle,
                                    x1, y1, x2, y2):
        """Find intersection of ray with line segment."""
        dx = np.cos(angle)
        dy = np.sin(angle)

        sx = x2 - x1
        sy = y2 - y1

        denom = dx * sy - dy * sx
        if abs(denom) < 1e-10:
            return None

        t = ((x1 - ox) * sy - (y1 - oy) * sx) / denom
        u = ((x1 - ox) * dy - (y1 - oy) * dx) / denom

        if t > 0 and 0 <= u <= 1:
            return t
        return None


class SimpleSLAM:
    """
    Simple 2D SLAM system.

    Combines:
    - Odometry (predict)
    - LiDAR scanning (observe)
    - Occupancy grid mapping (build map)
    """

    def __init__(self):
        self.map = OccupancyGrid(
            width=30.0, height=30.0, resolution=0.1)
        self.lidar = LiDARSimulator(
            num_beams=180, max_range=8.0, noise=0.03)

        # Robot state estimate
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # History
        self.trajectory = [(0.0, 0.0)]

    def move(self, v: float, omega: float, dt: float,
             noise_v: float = 0.02, noise_omega: float = 0.01):
        """Move robot with noisy odometry."""
        # Add noise to simulate real odometry
        v_noisy = v + np.random.normal(0, noise_v)
        omega_noisy = omega + np.random.normal(0, noise_omega)

        self.x += v_noisy * np.cos(self.theta) * dt
        self.y += v_noisy * np.sin(self.theta) * dt
        self.theta += omega_noisy * dt
        self.theta = (self.theta + np.pi) % (2*np.pi) - np.pi

        self.trajectory.append((self.x, self.y))

    def scan_and_update(self, walls: list):
        """Take LiDAR scan and update map."""
        readings = self.lidar.scan(self.x, self.y, self.theta, walls)

        for angle, distance, hit in readings:
            world_angle = self.theta + angle
            hit_x = self.x + distance * np.cos(world_angle)
            hit_y = self.y + distance * np.sin(world_angle)

            self.map.update_ray(self.x, self.y, hit_x, hit_y, hit)


def create_environment():
    """Create a room with walls and obstacles."""
    walls = [
        # Room boundary (15m × 15m)
        (-7, -7, 7, -7),    # bottom
        (7, -7, 7, 7),      # right
        (7, 7, -7, 7),      # top
        (-7, 7, -7, -7),    # left

        # Internal walls
        (-3, -7, -3, -2),   # vertical wall
        (3, -3, 3, 4),      # vertical wall
        (-7, 3, -1, 3),     # horizontal wall
        (1, -4, 5, -4),     # horizontal wall

        # Obstacles (small walls)
        (-1, -1, 1, -1),
        (1, -1, 1, 1),
        (-5, 5, -5, 6),
        (4, 5, 6, 5),
    ]
    return walls


def demo_slam():
    """Run SLAM simulation."""
    print("Occupancy Grid SLAM Demo")
    print("========================\n")

    walls = create_environment()
    slam = SimpleSLAM()

    # Robot drives through the environment
    dt = 0.1
    steps_per_scan = 5

    # Trajectory: explore the room
    commands = [
        (1.0, 0.0, 50),    # Forward
        (0.5, 0.5, 30),    # Turn left
        (1.0, 0.0, 60),    # Forward
        (0.5, -0.3, 25),   # Turn right
        (1.0, 0.0, 40),    # Forward
        (0.5, 0.5, 30),    # Turn left
        (1.0, 0.0, 50),    # Forward
        (0.5, -0.5, 30),   # Turn right
        (1.0, 0.0, 40),    # Forward
        (0.5, 0.7, 20),    # Turn left
        (1.0, 0.0, 30),    # Forward
    ]

    total_steps = 0
    for v, omega, n_steps in commands:
        for step in range(n_steps):
            slam.move(v, omega, dt)

            if total_steps % steps_per_scan == 0:
                slam.scan_and_update(walls)

            total_steps += 1

    # Visualize final map
    fig, axes = plt.subplots(1, 2, figsize=(16, 7))

    # Occupancy grid
    ax = axes[0]
    prob_map = slam.map.get_probability_map()
    ax.imshow(prob_map, cmap='gray_r', origin='lower',
              extent=[slam.map.origin_x, slam.map.origin_x + slam.map.width,
                      slam.map.origin_y, slam.map.origin_y + slam.map.height])

    # Draw trajectory
    traj = np.array(slam.trajectory)
    ax.plot(traj[:, 0], traj[:, 1], 'b-', linewidth=1, alpha=0.7)
    ax.plot(traj[0, 0], traj[0, 1], 'go', markersize=10, label="Start")
    ax.plot(traj[-1, 0], traj[-1, 1], 'r*', markersize=15, label="End")
    ax.set_title("SLAM Map (Occupancy Grid)")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.legend()

    # Ground truth
    ax = axes[1]
    ax.set_xlim(-8, 8)
    ax.set_ylim(-8, 8)
    for x1, y1, x2, y2 in walls:
        ax.plot([x1, x2], [y1, y2], 'k-', linewidth=2)
    ax.plot(traj[:, 0], traj[:, 1], 'b-', linewidth=1, alpha=0.7)
    ax.set_title("Ground Truth")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_aspect('equal')

    plt.tight_layout()
    plt.savefig("slam_result.png", dpi=150)
    plt.show()

    print(f"Map size: {slam.map.cols}×{slam.map.rows} cells")
    print(f"Resolution: {slam.map.resolution} m/cell")
    print(f"Total steps: {total_steps}")
    print(f"Trajectory length: {len(slam.trajectory)} points")


if __name__ == "__main__":
    demo_slam()
```

---

## Production SLAM Systems

```
┌──────────────────────────────────────────────────────────────┐
│ Algorithm     │ Sensor  │ 2D/3D │ Loop Closure │ ROS 2 Pkg  │
├──────────────┼─────────┼───────┼──────────────┼────────────┤
│ GMapping     │ LiDAR   │ 2D    │ Yes          │ slam_gmapping│
│ Cartographer │ LiDAR   │ 2D/3D │ Yes          │ cartographer │
│ RTAB-Map     │ Camera  │ 3D    │ Yes          │ rtabmap_ros │
│ ORB-SLAM3    │ Camera  │ 3D    │ Yes          │ orb_slam3   │
│ KISS-ICP     │ LiDAR   │ 3D    │ No           │ kiss_icp    │
└──────────────┴─────────┴───────┴──────────────┴────────────┘
```

---

## Exercises

### Exercise 1: Loop Closure
The robot returns to a previously visited area.
Detect when this happens and correct the map.

### Exercise 2: Use ROS 2 SLAM
Install `slam_toolbox` in ROS 2 and run SLAM with a
simulated TurtleBot in Gazebo.

### Exercise 3: 3D Occupancy
Extend the grid to 3D (voxel grid).
Use elevation data or 3D LiDAR.

---

## What's Next

Combine multiple sensors:

👉 **[05 – Sensor Fusion](../05-sensor-fusion/)**
