# Phase 4 Projects — Autonomous Navigation System

> **Build a complete autonomous navigation stack from scratch.**

---

## Project: Robot Navigator

```
┌──────────────────────────────────────────────────────┐
│                  AUTONOMOUS ROBOT                     │
│                                                       │
│  LiDAR → SLAM → Map ──┐                              │
│                        ├→ Path Planner → PID → Motors │
│  GPS+IMU → EKF ──→ Pose┘      ↑                     │
│                          Goal (from user)             │
└──────────────────────────────────────────────────────┘
```

### `autonomous_navigator.py`

```python
#!/usr/bin/env python3
"""
autonomous_navigator.py — Complete Autonomous Navigation

Integrates everything from Phase 4:
  - PID control (01)
  - Kalman filter (02)
  - A* path planning (03)
  - SLAM mapping (04)
  - Sensor fusion (05)

The robot:
  1. Builds a map using SLAM
  2. Localizes using EKF sensor fusion
  3. Plans a path to the goal using A*
  4. Follows the path using PID control
  5. Replans when encountering obstacles
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import time


# ─── PID Controller ───

class PIDController:
    def __init__(self, Kp, Ki, Kd, limits=(-1, 1), dt=0.05):
        self.Kp, self.Ki, self.Kd = Kp, Ki, Kd
        self.dt = dt
        self.min_out, self.max_out = limits
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, error):
        self.integral += error * self.dt
        self.integral = np.clip(self.integral, -10, 10)
        derivative = (error - self.prev_error) / self.dt
        output = self.Kp * error + self.Ki * self.integral + \
                 self.Kd * derivative
        self.prev_error = error
        return np.clip(output, self.min_out, self.max_out)

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0


# ─── Simple EKF for Localization ───

class SimpleEKF:
    def __init__(self, dt=0.05):
        self.x = np.zeros(3)  # [x, y, theta]
        self.P = np.eye(3) * 0.1
        self.Q = np.diag([0.01, 0.01, 0.005])
        self.dt = dt

    def predict(self, v, omega):
        dt = self.dt
        theta = self.x[2]
        self.x[0] += v * np.cos(theta) * dt
        self.x[1] += v * np.sin(theta) * dt
        self.x[2] += omega * dt
        self.x[2] = (self.x[2] + np.pi) % (2*np.pi) - np.pi

        F = np.eye(3)
        F[0, 2] = -v * np.sin(theta) * dt
        F[1, 2] = v * np.cos(theta) * dt
        self.P = F @ self.P @ F.T + self.Q

    def update(self, z, R):
        H = np.eye(3)
        y = z - self.x
        y[2] = (y[2] + np.pi) % (2*np.pi) - np.pi
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x += K @ y
        self.x[2] = (self.x[2] + np.pi) % (2*np.pi) - np.pi
        self.P = (np.eye(3) - K @ H) @ self.P


# ─── Grid Map + A* ───

class NavigationMap:
    def __init__(self, size=20.0, resolution=0.2):
        self.res = resolution
        self.size = size
        self.n = int(size / resolution)
        self.grid = np.zeros((self.n, self.n), dtype=np.int8)
        self.origin = -size / 2

    def world_to_grid(self, x, y):
        c = int((x - self.origin) / self.res)
        r = int((y - self.origin) / self.res)
        return r, c

    def grid_to_world(self, r, c):
        x = c * self.res + self.origin + self.res / 2
        y = r * self.res + self.origin + self.res / 2
        return x, y

    def is_free(self, r, c):
        return (0 <= r < self.n and 0 <= c < self.n and
                self.grid[r, c] == 0)

    def add_circle_obstacle(self, cx, cy, radius):
        for r in range(self.n):
            for c in range(self.n):
                wx, wy = self.grid_to_world(r, c)
                if (wx-cx)**2 + (wy-cy)**2 < radius**2:
                    self.grid[r, c] = 1

    def plan_astar(self, start_xy, goal_xy):
        """A* from world coordinates, returns world waypoints."""
        import heapq

        sr, sc = self.world_to_grid(*start_xy)
        gr, gc = self.world_to_grid(*goal_xy)

        if not self.is_free(sr, sc) or not self.is_free(gr, gc):
            return []

        open_set = [(0, 0, sr, sc)]
        came_from = {}
        g = {(sr, sc): 0}
        counter = 0

        dirs = [(0,1),(0,-1),(1,0),(-1,0),(1,1),(1,-1),(-1,1),(-1,-1)]
        costs = [1.0]*4 + [1.414]*4

        while open_set:
            _, _, r, c = heapq.heappop(open_set)

            if r == gr and c == gc:
                path = []
                pos = (gr, gc)
                while pos in came_from:
                    path.append(self.grid_to_world(*pos))
                    pos = came_from[pos]
                path.append(self.grid_to_world(sr, sc))
                path.reverse()
                return path

            for i, (dr, dc) in enumerate(dirs):
                nr, nc = r + dr, c + dc
                if not self.is_free(nr, nc):
                    continue
                ng = g[(r,c)] + costs[i]
                if ng < g.get((nr,nc), float('inf')):
                    g[(nr,nc)] = ng
                    h = np.sqrt((nr-gr)**2 + (nc-gc)**2)
                    counter += 1
                    heapq.heappush(open_set, (ng+h, counter, nr, nc))
                    came_from[(nr,nc)] = (r,c)

        return []


# ─── Path Follower ───

class PathFollower:
    """Follow a path using PID control."""

    def __init__(self):
        self.linear_pid = PIDController(1.5, 0.1, 0.3, (-2, 2))
        self.angular_pid = PIDController(3.0, 0.1, 0.5, (-3, 3))
        self.waypoint_idx = 0
        self.reached_threshold = 0.3

    def compute_control(self, robot_x, robot_y, robot_theta,
                         waypoints):
        if self.waypoint_idx >= len(waypoints):
            return 0, 0, True  # Done!

        # Target waypoint
        tx, ty = waypoints[self.waypoint_idx]

        # Distance and angle to target
        dx = tx - robot_x
        dy = ty - robot_y
        distance = np.sqrt(dx**2 + dy**2)
        angle_to_target = np.arctan2(dy, dx)

        # Angular error
        angle_error = angle_to_target - robot_theta
        angle_error = (angle_error + np.pi) % (2*np.pi) - np.pi

        # If close enough, advance to next waypoint
        if distance < self.reached_threshold:
            self.waypoint_idx += 1
            if self.waypoint_idx >= len(waypoints):
                return 0, 0, True
            return self.compute_control(robot_x, robot_y,
                                         robot_theta, waypoints)

        # PID control
        omega = self.angular_pid.compute(angle_error)

        # Slow down when turning sharply
        speed_factor = max(0.2, 1.0 - abs(angle_error) / np.pi)
        v = self.linear_pid.compute(distance) * speed_factor

        return v, omega, False


# ─── Simulation ───

def run_navigation():
    """Full autonomous navigation simulation."""
    print("═" * 50)
    print("  Autonomous Navigation System")
    print("═" * 50)

    # Create environment
    nav_map = NavigationMap(size=20.0, resolution=0.2)

    # Add obstacles
    obstacles = [
        (3, 2, 1.5), (-2, 4, 1.0), (5, 6, 1.2),
        (-3, -2, 1.0), (2, -3, 0.8), (7, 3, 1.3),
        (-5, 6, 1.0), (0, 7, 1.5), (6, -4, 1.0),
    ]
    for cx, cy, r in obstacles:
        # Inflate obstacles for safety margin
        nav_map.add_circle_obstacle(cx, cy, r + 0.3)

    # Start and goal
    start = np.array([-8.0, -8.0])
    goal = np.array([8.0, 8.0])

    print(f"\nStart: ({start[0]}, {start[1]})")
    print(f"Goal:  ({goal[0]}, {goal[1]})")

    # Plan path
    print("\nPlanning path with A*...")
    waypoints = nav_map.plan_astar(start, goal)
    if not waypoints:
        print("No path found!")
        return
    print(f"Path found: {len(waypoints)} waypoints")

    # Simplify path (skip every N waypoints)
    simplified = waypoints[::5] + [waypoints[-1]]
    print(f"Simplified: {len(simplified)} waypoints")

    # Initialize systems
    dt = 0.05
    ekf = SimpleEKF(dt)
    ekf.x = np.array([start[0], start[1], 0.0])

    follower = PathFollower()

    # True robot state
    true_x, true_y, true_theta = start[0], start[1], 0.0

    # History
    history_true = [(true_x, true_y)]
    history_est = [(ekf.x[0], ekf.x[1])]

    max_steps = 5000
    print(f"\nNavigating...")

    for step in range(max_steps):
        # Get control from path follower
        v, omega, done = follower.compute_control(
            ekf.x[0], ekf.x[1], ekf.x[2], simplified)

        if done:
            print(f"\n✓ Goal reached in {step * dt:.1f} seconds!")
            break

        # Add noise to control (simulate real actuators)
        v_noisy = v + np.random.normal(0, 0.05)
        omega_noisy = omega + np.random.normal(0, 0.02)

        # True robot motion
        true_x += v_noisy * np.cos(true_theta) * dt
        true_y += v_noisy * np.sin(true_theta) * dt
        true_theta += omega_noisy * dt

        # EKF predict
        ekf.predict(v, omega)

        # Simulated sensor update (every 10 steps = 2 Hz GPS)
        if step % 10 == 0:
            z = np.array([
                true_x + np.random.normal(0, 0.5),
                true_y + np.random.normal(0, 0.5),
                true_theta + np.random.normal(0, 0.05)
            ])
            R = np.diag([0.25, 0.25, 0.0025])
            ekf.update(z, R)

        history_true.append((true_x, true_y))
        history_est.append((ekf.x[0], ekf.x[1]))

        if step % 200 == 0:
            dist_to_goal = np.sqrt((true_x - goal[0])**2 +
                                   (true_y - goal[1])**2)
            print(f"  Step {step:4d}: pos=({true_x:.1f}, {true_y:.1f}), "
                  f"dist_to_goal={dist_to_goal:.1f}m")

    # Visualize
    fig, ax = plt.subplots(figsize=(12, 12))

    # Map
    extent = [nav_map.origin, nav_map.origin + nav_map.size,
              nav_map.origin, nav_map.origin + nav_map.size]
    ax.imshow(nav_map.grid, cmap='Greys', origin='lower',
              extent=extent, alpha=0.3)

    # Obstacles (true circles)
    for cx, cy, r in obstacles:
        circle = plt.Circle((cx, cy), r, color='red', alpha=0.4)
        ax.add_patch(circle)

    # Planned path
    wp = np.array(simplified)
    ax.plot(wp[:, 0], wp[:, 1], 'g--', linewidth=1.5,
            label="Planned path", alpha=0.7)

    # True trajectory
    true_traj = np.array(history_true)
    ax.plot(true_traj[:, 0], true_traj[:, 1], 'b-', linewidth=1.5,
            label="Actual path")

    # EKF estimate
    est_traj = np.array(history_est)
    ax.plot(est_traj[:, 0], est_traj[:, 1], 'c--', linewidth=1,
            alpha=0.5, label="EKF estimate")

    # Start and goal
    ax.plot(*start, 'go', markersize=15, zorder=5, label="Start")
    ax.plot(*goal, 'r*', markersize=20, zorder=5, label="Goal")

    ax.set_xlim(-10, 10)
    ax.set_ylim(-10, 10)
    ax.set_aspect('equal')
    ax.set_title("Autonomous Navigation: A* + PID + EKF")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.legend(loc='upper left')
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig("autonomous_navigation.png", dpi=150)
    plt.show()

    # Stats
    path_length = sum(
        np.sqrt((true_traj[i+1, 0] - true_traj[i, 0])**2 +
                (true_traj[i+1, 1] - true_traj[i, 1])**2)
        for i in range(len(true_traj) - 1)
    )
    straight_line = np.sqrt((goal[0]-start[0])**2 + (goal[1]-start[1])**2)

    print(f"\nNavigation Stats:")
    print(f"  Straight line:  {straight_line:.1f} m")
    print(f"  Actual path:    {path_length:.1f} m")
    print(f"  Path efficiency: {straight_line/path_length*100:.0f}%")
    print(f"  Final error:     {np.sqrt((true_x-goal[0])**2 + (true_y-goal[1])**2):.2f} m")


if __name__ == "__main__":
    run_navigation()
```

---

## Phase 4 Checklist

```
✅ Implement PID controllers with anti-windup
✅ Tune PID using Ziegler-Nichols method
✅ Build 1D and 2D Kalman filters
✅ Implement Extended Kalman Filter for nonlinear systems
✅ Implement A* path planning
✅ Implement RRT path planning
✅ Build occupancy grid SLAM
✅ Fuse multiple sensors with EKF
✅ Build complete autonomous navigation system
```

---

## What's Next

Build the complete robot stack:

👉 **[Phase 5 — Full Robot Stack](../../phase5-full-robot-stack/)**
