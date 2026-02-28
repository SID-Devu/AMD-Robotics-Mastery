# 03 – Path Planning

> **Week 3 | Estimated time: 12-15 hours**  
> **Goal:** Find optimal paths from start to goal while avoiding obstacles.

---

## Path Planning Overview

```
Start (S) ──→ ??? ──→ Goal (G)

Map with obstacles:
  ┌──────────────────────────────┐
  │ S . . . . . ████ . . . . .  │
  │ . . . . . . ████ . . . . .  │
  │ . . ██ . . . . . . ██ . .  │
  │ . . ██ . . . . . . ██ . .  │
  │ . . . . . ████ . . . . . G │
  └──────────────────────────────┘

Algorithms:
  A*   — Grid-based, optimal, guaranteed
  RRT  — Random sampling, fast in high dimensions
  RRT* — RRT + optimization = asymptotically optimal
```

---

## Algorithm 1: A* Search

```
A* = "Best of both worlds"

Dijkstra: Explores all directions equally (slow)
Greedy:   Goes straight to goal (not optimal)
A*:       Guided exploration using f(n) = g(n) + h(n)

  g(n) = cost from start to n (actual)
  h(n) = estimated cost from n to goal (heuristic)
  f(n) = total estimated cost through n

  Uses a priority queue sorted by f(n)
  Always expands the most promising node first
```

### `astar.py`

```python
#!/usr/bin/env python3
"""
astar.py — A* Path Planning Algorithm

A* is the most widely used pathfinding algorithm.
It finds the shortest path in a grid while avoiding obstacles.
Used in: Nav2 (ROS 2), video games, logistics, robotics.
"""

import heapq
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.colors import ListedColormap
import time


class GridMap:
    """2D occupancy grid map."""

    FREE = 0
    OBSTACLE = 1

    def __init__(self, width: int, height: int):
        self.width = width
        self.height = height
        self.grid = np.zeros((height, width), dtype=np.int8)

    def add_obstacle(self, x: int, y: int, w: int, h: int):
        """Add rectangular obstacle."""
        self.grid[y:y+h, x:x+w] = self.OBSTACLE

    def is_free(self, x: int, y: int) -> bool:
        if 0 <= x < self.width and 0 <= y < self.height:
            return self.grid[y, x] == self.FREE
        return False

    def add_random_obstacles(self, n: int, max_size: int = 5):
        """Add random obstacles."""
        for _ in range(n):
            w = np.random.randint(1, max_size)
            h = np.random.randint(1, max_size)
            x = np.random.randint(0, self.width - w)
            y = np.random.randint(0, self.height - h)
            self.add_obstacle(x, y, w, h)


class AStarPlanner:
    """
    A* path planning on a 2D grid.

    Supports 4-connected and 8-connected grids.
    Uses Manhattan or Euclidean heuristic.
    """

    def __init__(self, grid_map: GridMap, connectivity: int = 8):
        self.map = grid_map
        self.connectivity = connectivity

        # Movement directions
        if connectivity == 4:
            self.directions = [(0,1), (0,-1), (1,0), (-1,0)]
            self.costs = [1.0] * 4
        else:  # 8-connected
            self.directions = [
                (0,1), (0,-1), (1,0), (-1,0),
                (1,1), (1,-1), (-1,1), (-1,-1)
            ]
            self.costs = [1.0]*4 + [1.414]*4  # diagonal = √2

    def heuristic(self, a: tuple, b: tuple) -> float:
        """Euclidean distance heuristic."""
        return np.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)

    def plan(self, start: tuple, goal: tuple) -> dict:
        """
        Find shortest path from start to goal.

        Args:
            start: (x, y) start position
            goal: (x, y) goal position

        Returns:
            dict with 'path', 'cost', 'explored_nodes', 'time_ms'
        """
        t0 = time.perf_counter()

        # Priority queue: (f_cost, counter, (x, y))
        open_set = []
        counter = 0
        heapq.heappush(open_set, (0, counter, start))

        came_from = {}
        g_score = {start: 0}
        f_score = {start: self.heuristic(start, goal)}
        explored = set()

        while open_set:
            _, _, current = heapq.heappop(open_set)

            if current == goal:
                # Reconstruct path
                path = [current]
                while current in came_from:
                    current = came_from[current]
                    path.append(current)
                path.reverse()

                return {
                    'path': path,
                    'cost': g_score[goal],
                    'explored_nodes': len(explored),
                    'time_ms': (time.perf_counter() - t0) * 1000,
                    'explored_set': explored,
                }

            if current in explored:
                continue
            explored.add(current)

            # Expand neighbors
            for i, (dx, dy) in enumerate(self.directions):
                neighbor = (current[0] + dx, current[1] + dy)

                if not self.map.is_free(neighbor[0], neighbor[1]):
                    continue

                tentative_g = g_score[current] + self.costs[i]

                if tentative_g < g_score.get(neighbor, float('inf')):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = tentative_g + \
                        self.heuristic(neighbor, goal)

                    counter += 1
                    heapq.heappush(open_set,
                        (f_score[neighbor], counter, neighbor))

        return {
            'path': [],
            'cost': float('inf'),
            'explored_nodes': len(explored),
            'time_ms': (time.perf_counter() - t0) * 1000,
            'explored_set': explored,
        }


def visualize_path(grid_map, result, start, goal, title="A* Path"):
    """Visualize the grid, explored nodes, and path."""
    fig, ax = plt.subplots(figsize=(10, 10))

    # Draw grid
    display = np.zeros((grid_map.height, grid_map.width, 3))
    display[grid_map.grid == 1] = [0.2, 0.2, 0.2]  # obstacles = dark
    display[grid_map.grid == 0] = [0.95, 0.95, 0.95]  # free = light

    # Draw explored nodes
    for (x, y) in result.get('explored_set', []):
        display[y, x] = [0.8, 0.9, 1.0]  # light blue

    # Draw path
    path = result.get('path', [])
    for (x, y) in path:
        display[y, x] = [0.0, 0.5, 1.0]  # blue

    # Start and goal
    display[start[1], start[0]] = [0.0, 1.0, 0.0]  # green
    display[goal[1], goal[0]] = [1.0, 0.0, 0.0]    # red

    ax.imshow(display, origin='lower')
    ax.set_title(f"{title}\nCost: {result['cost']:.1f} | "
                 f"Explored: {result['explored_nodes']} | "
                 f"Time: {result['time_ms']:.1f}ms")
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    plt.tight_layout()
    plt.savefig("astar_path.png", dpi=150)
    plt.show()


def demo_astar():
    """Run A* on a sample map."""
    # Create map
    grid = GridMap(80, 80)

    # Add obstacles (walls, rooms, narrow passages)
    grid.add_obstacle(20, 10, 3, 30)  # vertical wall
    grid.add_obstacle(40, 20, 3, 40)  # another wall
    grid.add_obstacle(55, 0, 3, 50)   # right wall
    grid.add_obstacle(10, 50, 35, 3)  # horizontal wall
    grid.add_obstacle(30, 30, 10, 3)  # short wall

    # Add some random clutter
    np.random.seed(42)
    grid.add_random_obstacles(20, max_size=3)

    start = (5, 5)
    goal = (70, 70)

    # Plan
    planner = AStarPlanner(grid, connectivity=8)

    print("Running A*...")
    result = planner.plan(start, goal)

    if result['path']:
        print(f"Path found!")
        print(f"  Length: {len(result['path'])} cells")
        print(f"  Cost:   {result['cost']:.1f}")
        print(f"  Explored: {result['explored_nodes']} nodes")
        print(f"  Time:   {result['time_ms']:.1f} ms")
    else:
        print("No path found!")

    visualize_path(grid, result, start, goal)


if __name__ == "__main__":
    demo_astar()
```

---

## Algorithm 2: RRT (Rapidly-exploring Random Trees)

```
RRT Strategy:
  1. Pick random point in space
  2. Find nearest node in tree
  3. Extend toward random point
  4. If no collision → add to tree
  5. Repeat until goal reached

       *   random point
      /
     /  extend
    /
   * ← nearest node
   |
   * ← tree
   |
   S (start)

RRT is FAST in high dimensions (robot arms with 6+ joints)
A* is BETTER in 2D grids (guaranteed optimal)
```

### `rrt.py`

```python
#!/usr/bin/env python3
"""
rrt.py — Rapidly-exploring Random Tree path planning

RRT is better than A* when:
- The space is continuous (not a grid)
- The robot has many degrees of freedom
- You need a quick feasible path (not necessarily optimal)
"""

import numpy as np
import matplotlib.pyplot as plt
import time


class RRTPlanner:
    """RRT planner for 2D continuous space."""

    def __init__(self, x_range: tuple, y_range: tuple,
                 obstacles: list, step_size: float = 1.0,
                 max_iter: int = 5000, goal_bias: float = 0.1):
        """
        Args:
            x_range: (x_min, x_max)
            y_range: (y_min, y_max)
            obstacles: list of (cx, cy, radius) circles
            step_size: max extension distance per step
            max_iter: maximum iterations
            goal_bias: probability of sampling goal (0-1)
        """
        self.x_range = x_range
        self.y_range = y_range
        self.obstacles = obstacles
        self.step_size = step_size
        self.max_iter = max_iter
        self.goal_bias = goal_bias
        self.goal_tolerance = step_size * 1.5

    def is_collision_free(self, p1: np.ndarray, p2: np.ndarray) -> bool:
        """Check if line segment p1→p2 is collision-free."""
        direction = p2 - p1
        distance = np.linalg.norm(direction)
        if distance < 1e-6:
            return True

        # Check points along the line
        n_checks = max(int(distance / 0.5), 2)
        for i in range(n_checks + 1):
            t = i / n_checks
            point = p1 + t * direction

            for cx, cy, r in self.obstacles:
                if np.sqrt((point[0]-cx)**2 + (point[1]-cy)**2) < r:
                    return False
        return True

    def plan(self, start: np.ndarray, goal: np.ndarray) -> dict:
        """
        Plan path from start to goal using RRT.

        Returns dict with 'path', 'tree_nodes', 'tree_edges'
        """
        t0 = time.perf_counter()

        nodes = [start.copy()]
        parents = [-1]  # root has no parent

        for iteration in range(self.max_iter):
            # Sample random point (with goal bias)
            if np.random.random() < self.goal_bias:
                sample = goal.copy()
            else:
                sample = np.array([
                    np.random.uniform(*self.x_range),
                    np.random.uniform(*self.y_range)
                ])

            # Find nearest node
            distances = [np.linalg.norm(n - sample) for n in nodes]
            nearest_idx = np.argmin(distances)
            nearest = nodes[nearest_idx]

            # Steer toward sample
            direction = sample - nearest
            dist = np.linalg.norm(direction)
            if dist > self.step_size:
                direction = direction / dist * self.step_size
            new_node = nearest + direction

            # Check collision
            if not self.is_collision_free(nearest, new_node):
                continue

            # Add to tree
            nodes.append(new_node)
            parents.append(nearest_idx)

            # Check if we reached the goal
            if np.linalg.norm(new_node - goal) < self.goal_tolerance:
                # Add goal node
                if self.is_collision_free(new_node, goal):
                    nodes.append(goal.copy())
                    parents.append(len(nodes) - 2)

                    # Reconstruct path
                    path = []
                    idx = len(nodes) - 1
                    while idx != -1:
                        path.append(nodes[idx])
                        idx = parents[idx]
                    path.reverse()

                    elapsed = (time.perf_counter() - t0) * 1000

                    # Calculate path length
                    length = sum(np.linalg.norm(path[i+1] - path[i])
                                for i in range(len(path)-1))

                    return {
                        'path': path,
                        'length': length,
                        'iterations': iteration + 1,
                        'tree_size': len(nodes),
                        'time_ms': elapsed,
                        'nodes': nodes,
                        'parents': parents,
                    }

        return {
            'path': [],
            'length': float('inf'),
            'iterations': self.max_iter,
            'tree_size': len(nodes),
            'time_ms': (time.perf_counter() - t0) * 1000,
            'nodes': nodes,
            'parents': parents,
        }


def demo_rrt():
    """Demo RRT path planning."""
    # Obstacles (circles: cx, cy, radius)
    obstacles = [
        (20, 20, 5), (40, 30, 6), (30, 50, 4),
        (60, 20, 7), (50, 60, 5), (70, 45, 4),
        (15, 40, 3), (75, 70, 5), (35, 75, 4),
    ]

    start = np.array([5.0, 5.0])
    goal = np.array([90.0, 90.0])

    planner = RRTPlanner(
        x_range=(0, 100), y_range=(0, 100),
        obstacles=obstacles,
        step_size=3.0, max_iter=5000, goal_bias=0.1
    )

    print("Running RRT...")
    result = planner.plan(start, goal)

    # Visualize
    fig, ax = plt.subplots(figsize=(10, 10))

    # Draw obstacles
    for cx, cy, r in obstacles:
        circle = plt.Circle((cx, cy), r, color='gray', alpha=0.7)
        ax.add_patch(circle)

    # Draw tree
    nodes = result['nodes']
    parents = result['parents']
    for i in range(1, len(nodes)):
        p = nodes[parents[i]]
        n = nodes[i]
        ax.plot([p[0], n[0]], [p[1], n[1]], 'c-', linewidth=0.3, alpha=0.3)

    # Draw path
    if result['path']:
        path = np.array(result['path'])
        ax.plot(path[:, 0], path[:, 1], 'b-', linewidth=2.5)
        print(f"Path found!")
        print(f"  Length:     {result['length']:.1f}")
        print(f"  Iterations: {result['iterations']}")
        print(f"  Tree size:  {result['tree_size']}")
        print(f"  Time:       {result['time_ms']:.1f} ms")
    else:
        print("No path found!")

    ax.plot(*start, 'go', markersize=15, label="Start")
    ax.plot(*goal, 'r*', markersize=15, label="Goal")
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 100)
    ax.set_aspect('equal')
    ax.set_title(f"RRT Path Planning\n"
                 f"Length: {result['length']:.1f} | "
                 f"Nodes: {result['tree_size']}")
    ax.legend()
    ax.grid(True, alpha=0.3)
    plt.savefig("rrt_path.png", dpi=150)
    plt.show()


if __name__ == "__main__":
    demo_rrt()
```

---

## Comparing Path Planners

```
┌──────────────┬───────────┬───────────┬───────────────────┐
│ Algorithm    │ Optimal?  │ Complete? │ Best For          │
├──────────────┼───────────┼───────────┼───────────────────┤
│ Dijkstra     │ ✅ Yes    │ ✅ Yes    │ Uniform cost grid │
│ A*           │ ✅ Yes    │ ✅ Yes    │ 2D/3D grids       │
│ RRT          │ ❌ No     │ ✅ Prob.  │ High dimensions   │
│ RRT*         │ ✅ Asymp. │ ✅ Prob.  │ Optimal + fast    │
│ D* Lite      │ ✅ Yes    │ ✅ Yes    │ Dynamic obstacles │
└──────────────┴───────────┴───────────┴───────────────────┘
```

---

## Exercises

### Exercise 1: Dijkstra vs A*
Implement Dijkstra (A* with h=0). Compare:
- Number of explored nodes
- Planning time
- Path quality

### Exercise 2: RRT*
Extend RRT to RRT* by adding rewiring:
After adding a new node, check if nearby nodes
would benefit from going through the new node.

### Exercise 3: Dynamic Replanning
Implement a planner that replans when a new obstacle appears.
Start with A*, then switch to D* Lite for efficiency.

---

## What's Next

Build maps while navigating:

👉 **[04 – SLAM Basics](../04-slam-basics/)**
