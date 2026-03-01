# 05 – Sensor Fusion

> **Week 4 | Estimated time: 10-12 hours**  
> **Goal:** Combine multiple sensors for robust robot perception.

---

## Why Sensor Fusion?

```
Single sensor = fragile:
  GPS alone    → 3m accuracy, drops out indoors
  IMU alone    → drifts within seconds
  Camera alone → fails in darkness
  LiDAR alone  → no color, expensive

Multiple sensors = robust:
  GPS + IMU + Wheel encoders = precise outdoor navigation
  Camera + LiDAR + IMU = robust perception day/night
  
"Never trust a single sensor. Always fuse."
```

---

## Fusion Architectures

```
1. LOOSELY COUPLED (simple, modular)
   Each sensor produces its own estimate → combine estimates

   GPS → [Position est.]  ──┐
   IMU → [Position est.]  ──┼→ [Weighted Average] → Final
   Odom → [Position est.] ──┘

2. TIGHTLY COUPLED (accurate, complex)
   Raw measurements go into a single filter

   GPS  (raw) ──┐
   IMU  (raw) ──┼→ [Extended Kalman Filter] → Final
   Odom (raw) ──┘

3. DEEPLY INTEGRATED (most accurate)
   Sensor models deeply embedded in estimation

   All sensors → [Factor Graph Optimization] → Final
```

---

## Multi-Sensor Fusion with EKF

### `sensor_fusion.py`

```python
#!/usr/bin/env python3
"""
sensor_fusion.py — Multi-sensor fusion for robot localization

Fuses:
  - IMU: acceleration + angular velocity (100 Hz, drifts)
  - GPS: position (10 Hz, noisy but no drift)
  - Wheel encoders: velocity (50 Hz, accurate short-term)
  - Compass: heading (10 Hz, noisy)

Uses Extended Kalman Filter for tightly-coupled fusion.
"""

import numpy as np
import matplotlib.pyplot as plt


class SensorFusionEKF:
    """
    Multi-sensor EKF for robot localization.
    State: [x, y, vx, vy, theta, omega]
    """

    def __init__(self, dt: float = 0.01):
        self.dt = dt

        # State: [x, y, vx, vy, theta, omega]
        self.x = np.zeros(6)

        # Covariance
        self.P = np.diag([1.0, 1.0, 0.5, 0.5, 0.1, 0.05])

        # Process noise
        self.Q = np.diag([0.01, 0.01, 0.1, 0.1, 0.01, 0.005])

    def predict(self, accel: np.ndarray, gyro: float):
        """
        Predict using IMU data.

        Args:
            accel: [ax, ay] in body frame (m/s²)
            gyro: angular velocity (rad/s)
        """
        dt = self.dt
        theta = self.x[4]

        # Rotate acceleration from body to world frame
        cos_t, sin_t = np.cos(theta), np.sin(theta)
        ax_world = accel[0] * cos_t - accel[1] * sin_t
        ay_world = accel[0] * sin_t + accel[1] * cos_t

        # State prediction (nonlinear motion model)
        self.x[0] += self.x[2] * dt + 0.5 * ax_world * dt**2
        self.x[1] += self.x[3] * dt + 0.5 * ay_world * dt**2
        self.x[2] += ax_world * dt
        self.x[3] += ay_world * dt
        self.x[4] += gyro * dt
        self.x[5] = gyro

        # Normalize theta
        self.x[4] = (self.x[4] + np.pi) % (2*np.pi) - np.pi

        # Jacobian of motion model
        F = np.eye(6)
        F[0, 2] = dt
        F[1, 3] = dt
        F[0, 4] = (-accel[0]*sin_t - accel[1]*cos_t) * 0.5*dt**2
        F[1, 4] = (accel[0]*cos_t - accel[1]*sin_t) * 0.5*dt**2
        F[2, 4] = (-accel[0]*sin_t - accel[1]*cos_t) * dt
        F[3, 4] = (accel[0]*cos_t - accel[1]*sin_t) * dt

        self.P = F @ self.P @ F.T + self.Q

    def update_gps(self, gps_x: float, gps_y: float,
                    noise: float = 2.0):
        """Update with GPS position."""
        H = np.zeros((2, 6))
        H[0, 0] = 1  # GPS measures x
        H[1, 1] = 1  # GPS measures y

        R = noise**2 * np.eye(2)
        z = np.array([gps_x, gps_y])
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.x += K @ y
        self.P = (np.eye(6) - K @ H) @ self.P

    def update_encoder(self, velocity: float, noise: float = 0.1):
        """Update with wheel encoder velocity (forward direction)."""
        theta = self.x[4]

        # Encoder measures speed in robot's forward direction
        # h(x) = cos(theta)*vx + sin(theta)*vy  (nonlinear in theta)
        H = np.zeros((1, 6))
        H[0, 2] = np.cos(theta)   # ∂h/∂vx
        H[0, 3] = np.sin(theta)   # ∂h/∂vy
        H[0, 4] = -np.sin(theta) * self.x[2] + np.cos(theta) * self.x[3]  # ∂h/∂θ

        R = np.array([[noise**2]])
        z = np.array([velocity])
        y = z - H @ self.x

        S = H @ self.P @ H.T + R
        K = self.P @ H.T / S[0, 0]

        self.x += K.flatten() * y[0]
        self.P = (np.eye(6) - K @ H) @ self.P

    def update_compass(self, heading: float, noise: float = 0.1):
        """Update with compass heading."""
        H = np.zeros((1, 6))
        H[0, 4] = 1  # compass measures theta

        R = np.array([[noise**2]])
        z = np.array([heading])
        y = z - H @ self.x

        # Angle wrapping
        y[0] = (y[0] + np.pi) % (2*np.pi) - np.pi

        S = H @ self.P @ H.T + R
        K = self.P @ H.T / S[0, 0]

        self.x += K.flatten() * y[0]
        self.x[4] = (self.x[4] + np.pi) % (2*np.pi) - np.pi
        self.P = (np.eye(6) - K @ H) @ self.P

    @property
    def position(self):
        return self.x[0], self.x[1]

    @property
    def heading(self):
        return self.x[4]


def simulate_fusion():
    """Simulate multi-sensor fusion."""
    dt = 0.01  # 100 Hz main loop
    duration = 30.0
    N = int(duration / dt)

    # True trajectory: figure-8
    true_x = np.zeros(N)
    true_y = np.zeros(N)
    true_theta = np.zeros(N)
    true_v = np.zeros(N)

    for i in range(1, N):
        t = i * dt
        # Smooth figure-8 trajectory
        true_v[i] = 2.0  # m/s
        omega = 0.5 * np.sin(0.2 * t)
        true_theta[i] = true_theta[i-1] + omega * dt
        true_x[i] = true_x[i-1] + true_v[i] * np.cos(true_theta[i]) * dt
        true_y[i] = true_y[i-1] + true_v[i] * np.sin(true_theta[i]) * dt

    # Sensor rates
    gps_interval = int(0.1 / dt)      # 10 Hz
    encoder_interval = int(0.02 / dt)  # 50 Hz
    compass_interval = int(0.1 / dt)   # 10 Hz

    # Run EKF fusion
    ekf = SensorFusionEKF(dt)

    # Storage
    est_x = np.zeros(N)
    est_y = np.zeros(N)
    gps_x_list, gps_y_list = [], []
    imu_only_x = np.zeros(N)
    imu_only_y = np.zeros(N)
    imu_theta = 0.0
    imu_vx, imu_vy = 0.0, 0.0

    for i in range(N):
        # IMU data (100 Hz, always available)
        # True acceleration + noise + bias
        ax = (true_v[min(i+1, N-1)] - true_v[max(i-1, 0)]) / (2*dt)
        theta = true_theta[i]
        accel = np.array([
            ax + np.random.normal(0, 0.3),
            np.random.normal(0, 0.3)
        ])
        omega_true = (true_theta[min(i+1, N-1)] - true_theta[max(i-1, 0)]) / (2*dt)
        gyro = omega_true + np.random.normal(0, 0.02)

        # IMU-only dead reckoning (to show drift)
        imu_theta += gyro * dt
        cos_t, sin_t = np.cos(imu_theta), np.sin(imu_theta)
        ax_w = accel[0] * cos_t - accel[1] * sin_t
        ay_w = accel[0] * sin_t + accel[1] * cos_t
        imu_vx += ax_w * dt
        imu_vy += ay_w * dt
        if i > 0:
            imu_only_x[i] = imu_only_x[i-1] + imu_vx * dt
            imu_only_y[i] = imu_only_y[i-1] + imu_vy * dt

        # EKF predict with IMU
        ekf.predict(accel, gyro)

        # GPS update (10 Hz)
        if i % gps_interval == 0:
            gps_noise = 2.0
            gps_x = true_x[i] + np.random.normal(0, gps_noise)
            gps_y = true_y[i] + np.random.normal(0, gps_noise)
            ekf.update_gps(gps_x, gps_y, gps_noise)
            gps_x_list.append(gps_x)
            gps_y_list.append(gps_y)

        # Encoder update (50 Hz)
        if i % encoder_interval == 0:
            enc_v = true_v[i] + np.random.normal(0, 0.05)
            ekf.update_encoder(enc_v, 0.05)

        # Compass update (10 Hz)
        if i % compass_interval == 0:
            compass = true_theta[i] + np.random.normal(0, 0.1)
            ekf.update_compass(compass, 0.1)

        est_x[i], est_y[i] = ekf.position

    # Visualize
    fig, axes = plt.subplots(1, 2, figsize=(16, 7))

    # Trajectory comparison
    ax = axes[0]
    ax.scatter(gps_x_list, gps_y_list, c='red', s=5, alpha=0.3,
               label="GPS (noisy)")
    ax.plot(true_x, true_y, 'g-', linewidth=2, label="True path")
    ax.plot(imu_only_x, imu_only_y, 'm--', linewidth=1, alpha=0.5,
            label="IMU only (drifts!)")
    ax.plot(est_x, est_y, 'b-', linewidth=1.5, label="Fused (EKF)")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_title("Multi-Sensor Fusion")
    ax.legend()
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)

    # Error comparison
    ax = axes[1]
    times = np.arange(N) * dt
    error_gps = np.sqrt(
        np.interp(times, np.arange(len(gps_x_list)) * gps_interval * dt,
                  [(gx - tx)**2 + (gy - ty)**2
                   for gx, gy, tx, ty in zip(
                       gps_x_list, gps_y_list,
                       true_x[::gps_interval][:len(gps_x_list)],
                       true_y[::gps_interval][:len(gps_x_list)])])
    )
    error_imu = np.sqrt((imu_only_x - true_x)**2 + (imu_only_y - true_y)**2)
    error_fused = np.sqrt((est_x - true_x)**2 + (est_y - true_y)**2)

    ax.plot(times, error_imu, 'm-', alpha=0.5, label="IMU only")
    ax.plot(times, error_fused, 'b-', label="Fused (EKF)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Position Error (m)")
    ax.set_title("Error Over Time")
    ax.legend()
    ax.grid(True)

    plt.tight_layout()
    plt.savefig("sensor_fusion.png", dpi=150)
    plt.show()

    print(f"\nRMSE Comparison:")
    print(f"  IMU only:  {np.sqrt(np.mean(error_imu**2)):.2f} m (drifts!)")
    print(f"  Fused EKF: {np.sqrt(np.mean(error_fused**2)):.2f} m")


if __name__ == "__main__":
    simulate_fusion()
```

---

## ROS 2 Sensor Fusion: `robot_localization`

```bash
# Install robot_localization (production-ready EKF for ROS 2)
sudo apt install ros-humble-robot-localization

# Configuration: ekf.yaml
ekf_filter_node:
  ros__parameters:
    frequency: 30.0
    sensor_timeout: 0.1
    two_d_mode: true
    
    # IMU
    imu0: /imu/data
    imu0_config: [false, false, false,   # x, y, z
                  false, false, true,    # roll, pitch, yaw
                  false, false, false,   # vx, vy, vz
                  false, false, true,    # vroll, vpitch, vyaw
                  true,  false, false]   # ax, ay, az

    # Wheel odometry
    odom0: /wheel_odom
    odom0_config: [true, true, false,    # x, y, z
                   false, false, false,
                   true, true, false,    # vx, vy
                   false, false, true,
                   false, false, false]

    # GPS (after navsat_transform)
    odom1: /gps/odom
    odom1_config: [true, true, false,
                   false, false, false,
                   false, false, false,
                   false, false, false,
                   false, false, false]
```

---

## Exercises

### Exercise 1: Sensor Dropout
Simulate GPS dropout for 5 seconds. How does the fused
estimate degrade? Compare with/without encoders.

### Exercise 2: Sensor Weighting
Experiment with different noise values in R.
What happens when you over-trust one sensor?

### Exercise 3: ROS 2 Integration
Use `robot_localization` with a simulated TurtleBot.
Compare EKF output with ground truth.

---

## What's Next

Build a complete navigation system:

👉 **[Phase 4 Projects](../projects/)**
