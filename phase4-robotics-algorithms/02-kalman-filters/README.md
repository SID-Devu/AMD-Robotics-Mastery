# 02 – Kalman Filters

> **Week 2 | Estimated time: 12-15 hours**  
> **Goal:** Estimate robot state from noisy sensor measurements.

---

## The Problem: Noisy Sensors

```
Real robot position:  ████████████████████████ (smooth line)

GPS readings:         x  x   x x  x  x   x   (scattered points)
                        ↑ noise!

IMU readings:         ///////////////////////////  (drifts over time)
                        ↑ drift!

Kalman filter output: ◆◆◆◆◆◆◆◆◆◆◆◆◆◆◆◆◆◆◆◆◆  (follows true path!)
```

**Every sensor lies.** GPS has noise. IMUs drift. Encoders miss counts.
A Kalman filter combines imperfect measurements to get the best possible estimate.

---

## Kalman Filter Intuition

```
The Kalman filter has two steps:

1. PREDICT: "Based on physics, I think I'm here"
   x̂ₖ = F · x̂ₖ₋₁ + B · uₖ     (state prediction)
   Pₖ = F · Pₖ₋₁ · Fᵀ + Q       (uncertainty grows)

2. UPDATE: "My sensor says I'm here, let me combine"
   K = Pₖ · Hᵀ · (H · Pₖ · Hᵀ + R)⁻¹  (Kalman gain)
   x̂ₖ = x̂ₖ + K · (zₖ - H · x̂ₖ)        (corrected estimate)
   Pₖ = (I - K · H) · Pₖ                 (uncertainty shrinks)

The Kalman Gain (K) decides:
  - K ≈ 1: Trust the sensor more (low sensor noise R)
  - K ≈ 0: Trust the prediction more (low process noise Q)
```

---

## Kalman Filter Variables

```
x̂  = State estimate vector     [position, velocity, ...]
P  = Estimation uncertainty     (covariance matrix)
F  = State transition matrix    (physics model)
B  = Control input matrix       (how inputs affect state)
u  = Control input              (motor commands)
Q  = Process noise covariance   (how much we trust physics)
z  = Measurement vector         (sensor readings)
H  = Measurement matrix         (maps state to sensors)
R  = Measurement noise cov.     (how much we trust sensors)
K  = Kalman gain               (auto-computed blend factor)
```

---

## 1D Kalman Filter (Start Here)

### `kalman_1d.py`

```python
#!/usr/bin/env python3
"""
kalman_1d.py — 1D Kalman Filter for position estimation

The simplest Kalman filter: estimating position from noisy GPS.

State: [position, velocity]
Measurement: noisy position (GPS)
"""

import numpy as np
import matplotlib.pyplot as plt


class KalmanFilter1D:
    """
    1D Kalman filter tracking position and velocity.

    State vector: x = [position, velocity]ᵀ

    This is the most common form used in robotics.
    Every more complex Kalman filter is just a bigger version of this.
    """

    def __init__(self, dt: float, process_noise: float,
                 measurement_noise: float):
        """
        Args:
            dt: Time step (seconds)
            process_noise: How much we trust the physics model (σ²)
            measurement_noise: GPS noise variance (σ²)
        """
        self.dt = dt

        # State: [position, velocity]
        self.x = np.array([0.0, 0.0])

        # State transition matrix (constant velocity model)
        # position_new = position + velocity * dt
        # velocity_new = velocity
        self.F = np.array([
            [1.0, dt],
            [0.0, 1.0]
        ])

        # Measurement matrix (we can only measure position)
        self.H = np.array([[1.0, 0.0]])

        # Process noise covariance
        # Models uncertainty in our physics (wind, bumps, etc.)
        self.Q = process_noise * np.array([
            [dt**4/4, dt**3/2],
            [dt**3/2, dt**2]
        ])

        # Measurement noise covariance (GPS noise)
        self.R = np.array([[measurement_noise]])

        # Estimation covariance (start uncertain)
        self.P = np.array([
            [100.0, 0.0],
            [0.0, 100.0]
        ])

    def predict(self, u: float = 0.0):
        """
        Predict next state based on physics model.

        Args:
            u: Control input (acceleration), optional
        """
        # Control matrix (acceleration → position/velocity)
        B = np.array([0.5 * self.dt**2, self.dt])

        # Predict state
        self.x = self.F @ self.x + B * u

        # Predict covariance (uncertainty grows!)
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, z: float):
        """
        Update estimate with measurement.

        Args:
            z: Measured position (e.g., GPS reading)
        """
        # Innovation (measurement residual)
        y = z - self.H @ self.x

        # Innovation covariance
        S = self.H @ self.P @ self.H.T + self.R

        # Kalman gain (how much to trust measurement)
        K = self.P @ self.H.T @ np.linalg.inv(S)

        # Update state estimate
        self.x = self.x + K.flatten() * y.flatten()[0]

        # Update covariance (uncertainty shrinks!)
        I = np.eye(2)
        self.P = (I - K @ self.H) @ self.P

    @property
    def position(self):
        return self.x[0]

    @property
    def velocity(self):
        return self.x[1]

    @property
    def position_uncertainty(self):
        return np.sqrt(self.P[0, 0])


def simulate_robot_gps():
    """
    Simulate a robot moving and estimate position from noisy GPS.
    """
    dt = 0.1           # 10 Hz
    duration = 20.0     # 20 seconds
    N = int(duration / dt)

    # Truth: robot accelerates, then constant velocity
    true_pos = np.zeros(N)
    true_vel = np.zeros(N)
    acceleration = 0.5  # m/s²

    for i in range(1, N):
        if i * dt < 5.0:  # Accelerate for 5 seconds
            true_vel[i] = true_vel[i-1] + acceleration * dt
        elif i * dt < 15.0:  # Constant velocity
            true_vel[i] = true_vel[i-1]
        else:  # Decelerate
            true_vel[i] = max(0, true_vel[i-1] - acceleration * dt)
        true_pos[i] = true_pos[i-1] + true_vel[i] * dt

    # Noisy GPS measurements (±3 meters noise)
    gps_noise = 3.0
    gps_readings = true_pos + np.random.normal(0, gps_noise, N)

    # Sometimes GPS drops out (realistic!)
    gps_available = np.ones(N, dtype=bool)
    gps_available[50:70] = False   # GPS blackout
    gps_available[120:135] = False

    # Kalman filter
    kf = KalmanFilter1D(dt, process_noise=0.1,
                         measurement_noise=gps_noise**2)

    # Run filter
    estimates_pos = np.zeros(N)
    estimates_vel = np.zeros(N)
    uncertainties = np.zeros(N)

    for i in range(N):
        # Predict
        kf.predict()

        # Update only if GPS available
        if gps_available[i]:
            kf.update(gps_readings[i])

        estimates_pos[i] = kf.position
        estimates_vel[i] = kf.velocity
        uncertainties[i] = kf.position_uncertainty

    # Plot results
    times = np.arange(N) * dt

    fig, axes = plt.subplots(3, 1, figsize=(12, 10), sharex=True)
    fig.suptitle("Kalman Filter: Robot Position from Noisy GPS", fontsize=14)

    # Position
    ax = axes[0]
    ax.plot(times, true_pos, 'g-', linewidth=2, label="True position")
    gps_plot = gps_readings.copy()
    gps_plot[~gps_available] = np.nan
    ax.scatter(times, gps_plot, c='r', s=5, alpha=0.5, label="GPS readings")
    ax.plot(times, estimates_pos, 'b-', linewidth=1.5,
            label="Kalman estimate")
    ax.fill_between(times,
                     estimates_pos - 2*uncertainties,
                     estimates_pos + 2*uncertainties,
                     alpha=0.2, color='blue', label="95% confidence")
    # Mark GPS blackouts
    for i in range(N-1):
        if not gps_available[i] and (i == 0 or gps_available[i-1]):
            # Find end of blackout period
            j = i
            while j < N and not gps_available[j]:
                j += 1
            ax.axvspan(times[i], times[min(j, N-1)], color='red', alpha=0.3, label='GPS blackout' if i == 0 or gps_available[i-1] else None)
    ax.set_ylabel("Position (m)")
    ax.legend(loc='upper left')
    ax.grid(True)

    # Velocity
    ax = axes[1]
    ax.plot(times, true_vel, 'g-', linewidth=2, label="True velocity")
    ax.plot(times, estimates_vel, 'b-', linewidth=1.5,
            label="Estimated velocity")
    ax.set_ylabel("Velocity (m/s)")
    ax.legend()
    ax.grid(True)

    # Error
    ax = axes[2]
    error = np.abs(estimates_pos - true_pos)
    raw_error = np.abs(gps_readings - true_pos)
    ax.plot(times, raw_error, 'r-', alpha=0.3, label="GPS error")
    ax.plot(times, error, 'b-', label="Kalman error")
    ax.set_ylabel("Absolute Error (m)")
    ax.set_xlabel("Time (s)")
    ax.legend()
    ax.grid(True)

    plt.tight_layout()
    plt.savefig("kalman_1d.png", dpi=150)
    plt.show()

    print(f"\nResults:")
    print(f"  GPS RMSE:    {np.sqrt(np.mean(raw_error**2)):.2f} m")
    print(f"  Kalman RMSE: {np.sqrt(np.mean(error**2)):.2f} m")
    print(f"  Improvement: {np.sqrt(np.mean(raw_error**2)) / np.sqrt(np.mean(error**2)):.1f}× better")


if __name__ == "__main__":
    simulate_robot_gps()
```

---

## 2D Kalman Filter for Robot Tracking

### `kalman_2d.py`

```python
#!/usr/bin/env python3
"""
kalman_2d.py — 2D Kalman Filter for robot tracking

State: [x, y, vx, vy]  — position and velocity in 2D
Measurement: [x, y]    — noisy GPS/LiDAR position
"""

import numpy as np
import matplotlib.pyplot as plt


class KalmanFilter2D:
    """
    2D Kalman filter tracking position and velocity.
    State: [x, y, vx, vy]ᵀ
    """

    def __init__(self, dt: float, process_noise: float = 0.1,
                 measurement_noise: float = 1.0):
        self.dt = dt

        # State: [x, y, vx, vy]
        self.x = np.zeros(4)

        # State transition (constant velocity model)
        self.F = np.array([
            [1, 0, dt, 0],
            [0, 1, 0, dt],
            [0, 0, 1,  0],
            [0, 0, 0,  1]
        ])

        # Measurement matrix (observe position only)
        self.H = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0]
        ])

        # Process noise
        q = process_noise
        self.Q = q * np.array([
            [dt**4/4, 0, dt**3/2, 0],
            [0, dt**4/4, 0, dt**3/2],
            [dt**3/2, 0, dt**2, 0],
            [0, dt**3/2, 0, dt**2]
        ])

        # Measurement noise
        self.R = measurement_noise * np.eye(2)

        # Initial covariance
        self.P = 100.0 * np.eye(4)

    def predict(self):
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, z):
        """z = [measured_x, measured_y]"""
        y = z - self.H @ self.x
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ self.H) @ self.P


def simulate_2d_tracking():
    """Track a robot moving in a figure-8 pattern."""
    dt = 0.1
    N = 300

    # True trajectory: figure-8
    t = np.linspace(0, 4 * np.pi, N)
    true_x = 10 * np.sin(t)
    true_y = 5 * np.sin(2 * t)

    # Noisy measurements
    noise = 2.0
    meas_x = true_x + np.random.normal(0, noise, N)
    meas_y = true_y + np.random.normal(0, noise, N)

    # Kalman filter
    kf = KalmanFilter2D(dt, process_noise=0.5,
                         measurement_noise=noise**2)

    est_x, est_y = np.zeros(N), np.zeros(N)

    for i in range(N):
        kf.predict()
        kf.update(np.array([meas_x[i], meas_y[i]]))
        est_x[i] = kf.x[0]
        est_y[i] = kf.x[1]

    # Plot
    plt.figure(figsize=(10, 6))
    plt.scatter(meas_x, meas_y, c='red', s=5, alpha=0.3,
                label="Noisy measurements")
    plt.plot(true_x, true_y, 'g-', linewidth=2, label="True path")
    plt.plot(est_x, est_y, 'b-', linewidth=1.5, label="Kalman estimate")
    plt.xlabel("X (m)")
    plt.ylabel("Y (m)")
    plt.title("2D Kalman Filter: Robot Tracking")
    plt.legend()
    plt.axis('equal')
    plt.grid(True)
    plt.savefig("kalman_2d.png", dpi=150)
    plt.show()


if __name__ == "__main__":
    simulate_2d_tracking()
```

---

## Extended Kalman Filter (EKF)

```
Standard KF: Only works with LINEAR systems (Ax + Bu)
EKF:         Works with NONLINEAR systems using linearization

A robot with wheels is NONLINEAR:
  x' = x + v·cos(θ)·dt     ← nonlinear! (cos/sin)
  y' = y + v·sin(θ)·dt
  θ' = θ + ω·dt

EKF linearizes using the Jacobian matrix:
  F = ∂f/∂x (partial derivatives of state transition)
```

### `ekf_robot.py`

```python
#!/usr/bin/env python3
"""
ekf_robot.py — Extended Kalman Filter for differential drive robot

State: [x, y, θ]  — position and heading
Input: [v, ω]     — linear and angular velocity
Measurement: [x, y] from GPS + θ from compass
"""

import numpy as np
import matplotlib.pyplot as plt


class EKFRobot:
    """Extended Kalman Filter for a differential-drive robot."""

    def __init__(self, dt: float):
        self.dt = dt

        # State: [x, y, theta]
        self.x = np.zeros(3)

        # Covariance
        self.P = np.diag([1.0, 1.0, 0.1])

        # Process noise
        self.Q = np.diag([0.1, 0.1, 0.05])

        # Measurement noise (GPS + compass)
        self.R = np.diag([2.0, 2.0, 0.1])

    def predict(self, v: float, omega: float):
        """
        Predict using nonlinear motion model.

        Differential drive kinematics:
          x' = x + v·cos(θ)·dt
          y' = y + v·sin(θ)·dt
          θ' = θ + ω·dt
        """
        theta = self.x[2]
        dt = self.dt

        # Nonlinear state transition
        self.x[0] += v * np.cos(theta) * dt
        self.x[1] += v * np.sin(theta) * dt
        self.x[2] += omega * dt

        # Normalize angle to [-π, π]
        self.x[2] = (self.x[2] + np.pi) % (2 * np.pi) - np.pi

        # Jacobian of motion model (linearization!)
        F = np.array([
            [1, 0, -v * np.sin(theta) * dt],
            [0, 1,  v * np.cos(theta) * dt],
            [0, 0, 1]
        ])

        self.P = F @ self.P @ F.T + self.Q

    def update(self, z: np.ndarray):
        """
        Update with measurement z = [x_gps, y_gps, theta_compass].
        """
        # Measurement model is linear here: H = I
        H = np.eye(3)

        y = z - H @ self.x
        y[2] = (y[2] + np.pi) % (2 * np.pi) - np.pi  # angle wrap

        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.x = self.x + K @ y
        self.x[2] = (self.x[2] + np.pi) % (2 * np.pi) - np.pi

        self.P = (np.eye(3) - K @ H) @ self.P


def simulate_ekf():
    """Simulate a robot driving in a circle."""
    dt = 0.05
    N = 800

    # True trajectory: circle
    v = 2.0      # m/s
    omega = 0.3  # rad/s

    ekf = EKFRobot(dt)

    # True state
    true_state = np.zeros((N, 3))
    measurements = np.zeros((N, 3))
    estimates = np.zeros((N, 3))

    state = np.zeros(3)

    for i in range(N):
        # True motion
        state[0] += v * np.cos(state[2]) * dt
        state[1] += v * np.sin(state[2]) * dt
        state[2] += omega * dt
        true_state[i] = state.copy()

        # Noisy measurement
        z = state + np.array([
            np.random.normal(0, 1.5),     # GPS noise
            np.random.normal(0, 1.5),
            np.random.normal(0, 0.1)      # compass noise
        ])
        measurements[i] = z

        # EKF
        ekf.predict(v + np.random.normal(0, 0.1),
                    omega + np.random.normal(0, 0.02))
        ekf.update(z)
        estimates[i] = ekf.x.copy()

    # Plot
    plt.figure(figsize=(10, 8))
    plt.scatter(measurements[:, 0], measurements[:, 1],
                c='red', s=3, alpha=0.2, label="GPS readings")
    plt.plot(true_state[:, 0], true_state[:, 1], 'g-',
             linewidth=2, label="True path")
    plt.plot(estimates[:, 0], estimates[:, 1], 'b-',
             linewidth=1.5, label="EKF estimate")
    plt.xlabel("X (m)")
    plt.ylabel("Y (m)")
    plt.title("Extended Kalman Filter: Robot Navigation")
    plt.legend()
    plt.axis('equal')
    plt.grid(True)
    plt.savefig("ekf_robot.png", dpi=150)
    plt.show()

    # Calculate errors
    pos_error = np.sqrt(
        (estimates[:, 0] - true_state[:, 0])**2 +
        (estimates[:, 1] - true_state[:, 1])**2
    )
    meas_error = np.sqrt(
        (measurements[:, 0] - true_state[:, 0])**2 +
        (measurements[:, 1] - true_state[:, 1])**2
    )
    print(f"GPS RMSE:  {np.sqrt(np.mean(meas_error**2)):.2f} m")
    print(f"EKF RMSE:  {np.sqrt(np.mean(pos_error**2)):.2f} m")
    print(f"Improvement: {np.sqrt(np.mean(meas_error**2))/np.sqrt(np.mean(pos_error**2)):.1f}×")


if __name__ == "__main__":
    simulate_ekf()
```

---

## Exercises

### Exercise 1: Tune the Filter
Change Q and R values in the 1D filter. What happens when:
- Q is very large? (Don't trust physics)
- R is very large? (Don't trust GPS)
- Both are small?

### Exercise 2: IMU + GPS Fusion
Create a Kalman filter that fuses:
- GPS: position at 5 Hz (noisy)
- IMU: acceleration at 100 Hz (drifts)
Use the IMU for prediction and GPS for correction.

### Exercise 3: Predict-only mode
When GPS drops out, the filter runs predict-only.
Measure how quickly uncertainty grows. How long can a
robot navigate without GPS?

---

## What's Next

Plan paths for your robot:

👉 **[03 – Path Planning](../03-path-planning/)**
