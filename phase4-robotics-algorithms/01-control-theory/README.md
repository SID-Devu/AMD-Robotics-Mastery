# 01 – Control Theory

> **Week 1 | Estimated time: 12-15 hours**  
> **Goal:** Build PID controllers to make motors follow desired trajectories.

---

## What is Control?

```
                    error = desired - actual
                         │
desired ──→ [+] ──→ [Controller] ──→ [Plant/Motor] ──→ actual
             │ -                                         │
             └───────────── [Sensor] ←───────────────────┘
                        feedback loop

Without control: "Go to position 100" → overshoots, oscillates, never reaches
With PID control: "Go to position 100" → smooth, accurate, stable arrival
```

**Why robotics needs control:** Every motor, every joint, every wheel needs
precise control. A robot arm without PID is like driving without power steering.

---

## PID Controller Explained

```
PID = Proportional + Integral + Derivative

             error
              │
    ┌─────────┼─────────┐
    │         │         │
    ▼         ▼         ▼
   [P]       [I]       [D]
  Kp×e   Ki×∫e dt   Kd×de/dt
    │         │         │
    └────┬────┘─────────┘
         │
    output = P + I + D
```

### Each Term Explained

| Term | Formula | What It Does | Analogy |
|------|---------|-------------|---------|
| **P** (Proportional) | Kp × error | Push harder when far from target | Rubber band pulling you to target |
| **I** (Integral) | Ki × Σ(error × dt) | Eliminate steady-state error | Memory of past mistakes |
| **D** (Derivative) | Kd × Δerror/dt | Slow down when approaching | Shock absorber preventing overshoot |

### `pid_controller.py`

```python
#!/usr/bin/env python3
"""
pid_controller.py — PID Controller from scratch

A PID controller is the most fundamental control algorithm in robotics.
Every motor controller, every thermostat, every cruise control uses PID.
"""

import time
import math
import matplotlib.pyplot as plt


class PIDController:
    """
    A complete PID controller with anti-windup and derivative filtering.

    Parameters:
        Kp: Proportional gain — how hard to push toward target
        Ki: Integral gain — how much to correct steady-state error
        Kd: Derivative gain — how much to dampen oscillation
        output_limits: (min, max) to prevent actuator saturation
        dt: Time step (seconds)
    """

    def __init__(self, Kp: float, Ki: float, Kd: float,
                 output_limits: tuple = (-1.0, 1.0),
                 dt: float = 0.01):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.dt = dt
        self.min_output, self.max_output = output_limits

        # Internal state
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_derivative = 0.0

        # Anti-windup limit
        self.integral_limit = 100.0

        # Derivative filter coefficient (0-1, lower = more filtering)
        self.derivative_filter = 0.1

    def compute(self, setpoint: float, measurement: float) -> float:
        """
        Compute PID output.

        Args:
            setpoint: Desired value (where we want to be)
            measurement: Current value (where we are)

        Returns:
            Control output (e.g., motor voltage, wheel speed)
        """
        # Error = where we want to be - where we are
        error = setpoint - measurement

        # P term: proportional to current error
        P = self.Kp * error

        # I term: accumulated error over time
        self.integral += error * self.dt

        # Anti-windup: prevent integral from growing too large
        # (happens when actuator is saturated)
        self.integral = max(-self.integral_limit,
                           min(self.integral_limit, self.integral))
        I = self.Ki * self.integral

        # D term: rate of change of error
        raw_derivative = (error - self.prev_error) / self.dt

        # Low-pass filter on derivative (reduces noise amplification)
        derivative = (self.derivative_filter * raw_derivative +
                     (1 - self.derivative_filter) * self.prev_derivative)
        D = self.Kd * derivative

        # Total output
        output = P + I + D

        # Clamp output to actuator limits
        output = max(self.min_output, min(self.max_output, output))

        # Save state for next iteration
        self.prev_error = error
        self.prev_derivative = derivative

        return output

    def reset(self):
        """Reset controller state (use when switching targets)."""
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_derivative = 0.0


class MotorSimulator:
    """
    Simulates a DC motor with inertia and friction.

    Models: J * dω/dt = τ_motor - b * ω - τ_load
    Where:
        J = moment of inertia
        ω = angular velocity
        τ_motor = motor torque (proportional to voltage)
        b = viscous friction coefficient
        τ_load = external load torque

    Also simulates position as integral of velocity.
    """

    def __init__(self, inertia: float = 0.01, friction: float = 0.1,
                 motor_constant: float = 0.5):
        self.J = inertia
        self.b = friction
        self.Km = motor_constant

        # State
        self.position = 0.0
        self.velocity = 0.0
        self.acceleration = 0.0
        self.load_torque = 0.0

    def step(self, voltage: float, dt: float) -> tuple:
        """
        Simulate one time step.

        Args:
            voltage: Applied voltage (-1 to 1)
            dt: Time step in seconds

        Returns:
            (position, velocity) — current state
        """
        # Motor torque = Km * voltage
        torque = self.Km * voltage

        # Newton's second law for rotation
        self.acceleration = (torque - self.b * self.velocity -
                            self.load_torque) / self.J

        # Integrate: velocity += acceleration * dt
        self.velocity += self.acceleration * dt

        # Integrate: position += velocity * dt
        self.position += self.velocity * dt

        return self.position, self.velocity


def simulate_pid(Kp, Ki, Kd, setpoint, duration=5.0, dt=0.01,
                 disturbance_time=None):
    """Run a full PID simulation and return results."""
    pid = PIDController(Kp, Ki, Kd, output_limits=(-1.0, 1.0), dt=dt)
    motor = MotorSimulator()

    times = []
    positions = []
    velocities = []
    setpoints = []
    outputs = []

    t = 0.0
    while t < duration:
        # Apply disturbance halfway
        if disturbance_time and t >= disturbance_time:
            motor.load_torque = 0.2

        output = pid.compute(setpoint, motor.position)
        motor.step(output, dt)

        times.append(t)
        positions.append(motor.position)
        velocities.append(motor.velocity)
        setpoints.append(setpoint)
        outputs.append(output)

        t += dt

    return times, positions, velocities, setpoints, outputs


def demo_pid_tuning():
    """
    Demonstrate the effect of PID gains.
    This is how you learn PID tuning — by seeing what each parameter does.
    """
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    fig.suptitle("PID Tuning: Effect of Each Gain", fontsize=16)
    setpoint = 1.0

    # 1. P-only controller
    ax = axes[0, 0]
    ax.set_title("P-only Control (No I, No D)")
    for Kp in [0.5, 1.0, 2.0, 5.0]:
        t, pos, _, sp, _ = simulate_pid(Kp, 0, 0, setpoint)
        ax.plot(t, pos, label=f"Kp={Kp}")
    ax.plot(t, sp, 'k--', label="Setpoint")
    ax.set_ylabel("Position")
    ax.legend()
    ax.grid(True)
    ax.set_xlabel("Time (s)")

    # 2. PI controller
    ax = axes[0, 1]
    ax.set_title("PI Control (I eliminates steady-state error)")
    for Ki in [0.0, 0.5, 1.0, 3.0]:
        t, pos, _, sp, _ = simulate_pid(2.0, Ki, 0, setpoint)
        ax.plot(t, pos, label=f"Ki={Ki}")
    ax.plot(t, sp, 'k--', label="Setpoint")
    ax.set_ylabel("Position")
    ax.legend()
    ax.grid(True)
    ax.set_xlabel("Time (s)")

    # 3. PD controller
    ax = axes[1, 0]
    ax.set_title("PD Control (D reduces overshoot)")
    for Kd in [0.0, 0.05, 0.1, 0.3]:
        t, pos, _, sp, _ = simulate_pid(5.0, 0, Kd, setpoint)
        ax.plot(t, pos, label=f"Kd={Kd}")
    ax.plot(t, sp, 'k--', label="Setpoint")
    ax.set_ylabel("Position")
    ax.set_xlabel("Time (s)")
    ax.legend()
    ax.grid(True)

    # 4. Full PID with disturbance
    ax = axes[1, 1]
    ax.set_title("Full PID with Disturbance at t=2.5s")
    t, pos, _, sp, _ = simulate_pid(5.0, 2.0, 0.1, setpoint,
                                      disturbance_time=2.5)
    ax.plot(t, pos, label="PID response")
    ax.plot(t, sp, 'k--', label="Setpoint")
    ax.axvline(x=2.5, color='r', linestyle=':', label="Disturbance")
    ax.set_ylabel("Position")
    ax.set_xlabel("Time (s)")
    ax.legend()
    ax.grid(True)

    plt.tight_layout()
    plt.savefig("pid_tuning.png", dpi=150)
    plt.show()
    print("Saved: pid_tuning.png")


def demo_pid_step_response():
    """Analyze step response characteristics."""
    Kp, Ki, Kd = 5.0, 2.0, 0.1
    t, pos, vel, sp, out = simulate_pid(Kp, Ki, Kd, 1.0, duration=5.0)

    # Find key metrics
    setpoint = 1.0

    # Rise time: time to first reach 90% of setpoint
    rise_time = None
    for i, p in enumerate(pos):
        if p >= 0.9 * setpoint:
            rise_time = t[i]
            break

    # Overshoot
    max_pos = max(pos)
    overshoot = (max_pos - setpoint) / setpoint * 100

    # Settling time: time to stay within 2% of setpoint
    settling_time = None
    for i in range(len(pos) - 1, -1, -1):
        if abs(pos[i] - setpoint) > 0.02 * setpoint:
            settling_time = t[i]
            break

    # Steady-state error
    ss_error = abs(pos[-1] - setpoint)

    print(f"\nStep Response Analysis (Kp={Kp}, Ki={Ki}, Kd={Kd}):")
    print(f"  Rise time (0→90%):   {rise_time:.3f} s" if rise_time is not None else "  Rise time (0→90%):   N/A (never reached 90%)")
    print(f"  Overshoot:           {overshoot:.1f}%")
    print(f"  Settling time (2%):  {settling_time:.3f} s" if settling_time is not None else "  Settling time (2%):  0.000 s (never exceeded 2% band)")
    print(f"  Steady-state error:  {ss_error:.6f}")
    print(f"  Final position:      {pos[-1]:.6f}")


if __name__ == "__main__":
    print("PID Controller Demo\n")
    demo_pid_step_response()
    demo_pid_tuning()
```

---

## Ziegler-Nichols Tuning Method

```
Step 1: Set Ki=0, Kd=0
Step 2: Increase Kp until sustained oscillation → Ku (ultimate gain)
Step 3: Measure oscillation period → Tu

┌─────────────┬──────────┬──────────┬──────────┐
│ Controller  │   Kp     │   Ti     │   Td     │
├─────────────┼──────────┼──────────┼──────────┤
│ P           │ 0.5·Ku   │   ∞      │   0      │
│ PI          │ 0.45·Ku  │ Tu/1.2   │   0      │
│ PID         │ 0.6·Ku   │  Tu/2    │  Tu/8    │
└─────────────┴──────────┴──────────┴──────────┘

Where Ki = Kp/Ti and Kd = Kp·Td in parallel form.
```

---

## Cascaded PID for Robot Arms

```
For a robot joint, you often need two PIDs in cascade:

Position PID → Velocity PID → Motor
     │              │           │
     └── outer ─────┘── inner ──┘

Outer loop: "I want to be at angle 90°"
 → Outputs desired velocity

Inner loop: "I want velocity X rad/s"
 → Outputs motor voltage
```

### `cascade_pid.py`

```python
#!/usr/bin/env python3
"""
cascade_pid.py — Cascaded PID for robot joint control

The outer PID controls position, the inner PID controls velocity.
This gives smoother, more precise control than a single PID.
"""

import numpy as np
import matplotlib.pyplot as plt
from pid_controller import PIDController  # From earlier in this lesson


class CascadePID:
    """Two PID controllers in cascade: position → velocity → torque."""

    def __init__(self):
        # Outer loop: position → desired velocity
        self.pos_pid = PIDController(
            Kp=4.0, Ki=0.5, Kd=0.8,
            output_limits=(-10.0, 10.0),  # max velocity rad/s
            dt=0.01
        )

        # Inner loop: velocity → motor voltage
        self.vel_pid = PIDController(
            Kp=2.0, Ki=5.0, Kd=0.01,
            output_limits=(-1.0, 1.0),  # motor voltage
            dt=0.01
        )

    def compute(self, desired_pos, current_pos, current_vel):
        # Outer loop: how fast should we move?
        desired_vel = self.pos_pid.compute(desired_pos, current_pos)

        # Inner loop: what voltage achieves that speed?
        voltage = self.vel_pid.compute(desired_vel, current_vel)

        return voltage, desired_vel
```

```python
def demo_cascade():
    """Compare single PID vs cascade PID."""
    dt = 0.01
    duration = 5.0

    # Trajectory: step to 90 degrees (π/2 radians)
    target = np.pi / 2

    # Single PID
    single = PIDController(5.0, 2.0, 0.3, (-1.0, 1.0), dt)
    motor1 = MotorSimulator(inertia=0.05, friction=0.2)

    # Cascade PID
    cascade = CascadePID()
    motor2 = MotorSimulator(inertia=0.05, friction=0.2)

    times, single_pos, cascade_pos = [], [], []
    t = 0
    while t < duration:
        # Single PID
        v1 = single.compute(target, motor1.position)
        motor1.step(v1, dt)

        # Cascade PID
        v2, _ = cascade.compute(target, motor2.position, motor2.velocity)
        motor2.step(v2, dt)

        times.append(t)
        single_pos.append(motor1.position)
        cascade_pos.append(motor2.position)
        t += dt

    # Plot
    plt.figure(figsize=(10, 5))
    plt.plot(times, single_pos, label="Single PID")
    plt.plot(times, cascade_pos, label="Cascade PID")
    plt.axhline(y=target, color='k', linestyle='--', label="Target")
    plt.xlabel("Time (s)")
    plt.ylabel("Position (rad)")
    plt.title("Single PID vs Cascade PID")
    plt.legend()
    plt.grid(True)
    plt.savefig("cascade_comparison.png", dpi=150)
    plt.show()


if __name__ == "__main__":
    demo_cascade()
```

---

## Exercises

### Exercise 1: Tune a PID Controller
Using the simulator, find Kp/Ki/Kd values that give:
- Rise time < 0.5s
- Overshoot < 5%
- Settling time < 1.5s
- Zero steady-state error

### Exercise 2: Trajectory Following
Instead of a step input, make the motor follow a sinusoidal trajectory:
`desired = A * sin(2π * f * t)`
Measure tracking error at different frequencies.

### Exercise 3: ROS 2 PID Node
Create a ROS 2 node that:
- Subscribes to `/joint_states` (sensor_msgs/JointState)
- Publishes to `/joint_commands` (std_msgs/Float64)
- Uses PID to control position

### Exercise 4: Anti-Windup Comparison
Disable anti-windup and observe what happens when the motor
saturates. Then re-enable and compare.

---

## What's Next

Filter noisy sensors with Kalman filters:

👉 **[02 – Kalman Filters](../02-kalman-filters/)**
