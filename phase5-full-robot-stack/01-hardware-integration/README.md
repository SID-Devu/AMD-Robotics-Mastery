# 01 – Hardware Integration

> **Week 1 | Estimated time: 12-15 hours**  
> **Goal:** Interface with real sensors and actuators via GPIO, SPI, I2C, CAN bus.

---

## Communication Protocols for Robotics

```
┌──────────┬──────────┬──────────┬───────────────────────┐
│ Protocol │ Speed    │ Distance │ Use Case              │
├──────────┼──────────┼──────────┼───────────────────────┤
│ GPIO     │ Fast     │ On-board │ LEDs, buttons, relays │
│ I2C      │ 400 kHz  │ 1m      │ IMU, temperature      │
│ SPI      │ 50 MHz   │ 0.3m    │ ADC, display, flash   │
│ UART     │ 115200   │ 15m     │ GPS, debug console    │
│ CAN      │ 1 Mbps   │ 40m     │ Motor controllers     │
│ USB      │ 480 Mbps │ 5m      │ Cameras, LiDAR        │
│ Ethernet │ 1 Gbps   │ 100m    │ 3D LiDAR, GPU boards  │
└──────────┴──────────┴──────────┴───────────────────────┘
```

---

## GPIO (General Purpose Input/Output)

```
GPIO = Digital pins on your robot's brain (SBC)

  HIGH (3.3V) ────┐
                   │ → Read button state
  LOW  (0V)  ─────┘ → Control LED/relay

      SBC (Raspberry Pi / AMD Kria)
      ┌──────────────────────┐
      │  GPIO 17 ──→ LED     │
      │  GPIO 27 ←── Button  │
      │  GPIO 22 ──→ Motor   │
      └──────────────────────┘
```

### `gpio_controller.py`

```python
#!/usr/bin/env python3
"""
gpio_controller.py — GPIO control for robot hardware

Uses Linux sysfs GPIO interface (works on any Linux SBC).
For production, use libgpiod (faster, safer).
"""

import os
import time


class GPIOPin:
    """Control a single GPIO pin via Linux sysfs."""

    GPIO_PATH = "/sys/class/gpio"

    def __init__(self, pin: int, direction: str = "out"):
        """
        Args:
            pin: GPIO number (not physical pin number!)
            direction: "in" for reading, "out" for writing
        """
        self.pin = pin
        self.direction = direction
        self._export()

    def _export(self):
        """Make GPIO available to userspace."""
        export_path = f"{self.GPIO_PATH}/export"
        pin_path = f"{self.GPIO_PATH}/gpio{self.pin}"

        if not os.path.exists(pin_path):
            with open(export_path, 'w') as f:
                f.write(str(self.pin))
            time.sleep(0.1)  # Wait for sysfs

        with open(f"{pin_path}/direction", 'w') as f:
            f.write(self.direction)

    def write(self, value: int):
        """Set pin HIGH (1) or LOW (0)."""
        with open(f"{self.GPIO_PATH}/gpio{self.pin}/value", 'w') as f:
            f.write(str(value))

    def read(self) -> int:
        """Read pin state (0 or 1)."""
        with open(f"{self.GPIO_PATH}/gpio{self.pin}/value", 'r') as f:
            return int(f.read().strip())

    def cleanup(self):
        """Release GPIO."""
        with open(f"{self.GPIO_PATH}/unexport", 'w') as f:
            f.write(str(self.pin))


class MotorDriver:
    """Control DC motors via GPIO + PWM.

    Note: On real hardware, prefer a motor controller IC (e.g., L298N, DRV8833)
    over direct GPIO. This example shows the control interface pattern.
    """

    def __init__(self, pin_fwd: int, pin_rev: int, pin_en: int):
        self.fwd = GPIOPin(pin_fwd, "out")
        self.rev = GPIOPin(pin_rev, "out")
        self.en = GPIOPin(pin_en, "out")

    def forward(self):
        self.fwd.write(1)
        self.rev.write(0)
        self.en.write(1)

    def reverse(self):
        self.fwd.write(0)
        self.rev.write(1)
        self.en.write(1)

    def stop(self):
        self.fwd.write(0)
        self.rev.write(0)
        self.en.write(0)

    def cleanup(self):
        self.stop()
        self.fwd.cleanup()
        self.rev.cleanup()
        self.en.cleanup()
```

---

## I2C — Getting IMU Data

```
I2C = Two-wire protocol (SDA + SCL)
Perfect for sensors: IMU, barometer, temperature

Master (SBC) ──SDA──┬── Sensor 1 (addr 0x68)
              ──SCL──┤── Sensor 2 (addr 0x76)
                     └── Sensor 3 (addr 0x1E)
```

### `imu_driver.py`

```python
#!/usr/bin/env python3
"""
imu_driver.py — Read IMU via I2C (MPU6050)

The MPU6050 is the most common IMU in robotics.
It provides 3-axis accelerometer + 3-axis gyroscope.
"""

import struct
import time


class MPU6050:
    """MPU6050 IMU driver via I2C."""

    # Register addresses
    PWR_MGMT_1 = 0x6B
    ACCEL_XOUT_H = 0x3B
    GYRO_XOUT_H = 0x43
    WHO_AM_I = 0x75

    def __init__(self, bus: int = 1, address: int = 0x68):
        """
        Args:
            bus: I2C bus number (1 for RPi, varies for others)
            address: I2C address (0x68 default, 0x69 if AD0=HIGH)
        """
        try:
            import smbus2
            self.bus = smbus2.SMBus(bus)
        except ImportError:
            print("Install smbus2: pip install smbus2")
            print("Falling back to simulation mode")
            self.bus = None
        self.addr = address

        if self.bus:
            # Wake up MPU6050
            self.bus.write_byte_data(self.addr, self.PWR_MGMT_1, 0)
            time.sleep(0.1)

            # Verify connection
            who = self.bus.read_byte_data(self.addr, self.WHO_AM_I)
            print(f"MPU6050 connected: WHO_AM_I = 0x{who:02X}")

    def read_raw(self) -> dict:
        """Read raw accelerometer and gyroscope data."""
        if not self.bus:
            # Simulated data
            import random
            return {
                'ax': random.gauss(0, 0.1),
                'ay': random.gauss(0, 0.1),
                'az': random.gauss(9.81, 0.1),
                'gx': random.gauss(0, 0.5),
                'gy': random.gauss(0, 0.5),
                'gz': random.gauss(0, 0.5),
            }

        # Read 14 bytes starting from ACCEL_XOUT_H
        data = self.bus.read_i2c_block_data(
            self.addr, self.ACCEL_XOUT_H, 14)

        # Convert to signed 16-bit values
        def to_signed(high, low):
            val = (high << 8) | low
            if val >= 0x8000:
                val -= 0x10000
            return val

        ax = to_signed(data[0], data[1]) / 16384.0  # ±2g
        ay = to_signed(data[2], data[3]) / 16384.0
        az = to_signed(data[4], data[5]) / 16384.0
        # data[6:8] is temperature
        gx = to_signed(data[8], data[9]) / 131.0    # ±250°/s
        gy = to_signed(data[10], data[11]) / 131.0
        gz = to_signed(data[12], data[13]) / 131.0

        return {
            'ax': ax * 9.81,  # Convert to m/s²
            'ay': ay * 9.81,
            'az': az * 9.81,
            'gx': gx * 0.01745,  # Convert to rad/s
            'gy': gy * 0.01745,
            'gz': gz * 0.01745,
        }


if __name__ == "__main__":
    imu = MPU6050()
    print("\nReading IMU data (Ctrl+C to stop)...")
    try:
        while True:
            data = imu.read_raw()
            print(f"Accel: ({data['ax']:+.2f}, {data['ay']:+.2f}, "
                  f"{data['az']:+.2f}) m/s²  |  "
                  f"Gyro: ({data['gx']:+.3f}, {data['gy']:+.3f}, "
                  f"{data['gz']:+.3f}) rad/s")
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\nStopped.")
```

---

## CAN Bus — Motor Controller Communication

```
CAN Bus = Controller Area Network
  - Used in cars, robots, industrial machines
  - Multi-master: any device can send
  - Error handling built in
  - Up to 1 Mbps over 40m

  SBC ──CAN──┬── Motor Controller 1 (ID: 0x01)
             ├── Motor Controller 2 (ID: 0x02)
             ├── Motor Controller 3 (ID: 0x03)
             └── Battery Monitor   (ID: 0x10)
```

### `can_motor.py`

```python
#!/usr/bin/env python3
"""
can_motor.py — CAN bus motor control

Uses python-can library and SocketCAN (Linux).

Setup:
  sudo modprobe can
  sudo modprobe vcan  # Virtual CAN for testing
  sudo ip link add dev vcan0 type vcan
  sudo ip link set up vcan0
"""

import struct
import time


class CANMotorController:
    """Control motors via CAN bus."""

    CMD_SET_SPEED = 0x01
    CMD_SET_POSITION = 0x02
    CMD_GET_STATUS = 0x03
    CMD_EMERGENCY_STOP = 0xFF

    def __init__(self, channel: str = 'vcan0', motor_id: int = 0x01):
        try:
            import can
            self.bus = can.interface.Bus(
                channel=channel, bustype='socketcan')
        except ImportError:
            print("Install python-can: pip install python-can")
            self.bus = None
        self.motor_id = motor_id

    def set_speed(self, rpm: float):
        """Set motor speed in RPM."""
        if not self.bus:
            print(f"[SIM] Motor {self.motor_id}: speed={rpm:.0f} RPM")
            return

        import can
        data = struct.pack('<Bf', self.CMD_SET_SPEED, rpm)
        msg = can.Message(
            arbitration_id=self.motor_id,
            data=data, is_extended_id=False)
        self.bus.send(msg)

    def emergency_stop(self):
        """Emergency stop all motors."""
        if not self.bus:
            print(f"[SIM] EMERGENCY STOP!")
            return

        import can
        msg = can.Message(
            arbitration_id=0x000,  # Broadcast
            data=[self.CMD_EMERGENCY_STOP],
            is_extended_id=False)
        self.bus.send(msg)


if __name__ == "__main__":
    motor = CANMotorController(motor_id=0x01)
    print("CAN Motor Controller Demo")
    motor.set_speed(100)
    time.sleep(1)
    motor.set_speed(200)
    time.sleep(1)
    motor.emergency_stop()
```

---

## Exercises

### Exercise 1: Sensor Dashboard
Create a real-time dashboard that reads GPIO buttons,
IMU data via I2C, and displays on a terminal with curses.

### Exercise 2: ROS 2 Hardware Node
Create a ROS 2 node that:
- Reads IMU via I2C → publishes `sensor_msgs/Imu`
- Subscribes to `geometry_msgs/Twist` → sends CAN motor commands

### Exercise 3: Hardware Abstraction Layer
Design a HAL that works on both:
- Real hardware (RPi with real I2C/CAN)
- Simulation (fake data for testing on PC)

---

## What's Next

Set up the navigation stack:

👉 **[02 – Navigation](../02-navigation/)**
