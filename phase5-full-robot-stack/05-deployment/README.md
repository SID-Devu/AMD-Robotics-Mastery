# 05 – Deployment & Production

> **Week 4 | Estimated time: 12-15 hours**  
> **Goal:** Deploy your robot system for production with Docker, systemd, and CI/CD.

---

## Deployment Architecture

```
Development PC                   Robot Hardware
┌──────────────────┐             ┌──────────────────┐
│ Write Code       │             │ Ubuntu + ROCm    │
│ Build Docker     │──push──▶   │                  │
│ Run CI/CD        │             │ ┌──────────────┐ │
│                  │             │ │  Docker       │ │
│ GitHub Actions   │             │ │  Containers   │ │
│ ┌──────────┐    │             │ │ ┌──────────┐ │ │
│ │ Build    │    │             │ │ │ ROS 2    │ │ │
│ │ Test     │    │             │ │ │ + ROCm   │ │ │
│ │ Package  │    │             │ │ │ + Nav2   │ │ │
│ └──────────┘    │             │ │ └──────────┘ │ │
└──────────────────┘             │ └──────────────┘ │
                                 │                  │
                                 │  systemd manages │
                                 │  auto-start      │
                                 └──────────────────┘
```

---

## Docker for Robots

### `Dockerfile`

```dockerfile
# ============================================
# Multi-stage Dockerfile for AMD Robot Stack
# ============================================

# Stage 1: Build dependencies
FROM rocm/dev-ubuntu-22.04:6.0 AS builder

# Install ROS 2 Humble
RUN apt-get update && apt-get install -y \
    curl gnupg2 lsb-release && \
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      | gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg && \
    echo "deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
      http://packages.ros.org/ros2/ubuntu jammy main" \
      > /etc/apt/sources.list.d/ros2.list && \
    apt-get update && apt-get install -y \
    ros-humble-ros-base \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    ros-humble-vision-msgs \
    python3-pip \
    && rm -rf /var/lib/apt/lists/*

# Install Python dependencies
COPY requirements.txt /tmp/
RUN pip3 install --no-cache-dir -r /tmp/requirements.txt

# Build ROS 2 workspace
WORKDIR /ros2_ws
COPY src/ src/
RUN . /opt/ros/humble/setup.sh && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

# Stage 2: Runtime (smaller image)
FROM rocm/dev-ubuntu-22.04:6.0

# Install ROS 2 runtime only
RUN apt-get update && apt-get install -y \
    curl gnupg2 lsb-release && \
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      | gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg && \
    echo "deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
      http://packages.ros.org/ros2/ubuntu jammy main" \
      > /etc/apt/sources.list.d/ros2.list && \
    apt-get update && apt-get install -y \
    ros-humble-ros-base \
    ros-humble-nav2-bringup \
    python3-pip \
    && rm -rf /var/lib/apt/lists/*

# Copy built workspace from builder
COPY --from=builder /ros2_ws/install /ros2_ws/install
COPY --from=builder /usr/local/lib/python3.10 \
     /usr/local/lib/python3.10

# Copy models and configs
COPY models/ /ros2_ws/models/
COPY config/ /ros2_ws/config/

# Entrypoint script
COPY docker-entrypoint.sh /
RUN chmod +x /docker-entrypoint.sh

WORKDIR /ros2_ws
ENTRYPOINT ["/docker-entrypoint.sh"]
CMD ["ros2", "launch", "my_robot_bringup", "full_robot.launch.py"]
```

### `docker-entrypoint.sh`

```bash
#!/bin/bash
set -e

# Source ROS 2
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash

# Set ROS domain (isolate from other robots)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

# Configure DDS
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///ros2_ws/config/cyclonedds.xml

echo "=== AMD Robot Stack ==="
echo "ROS_DOMAIN_ID: $ROS_DOMAIN_ID"
echo "DDS: $RMW_IMPLEMENTATION"
echo "======================="

exec "$@"
```

### `docker-compose.yml`

```yaml
services:
  robot-core:
    build:
      context: .
      dockerfile: Dockerfile
    container_name: amd-robot
    privileged: true        # Required for hardware access
    network_mode: host      # Share host network for DDS
    
    volumes:
      # GPU access
      - /dev/kfd:/dev/kfd
      - /dev/dri:/dev/dri
      # Persistent data
      - robot_data:/ros2_ws/data
      - ./maps:/ros2_ws/maps
      - ./config:/ros2_ws/config
    
    devices:
      - /dev/video0:/dev/video0    # Camera
      - /dev/ttyUSB0:/dev/ttyUSB0  # LiDAR
      
    environment:
      - ROS_DOMAIN_ID=42
      - DISPLAY=${DISPLAY}
      
    group_add:
      - video    # GPU access
      - render   # GPU access
      
    restart: unless-stopped
    
    command: >
      ros2 launch my_robot_bringup
      full_robot.launch.py
      use_sim_time:=false

  monitoring:
    build:
      context: .
      dockerfile: Dockerfile
    container_name: robot-monitor
    network_mode: host
    environment:
      - ROS_DOMAIN_ID=42
    command: >
      ros2 launch my_robot_monitor
      monitoring.launch.py
    depends_on:
      - robot-core

volumes:
  robot_data:
```

---

## systemd — Auto-Start on Boot

### `robot.service`

```ini
# /etc/systemd/system/robot.service
[Unit]
Description=AMD Robot Stack
After=network-online.target docker.service
Requires=docker.service
Wants=network-online.target

[Service]
Type=simple
User=robot
Group=robot

# Pre-start checks
ExecStartPre=/usr/bin/docker compose -f /opt/robot/docker-compose.yml pull
ExecStartPre=/bin/bash -c 'rocm-smi --showtemp || true'

# Start robot
ExecStart=/usr/bin/docker compose \
    -f /opt/robot/docker-compose.yml \
    up --force-recreate

# Stop gracefully
ExecStop=/usr/bin/docker compose \
    -f /opt/robot/docker-compose.yml \
    down --timeout 30

# Restart policy
Restart=on-failure
RestartSec=10
# Note: StartLimitIntervalSec and StartLimitBurst belong in [Unit] section
# for systemd v230+. Placed here for single-file readability.
StartLimitIntervalSec=300
StartLimitBurst=5

# Resource limits
MemoryMax=8G
CPUQuota=80%

# Logging
StandardOutput=journal
StandardError=journal
SyslogIdentifier=robot

[Install]
WantedBy=multi-user.target
```

### systemd Commands

```bash
# Install and enable
sudo cp robot.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable robot.service
sudo systemctl start robot.service

# Monitor
sudo systemctl status robot.service
sudo journalctl -u robot.service -f  # Live logs

# Manage
sudo systemctl restart robot.service
sudo systemctl stop robot.service
```

---

## CI/CD with GitHub Actions

### `.github/workflows/robot-ci.yml`

```yaml
name: Robot CI/CD

on:
  push:
    branches: [main]
  pull_request:
    branches: [main]

jobs:
  # ---- Job 1: Build and Test ----
  build-and-test:
    runs-on: ubuntu-22.04
    container:
      image: ros:humble
    
    steps:
      - uses: actions/checkout@v4
      
      - name: Install dependencies
        run: |
          apt-get update
          apt-get install -y python3-pip python3-colcon-common-extensions
          pip3 install -r requirements.txt
          rosdep update
          rosdep install --from-paths src --ignore-src -r -y
      
      - name: Build
        run: |
          source /opt/ros/humble/setup.bash
          colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
      
      - name: Test
        run: |
          source /opt/ros/humble/setup.bash
          source install/setup.bash
          colcon test
          colcon test-result --verbose
  
  # ---- Job 2: Build Docker Image ----
  docker-build:
    needs: build-and-test
    runs-on: ubuntu-22.04
    if: github.ref == 'refs/heads/main'
    
    steps:
      - uses: actions/checkout@v4
      
      - name: Set up Docker Buildx
        uses: docker/setup-buildx-action@v3
      
      - name: Login to GitHub Container Registry
        uses: docker/login-action@v3
        with:
          registry: ghcr.io
          username: ${{ github.actor }}
          password: ${{ secrets.GITHUB_TOKEN }}
      
      - name: Build and push
        uses: docker/build-push-action@v5
        with:
          context: .
          push: true
          tags: |
            ghcr.io/${{ github.repository }}:latest
            ghcr.io/${{ github.repository }}:${{ github.sha }}
          cache-from: type=gha
          cache-to: type=gha,mode=max
```

---

## Monitoring & Logging

### `monitoring_stack.yml`

```yaml
# Deploy with: docker compose -f monitoring_stack.yml up -d

services:
  # ---- Prometheus: Metrics Collection ----
  prometheus:
    image: prom/prometheus
    container_name: prometheus
    volumes:
      - ./monitoring/prometheus.yml:/etc/prometheus/prometheus.yml
    ports:
      - "9090:9090"

  # ---- Grafana: Dashboard ----
  grafana:
    image: grafana/grafana
    container_name: grafana
    ports:
      - "3000:3000"
    environment:
      - GF_SECURITY_ADMIN_PASSWORD=robot123
    volumes:
      - ./monitoring/dashboards:/var/lib/grafana/dashboards

  # ---- ROS 2 Metrics Exporter ----
  ros-exporter:
    build:
      context: .
      dockerfile: Dockerfile
    container_name: ros-exporter
    network_mode: host
    command: python3 ros_metrics_exporter.py
```

---

## Production Checklist

```
PRE-DEPLOYMENT:
  □ All tests pass (unit, integration, simulation)
  □ Model accuracy validated on test dataset
  □ Resource usage profiled (CPU, GPU, memory)
  □ Recovery behaviors tested
  □ Emergency stop tested physically
  □ Network configuration verified
  □ DDS discovery tested on target network
  □ Real-time priorities configured

DEPLOYMENT:
  □ Docker image built and tagged
  □ Docker compose configured for hardware
  □ systemd service installed
  □ Auto-restart on failure configured
  □ Log rotation configured
  □ Monitoring dashboards set up

POST-DEPLOYMENT:
  □ System boots and auto-starts
  □ All sensors publishing data
  □ GPU acceleration active (check rocm-smi)
  □ Navigation tested in real environment
  □ Perception accuracy verified in-situ
  □ Battery life meets requirements
  □ Thermal management adequate
  □ 24-hour stability test passed
```

---

## Exercises

### Exercise 1: Blue-Green Deployment
Implement blue-green deployment so you can update the
robot software without downtime:
- Run new version alongside old
- Health check passes → switch traffic
- Problem → instant rollback

### Exercise 2: OTA Updates
Create an over-the-air update system:
- Robot checks for updates every hour
- Downloads new Docker image
- Validates integrity (SHA256)
- Switches to new version

### Exercise 3: Fleet Management
Build a simple fleet management dashboard:
- Track 3+ robots on a map
- Monitor health of each robot
- Send tasks to specific robots
- Collect and aggregate logs

---

## What's Next

Put it all together in a capstone project:

👉 **[Projects](../projects/)**
