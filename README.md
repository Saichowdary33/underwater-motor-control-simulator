# Underwater Robotics Motor Control Simulator

A ROS 2 Jazzy-based motor control firmware simulator and communication bridge for underwater robotics applications.

This project receives velocity commands through ROS 2, converts them into left and right propulsor RPM targets, simulates motor response dynamics, and publishes real-time motor telemetry.

## 1. Project Overview

The simulator represents a simplified differential-thrust propulsion system for an underwater robotic vehicle.

It provides a software environment to test motor command conversion, RPM limits, acceleration constraints, motor response behavior, and command timeout safety without requiring physical motors or ESC hardware.

## 2. Features

- ROS 2 Jazzy integration.
- Velocity command subscription using `/cmd_vel`.
- Linear and angular velocity to motor RPM conversion.
- Differential-thrust control model.
- Independent left and right motor simulation.
- Configurable maximum RPM.
- First-order motor response model.
- Maximum motor acceleration limiting.
- Command timeout and automatic stopping.
- Real-time motor telemetry publishing at 50 Hz.
- YAML-based motor configuration.
- Automated unit and code-quality tests.

## 3. System Requirements

| Component | Requirement |
|---|---|
| Operating System | Ubuntu 24.04 |
| ROS 2 | Jazzy |
| Python | 3.12 |
| Build System | colcon |
| Testing | pytest |

## 4. Project Architecture

```text
Velocity Command
       |
       v
   /cmd_vel
       |
       v
 ROS 2 Motor Controller
       |
       v
 Velocity-to-RPM Conversion
       |
       v
 Maximum RPM Limiting
       |
       v
 Motor Response Simulation
       |
       v
 Acceleration Limiting
       |
       v
 Left and Right Motor RPM
       |
       v
 ROS 2 Telemetry Publishing
       |
       +---- /motor/left_rpm
       |
       +---- /motor/right_rpm
       |
       +---- /motor/telemetry
```

## 5. Project Structure

```text
underwater_motor_sim/
├── config/
│   └── motor_params.yaml
├── launch/
│   └── motor_sim.launch.py
├── resource/
│   └── underwater_motor_sim
├── test/
│   ├── test_copyright.py
│   ├── test_flake8.py
│   ├── test_motor_math.py
│   └── test_pep257.py
├── underwater_motor_sim/
│   ├── __init__.py
│   └── motor_controller.py
├── package.xml
├── setup.cfg
├── setup.py
├── LICENSE
└── README.md
```

## 6. Installation and Build

Source ROS 2:

```bash
source /opt/ros/jazzy/setup.bash
```

Navigate to the workspace:

```bash
cd ~/underwater_ws
```

Build the package:

```bash
colcon build --packages-select underwater_motor_sim
```

Source the workspace:

```bash
source install/setup.bash
```

Verify package availability:

```bash
ros2 pkg list | grep underwater_motor_sim
```

## 7. Run the Simulator

Launch the motor controller:

```bash
ros2 launch underwater_motor_sim motor_sim.launch.py
```

The node subscribes to `/cmd_vel` and publishes motor RPM telemetry.

## 8. Send Velocity Commands

Open another terminal and source ROS 2 and the workspace.

**Forward movement:**

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.0}}"
```

**Reverse movement:**

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: -0.5}, angular: {z: 0.0}}"
```

**Turning movement:**

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.5}}"
```

Stop publishing commands using `Ctrl+C`. After the configured command timeout, the simulated motors return toward zero RPM.

## 9. ROS 2 Topics

| Topic | Message Type | Description |
|---|---|---|
| `/cmd_vel` | geometry_msgs/msg/Twist | Incoming velocity commands |
| `/motor/left_rpm` | std_msgs/msg/Float32 | Actual left motor RPM |
| `/motor/right_rpm` | std_msgs/msg/Float32 | Actual right motor RPM |
| `/motor/telemetry` | std_msgs/msg/Float32MultiArray | Combined motor telemetry |

### Telemetry Format

The combined telemetry array contains:

```text
[
  left_actual_rpm,
  right_actual_rpm,
  left_target_rpm,
  right_target_rpm
]
```

Monitor telemetry:

```bash
ros2 topic echo /motor/telemetry
```

Monitor individual motors:

```bash
ros2 topic echo /motor/left_rpm
ros2 topic echo /motor/right_rpm
```

Inspect available topics:

```bash
ros2 topic list
```

## 10. Motor Configuration

Configuration is stored in:

`config/motor_params.yaml`

| Parameter | Default Value | Description |
|---|---:|---|
| wheel_separation | 0.40 m | Distance between propulsion units |
| propulsor_radius | 0.10 m | Effective propulsor radius |
| max_rpm | 300 RPM | Maximum motor speed |
| time_constant | 0.35 s | Motor response time constant |
| publish_rate | 50 Hz | Telemetry publishing frequency |
| command_timeout | 0.50 s | Velocity command timeout |
| max_acceleration | 500 RPM/s | Maximum RPM change per second |

## 11. Motor Control Mathematics

The simulator converts linear and angular velocity commands into individual motor velocities.

Left motor linear velocity:

```text
V_left = V_linear - (W_angular × L / 2)
```

Right motor linear velocity:

```text
V_right = V_linear + (W_angular × L / 2)
```

Conversion from linear velocity to RPM:

```text
RPM = V × 60 / (2 × π × R)
```

Where:

- `V` = Linear velocity of the propulsion unit.
- `W` = Angular velocity.
- `L` = Separation between propulsion units.
- `R` = Effective propulsor radius.

The calculated RPM targets are constrained by the configured maximum RPM.

A first-order response model simulates gradual motor speed changes, while acceleration limiting constrains the rate of RPM change.

## 12. Automated Testing

Run the direct Python test suite:

```bash
cd ~/underwater_ws/src/underwater_motor_sim
python3 -m pytest test/ -v
```

Run the ROS 2 package tests:

```bash
cd ~/underwater_ws
source /opt/ros/jazzy/setup.bash

colcon test --packages-select underwater_motor_sim --python-testing pytest

colcon test-result --verbose
```

### Verified Test Results

```text
Summary: 8 tests, 0 errors, 0 failures, 1 skipped
```

Seven tests passed, and one copyright test was skipped.

Test coverage includes:

- Zero velocity conversion.
- Forward motion.
- Turning motion.
- Reverse motion.
- RPM clamping.
- Python code-style checks.
- Documentation-style checks.

## 13. Current Limitations

- Uses a simplified differential-thrust propulsion model.
- Does not communicate with physical motors or ESC hardware.
- Does not yet include a complete underwater hydrodynamic model.
- Does not implement vehicle-specific thruster allocation.
- Motor parameters require calibration for real hardware applications.

## 14. Future Development

Planned improvements include:

- Multi-thruster allocation for ROV configurations.
- PID-based motor speed control.
- ESC communication interface.
- Motor fault detection and diagnostics.
- Gazebo-based underwater vehicle simulation.
- ROS 2 diagnostic monitoring.
- Hardware-in-the-loop testing.

## 15. License

This project is licensed under the MIT License.

