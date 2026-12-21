# Underwater Robotics Motor Control Simulator

A ROS 2 Jazzy-based motor control simulator designed for underwater
robotics applications. It converts velocity commands into left and
right propulsor RPM commands and publishes real-time motor telemetry.

## Features

- ROS 2 Jazzy integration
- Velocity-to-motor RPM conversion
- Differential thrust control model
- Configurable motor parameters
- Maximum RPM limiting
- First-order motor response simulation
- Command timeout safety behavior
- Real-time motor telemetry at 50 Hz
- Automated Python unit tests

## System Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3.12
- colcon
- pytest

## Project Structure

```text
underwater_motor_sim/
├── config/
│   └── motor_params.yaml
├── launch/
│   └── motor_sim.launch.py
├── test/
│   └── test_motor_math.py
├── underwater_motor_sim/
│   ├── __init__.py
│   └── motor_controller.py
├── package.xml
├── setup.py
└── README.md
```

## Installation

Source ROS 2:

```bash
source /opt/ros/jazzy/setup.bash
```

Build the workspace:

```bash
cd ~/underwater_ws
colcon build --symlink-install
source install/setup.bash
```

## Run the Simulator

```bash
ros2 launch underwater_motor_sim motor_sim.launch.py
```

## Send Velocity Commands

Forward movement:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
```

Turning movement:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.2}}"
```

Reverse movement:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: -0.3}}"
```

## ROS 2 Topics

| Topic | Message Type | Purpose |
|---|---|---|
| /cmd_vel | geometry_msgs/msg/Twist | Velocity commands |
| /motor/left_rpm | std_msgs/msg/Float32 | Left motor RPM |
| /motor/right_rpm | std_msgs/msg/Float32 | Right motor RPM |
| /motor/telemetry | std_msgs/msg/Float32MultiArray | Motor telemetry |

Telemetry array:

```text
[left_actual_rpm, right_actual_rpm,
 left_target_rpm, right_target_rpm]
```

## Motor Parameters

| Parameter | Default |
|---|---:|
| Wheel separation | 0.40 m |
| Propulsor radius | 0.10 m |
| Maximum RPM | 300 |
| Motor time constant | 0.35 s |
| Publish rate | 50 Hz |
| Command timeout | 0.50 s |

## Automated Testing

Run:

```bash
python3 -m pytest -v test/test_motor_math.py
```

Current test results: **5 passed**

Tests cover:
- Zero velocity
- Forward movement
- Turning movement
- Reverse movement
- RPM clamping

## Limitations

This project currently uses a simplified differential-thrust model.
Real underwater vehicles require vehicle-specific thruster allocation,
calibration, and consideration of hydrodynamic forces.

This is a software simulator and is not directly connected to physical
motors or ESC hardware.

## Future Improvements

- Thruster allocation matrix for ROV configurations
- ESC communication interface
- Motor fault detection
- PID-based motor speed control
- Gazebo underwater simulation
- ROS 2 diagnostics and monitoring

## License

MIT License
