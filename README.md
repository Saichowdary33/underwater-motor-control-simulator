# Underwater Motor Control Simulator

A ROS 2 Jazzy-based underwater motor control simulator developed in Python. This project converts velocity commands into motor RPM targets, simulates motor response, implements independent PID controllers, and publishes real-time motor telemetry.

## Project Overview

The simulator provides a basic motor-control and ROS 2 communication framework for underwater robotics development.

It supports:
- ROS 2 velocity command subscription.
- Differential motor RPM calculation.
- Independent left and right PID controllers.
- First-order motor response simulation.
- Acceleration limiting.
- Command timeout safety.
- Real-time motor RPM telemetry.
- Automated unit testing.

## Technologies Used

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3
- rclpy
- geometry_msgs
- std_msgs
- pytest

## Architecture

```text
             ROS 2 Application
                    |
                    v
                 /cmd_vel
                    |
                    v
          Velocity-to-RPM Converter
                    |
                    v
            Target RPM Calculation
                    |
             +------+------+
             |             |
             v             v
        Left PID       Right PID
        Controller     Controller
             |             |
             v             v
        Motor Model    Motor Model
             |             |
             v             v
        Actual RPM     Actual RPM
             |             |
             +------+------+
                    |
                    v
             Motor Telemetry
                    |
        +-----------+-----------+
        |           |           |
        v           v           v
    /motor/     /motor/     /motor/
    left_rpm   right_rpm   telemetry

##Package Structure

underwater_motor_sim/
├── config/
│   └── motor_params.yaml
├── launch/
│   └── motor_sim.launch.py
├── test/
│   ├── test_motor_math.py
│   ├── test_pid_controller.py
│   ├── test_copyright.py
│   ├── test_flake8.py
│   └── test_pep257.py
├── underwater_motor_sim/
│   ├── __init__.py
│   ├── motor_controller.py
│   └── motor_controller_backup.py
├── package.xml
├── setup.py
├── setup.cfg
└── README.md
