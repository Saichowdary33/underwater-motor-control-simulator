# Underwater Motor Control Simulator

A ROS 2 Jazzy-based underwater motor control simulator developed in Python. The project converts velocity commands into motor RPM targets, simulates motor dynamics, applies independent PID controllers, and publishes real-time motor telemetry.

The simulator provides a software framework for testing motor-control behavior in underwater robotic applications without requiring physical motor hardware.

## 1. Project Overview

The system receives velocity commands through `/cmd_vel`, calculates individual left and right motor RPM targets, and simulates motor response using independent PID controllers.

### Key Features

- ROS 2 velocity command subscription.
- Differential-drive motor RPM calculation.
- Independent left and right PID controllers.
- First-order motor response simulation.
- Motor acceleration limiting.
- Command-timeout safety mechanism.
- Real-time motor RPM telemetry.
- Live motor telemetry dashboard.
- Automated performance recording and CSV reporting.
- Unit testing for motor mathematics and PID control.

## 2. Technologies Used

| Technology | Purpose |
|---|---|
| Ubuntu 24.04 | Operating system |
| ROS 2 Jazzy | Robotics middleware |
| Python 3 | Application development |
| rclpy | ROS 2 Python client library |
| geometry_msgs | Velocity command messages |
| std_msgs | Motor telemetry messages |
| pytest | Unit testing |
| Matplotlib | Telemetry visualization |

## 3. System Architecture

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
             Left PID      Right PID
             Controller    Controller
                 |             |
                 v             v
             Motor Model   Motor Model
                 |             |
                 v             v
             Actual RPM    Actual RPM
                 |             |
                 +------+------+
                        |
                        v
                 Motor Telemetry
                        |
              +---------+---------+
              |         |         |
              v         v         v
          /motor/   /motor/   /motor/
          left_rpm right_rpm telemetry
```

## 4. Differential Motor Control

The simulator calculates individual motor velocities using differential-drive kinematics.

For linear velocity \(v\), angular velocity \(\omega\), and wheel separation \(L\):

\[
v_L = v - \frac{\omega L}{2}
\]

\[
v_R = v + \frac{\omega L}{2}
\]

Motor RPM is calculated using:

\[
RPM = \frac{v \times 60}{2\pi r}
\]

Where:
- \(v\) = individual motor linear velocity
- \(r\) = propulsor radius

## 5. PID Motor Control

Independent PID controllers regulate the left and right motor responses.

The controller uses:

\[
u(t)=K_p e(t)+K_i\int e(t)dt+K_d\frac{de(t)}{dt}
\]

Configured PID gains:

| Parameter | Value |
|---|---:|
| Proportional (Kp) | 2.0 |
| Integral (Ki) | 0.5 |
| Derivative (Kd) | 0.05 |

Additional control mechanisms include integral limiting, output limiting, acceleration limiting, and derivative filtering.

## 6. ROS 2 Topics

| Topic | Message Type | Purpose |
|---|---|---|
| `/cmd_vel` | geometry_msgs/msg/Twist | Velocity commands |
| `/motor/left_rpm` | std_msgs/msg/Float32 | Left motor RPM |
| `/motor/right_rpm` | std_msgs/msg/Float32 | Right motor RPM |
| `/motor/telemetry` | std_msgs/msg/Float32MultiArray | Motor target and actual RPM |
| `/motor/left_drive` | std_msgs/msg/Float32 | Left motor drive output |
| `/motor/right_drive` | std_msgs/msg/Float32 | Right motor drive output |

The telemetry array contains:

1. Left actual RPM
2. Right actual RPM
3. Left target RPM
4. Right target RPM

## 7. Installation and Execution

### Prerequisites

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3

### Clone the Repository

```bash
git clone https://github.com/Saichowdary33/underwater-motor-control-simulator.git
cd underwater-motor-control-simulator
```

### Build the Package

```bash
source /opt/ros/jazzy/setup.bash

cd ~/underwater_ws

colcon build --packages-select underwater_motor_sim

source install/setup.bash
```

### Launch the Simulator

```bash
ros2 launch underwater_motor_sim motor_sim.launch.py
```

### Send a Forward Velocity Command

```bash
ros2 topic pub -r 10 --times 100 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.0}}"
```

### Run the Performance Recorder

```bash
python3 ~/underwater_ws/src/underwater_motor_sim/scripts/motor_performance_test.py
```

Press `Ctrl+C` after the test to analyze the recorded performance and save the CSV report.

### Run the Live Dashboard

```bash
python3 ~/underwater_ws/src/underwater_motor_sim/scripts/motor_telemetry_plot.py
```

## 8. Performance Benchmark Results

The simulator was evaluated using forward, reverse, left-turn, and right-turn velocity commands.

| Test | Tracking Accuracy | Rise Time | Settling Time | Overshoot |
|---|---:|---:|---:|---:|
| Forward | 99.56% | 0.261 s | 0.400 s | 1.97% |
| Reverse | 99.56% | 0.260 s | 0.400 s | 1.98% |
| Left turn | 99.62% | 0.221 s | 0.380 s | 1.67% |
| Right turn | 99.63% | 0.220 s | 0.380 s | 1.66% |

### Command-Timeout Validation

The command-timeout safety mechanism was tested by stopping velocity command publication.

Observed telemetry after the timeout:

| Parameter | Value |
|---|---:|
| Left target RPM | 0.0 |
| Right target RPM | 0.0 |
| Left actual RPM | Approximately 0 RPM |
| Right actual RPM | Approximately 0 RPM |

The measured actual motor speeds returned to effectively zero.

### Benchmark Data

The recorded benchmark CSV files are available in the `results/` directory:

- `motor_test_1797880398.csv` — Forward
- `motor_test_1797880531.csv` — Reverse
- `motor_test_1797880599.csv` — Left turn
- `motor_test_1797880660.csv` — Right turn

**Note:** These measurements represent simulated motor performance, not physical underwater motor testing.

## 9. Testing

The project includes automated tests for motor mathematics and PID controller behavior.

Run the package tests using:

```bash
cd ~/underwater_ws

source /opt/ros/jazzy/setup.bash

colcon test --packages-select underwater_motor_sim

colcon test-result --verbose
```

The previously executed test suite reported 14 tests, with 13 passing and 1 skipped.

## 10. Project Structure

```text
underwater_motor_sim/
│
├── config/
│   └── motor_params.yaml
│
├── launch/
│   └── motor_sim.launch.py
│
├── scripts/
│   ├── motor_performance_test.py
│   └── motor_telemetry_plot.py
│
├── results/
│   ├── motor_test_1797880398.csv
│   ├── motor_test_1797880531.csv
│   ├── motor_test_1797880599.csv
│   └── motor_test_1797880660.csv
│
├── test/
│   ├── test_motor_math.py
│   ├── test_pid_controller.py
│   ├── test_copyright.py
│   ├── test_flake8.py
│   └── test_pep257.py
│
├── underwater_motor_sim/
│   ├── __init__.py
│   └── motor_controller.py
│
├── package.xml
├── setup.py
├── setup.cfg
└── README.md
```

## 11. Limitations and Future Improvements

Current implementation focuses on software-level motor-control simulation.

Potential future improvements:

- Integration with physical underwater thrusters.
- Hardware-in-the-loop testing.
- More realistic underwater hydrodynamic modeling.
- Thruster response characterization.
- Integration with a complete underwater vehicle simulation.
- Testing with real motor drivers and embedded controllers.

## 12. Author

**Sai Kumar Bollineni**

GitHub: https://github.com/Saichowdary33

Project: [Underwater Motor Control Simulator](https://github.com/Saichowdary33/underwater-motor-control-simulator)

---

Developed as a ROS 2-based motor-control simulation project for underwater robotics applications.
