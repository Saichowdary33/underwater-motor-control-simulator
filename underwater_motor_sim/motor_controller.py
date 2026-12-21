import math
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray


def clamp(value, minimum, maximum):
    """Limit a value within the specified range."""
    return max(minimum, min(value, maximum))


def velocity_to_rpm(linear_x, angular_z, separation, radius):
    """Convert linear and angular velocity into motor RPM."""
    left_velocity = linear_x - angular_z * separation / 2.0
    right_velocity = linear_x + angular_z * separation / 2.0

    conversion = 60.0 / (2.0 * math.pi * radius)

    return (
        left_velocity * conversion,
        right_velocity * conversion
    )


class PIDController:
    """PID controller with integral limiting and derivative filtering."""

    def __init__(
        self,
        kp,
        ki,
        kd,
        integral_limit,
        output_limit,
        derivative_filter
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = integral_limit
        self.output_limit = output_limit
        self.derivative_filter = derivative_filter

        self.integral = 0.0
        self.previous_error = 0.0
        self.filtered_derivative = 0.0
        self.initialized = False

    def reset(self):
        """Reset PID internal state."""
        self.integral = 0.0
        self.previous_error = 0.0
        self.filtered_derivative = 0.0
        self.initialized = False

    def update(self, setpoint, measured, dt):
        """Calculate PID correction from target and measured RPM."""
        if dt <= 0.0:
            return 0.0

        error = setpoint - measured

        if self.initialized:
            derivative = (
                error - self.previous_error
            ) / dt
        else:
            derivative = 0.0
            self.initialized = True

        self.filtered_derivative += (
            self.derivative_filter
            * (derivative - self.filtered_derivative)
        )

        proposed_integral = clamp(
            self.integral + error * dt,
            -self.integral_limit,
            self.integral_limit
        )

        raw_output = (
            self.kp * error
            + self.ki * proposed_integral
            + self.kd * self.filtered_derivative
        )

        output = clamp(
            raw_output,
            -self.output_limit,
            self.output_limit
        )

        # Conditional integration for anti-windup.
        if (
            raw_output == output
            or (raw_output > output and error < 0.0)
            or (raw_output < output and error > 0.0)
        ):
            self.integral = proposed_integral

        self.previous_error = error

        return output


class MotorController(Node):

    def __init__(self):
        super().__init__('underwater_motor_controller')

        # Motor configuration
        self.declare_parameter('wheel_separation', 0.40)
        self.declare_parameter('propulsor_radius', 0.10)
        self.declare_parameter('max_rpm', 300.0)
        self.declare_parameter('time_constant', 0.35)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('command_timeout', 0.50)
        self.declare_parameter('max_acceleration', 500.0)

        # PID configuration
        self.declare_parameter('pid_kp', 2.0)
        self.declare_parameter('pid_ki', 0.5)
        self.declare_parameter('pid_kd', 0.05)
        self.declare_parameter('integral_limit', 100.0)
        self.declare_parameter('pid_output_limit', 300.0)
        self.declare_parameter('derivative_filter', 0.1)

        # Read motor parameters
        self.separation = float(
            self.get_parameter('wheel_separation').value
        )
        self.radius = float(
            self.get_parameter('propulsor_radius').value
        )
        self.max_rpm = float(
            self.get_parameter('max_rpm').value
        )
        self.time_constant = float(
            self.get_parameter('time_constant').value
        )
        self.publish_rate = float(
            self.get_parameter('publish_rate').value
        )
        self.command_timeout = float(
            self.get_parameter('command_timeout').value
        )
        self.max_acceleration = float(
            self.get_parameter('max_acceleration').value
        )

        # Read PID parameters
        kp = float(self.get_parameter('pid_kp').value)
        ki = float(self.get_parameter('pid_ki').value)
        kd = float(self.get_parameter('pid_kd').value)

        integral_limit = float(
            self.get_parameter('integral_limit').value
        )
        output_limit = float(
            self.get_parameter('pid_output_limit').value
        )
        derivative_filter = float(
            self.get_parameter('derivative_filter').value
        )

        # Validate configuration
        positive_values = [
            self.separation,
            self.radius,
            self.max_rpm,
            self.time_constant,
            self.publish_rate,
            self.command_timeout,
            self.max_acceleration,
            output_limit
        ]

        if any(value <= 0.0 for value in positive_values):
            raise ValueError('Motor parameters must be positive')

        if integral_limit < 0.0:
            raise ValueError('Integral limit cannot be negative')

        if min(kp, ki, kd) < 0.0:
            raise ValueError('PID gains cannot be negative')

        if not 0.0 <= derivative_filter <= 1.0:
            raise ValueError(
                'Derivative filter must be between 0 and 1'
            )

        # Motor target and actual RPM
        self.target_left_rpm = 0.0
        self.target_right_rpm = 0.0

        self.actual_left_rpm = 0.0
        self.actual_right_rpm = 0.0

        # PID drive outputs
        self.left_drive = 0.0
        self.right_drive = 0.0

        # Independent PID controllers
        self.left_pid = PIDController(
            kp, ki, kd,
            integral_limit,
            output_limit,
            derivative_filter
        )

        self.right_pid = PIDController(
            kp, ki, kd,
            integral_limit,
            output_limit,
            derivative_filter
        )

        self.last_command_time = time.monotonic()
        self.last_update_time = time.monotonic()

        # Velocity command subscriber
        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Motor RPM publishers
        self.left_pub = self.create_publisher(
            Float32,
            '/motor/left_rpm',
            10
        )

        self.right_pub = self.create_publisher(
            Float32,
            '/motor/right_rpm',
            10
        )

        # Combined telemetry publisher
        self.telemetry_pub = self.create_publisher(
            Float32MultiArray,
            '/motor/telemetry',
            10
        )

        # PID drive publishers
        self.left_drive_pub = self.create_publisher(
            Float32,
            '/motor/left_drive',
            10
        )

        self.right_drive_pub = self.create_publisher(
            Float32,
            '/motor/right_drive',
            10
        )

        # Motor update timer
        self.timer = self.create_timer(
            1.0 / self.publish_rate,
            self.update_motors
        )

        self.get_logger().info(
            'Underwater PID Motor Controller initialized!'
        )
        self.get_logger().info('Listening to /cmd_vel')
        self.get_logger().info('PID control enabled for both motors')
        self.get_logger().info(
            f'PID gains: Kp={kp}, Ki={ki}, Kd={kd}'
        )

    def cmd_vel_callback(self, msg):
        """Convert velocity commands into target motor RPM."""
        left_rpm, right_rpm = velocity_to_rpm(
            msg.linear.x,
            msg.angular.z,
            self.separation,
            self.radius
        )

        self.target_left_rpm = clamp(
            left_rpm,
            -self.max_rpm,
            self.max_rpm
        )

        self.target_right_rpm = clamp(
            right_rpm,
            -self.max_rpm,
            self.max_rpm
        )

        self.last_command_time = time.monotonic()

    def update_motors(self):
        """Run PID control and publish motor telemetry."""
        current_time = time.monotonic()

        dt = current_time - self.last_update_time
        self.last_update_time = current_time

        if dt <= 0.0:
            return

        # Safety timeout
        if (
            current_time - self.last_command_time
            > self.command_timeout
        ):
            self.target_left_rpm = 0.0
            self.target_right_rpm = 0.0

        # Calculate independent PID corrections
        self.left_drive = self.left_pid.update(
            self.target_left_rpm,
            self.actual_left_rpm,
            dt
        )

        self.right_drive = self.right_pid.update(
            self.target_right_rpm,
            self.actual_right_rpm,
            dt
        )

        # Feedforward target RPM plus PID correction
        left_desired_rpm = clamp(
            self.target_left_rpm + self.left_drive,
            -self.max_rpm,
            self.max_rpm
        )

        right_desired_rpm = clamp(
            self.target_right_rpm + self.right_drive,
            -self.max_rpm,
            self.max_rpm
        )

        # First-order motor response
        alpha = 1.0 - math.exp(
            -dt / self.time_constant
        )

        # Maximum allowed RPM change
        max_change = self.max_acceleration * dt

        left_change = clamp(
            alpha * (
                left_desired_rpm - self.actual_left_rpm
            ),
            -max_change,
            max_change
        )

        right_change = clamp(
            alpha * (
                right_desired_rpm - self.actual_right_rpm
            ),
            -max_change,
            max_change
        )

        # Update actual motor RPM
        self.actual_left_rpm = clamp(
            self.actual_left_rpm + left_change,
            -self.max_rpm,
            self.max_rpm
        )

        self.actual_right_rpm = clamp(
            self.actual_right_rpm + right_change,
            -self.max_rpm,
            self.max_rpm
        )

        # Publish left RPM
        left_msg = Float32()
        left_msg.data = float(self.actual_left_rpm)
        self.left_pub.publish(left_msg)

        # Publish right RPM
        right_msg = Float32()
        right_msg.data = float(self.actual_right_rpm)
        self.right_pub.publish(right_msg)

        # Combined telemetry:
        # [left actual, right actual, left target, right target]
        telemetry = Float32MultiArray()
        telemetry.data = [
            float(self.actual_left_rpm),
            float(self.actual_right_rpm),
            float(self.target_left_rpm),
            float(self.target_right_rpm)
        ]
        self.telemetry_pub.publish(telemetry)

        # Publish PID drive corrections
        left_drive_msg = Float32()
        left_drive_msg.data = float(self.left_drive)
        self.left_drive_pub.publish(left_drive_msg)

        right_drive_msg = Float32()
        right_drive_msg.data = float(self.right_drive)
        self.right_drive_pub.publish(right_drive_msg)


def main(args=None):
    """Start the ROS 2 PID motor controller."""
    rclpy.init(args=args)

    node = MotorController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
