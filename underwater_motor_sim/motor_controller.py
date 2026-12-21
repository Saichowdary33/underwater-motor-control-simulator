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
    left_velocity = linear_x - (angular_z * separation / 2.0)
    right_velocity = linear_x + (angular_z * separation / 2.0)

    conversion = 60.0 / (2.0 * math.pi * radius)

    left_rpm = left_velocity * conversion
    right_rpm = right_velocity * conversion

    return left_rpm, right_rpm


class MotorController(Node):

    def __init__(self):
        super().__init__('underwater_motor_controller')

        # Motor configuration parameters
        self.declare_parameter('wheel_separation', 0.40)
        self.declare_parameter('propulsor_radius', 0.10)
        self.declare_parameter('max_rpm', 300.0)
        self.declare_parameter('time_constant', 0.35)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('command_timeout', 0.50)
        self.declare_parameter('max_acceleration', 500.0)

        # Read configuration parameters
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

        # Validate parameters
        if self.separation <= 0 or self.radius <= 0:
            raise ValueError('Separation and radius must be positive')

        if self.max_rpm <= 0 or self.time_constant <= 0:
            raise ValueError('RPM limit and time constant must be positive')

        if self.publish_rate <= 0 or self.command_timeout <= 0:
            raise ValueError('Publish rate and timeout must be positive')

        if self.max_acceleration <= 0:
            raise ValueError('Maximum acceleration must be positive')

        # Motor states
        self.target_left_rpm = 0.0
        self.target_right_rpm = 0.0

        self.actual_left_rpm = 0.0
        self.actual_right_rpm = 0.0

        self.last_command_time = time.monotonic()
        self.last_update_time = time.monotonic()

        # Subscribe to velocity commands
        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Individual motor RPM publishers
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

        # Combined motor telemetry publisher
        self.telemetry_pub = self.create_publisher(
            Float32MultiArray,
            '/motor/telemetry',
            10
        )

        # Motor simulation timer
        self.timer = self.create_timer(
            1.0 / self.publish_rate,
            self.update_motors
        )

        self.get_logger().info(
            'Underwater Motor Controller initialized successfully!'
        )

        self.get_logger().info('Listening to /cmd_vel')
        self.get_logger().info('Publishing motor RPM telemetry')
        self.get_logger().info(
            f'Maximum motor RPM: {self.max_rpm}'
        )
        self.get_logger().info(
            f'Maximum acceleration: {self.max_acceleration} RPM/s'
        )

    def cmd_vel_callback(self, msg):
        """Convert incoming velocity commands into motor RPM."""
        linear_velocity = msg.linear.x
        angular_velocity = msg.angular.z

        left_rpm, right_rpm = velocity_to_rpm(
            linear_velocity,
            angular_velocity,
            self.separation,
            self.radius
        )

        # Apply maximum RPM limits
        self.target_left_rpm = clamp(
            left_rpm, -self.max_rpm, self.max_rpm
        )

        self.target_right_rpm = clamp(
            right_rpm, -self.max_rpm, self.max_rpm
        )

        self.last_command_time = time.monotonic()

    def update_motors(self):
        """Simulate motor response and publish RPM telemetry."""
        current_time = time.monotonic()

        dt = max(
            0.0,
            current_time - self.last_update_time
        )

        self.last_update_time = current_time

        # Stop motors if command timeout is exceeded
        if current_time - self.last_command_time > self.command_timeout:
            self.target_left_rpm = 0.0
            self.target_right_rpm = 0.0

        # First-order motor response model
        alpha = 1.0 - math.exp(-dt / self.time_constant)

        # Maximum RPM change allowed per update
        max_rpm_change = self.max_acceleration * dt

        left_change = alpha * (
            self.target_left_rpm - self.actual_left_rpm
        )

        right_change = alpha * (
            self.target_right_rpm - self.actual_right_rpm
        )

        # Apply acceleration and deceleration limits
        left_change = clamp(
            left_change,
            -max_rpm_change,
            max_rpm_change
        )

        right_change = clamp(
            right_change,
            -max_rpm_change,
            max_rpm_change
        )

        # Update actual motor RPM
        self.actual_left_rpm += left_change
        self.actual_right_rpm += right_change

        # Left motor telemetry
        left_msg = Float32()
        left_msg.data = float(self.actual_left_rpm)

        # Right motor telemetry
        right_msg = Float32()
        right_msg.data = float(self.actual_right_rpm)

        # Combined telemetry:
        # [left actual, right actual, left target, right target]
        telemetry_msg = Float32MultiArray()

        telemetry_msg.data = [
            float(self.actual_left_rpm),
            float(self.actual_right_rpm),
            float(self.target_left_rpm),
            float(self.target_right_rpm)
        ]

        # Publish telemetry
        self.left_pub.publish(left_msg)
        self.right_pub.publish(right_msg)
        self.telemetry_pub.publish(telemetry_msg)


def main(args=None):
    """Start the ROS 2 motor controller node."""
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
