#!/usr/bin/env python3

import time
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation


class MotorTelemetryPlot(Node):

    def __init__(self):
        super().__init__('motor_telemetry_plot')

        self.start_time = time.time()

        self.timestamps = deque(maxlen=200)
        self.left_actual = deque(maxlen=200)
        self.right_actual = deque(maxlen=200)
        self.left_target = deque(maxlen=200)
        self.right_target = deque(maxlen=200)
        self.left_drive = deque(maxlen=200)
        self.right_drive = deque(maxlen=200)

        self.create_subscription(
            Float32MultiArray,
            '/motor/telemetry',
            self.telemetry_callback,
            10
        )

        self.create_subscription(
            Float32,
            '/motor/left_drive',
            self.left_drive_callback,
            10
        )

        self.create_subscription(
            Float32,
            '/motor/right_drive',
            self.right_drive_callback,
            10
        )

        self.get_logger().info('Motor telemetry dashboard connected.')

    def telemetry_callback(self, msg):
        if len(msg.data) < 4:
            return

        elapsed = time.time() - self.start_time

        self.timestamps.append(elapsed)
        self.left_actual.append(msg.data[0])
        self.right_actual.append(msg.data[1])
        self.left_target.append(msg.data[2])
        self.right_target.append(msg.data[3])

    def left_drive_callback(self, msg):
        self.left_drive.append(msg.data)

    def right_drive_callback(self, msg):
        self.right_drive.append(msg.data)


def main():
    rclpy.init()
    node = MotorTelemetryPlot()

    fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    fig.suptitle('Underwater Motor Control - Live Telemetry', fontsize=15)

    left_target_line, = axes[0].plot([], [], '--', label='Target RPM')
    left_actual_line, = axes[0].plot([], [], label='Actual RPM')

    right_target_line, = axes[1].plot([], [], '--', label='Target RPM')
    right_actual_line, = axes[1].plot([], [], label='Actual RPM')

    left_pid_line, = axes[2].plot([], [], label='Left PID correction')
    right_pid_line, = axes[2].plot([], [], label='Right PID correction')

    axes[0].set_title('Left Motor')
    axes[1].set_title('Right Motor')
    axes[2].set_title('PID Controller Output')

    axes[0].set_ylabel('RPM')
    axes[1].set_ylabel('RPM')
    axes[2].set_ylabel('Correction')
    axes[2].set_xlabel('Time (seconds)')

    for ax in axes:
        ax.grid(True)
        ax.legend(loc='upper left')

    status = fig.text(0.5, 0.01, 'Waiting for motor telemetry...',
                      ha='center')

    def update(frame):
        rclpy.spin_once(node, timeout_sec=0.0)

        if not node.timestamps:
            return (
                left_target_line, left_actual_line,
                right_target_line, right_actual_line,
                left_pid_line, right_pid_line, status
            )

        t = list(node.timestamps)

        left_target_line.set_data(t, list(node.left_target))
        left_actual_line.set_data(t, list(node.left_actual))

        right_target_line.set_data(t, list(node.right_target))
        right_actual_line.set_data(t, list(node.right_actual))

        pid_time = t[-len(node.left_drive):] if node.left_drive else []
        left_pid_line.set_data(pid_time, list(node.left_drive))

        right_pid_time = (
            t[-len(node.right_drive):] if node.right_drive else []
        )
        right_pid_line.set_data(
            right_pid_time, list(node.right_drive)
        )

        for ax in axes:
            ax.relim()
            ax.autoscale_view()

        left_error = node.left_target[-1] - node.left_actual[-1]
        right_error = node.right_target[-1] - node.right_actual[-1]

        status.set_text(
            f'Left tracking error: {left_error:.2f} RPM   |   '
            f'Right tracking error: {right_error:.2f} RPM'
        )

        return (
            left_target_line, left_actual_line,
            right_target_line, right_actual_line,
            left_pid_line, right_pid_line, status
        )

    animation = FuncAnimation(
        fig, update, interval=100, blit=False, cache_frame_data=False
    )

    try:
        plt.tight_layout(rect=[0, 0.04, 1, 0.95])
        plt.show()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
