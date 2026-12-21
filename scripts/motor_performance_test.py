#!/usr/bin/env python3

import csv
import os
import time
import statistics

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class MotorPerformanceTest(Node):

    def __init__(self):
        super().__init__('motor_performance_test')

        self.start_time = time.monotonic()
        self.samples = []

        self.subscription = self.create_subscription(
            Float32MultiArray,
            '/motor/telemetry',
            self.callback,
            10
        )

        self.get_logger().info('Recording motor telemetry...')
        self.get_logger().info(
            'Press Ctrl+C after the test to analyse results.'
        )

    def callback(self, msg):
        if len(msg.data) < 4:
            return

        elapsed = time.monotonic() - self.start_time

        self.samples.append([
            elapsed,
            float(msg.data[0]),
            float(msg.data[1]),
            float(msg.data[2]),
            float(msg.data[3])
        ])


def analyse_motor(times, actual, target, motor_name):

    active = [
        i for i, value in enumerate(target)
        if abs(value) > 1.0
    ]

    if len(active) < 2:
        print(f'{motor_name}: No active motor command found.')
        return

    start = active[0]
    end = active[-1] + 1

    times = times[start:end]
    actual = actual[start:end]
    target = target[start:end]

    final_target = statistics.mean(target[-min(20, len(target)):])

    magnitude = abs(final_target)

    if magnitude < 1.0:
        print(f'{motor_name}: Target RPM too small to analyse.')
        return

    sign = 1 if final_target > 0 else -1
    normalized = [sign * value for value in actual]

    def crossing_time(level):
        for i, value in enumerate(normalized):
            if value >= level * magnitude:
                return times[i]
        return None

    t10 = crossing_time(0.10)
    t90 = crossing_time(0.90)

    rise_time = (
        t90 - t10
        if t10 is not None and t90 is not None
        else None
    )

    tolerance = 0.02 * magnitude
    settling_window = 0.5
    settled_time = None

    # Require continuous stability within ±2% for 0.5 seconds.
    for i in range(len(actual)):

        window_end = i

        while (
            window_end < len(actual)
            and times[window_end] - times[i] < settling_window
        ):
            window_end += 1

        if window_end >= len(actual):
            break

        stable = all(
            abs(normalized[j] - magnitude) <= tolerance
            for j in range(i, window_end + 1)
        )

        if stable:
            settled_time = times[i] - times[0]
            break

    peak_actual = max(normalized)
    overshoot = max(0.0, peak_actual - magnitude)
    overshoot_percent = overshoot / magnitude * 100

    final_actual = statistics.mean(
        actual[-min(20, len(actual)):]
    )

    steady_error = abs(final_target - final_actual)

    accuracy = max(
        0.0,
        100 * (1 - steady_error / magnitude)
    )

    print(f'\n========== {motor_name} PERFORMANCE ==========')
    print(f'Active samples: {len(actual)}')
    print(f'Target RPM: {final_target:.3f}')
    print(f'Final actual RPM: {final_actual:.3f}')

    if rise_time is not None:
        print(f'Rise time (10-90%): {rise_time:.3f} seconds')
    else:
        print('Rise time: Not reached')

    if settled_time is not None:
        print(f'Settling time (±2%, 0.5s window): {settled_time:.3f} seconds')
    else:
        print('Settling time: Not settled during command')

    print(f'Overshoot: {overshoot_percent:.2f}%')
    print(f'Steady-state error: {steady_error:.3f} RPM')
    print(f'Tracking accuracy: {accuracy:.2f}%')
    print('===============================================')


def main():

    rclpy.init()
    node = MotorPerformanceTest()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        print('\nRecording stopped.')
        print(f'Total samples recorded: {len(node.samples)}')

        if node.samples:

            output_dir = os.path.join(
                os.path.dirname(os.path.abspath(__file__)),
                '..',
                'results'
            )

            os.makedirs(output_dir, exist_ok=True)

            filename = os.path.join(
                output_dir,
                f'motor_test_{int(time.time())}.csv'
            )

            with open(filename, 'w', newline='') as file:

                writer = csv.writer(file)

                writer.writerow([
                    'time_seconds',
                    'left_actual_rpm',
                    'right_actual_rpm',
                    'left_target_rpm',
                    'right_target_rpm'
                ])

                writer.writerows(node.samples)

            print(f'\nCSV saved: {filename}')

            times = [row[0] for row in node.samples]

            left_actual = [row[1] for row in node.samples]
            right_actual = [row[2] for row in node.samples]

            left_target = [row[3] for row in node.samples]
            right_target = [row[4] for row in node.samples]

            analyse_motor(
                times,
                left_actual,
                left_target,
                'LEFT MOTOR'
            )

            analyse_motor(
                times,
                right_actual,
                right_target,
                'RIGHT MOTOR'
            )

        else:
            print('No telemetry samples received.')

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
