import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    config = os.path.join(
        get_package_share_directory('underwater_motor_sim'),
        'config',
        'motor_params.yaml'
    )

    return LaunchDescription([

        Node(
            package='underwater_motor_sim',
            executable='motor_controller',
            name='underwater_motor_controller',
            output='screen',
            parameters=[config]
        )

    ])
