from glob import glob
import os

from setuptools import setup

package_name = 'underwater_motor_sim'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')
        ),
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='Sai Kumar',
    maintainer_email='saikumarbollineni1@gmail.com',

    description='Underwater robotics motor control simulator',

    license='MIT',

    entry_points={
        'console_scripts': [
            'motor_controller = underwater_motor_sim.motor_controller:main',
        ],
    },
)
