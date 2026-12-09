from setuptools import setup
from glob import glob
import os

package_name = 'robotic_arm_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
    ],
    install_requires=['setuptools', 'numpy', 'pyserial'],
    zip_safe=True,
    maintainer='aly',
    maintainer_email='aabdelazizeid@gmail.com',
    description='Kinematics, Jacobian and ROS 2 control for a robotic arm',
    license='MIT',
    entry_points={
        'console_scripts': [
            'continuous_jacobian_control = robotic_arm_control.continuous_jacobian_control:main',
            'continuous_jacobian_control_v2 = robotic_arm_control.continuous_jacobian_control_v2:main',
            'jacobian_gazebo_control = robotic_arm_control.jacobian_gazebo_control:main',
            'move_arm_to_target = robotic_arm_control.move_arm_to_target:main',
            'robot_arm_gui = robotic_arm_control.robot_arm_gui:main',
            'arduino_serial_bridge = robotic_arm_control.arduino_serial_bridge:main',
            'pick_and_place_server = robotic_arm_control.pick_and_place_server:main',
        ],
    },
)
