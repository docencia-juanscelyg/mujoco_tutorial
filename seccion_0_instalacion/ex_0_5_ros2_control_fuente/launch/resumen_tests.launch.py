"""Resume los tests YA ejecutados de mujoco_ros2_control (no los relanza).

    ros2 launch ex_0_5_ros2_control_fuente resumen_tests.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="ex_0_5_ros2_control_fuente", executable="tests_fuente",
             arguments=["--sin-ejecutar"], output="screen"),
    ])
