"""Lanza ``comparar_jacobianos``.

    ros2 launch ex_2_1_jacobianos comparar_jacobianos.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="ex_2_1_jacobianos", executable="comparar_jacobianos", output="screen"),
    ])
