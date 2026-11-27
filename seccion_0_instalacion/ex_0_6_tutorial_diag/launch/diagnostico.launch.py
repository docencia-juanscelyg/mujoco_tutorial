"""Diagnóstico completo (equivale a ``ros2 run tutorial_diag check``).

    ros2 launch tutorial_diag diagnostico.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(package="tutorial_diag", executable="check", output="screen")])
