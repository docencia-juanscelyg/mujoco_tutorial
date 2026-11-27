"""Simulador con servicios.

    ros2 launch ex_3_4_servicios_sim simulador.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="ex_3_4_servicios_sim", executable="simulador_servicios", output="screen"),
    ])
