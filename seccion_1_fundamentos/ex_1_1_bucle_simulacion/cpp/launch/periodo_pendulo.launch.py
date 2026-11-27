"""Lanza ``periodo_pendulo`` con las amplitudes por defecto.

    ros2 launch ex_1_1_bucle_simulacion periodo_pendulo.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="ex_1_1_bucle_simulacion", executable="periodo_pendulo", output="screen"),
    ])
