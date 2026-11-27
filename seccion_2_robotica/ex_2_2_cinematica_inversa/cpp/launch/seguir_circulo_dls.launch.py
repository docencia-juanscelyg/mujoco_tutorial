"""Lanza ``seguir_circulo_dls``.

    ros2 launch ex_2_2_cinematica_inversa seguir_circulo_dls.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="ex_2_2_cinematica_inversa", executable="seguir_circulo_dls",
             output="screen"),
    ])
