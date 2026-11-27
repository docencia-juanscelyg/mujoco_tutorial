"""Lanza ``comparar_controladores``.

    ros2 launch ex_2_3_control_articular comparar_controladores.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="ex_2_3_control_articular", executable="comparar_controladores",
             output="screen"),
    ])
