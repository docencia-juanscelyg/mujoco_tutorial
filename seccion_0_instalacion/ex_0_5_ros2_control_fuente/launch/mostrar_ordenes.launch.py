"""Muestra (sin ejecutar) las órdenes para compilar mujoco_ros2_control desde fuente.

    ros2 launch ex_0_5_ros2_control_fuente mostrar_ordenes.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="ex_0_5_ros2_control_fuente", executable="compilar_fuente",
             arguments=["--mostrar"], output="screen"),
    ])
