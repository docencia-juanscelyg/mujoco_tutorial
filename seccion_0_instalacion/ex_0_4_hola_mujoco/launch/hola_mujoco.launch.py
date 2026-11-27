"""Lanza ``hola_mujoco`` como un nodo más de un launch.

El programa no usa ROS, pero lanzarlo así permite combinarlo con otros nodos.
``output="screen"`` muestra su salida estándar en la terminal.

    ros2 launch ex_0_4_hola_mujoco hola_mujoco.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="ex_0_4_hola_mujoco", executable="hola_mujoco", output="screen"),
    ])
