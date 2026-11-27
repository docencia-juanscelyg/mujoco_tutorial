"""Lanza el nodo simulador con sus parámetros.

    ros2 launch ex_3_1_nodo_simulador simulador.launch.py
    ros2 launch ex_3_1_nodo_simulador simulador.launch.py factor_tiempo_real:=0.0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("factor_tiempo_real", default_value="1.0",
                              description="1 = tiempo real, 0 = lo más rápido posible"),
        Node(package="ex_3_1_nodo_simulador", executable="nodo_simulador", output="screen",
             parameters=[{"factor_tiempo_real": LaunchConfiguration("factor_tiempo_real"),
                          "periodo_estado": 0.01}]),
    ])
