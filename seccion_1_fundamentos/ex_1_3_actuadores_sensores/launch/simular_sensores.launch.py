"""Lanza ``simular_sensores`` con el actuador elegido.

    ros2 launch ex_1_3_actuadores_sensores simular_sensores.launch.py actuador:=posicion
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("actuador", default_value="motor",
                              description="motor | posicion | velocidad"),
        Node(package="ex_1_3_actuadores_sensores", executable="simular_sensores",
             arguments=["--actuador", LaunchConfiguration("actuador")], output="screen"),
    ])
