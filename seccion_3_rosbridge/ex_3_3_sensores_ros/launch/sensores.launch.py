"""Simulador de sensores + detector del cubo (+ RViz opcional).

    ros2 launch ex_3_3_sensores_ros sensores.launch.py
    ros2 launch ex_3_3_sensores_ros sensores.launch.py rviz:=true semilla:=4
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("ex_3_3_sensores_ros"))
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("semilla", default_value="0"),
        Node(package="ex_3_3_sensores_ros", executable="simulador_sensores", output="screen",
             parameters=[{"semilla": LaunchConfiguration("semilla")}]),
        Node(package="ex_3_3_sensores_ros", executable="detector_cubo", output="screen",
             parameters=[{"use_sim_time": True}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(share / "rviz" / "sensores.rviz")],
             parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
