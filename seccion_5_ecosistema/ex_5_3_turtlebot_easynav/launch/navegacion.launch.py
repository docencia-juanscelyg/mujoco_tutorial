"""Simulador MuJoCo del TB3 + EasyNav (+ RViz y waypoints opcionales).

    ros2 launch ex_5_3_turtlebot_easynav navegacion.launch.py                # sim + EasyNav
    ros2 launch ex_5_3_turtlebot_easynav navegacion.launch.py rviz:=true
    ros2 launch ex_5_3_turtlebot_easynav navegacion.launch.py waypoints:=true

Argumentos: semilla (3), rviz (false), waypoints (false), factor_tiempo_real (1.0).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("ex_5_3_turtlebot_easynav")
    params = os.path.join(share, "config", "easynav_tb3.yaml")
    semilla = LaunchConfiguration("semilla")

    simulador = Node(
        package="ex_5_3_turtlebot_easynav", executable="simulador_tb3", output="screen",
        parameters=[{"semilla": semilla,
                     "factor_tiempo_real": LaunchConfiguration("factor_tiempo_real")}])

    # system_main arranca en un proceso todos los nodos de EasyNav (controller_node,
    # localizer_node, maps_manager_node, planner_node, sensors_node, system_node...)
    # y los lleva por su ciclo de vida. Se le pasa un único fichero de parámetros.
    easynav = Node(package="easynav_system", executable="system_main", output="screen",
                   parameters=[params])

    rviz = Node(package="rviz2", executable="rviz2", output="log",
                arguments=["-d", os.path.join(share, "rviz", "easynav_tb3.rviz")],
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(LaunchConfiguration("rviz")))

    waypoints = Node(package="ex_5_3_turtlebot_easynav", executable="navegar_waypoints",
                     output="screen", parameters=[{"use_sim_time": True}],
                     condition=IfCondition(LaunchConfiguration("waypoints")))

    return LaunchDescription([
        DeclareLaunchArgument("semilla", default_value="3"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("waypoints", default_value="false"),
        DeclareLaunchArgument("factor_tiempo_real", default_value="1.0"),
        simulador,
        # EasyNav arranca cuando ya hay /clock, TF y mapa.
        TimerAction(period=2.0, actions=[easynav]),
        rviz,
        TimerAction(period=6.0, actions=[waypoints]),
    ])
