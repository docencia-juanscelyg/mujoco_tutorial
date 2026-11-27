"""Simulador (3.1) + robot_state_publisher + RViz.

    ros2 launch ex_3_2_tf_rviz rviz.launch.py              # con RViz
    ros2 launch ex_3_2_tf_rviz rviz.launch.py rviz:=false  # sin ventana (tests)

Todos los nodos salvo el simulador usan use_sim_time: su reloj es /clock.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("ex_3_2_tf_rviz"))
    urdf = (share / "urdf" / "brazo.urdf").read_text()     # robot_description = texto del URDF

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        # Simulador del 3.1, publicando además el TF del site "efector" según MuJoCo.
        Node(package="ex_3_1_nodo_simulador", executable="nodo_simulador", output="screen",
             parameters=[{"sites_tf": ["efector"], "marco_mundo": "mundo"}]),
        # robot_state_publisher: URDF + /joint_states → TF de cada link.
        # publish_frequency limita cuántas veces por segundo publica /tf (por
        # defecto 20 Hz). Por encima de los 100 Hz de /joint_states publica
        # cada estado, y el TF de RViz no se queda atrás.
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf, "use_sim_time": True,
                          "publish_frequency": 500.0}]),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", str(share / "rviz" / "brazo.rviz")],
             parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
