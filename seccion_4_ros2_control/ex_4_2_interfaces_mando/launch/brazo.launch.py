"""Brazo con motores: control_posicion activo y control_esfuerzo cargado pero inactivo.

    ros2 launch ex_4_2_interfaces_mando brazo.launch.py headless:=true
    ros2 run ex_4_2_interfaces_mando cambiar_modo
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("ex_4_2_interfaces_mando")
    urdf = Command([FindExecutable(name="xacro"), " ",
                    PathJoinSubstitution([share, "urdf", "brazo.urdf.xacro"]),
                    " headless:=", LaunchConfiguration("headless")])
    controladores = PathJoinSubstitution([share, "config", "controladores.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(urdf, value_type=str),
                          "use_sim_time": True, "publish_frequency": 200.0}]),
        Node(package="mujoco_ros2_control", executable="ros2_control_node", output="both",
             parameters=[{"use_sim_time": True}, controladores]),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "control_posicion", "--param-file", controladores]),
        # --inactive: se carga y configura, pero no reclama las joints todavía.
        Node(package="controller_manager", executable="spawner",
             arguments=["control_esfuerzo", "--inactive", "--param-file", controladores]),
    ])
