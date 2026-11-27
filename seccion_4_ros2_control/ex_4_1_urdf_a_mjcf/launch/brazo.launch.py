"""Brazo simulado con mujoco_ros2_control y un controlador de trayectorias.

    ros2 launch ex_4_1_urdf_a_mjcf brazo.launch.py                 # con visor de MuJoCo
    ros2 launch ex_4_1_urdf_a_mjcf brazo.launch.py headless:=true  # sin ventana

Nodos:
  robot_state_publisher  publica /robot_description (el URDF expandido) y TF
  ros2_control_node      de mujoco_ros2_control: lee /robot_description, carga el
                         hardware MujocoSystemInterface (que carga el MJCF) y los
                         controladores
  spawner ×2             activan joint_state_broadcaster y controlador_trayectoria
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("ex_4_1_urdf_a_mjcf")
    # xacro se ejecuta al lanzar: el URDF resultante es un parámetro de texto.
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
             arguments=["joint_state_broadcaster", "--param-file", controladores]),
        Node(package="controller_manager", executable="spawner",
             arguments=["controlador_trayectoria", "--param-file", controladores]),
    ])
