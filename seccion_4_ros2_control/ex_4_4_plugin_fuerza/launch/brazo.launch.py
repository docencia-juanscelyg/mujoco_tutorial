"""Brazo con herramienta y el plugin del sensor F/T de muñeca.

Reutiliza el URDF, los controladores y el PID del ejemplo 4.2 (actuadores
motor, control_posicion) con el MJCF de este ejemplo.

    ros2 launch ex_4_4_plugin_fuerza brazo.launch.py headless:=true
    ros2 topic echo /fuerza_muneca
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ej42 = FindPackageShare("ex_4_2_interfaces_mando")
    ej44 = FindPackageShare("ex_4_4_plugin_fuerza")
    urdf = Command([FindExecutable(name="xacro"), " ",
                    PathJoinSubstitution([ej42, "urdf", "brazo.urdf.xacro"]),
                    " headless:=", LaunchConfiguration("headless"),
                    " mujoco_model:=", PathJoinSubstitution([ej44, "mjcf", "escena.xml"])])
    controladores = PathJoinSubstitution([ej42, "config", "controladores.yaml"])
    plugins = PathJoinSubstitution([ej44, "config", "plugins.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(urdf, value_type=str),
                          "use_sim_time": True, "publish_frequency": 200.0}]),
        # Los parámetros de los plugins se pasan al ros2_control_node.
        Node(package="mujoco_ros2_control", executable="ros2_control_node", output="both",
             parameters=[{"use_sim_time": True}, controladores, plugins]),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "control_posicion", "--param-file", controladores]),
    ])
