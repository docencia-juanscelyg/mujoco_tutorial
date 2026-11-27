"""Lanza el robot básico de mujoco_ros2_control_demos (instalado por apt).

Este launch no define nodos propios: INCLUYE el launch ``01_basic_robot`` del
paquete ``mujoco_ros2_control_demos`` y le pasa el argumento ``headless``.

    ros2 launch ex_0_2_paquetes_apt robot_basico.launch.py                 # con visor
    ros2 launch ex_0_2_paquetes_apt robot_basico.launch.py headless:=true  # sin ventana

Con el robot en marcha, en otra terminal:
    ros2 run ex_0_2_paquetes_apt mover_brazo --q1 0.5 --q2 -0.5
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        # Argumento propio de este launch; se reenvía al launch incluido.
        DeclareLaunchArgument(
            "headless", default_value="false",
            description="true = simular sin abrir la ventana de MuJoCo"),

        # FindPackageShare resuelve <prefijo>/share/mujoco_ros2_control_demos
        # en tiempo de lanzamiento, esté en /opt/ros o en el workspace.
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("mujoco_ros2_control_demos"),
                                  "launch", "01_basic_robot.launch.py"]),
            launch_arguments={"headless": LaunchConfiguration("headless")}.items()),
    ])
