"""Lanza la demo PID de mujoco_ros2_control_demos SIN ventana.

Igual que ``robot_basico.launch.py``, pero con la demo ``03_pid_control`` y
``headless`` fijado a ``true``: es la forma de ejecutar una simulación en un
servidor o en un test, donde no hay pantalla.

    ros2 launch ex_0_2_paquetes_apt pid_headless.launch.py

Para verificar que publica correctamente, en otra terminal:
    ros2 run ex_0_2_paquetes_apt verificar_joint_states --duracion 3
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("mujoco_ros2_control_demos"),
                                  "launch", "03_pid_control.launch.py"]),
            # Valor fijo: este launch existe precisamente para el modo headless.
            launch_arguments={"headless": "true"}.items()),
    ])
