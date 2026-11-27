"""Solo la sección de rendimiento del diagnóstico (RTF y FPS de render EGL).

    ros2 launch tutorial_diag rendimiento.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(package="tutorial_diag", executable="check", output="screen",
                                   arguments=["--solo", "rendimiento"])])
