"""Ejecuta el brazo (variante sim o real) y lo graba con `ros2 bag record`.

    ros2 launch ex_5_4_rosbag_analisis grabar.launch.py variante:=sim  bag:=bags/sim
    ros2 launch ex_5_4_rosbag_analisis grabar.launch.py variante:=real bag:=bags/real

Cuando robot_emulado termina la excitación, el launch se cierra y `ros2 bag record`
recibe SIGINT, que es como hay que pararlo para que cierre bien la bag.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot = Node(package="ex_5_4_rosbag_analisis", executable="robot_emulado", output="screen",
                 parameters=[{"variante": LaunchConfiguration("variante"),
                              "duracion": LaunchConfiguration("duracion")}])
    # -s mcap: formato por defecto en Rolling, explícito para que se vea.
    # En Rolling los topics van tras --topics (ya no como argumentos posicionales).
    grabar = ExecuteProcess(
        cmd=["ros2", "bag", "record", "-s", "mcap", "-o", LaunchConfiguration("bag"),
             "--topics", "/joint_states", "/comando"],
        output="screen")
    return LaunchDescription([
        DeclareLaunchArgument("variante", default_value="sim"),
        DeclareLaunchArgument("bag", default_value="bag_sim"),
        DeclareLaunchArgument("duracion", default_value="12.0"),
        grabar,
        robot,
        RegisterEventHandler(OnProcessExit(target_action=robot,
                                           on_exit=[EmitEvent(event=Shutdown())])),
    ])
