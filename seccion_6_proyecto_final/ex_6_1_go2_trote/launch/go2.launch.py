"""Go2 en MuJoCo (+ paseo de demostración).

    ros2 launch ex_6_1_go2_trote go2.launch.py                     # visor; mandar con teleop
    ros2 launch ex_6_1_go2_trote go2.launch.py paseo:=true         # paseo automático
    ros2 launch ex_6_1_go2_trote go2.launch.py visor:=false paseo:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim = Node(package="ex_6_1_go2_trote", executable="go2_sim", output="screen",
               parameters=[{"visor": ParameterValue(LaunchConfiguration("visor"), value_type=bool),
                            "factor_tiempo_real": ParameterValue(
                                LaunchConfiguration("factor_tiempo_real"), value_type=float)}])
    paseo = Node(package="ex_6_1_go2_trote", executable="paseo", output="screen",
                 condition=IfCondition(LaunchConfiguration("paseo")))
    return LaunchDescription([
        DeclareLaunchArgument("visor", default_value="true"),
        DeclareLaunchArgument("paseo", default_value="false"),
        DeclareLaunchArgument("factor_tiempo_real", default_value="1.0"),
        sim,
        TimerAction(period=1.0, actions=[paseo]),
        # Al acabar el paseo se cierra todo (útil sin visor).
        RegisterEventHandler(OnProcessExit(target_action=paseo,
                                           on_exit=[EmitEvent(event=Shutdown())])),
    ])
