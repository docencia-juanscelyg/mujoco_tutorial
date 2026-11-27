"""Panda en MuJoCo (robot y MJCF del ejemplo 5.1) + MoveIt Servo (+ teleoperación).

    ros2 launch ex_5_2_moveit_servo servo.launch.py                       # visor + RViz + teleoperar
    ros2 launch ex_5_2_moveit_servo servo.launch.py headless:=true rviz:=false
    ros2 launch ex_5_2_moveit_servo servo.launch.py teleoperar:=false     # mandos propios

No hay move_group: Servo calcula la cinemática (jacobiano) y comprueba colisiones
por su cuenta con su propio monitor de escena de planificación.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def configurar(context):
    share = get_package_share_directory("ex_5_2_moveit_servo")
    share_5_1 = get_package_share_directory("ex_5_1_moveit_pick_place")
    headless = LaunchConfiguration("headless").perform(context)

    moveit = (
        MoveItConfigsBuilder("moveit_resources_panda",
                             package_name="moveit_resources_panda_moveit_config")
        .robot_description(file_path=os.path.join(share_5_1, "urdf", "panda_mujoco.urdf.xacro"),
                           mappings={"headless": headless})
        .robot_description_semantic(file_path="config/panda.srdf")
        .joint_limits(file_path="config/hard_joint_limits.yaml")
        .to_moveit_configs()
    )
    with open(os.path.join(share, "config", "servo_panda.yaml")) as f:
        servo = yaml.safe_load(f)                     # {"moveit_servo": {...}}
    controladores = os.path.join(share_5_1, "config", "controladores.yaml")
    sim = {"use_sim_time": True}

    return [
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "world", "--child-frame-id", "panda_link0"]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[moveit.robot_description, sim, {"publish_frequency": 100.0}]),
        Node(package="mujoco_ros2_control", executable="ros2_control_node", output="both",
             parameters=[sim, controladores]),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "panda_arm_controller",
                        "--param-file", controladores]),
        Node(package="moveit_servo", executable="servo_node", name="servo_node", output="screen",
             parameters=[servo,
                         # Filtro de aceleración: periodo y grupo (como en las demos de Servo)
                         {"update_period": 0.01, "planning_group_name": "panda_arm"},
                         moveit.robot_description, moveit.robot_description_semantic,
                         moveit.robot_description_kinematics, moveit.joint_limits, sim]),
        Node(package="rviz2", executable="rviz2", output="log",
             arguments=["-d", os.path.join(get_package_share_directory("moveit_servo"),
                                           "config", "demo_rviz_config_ros.rviz")],
             parameters=[moveit.robot_description, moveit.robot_description_semantic, sim],
             condition=IfCondition(LaunchConfiguration("rviz"))),
        TimerAction(period=6.0, actions=[Node(
            package="ex_5_2_moveit_servo", executable="teleoperar", output="screen",
            parameters=[sim], condition=IfCondition(LaunchConfiguration("teleoperar")))]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("teleoperar", default_value="true"),
        OpaqueFunction(function=configurar),
    ])
