"""Panda en MuJoCo (mujoco_ros2_control) + MoveIt 2 (move_group) + pick & place.

    ros2 launch ex_5_1_moveit_pick_place pick_place.launch.py                 # visor + RViz + tarea
    ros2 launch ex_5_1_moveit_pick_place pick_place.launch.py headless:=true rviz:=false
    ros2 launch ex_5_1_moveit_pick_place pick_place.launch.py tarea:=false    # sin el nodo pick_place

La configuración de MoveIt (SRDF, cinemática, OMPL, límites y controladores) es
la de moveit_resources_panda_moveit_config; solo cambia el robot_description,
que lleva el hardware de MuJoCo.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def configurar(context):
    share = get_package_share_directory("ex_5_1_moveit_pick_place")
    headless = LaunchConfiguration("headless").perform(context)

    # MoveItConfigsBuilder lee los ficheros de panda_moveit_config. Las rutas
    # absolutas (nuestro xacro) se respetan tal cual.
    moveit = (
        MoveItConfigsBuilder("moveit_resources_panda",
                             package_name="moveit_resources_panda_moveit_config")
        .robot_description(file_path=os.path.join(share, "urdf", "panda_mujoco.urdf.xacro"),
                           mappings={"headless": headless})
        .robot_description_semantic(file_path="config/panda.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    controladores = os.path.join(share, "config", "controladores.yaml")
    sim = {"use_sim_time": True}

    nodos = [
        # El SRDF de panda_moveit_config define la virtual joint world → panda_link0
        # y MoveIt planifica en "world": hace falta ese TF (identidad: la base del
        # Panda está en el origen del mundo de MuJoCo).
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "world", "--child-frame-id", "panda_link0"]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[moveit.robot_description, sim, {"publish_frequency": 100.0}]),
        Node(package="mujoco_ros2_control", executable="ros2_control_node", output="both",
             parameters=[sim, controladores]),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "panda_arm_controller",
                        "panda_hand_controller", "--param-file", controladores]),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[moveit.to_dict(), sim]),
        Node(package="rviz2", executable="rviz2", output="log",
             arguments=["-d", os.path.join(share, "config", "moveit.rviz")],
             parameters=[moveit.robot_description, moveit.robot_description_semantic,
                         moveit.robot_description_kinematics, moveit.planning_pipelines,
                         moveit.joint_limits, sim],
             condition=IfCondition(LaunchConfiguration("rviz"))),
        # El nodo de la tarea necesita los mismos parámetros que move_group
        # (MoveGroupInterface carga el modelo del robot en el propio proceso).
        TimerAction(period=8.0, actions=[Node(
            package="ex_5_1_moveit_pick_place", executable="pick_place", output="screen",
            parameters=[moveit.robot_description, moveit.robot_description_semantic,
                        moveit.robot_description_kinematics, moveit.joint_limits, sim],
            condition=IfCondition(LaunchConfiguration("tarea")))]),
    ]
    return nodos


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("tarea", default_value="true"),
        OpaqueFunction(function=configurar),
    ])
