"""Robot del 4.2 (motores) con el controlador de impedancia propio.

    ros2 launch ex_4_3_controlador_impedancia impedancia.launch.py headless:=true
    ros2 topic pub -r 10 /impedancia/referencia std_msgs/msg/Float64MultiArray "{data: [0.5, -0.5]}"
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Descripción y MJCF del ejemplo 4.2: interfaz effort con actuadores motor.
    urdf = Command([FindExecutable(name="xacro"), " ",
                    PathJoinSubstitution([FindPackageShare("ex_4_2_interfaces_mando"), "urdf",
                                          "brazo.urdf.xacro"]),
                    " headless:=", LaunchConfiguration("headless")])
    controladores = PathJoinSubstitution([FindPackageShare("ex_4_3_controlador_impedancia"),
                                          "config", "controladores.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(urdf, value_type=str),
                          "use_sim_time": True, "publish_frequency": 200.0}]),
        Node(package="mujoco_ros2_control", executable="ros2_control_node", output="both",
             parameters=[{"use_sim_time": True}, controladores]),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "impedancia", "--param-file", controladores]),
    ])
