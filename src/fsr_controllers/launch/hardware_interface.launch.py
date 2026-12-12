import os
from launch import LaunchDescription
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    fsr_description = get_package_share_directory("fsr_description")
    fsr_controllers = get_package_share_directory("fsr_controllers")

    robot_description = ParameterValue(Command([
        "xacro ", 
        os.path.join(fsr_description, "urdf", "fsr_one.xacro"),
        " use_sim:=False"
        ]),
        value_type=str
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": False}
        ]
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description},
            os.path.join(fsr_controllers, "config", "fsr_controllers.yaml"),
            {"use_sim_time":      False},
        ]
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen",
        parameters=[
            {"use_sim_time": False}
        ]
    )
    
    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["fsr _controller"],
        output="screen",
        parameters=[
            {"use_sim_time": False}
        ]
    )

    return LaunchDescription([
        robot_state_publisher,
        controller_manager,
        joint_state_broadcaster_spawner,
        diff_drive_controller_spawner
    ])