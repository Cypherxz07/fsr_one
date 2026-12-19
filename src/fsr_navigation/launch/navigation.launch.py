from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os

def generate_launch_description():

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="True"
    )

    use_sim_time = LaunchConfiguration("use_sim_time")

    fsr_navigation_dir = get_package_share_directory("fsr_navigation")
    fsr_controller_server_config = os.path.join(fsr_navigation_dir, "config", "controller_server.yaml")
    fsr_planner_server_config = os.path.join(fsr_navigation_dir, "config", "planner_server.yaml")
    fsr_smoother_server_config = os.path.join(fsr_navigation_dir, "config", "smoother_server.yaml")
    fsr_bt_navigator_config = os.path.join(fsr_navigation_dir, "config", "bt_navigator.yaml")
    fsr_bt_navigator_xml = os.path.join(fsr_navigation_dir, "behaviour_tree", "navigate_serving.yaml")
    fsr_behavior_config = os.path.join(fsr_navigation_dir, "config", "behavior_server.yaml")
    

    lifecycle_nodes = ["controller_server", "planner_server", "smoother_server", "bt_navigator", "behavior_server"]

    nav2_controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[
            fsr_controller_server_config,
            {"use_sim_time": use_sim_time}
        ]
    )

    nav2_planner_server = Node(
        package="nav2_planner_server",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[
            fsr_planner_server_config,
            {"use_sim_time": use_sim_time}
        ]
    )

    nav2_smoother_server = Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[
                fsr_smoother_server_config,
                {"use_sim_time": use_sim_time}
            ]
        )

    nav2_bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[
            fsr_bt_navigator_config,
            {"default_nav_to_pose_bt_xml": fsr_bt_navigator_xml},
            {"default_nav_through_poses_bt_xml": fsr_bt_navigator_xml},
            {"use_sim_time": use_sim_time}
        ]
    )

    nav2_behaviors = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=[
            fsr_bt_navigator_config,
            {"default_nav_to_pose_bt_xml": fsr_bt_navigator_xml},
            {"default_nav_through_poses_bt_xml": fsr_bt_navigator_xml},
            {"use_sim_time": use_sim_time}
        ]
    )

    nav2_lifecyle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[
            {"node_names": lifecycle_nodes},
            {"use_sim_time": use_sim_time},
            {"autostart": True}
        ]
    )

    return LaunchDescription([
        use_sim_time_arg,
        nav2_controller_server,
        nav2_planner_server,
        nav2_smoother_server,
        nav2_bt_navigator,
        nav2_behaviors,
        nav2_lifecyle_manager
    ])

    