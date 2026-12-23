import os
import glob

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('fsr_hri')

    uid = os.getuid()
    matches = glob.glob(f'/run/user/{uid}/.mutter-Xwaylandauth.*')
    browser_env = {'DISPLAY': ':0'}
    if matches:
        # newest file, in case old ones are left over
        browser_env['XAUTHORITY'] = max(matches, key=os.path.getmtime)


    mock_nav_arg = DeclareLaunchArgument(
        'mock_nav',
        default_value='false',
        description='Simulate table navigation without requiring Nav2',
    )
    mock_travel_arg = DeclareLaunchArgument(
        'mock_travel_seconds',
        default_value='8.0',
        description='Simulated transit time (seconds) when mock_nav is true',
    )
    web_port_arg = DeclareLaunchArgument(
        'web_port',
        default_value='8080',
        description='HTTP port serving the Robot Face, Customer, and Kitchen web UIs',
    )
    rosbridge_port_arg = DeclareLaunchArgument(
        'rosbridge_port',
        default_value='9090',
        description='WebSocket port for rosbridge_websocket',
    )
    launch_rosbridge_arg = DeclareLaunchArgument(
        'launch_rosbridge',
        default_value='true',
        description='Launch rosbridge_server/rosbridge_websocket alongside HRI nodes',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock',
    )

    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('rosbridge_port'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
        condition=IfCondition(LaunchConfiguration('launch_rosbridge')),
    )

    hri_manager_node = Node(
        package='fsr_hri',
        executable='hri_manager.py',
        name='fsr_hri_manager',
        output='screen',
        parameters=[{
            'tables_config': os.path.join(pkg_share, 'config', 'tables.yaml'),
            'mock_nav': LaunchConfiguration('mock_nav'),
            'mock_travel_seconds': LaunchConfiguration('mock_travel_seconds'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    web_server_node = Node(
        package='fsr_hri',
        executable='web_server.py',
        name='fsr_web_server',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('web_port'),
            'rosbridge_port': LaunchConfiguration('rosbridge_port'),
            'web_dir': os.path.join(pkg_share, 'web'),
            'menu_config': os.path.join(pkg_share, 'config', 'menu.yaml'),
            'tables_config': os.path.join(pkg_share, 'config', 'tables.yaml'),
        }],
    )

    browser_launch = ExecuteProcess(
        cmd=[
            'firefox', '--kiosk', '--new-instance',
            'http://localhost:8080'
        ], 
        output='screen',
        additional_env=browser_env,
        respawn=True,
        respawn_delay=2.0
    )

    return LaunchDescription([
        mock_nav_arg,
        mock_travel_arg,
        web_port_arg,
        rosbridge_port_arg,
        launch_rosbridge_arg,
        use_sim_time_arg,
        rosbridge_node,
        hri_manager_node,
        web_server_node,
        TimerAction(period=10.0, actions=[browser_launch])
    ])

