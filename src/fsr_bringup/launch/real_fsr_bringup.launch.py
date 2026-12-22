import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition, UnlessCondition


def generate_launch_description():

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')

    use_slam_arg = DeclareLaunchArgument(
         'use_slam',
         default_value='false'
    )

    use_slam = LaunchConfiguration('use_slam')

    use_hri_arg = DeclareLaunchArgument(
        'use_hri',
        default_value='true',
        description='Launch the front-facing HRI web UI and order manager',
    )

    use_hri = LaunchConfiguration('use_hri')

    localization_pkg_share = get_package_share_directory('fsr_localization')
    localization_pkg_dir = os.path.join(localization_pkg_share, 'launch')

    controllers_pkg_share = get_package_share_directory('fsr_controllers')
    controllers_pkg_dir = os.path.join(controllers_pkg_share, 'launch')

    mapping_pkg_share = get_package_share_directory('fsr_mapping')
    mapping_pkg_dir = os.path.join(mapping_pkg_share, 'launch')

    navigation_pkg_share = get_package_share_directory("fsr_navigation")
    navigation_pkg_dir = os.path.join(navigation_pkg_share, 'launch')

    hri_pkg_share = get_package_share_directory('fsr_hri')
    hri_pkg_dir = os.path.join(hri_pkg_share, 'launch')

    imu_node = Node(
        package="fsr_utils",
        executable="mpu6050_driver.py",
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    def include(dir, filename, args=None, condition=None):
    
        if args is None:
            args={'use_sim_time': use_sim_time}
        else:
            args['use_sim_time'] = use_sim_time

        if condition is None:
            launch_descr = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(dir, filename)),
                launch_arguments=args.items(),
            )
        else:
            launch_descr = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(dir, filename)),
                launch_arguments=args.items(),
                condition=condition
            )

        return launch_descr
    
    hardware_interface = include(controllers_pkg_dir, 'hardware_interface.launch.py')

    laser_driver = Node(
        package="rplidar_ros",
        executable="rplidar_node",
        name="rplidar_node",
        parameters=[
            os.path.join(get_package_share_directory("fsr_bringup"), "config", "rplidar_a1.yaml")
        ],
        respawn=True,
        respawn_delay=0.5,
        output="screen"
    )

    local_localization = include(localization_pkg_dir, 'local_localization.launch.py'   )
    global_localization = include(localization_pkg_dir, 'global_localization.launch.py', condition=UnlessCondition(use_slam))
    slam_launch = include(mapping_pkg_dir, 'slam.launch.py', condition=IfCondition(use_slam))
    teleop_mux = include(controllers_pkg_dir, 'twist_mux_control.launch.py')
    navigation = include(navigation_pkg_dir, "navigation.launch.py", condition=UnlessCondition(use_slam))
    hri = include(hri_pkg_dir, 'hri.launch.py', {'mock_nav': 'false'}, condition=IfCondition(use_hri))

    return LaunchDescription([
        declare_use_sim_time,
        use_slam_arg,
        use_hri_arg,
        imu_node,
        hardware_interface,
        laser_driver,
        TimerAction(period=5.0, actions=[local_localization]),
        TimerAction(period=8.0, actions=[global_localization]),
        TimerAction(period=8.0, actions=[slam_launch]),
        TimerAction(period=8.0, actions=[navigation]),
        TimerAction(period=10.0, actions=[hri]),
        teleop_mux,
    ])