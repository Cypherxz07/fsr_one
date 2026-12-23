import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition


def generate_launch_description():
    bringup_pkg_share = get_package_share_directory('fsr_bringup')
    bringup_pkg_dir = os.path.join(bringup_pkg_share, 'launch')

    display_pkg_share = get_package_share_directory('fsr_description')
    display_pkg_dir = os.path.join(display_pkg_share, 'launch')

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

    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='True',
        description='Use simulation clock',
    )

    use_slam_arg = DeclareLaunchArgument(
             'use_slam',
             default_value='False'
    )
    
    use_slam = LaunchConfiguration('use_slam')

    use_hri_arg = DeclareLaunchArgument(
        'use_hri',
        default_value='True',
        description='Launch the front-facing HRI web UI and order manager',
    )

    use_hri = LaunchConfiguration('use_hri')

    world_name_arg = DeclareLaunchArgument(
        'world_name',
        default_value='restaurant',
        description='Gazebo world name (without .world extension)',
    )

    map_name_arg = DeclareLaunchArgument(
        'map_name',
        default_value='restaurant',
        description='Map directory name under fsr_mapping/maps/',
    )

    world_name = LaunchConfiguration('world_name')
    map_name = LaunchConfiguration('map_name')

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

    gazebo = include(display_pkg_dir, 'gazebo.launch.py', {'world_name': world_name})
    local_localization = include(localization_pkg_dir, 'local_localization.launch.py')
    global_localization = include(
        localization_pkg_dir,
        'global_localization.launch.py',
        {'map_name': map_name},
        condition=UnlessCondition(use_slam),
    )
    slam_launch = include(mapping_pkg_dir, 'slam.launch.py', condition=IfCondition(use_slam))
    teleop_mux = include(controllers_pkg_dir, 'twist_mux_control.launch.py')
    navigation = include(navigation_pkg_dir, "navigation.launch.py")
    hri = include(hri_pkg_dir, 'hri.launch.py', {'mock_nav': 'false'}, condition=IfCondition(use_hri))

    return LaunchDescription([
        declare_use_sim_time,
        use_slam_arg,
        use_hri_arg,
        world_name_arg,
        map_name_arg,
        gazebo,
        TimerAction(period=5.0, actions=[local_localization]),
        TimerAction(period=8.0, actions=[global_localization]),
        TimerAction(period=8.0, actions=[navigation]),
        TimerAction(period=10.0, actions=[hri]),
        teleop_mux,
        slam_launch,
    ])