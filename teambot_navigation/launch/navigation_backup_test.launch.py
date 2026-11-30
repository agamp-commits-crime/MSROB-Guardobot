from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():

    pkg_navigation = get_package_share_directory('teambot_navigation')
    pkg_nav2 = get_package_share_directory('nav2_bringup')

    map_file = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')

    nav2_params = PathJoinSubstitution([
        pkg_navigation,
        'config',
        'nav2.yaml'
    ])

    localization_params = PathJoinSubstitution([
        pkg_navigation,
        'config',
        'localization.yaml'
    ])

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                pkg_nav2,
                'launch',
                'localization_launch.py'
            ])
        ),
        launch_arguments={
            'map': map_file,
            'use_sim_time': use_sim_time,
            'params_file': localization_params,
            'autostart': autostart,
            'use_composition': 'False'
        }.items()
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                pkg_nav2,
                'launch',
                'navigation_launch.py'
            ])
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
            'autostart': autostart,
            'use_composition': 'False'
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            description='Absolute path to the map YAML file'
        ),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'autostart',
            default_value='true'
        ),

        localization,
        navigation
    ])
