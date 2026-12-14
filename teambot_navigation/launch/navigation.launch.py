import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():

    pkg_navigation = get_package_share_directory('teambot_navigation')
    pkg_bringup = get_package_share_directory('teambot_bringup')
    pkg_nav2 = get_package_share_directory('nav2_bringup')
    pkg_perception = get_package_share_directory('teambot_perception')

    nav2_params = os.path.join(
        pkg_navigation,
        'config',
        'nav2.yaml'
    )

    dummy_params = os.path.join(
        pkg_perception,
        'config',
        'exhibits.yaml'
    )

    aruco_params = os.path.join(
        pkg_perception,
        'config',
        'aruco.yaml'
    )

    localization_launch = os.path.join(
        pkg_bringup,
        'launch',
        'localization.launch.py'
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch),
        launch_arguments={
            'sim': LaunchConfiguration('sim'),
            'map_rviz': 'true',
            'teleop': 'false',
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'map': LaunchConfiguration('map'),
            'set_initial_pose': LaunchConfiguration('set_initial_pose'),
            'initial_x': LaunchConfiguration('initial_x'),
            'initial_y': LaunchConfiguration('initial_y'),
            'initial_yaw': LaunchConfiguration('initial_yaw'),
            'start_delay': LaunchConfiguration('start_delay'),
        }.items()
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_nav2,
                'launch',
                'navigation_launch.py'
            )
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': nav2_params,
            # bei delayed_nav2 startet der navigation_node Nav2 selbst, sobald AMCL laeuft
            'autostart': PythonExpression([
                "'false' if '", LaunchConfiguration('delayed_nav2'),
                "' == 'true' else '", LaunchConfiguration('autostart'), "'"]),
            'use_composition': 'False',
        }.items()
    )

    # Echte Perception (ArUco). Der Dummy darf nicht gleichzeitig laufen (gleiches Topic).
    aruco_detector = Node(
        package='teambot_perception',
        executable='aruco_detector',
        name='aruco_detector',
        output='screen',
        parameters=[
            aruco_params,
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('start_perception'), "' == 'true' and '",
            LaunchConfiguration('dummy_perception'), "' != 'true'"])),
    )

    dummy_publisher = Node(
        package='teambot_perception',
        executable='exhibit_publisher',
        name='exhibit_publisher',
        output='screen',
        parameters=[
            dummy_params,
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ],
        condition=IfCondition(LaunchConfiguration('dummy_perception')),
    )

    navigation_node = Node(
        package='teambot_navigation',
        executable='navigation_node',
        output='screen',
        parameters=[
            {'use_sim_time': LaunchConfiguration('use_sim_time'),
             'start_nav2_when_ready': LaunchConfiguration('delayed_nav2')}
        ]
    )

    mission_controller = Node(
        package='teambot_navigation',
        executable='mission_controller',
        output='screen',
        parameters=[
            {'use_sim_time': LaunchConfiguration('use_sim_time'),
             'scout': LaunchConfiguration('scout'),
             'scout_order': LaunchConfiguration('scout_order'),
             'detour_limit': LaunchConfiguration('detour_limit'),
             'reset_perception': LaunchConfiguration('reset_perception'),
             'view_from_marker': LaunchConfiguration('view_from_marker')}
        ],
        condition=IfCondition(LaunchConfiguration('start_mission')),
    )

    remove_dock = TimerAction(
        period=25.0,
        actions=[ExecuteProcess(
            cmd=['gz', 'service', '-s', '/world/museum_world/remove',
                 '--reqtype', 'gz.msgs.Entity',
                 '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '3000',
                 '--req', 'name: "standard_dock" type: MODEL'],
            output='screen',
            condition=IfCondition(LaunchConfiguration('sim')))]
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'start_mission',
            default_value='true',
            description='mission_controller starten (false = nur Nav2 testen)'
        ),

        DeclareLaunchArgument(
            'dummy_perception',
            default_value='false',
            description='true: Dummy-Exponate statt echter ArUco-Erkennung'
        ),

        DeclareLaunchArgument(
            'scout',
            default_value='true',
            description='Mission faehrt erst alle Plaetze an, damit alle Marker erkannt werden'
        ),

        DeclareLaunchArgument(
            'scout_order',
            default_value='optimal',
            description="Erkundungsreihenfolge: 'optimal' (kuerzeste Strecke) oder 'nearest'"
        ),

        DeclareLaunchArgument(
            'detour_limit',
            default_value='2.0',
            description='Sichern auf dem Weg: max. Umweg in m (z.B. 2.0), 0.0 = aus'
        ),

        DeclareLaunchArgument(
            'start_perception',
            default_value='true',
            description='aruco_detector hier starten (false, wenn er schon vom Mapping laeuft)'
        ),

        DeclareLaunchArgument(
            'reset_perception',
            default_value='true',
            description='Perception beim Missionsstart zuruecksetzen (false: Marker aus dem Mapping behalten)'
        ),

        DeclareLaunchArgument(
            'view_from_marker',
            default_value='false',
            description='Anfahrpunkte aus den erkannten Markerpositionen berechnen'
        ),

        DeclareLaunchArgument(
            'delayed_nav2',
            default_value='true',
            description='Nav2 erst starten, wenn AMCL map->base_link liefert (false = altes Verhalten)'
        ),

        DeclareLaunchArgument(
            'sim',
            default_value='true',
            description='Gazebo-Simulation starten'
        ),

        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(
                pkg_bringup,
                'maps',
                'museum_map.yaml'
            ),
            description='Pfad zur Museumskarte'
        ),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'autostart',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'set_initial_pose',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'initial_x',
            default_value='0.0'
        ),

        DeclareLaunchArgument(
            'initial_y',
            default_value='0.0'
        ),

        DeclareLaunchArgument(
            'initial_yaw',
            default_value='0.0'
        ),

        DeclareLaunchArgument(
            'start_delay',
            default_value='8.0'
        ),

        localization,
        navigation,
        aruco_detector,
        dummy_publisher,
        navigation_node,
        mission_controller,
        remove_dock,
    ])
