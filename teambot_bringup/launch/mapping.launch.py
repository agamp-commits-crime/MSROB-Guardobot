"""Mapping mit SLAM Toolbox (Online-Async) im Museum.

Von Hand kartieren:
    ros2 launch teambot_bringup mapping.launch.py
    Mit dem Teleop durch das Museum fahren, zum Startpunkt zurück, dann
    ros2 run teambot_bringup save_map.sh

Automatisch kartieren:
    ros2 launch teambot_bringup mapping.launch.py auto:=true [strategy:=waypoints]
    Startet zusätzlich Nav2 und mapping_tour.py. Der Roboter erkundet das Museum
    (oder fährt die Wegpunkte ab), kehrt zum Start zurück und speichert die Karte.
    shutdown_when_done:=true beendet danach das ganze Launch (für new_round.sh).

Läuft die Simulation schon: sim:=false.
Nicht zusammen mit localization.launch.py starten, beide senden map -> odom.
"""
import os

from ament_index_python.packages import (PackageNotFoundError,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _true(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ('true', '1', 'yes')


def _simulation(context):
    """sim.launch.py nur bei sim:=true einbinden.

    sim.launch.py würfelt das Layout schon beim Laden (current_layout.yaml).
    Ein Include mit IfCondition würde trotzdem geladen, deshalb OpaqueFunction.
    """
    if not _true(context, 'sim'):
        return []
    pkg = get_package_share_directory('teambot_bringup')
    teleop = 'false' if _true(context, 'auto') else LaunchConfiguration('teleop').perform(context)
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'teleop': teleop,
            # Das Argument gilt ohne Scope auch in dieser Datei, daher heißt
            # unser eigenes 'map_rviz'. GroupAction stört die TB4-Spawner.
            'rviz': 'false',
        }.items())]


def _auto_tour(context):
    """Nav2 und mapping_tour.py, nur mit auto:=true."""
    if not _true(context, 'auto'):
        return []

    nav2_params = LaunchConfiguration('nav2_params').perform(context)
    if not nav2_params:
        try:
            nav2_params = os.path.join(
                get_package_share_directory('teambot_navigation'), 'config', 'nav2.yaml')
        except PackageNotFoundError:
            raise RuntimeError(
                'auto:=true braucht Nav2-Parameter: teambot_navigation bauen '
                'oder nav2_params:=<pfad/zu/nav2.yaml> angeben.')

    # Nur die Nav2-Server ohne Map Server und AMCL, Karte und map -> odom
    # kommen von SLAM Toolbox.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': nav2_params,
            'autostart': 'true',
            'use_composition': 'False',
        }.items())

    tour = Node(
        package='teambot_bringup', executable='mapping_tour.py', name='mapping_tour',
        output='screen',
        parameters=[LaunchConfiguration('tour_file').perform(context), {
            'use_sim_time': _true(context, 'use_sim_time'),
            'map_name': LaunchConfiguration('map_name').perform(context),
            'map_dir': LaunchConfiguration('map_dir').perform(context),
            'strategy': LaunchConfiguration('strategy').perform(context),
        }])

    actions = [nav2, tour]
    if _true(context, 'shutdown_when_done'):
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=tour,
            on_exit=[LogInfo(msg='Kartierrunde beendet, fahre Mapping herunter.'),
                     EmitEvent(event=Shutdown(reason='Kartierrunde fertig'))])))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('teambot_bringup')
    slam_pkg = get_package_share_directory('slam_toolbox')

    use_sim_time = LaunchConfiguration('use_sim_time')

    # SLAM Toolbox ist ein Lifecycle-Node, das mitgelieferte Launch-File
    # übernimmt configure und activate.
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': LaunchConfiguration('slam_params_file'),
            'autostart': 'true',
        }.items())

    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', os.path.join(pkg, 'rviz', 'mapping.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('map_rviz')))

    # Ladestation entfernen wie in navigation.launch.py. Sie ist zu niedrig für
    # das Lidar, Nav2 würde sonst hineinfahren.
    remove_dock = ExecuteProcess(
        cmd=['gz', 'service', '-s', '/world/museum_world/remove',
             '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '3000', '--req', 'name: "standard_dock" type: MODEL'],
        output='screen', condition=IfCondition(LaunchConfiguration('remove_dock')))

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim', default_value='true',
            description='Simulation aus sim.launch.py mitstarten'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'teleop', default_value='true',
            description='Teleop-Fenster zum manuellen Kartieren öffnen (bei auto:=true immer aus)'),
        DeclareLaunchArgument(
            'map_rviz', default_value='true',
            description='Eigenes RViz (Fixed Frame map) starten'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(pkg, 'config', 'slam_toolbox_mapping.yaml'),
            description='Parameterdatei für SLAM Toolbox'),
        DeclareLaunchArgument(
            'slam_delay', default_value='8.0',
            description='Sekunden bis SLAM startet (Roboter wird in sim.launch.py nach 5 s '
                        'gespawnt); mit sim:=false reicht 0.0'),
        DeclareLaunchArgument(
            'remove_dock', default_value='true',
            description='Ladestation aus Gazebo entfernen'),
        DeclareLaunchArgument(
            'auto', default_value='false',
            description='true: automatische Kartierrunde mit Nav2, '
                        'Karte wird am Ende selbst gespeichert'),
        DeclareLaunchArgument(
            'strategy', default_value='explore',
            description='auto:=true: explore (Frontier-Exploration) oder '
                        'waypoints (feste Wegpunkte aus tour_file)'),
        DeclareLaunchArgument(
            'tour_file',
            default_value=os.path.join(pkg, 'config', 'mapping_tour.yaml'),
            description='Einstellungen und Wegpunkte der Auto-Runde'),
        DeclareLaunchArgument(
            'nav2_params', default_value='',
            description='Nav2-Parameter für auto:=true '
                        '(leer = teambot_navigation/config/nav2.yaml)'),
        DeclareLaunchArgument(
            'map_name', default_value='museum_map',
            description='Name, unter dem die Auto-Runde speichert'),
        DeclareLaunchArgument(
            'map_dir', default_value='',
            description='Zielordner der Auto-Runde (leer = teambot_bringup/maps im Quellordner)'),
        DeclareLaunchArgument(
            'shutdown_when_done', default_value='false',
            description='auto:=true: nach dem Speichern das ganze Launch beenden'),

        OpaqueFunction(function=_simulation),
        # SLAM erst starten, wenn Roboter, TF und /scan da sind.
        TimerAction(period=LaunchConfiguration('slam_delay'), actions=[slam, rviz]),
        TimerAction(period=12.0, actions=[remove_dock]),
        # Nav2 und Runde nach dem Entfernen der Ladestation.
        TimerAction(period=15.0, actions=[OpaqueFunction(function=_auto_tour)]),
    ])
