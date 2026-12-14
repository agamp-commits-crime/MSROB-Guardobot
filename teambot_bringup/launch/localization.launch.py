"""Lokalisierung auf der gespeicherten Karte (Nav2 Map Server + AMCL).

Der Map Server lädt maps/museum_map.yaml (oder map:=...), AMCL sendet map -> odom.
Startpose über initial_x/y/yaw im map-Frame oder use_saved_pose:=true.

Beispiele:
  ros2 launch teambot_bringup localization.launch.py
  ros2 launch teambot_bringup localization.launch.py sim:=false map_rviz:=false start_delay:=0.0
  ros2 launch teambot_bringup localization.launch.py map:=/pfad/karte.yaml initial_x:=1.0
  ros2 launch teambot_bringup localization.launch.py sim:=false use_saved_pose:=true

Nicht zusammen mit mapping.launch.py starten, beide senden map -> odom.
"""
import math
import os

import launch.logging
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _saved_pose(map_yaml, logger):
    """Pose aus <karte>_pose.yaml (schreibt save_map.sh) lesen, sonst None.

    Gesucht wird neben der Karte und neben dem Ziel des Symlinks
    (--symlink-install), weil save_map.sh in den Quellordner schreibt.
    """
    candidates = []
    for path in (map_yaml, os.path.realpath(map_yaml)):
        stem, _ = os.path.splitext(path)
        candidates.append(stem + '_pose.yaml')
    for pose_file in dict.fromkeys(candidates):
        if os.path.isfile(pose_file):
            with open(pose_file) as f:
                data = yaml.safe_load(f) or {}
            try:
                pose = (float(data['x']), float(data['y']), float(data['yaw']))
            except (KeyError, TypeError, ValueError):
                logger.warning(f'{pose_file}: x/y/yaw fehlen, nehme initial_x/y/yaw')
                return None
            logger.info(f'Startpose aus {pose_file}: x={pose[0]:.2f} y={pose[1]:.2f} '
                        f'yaw={pose[2]:.2f} ({math.degrees(pose[2]):.0f} Grad)')
            return pose
    logger.warning(f'Keine Pose-Datei gefunden ({candidates[0]}), nehme initial_x/y/yaw')
    return None


def _simulation(context):
    """sim.launch.py nur bei sim:=true einbinden.

    sim.launch.py würfelt das Layout schon beim Laden (current_layout.yaml).
    Ein Include mit IfCondition würde trotzdem geladen, deshalb OpaqueFunction.
    """
    if LaunchConfiguration('sim').perform(context).strip().lower() not in ('true', '1', 'yes'):
        return []
    pkg = get_package_share_directory('teambot_bringup')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'teleop': LaunchConfiguration('teleop'),
            # Das Argument gilt ohne Scope auch in dieser Datei, daher heißt
            # unser eigenes 'map_rviz'. GroupAction stört die TB4-Spawner.
            'rviz': 'false',
        }.items())]


def _localization_nodes(context):
    """Map Server, AMCL und Lifecycle Manager.

    OpaqueFunction, damit die Argumente als float/bool ankommen
    (initial_x:=1 geht dann auch).
    """
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    use_sim_time = arg('use_sim_time').lower() == 'true'
    params_file = arg('params_file')
    map_yaml = os.path.expanduser(arg('map'))

    if not os.path.isfile(map_yaml):
        raise RuntimeError(
            f'Karte nicht gefunden: {map_yaml}\n'
            'Erst mit mapping.launch.py kartieren und save_map.sh ausführen, '
            'dann colcon build (oder map:=<absoluter Pfad> angeben).')

    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        output='screen',
        parameters=[params_file, {
            'use_sim_time': use_sim_time,
            'yaml_filename': map_yaml,
        }])

    x, y, yaw = float(arg('initial_x')), float(arg('initial_y')), float(arg('initial_yaw'))
    if arg('use_saved_pose').lower() == 'true':
        saved = _saved_pose(map_yaml, launch.logging.get_logger('localization.launch'))
        if saved is not None:
            x, y, yaw = saved

    amcl = Node(
        package='nav2_amcl', executable='amcl', name='amcl', output='screen',
        parameters=[params_file, {
            'use_sim_time': use_sim_time,
            'set_initial_pose': arg('set_initial_pose').lower() == 'true',
            'initial_pose.x': x,
            'initial_pose.y': y,
            'initial_pose.z': 0.0,
            'initial_pose.yaw': yaw,
        }])

    # Map Server und AMCL sind Lifecycle-Nodes, der Manager aktiviert sie.
    lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization', output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }])

    return [map_server, amcl, lifecycle]


def generate_launch_description():
    pkg = get_package_share_directory('teambot_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')

    # Gleiche RViz-Konfiguration wie beim Mapping.
    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', os.path.join(pkg, 'rviz', 'mapping.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('map_rviz')))

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim', default_value='true',
            description='Simulation aus sim.launch.py mitstarten'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'map_rviz', default_value='true',
            description='Eigenes RViz (Fixed Frame map) starten'),
        DeclareLaunchArgument(
            'teleop', default_value='false',
            description='Teleop-Fenster öffnen (zum Testen, ob AMCL beim Fahren stimmt)'),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(pkg, 'maps', 'museum_map.yaml'),
            description='Pfad zur Karten-YAML (Nav2-Format)'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg, 'config', 'amcl_localization.yaml'),
            description='Parameter für map_server und amcl'),
        DeclareLaunchArgument(
            'set_initial_pose', default_value='true',
            description='true: AMCL startet an initial_x/y/yaw; '
                        'false: wartet auf /initialpose (z. B. RViz "2D Pose Estimate")'),
        DeclareLaunchArgument(
            'initial_x', default_value='0.0',
            description='Startpose im map-Frame [m]; 0 = Spawnpunkt beim Mapping'),
        DeclareLaunchArgument('initial_y', default_value='0.0',
                              description='Startpose im map-Frame [m]'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0',
                              description='Startausrichtung im map-Frame [rad]'),
        DeclareLaunchArgument(
            'use_saved_pose', default_value='false',
            description='true: Startpose aus <karte>_pose.yaml (schreibt save_map.sh beim '
                        'Speichern), für eine neue Runde bei laufender Simulation'),
        DeclareLaunchArgument(
            'start_delay', default_value='8.0',
            description='Sekunden bis zum Start (Roboter wird in sim.launch.py nach 5 s '
                        'gespawnt); mit sim:=false auf 0.0 setzen'),

        # Simulation ohne deren RViz
        OpaqueFunction(function=_simulation),
        TimerAction(period=LaunchConfiguration('start_delay'),
                    actions=[OpaqueFunction(function=_localization_nodes), rviz]),
    ])
