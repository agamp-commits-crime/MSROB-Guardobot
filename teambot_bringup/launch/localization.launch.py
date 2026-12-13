"""Lokalisierung auf der gespeicherten Museumskarte (Nav2 Map Server + AMCL).

Schnittstelle Mapping -> Navigation:
  - lädt maps/museum_map.yaml (oder map:=...) in den Nav2 Map Server -> Topic /map
  - AMCL veröffentlicht map -> odom, die Simulation odom -> base_link
  - Initialpose über initial_x / initial_y / initial_yaw (im map-Frame)

Beispiele:
  # Test allein: Simulation + Lokalisierung + RViz
  ros2 launch teambot_bringup localization.launch.py

  # Aus dem Navigations-Launch einbinden (Simulation läuft dort schon):
  ros2 launch teambot_bringup localization.launch.py sim:=false map_rviz:=false start_delay:=0.0

  # Andere Karte / andere Startpose:
  ros2 launch teambot_bringup localization.launch.py \
      map:=/pfad/zu/museum_map_runde2.yaml initial_x:=1.0 initial_y:=0.5 initial_yaw:=1.57

  # Neue Runde bei laufender Simulation: Startpose = Pose beim Speichern der Karte
  # (save_map.sh schreibt sie nach maps/museum_map_pose.yaml)
  ros2 launch teambot_bringup localization.launch.py sim:=false start_delay:=0.0 \
      use_saved_pose:=true

Nie gleichzeitig mit mapping.launch.py starten: SLAM Toolbox veröffentlicht
ebenfalls map -> odom.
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
    """Pose aus <karte>_pose.yaml (von save_map.sh) lesen, sonst None.

    Gesucht wird neben der angegebenen Karte und neben der echten Datei
    (bei colcon build --symlink-install zeigt install/ in den Quellordner,
    dort schreibt save_map.sh auch eine neu angelegte Pose-Datei hin).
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
    """sim.launch.py nur laden, wenn sim:=true.

    sim.launch.py würfelt die Ausstellung schon beim LADEN neu
    (random_spawn.py, überschreibt ~/.ros/museum/current_layout.yaml).
    Ein Include mit IfCondition(sim) lädt ROS 2 Launch trotzdem (beim Prüfen
    der Launch-Argumente). Bei sim:=false – z. B. aus dem Navigations-Launch
    oder bei einer neuen Runde – passte die Layout-Datei dann nicht mehr zur
    laufenden Simulation. So wird sie nur angefasst, wenn wir wirklich starten.
    """
    if LaunchConfiguration('sim').perform(context).strip().lower() not in ('true', '1', 'yes'):
        return []
    pkg = get_package_share_directory('teambot_bringup')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'teleop': LaunchConfiguration('teleop'),
            # Achtung: In Jazzy gilt dieser Wert danach auch in DIESER Datei
            # (Include ohne Scope). Darum heißt unser eigener Schalter 'map_rviz'.
            # Ein GroupAction-Scope geht nicht: Er bricht die verzögerten
            # Controller-Spawner im TB4-Spawn ('namespace' does not exist).
            'rviz': 'false',
        }.items())]


def _localization_nodes(context):
    """Map Server, AMCL und Lifecycle Manager.

    Als OpaqueFunction, damit die Launch-Argumente sauber in float/bool
    umgewandelt werden (z. B. initial_x:=1 statt 1.0 funktioniert auch).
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

    # Map Server und AMCL sind Lifecycle-Nodes: der Manager macht configure + activate.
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

    # Gleiche RViz-Config wie beim Mapping: Fixed Frame map, Karte, Scan,
    # Werkzeug "2D Pose Estimate" für die Initialpose.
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

        # Simulation (Welt + TB4 + Bridge) aus Exercise 1, ohne deren RViz und Teleop.
        OpaqueFunction(function=_simulation),
        TimerAction(period=LaunchConfiguration('start_delay'),
                    actions=[OpaqueFunction(function=_localization_nodes), rviz]),
    ])
