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

Nie gleichzeitig mit mapping.launch.py starten: SLAM Toolbox veröffentlicht
ebenfalls map -> odom.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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

    amcl = Node(
        package='nav2_amcl', executable='amcl', name='amcl', output='screen',
        parameters=[params_file, {
            'use_sim_time': use_sim_time,
            'set_initial_pose': arg('set_initial_pose').lower() == 'true',
            'initial_pose.x': float(arg('initial_x')),
            'initial_pose.y': float(arg('initial_y')),
            'initial_pose.z': 0.0,
            'initial_pose.yaw': float(arg('initial_yaw')),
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

    # Simulation (Welt + TB4 + Bridge) aus Exercise 1, ohne deren RViz und Teleop.
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'teleop': LaunchConfiguration('teleop'),
            # Achtung: In Jazzy gilt dieser Wert danach auch in DIESER Datei
            # (Include ohne Scope). Darum heißt unser eigener Schalter 'map_rviz'.
            # Ein GroupAction-Scope geht nicht: Er bricht die verzögerten
            # Controller-Spawner im TB4-Spawn ('namespace' does not exist).
            'rviz': 'false',
        }.items(),
        condition=IfCondition(LaunchConfiguration('sim')))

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
            'start_delay', default_value='8.0',
            description='Sekunden bis zum Start (Roboter wird in sim.launch.py nach 5 s '
                        'gespawnt); mit sim:=false auf 0.0 setzen'),

        simulation,
        TimerAction(period=LaunchConfiguration('start_delay'),
                    actions=[OpaqueFunction(function=_localization_nodes), rviz]),
    ])
