"""Mapping mit SLAM Toolbox im Museum.

Startet (optional) die Simulation aus sim.launch.py und dazu SLAM Toolbox
im Online-Async-Modus mit unseren eigenen Parametern.

Beispiele:
  # Manuell kartieren (Teleop-Fenster geht automatisch auf):
  ros2 launch teambot_bringup mapping.launch.py

  # Nur SLAM, Simulation läuft schon in einem anderen Terminal:
  ros2 launch teambot_bringup mapping.launch.py sim:=false

  # Für die Mission (Extra-Schwierigkeit): ohne Teleop, Nav2/Exploration kommen dazu
  ros2 launch teambot_bringup mapping.launch.py teleop:=false

Karte speichern:  ros2 run teambot_bringup save_map.sh   (siehe scripts/save_map.sh)
Danach navigieren: ros2 launch teambot_bringup localization.launch.py (Nav2 Map Server + AMCL)
Neue Runde:       dieses Launch mit sim:=false neu starten, kartieren, save_map.sh,
                  dann localization.launch.py sim:=false (lädt die neue museum_map.yaml)

Nie gleichzeitig mit localization.launch.py: beide veröffentlichen map -> odom.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('teambot_bringup')
    slam_pkg = get_package_share_directory('slam_toolbox')

    sim = LaunchConfiguration('sim')
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params = LaunchConfiguration('slam_params_file')

    # Simulation (Welt + TB4 + Bridge + Teleop) aus Exercise 1.
    # Deren RViz bleibt aus, wir starten unten eines mit Fixed Frame "map".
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
        condition=IfCondition(sim))

    # SLAM Toolbox ist in Jazzy ein Lifecycle-Node. Das offizielle Launch-File
    # übernimmt configure/activate, deshalb binden wir es ein statt den Node
    # selbst zu starten.
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params,
            'autostart': 'true',
        }.items())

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
            'teleop', default_value='true',
            description='Teleop-Fenster zum manuellen Kartieren öffnen'),
        DeclareLaunchArgument(
            'map_rviz', default_value='true',
            description='Eigenes RViz (Fixed Frame map) starten'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(pkg, 'config', 'slam_toolbox_mapping.yaml'),
            description='Parameterdatei für SLAM Toolbox'),
        DeclareLaunchArgument(
            'slam_delay', default_value='8.0',
            description='Sekunden bis SLAM startet (Roboter wird in sim.launch.py nach 5 s gespawnt)'),

        simulation,
        # Erst starten, wenn Roboter, TF und /scan da sind – sonst viele
        # "Message Filter dropping message"-Warnungen am Anfang.
        TimerAction(period=LaunchConfiguration('slam_delay'), actions=[slam]),
        TimerAction(period=LaunchConfiguration('slam_delay'), actions=[rviz]),
    ])
