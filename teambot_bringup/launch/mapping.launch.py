"""Mapping mit SLAM Toolbox im Museum (Museum3, Stand 13.12.).

Startet (optional) die Simulation aus sim.launch.py und dazu SLAM Toolbox
im Online-Async-Modus mit unseren eigenen Parametern.

Zwei Betriebsarten:

  1) Von Hand kartieren (Standard, Exercise-2-Meilenstein):
       ros2 launch teambot_bringup mapping.launch.py
     Teleop-Fenster geht auf, Museum abfahren, zum Startpunkt zurück,
     dann in einem zweiten Terminal:  ros2 run teambot_bringup save_map.sh

  2) Automatische Kartierrunde (Extra-Schwierigkeit "jede Runde neu kartieren"):
       ros2 launch teambot_bringup mapping.launch.py auto:=true
     Zusätzlich laufen Nav2 (Parameter aus teambot_navigation) und
     mapping_tour.py. Der Roboter fährt die Wegpunkte aus
     config/mapping_tour.yaml ab (an allen fünf Ausstellungsplätzen vorbei),
     kehrt zum Startpunkt zurück, speichert die Karte selbst und meldet
     MAP_READY auf /mapping/status.
     Mit shutdown_when_done:=true beendet sich danach das ganze Launch
     (so nutzt es scripts/new_round.sh).

Simulation läuft schon in einem anderen Terminal:  sim:=false
  (dann wird sim.launch.py gar nicht geladen und current_layout.yaml
  bleibt unverändert, siehe _simulation()).

Nie gleichzeitig mit localization.launch.py: beide veröffentlichen map -> odom.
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
    """sim.launch.py nur laden, wenn sim:=true.

    Wichtig seit dem Zufalls-Layout (random_spawn.py): sim.launch.py würfelt
    die Ausstellung schon beim LADEN neu und überschreibt dabei
    ~/.ros/museum/current_layout.yaml. Ein normales Include mit
    IfCondition(sim) wird von ROS 2 Launch trotzdem geladen (beim Prüfen der
    Launch-Argumente). Bei sim:=false passte die Layout-Datei dann nicht mehr
    zur laufenden Simulation. Mit dieser Funktion wird die Datei bei
    sim:=false gar nicht angefasst und bei sim:=true genau einmal erzeugt.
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
            # Achtung: In Jazzy gilt dieser Wert danach auch in DIESER Datei
            # (Include ohne Scope). Darum heißt unser eigener Schalter 'map_rviz'.
            # Ein GroupAction-Scope geht nicht: Er bricht die verzögerten
            # Controller-Spawner im TB4-Spawn ('namespace' does not exist).
            'rviz': 'false',
        }.items())]


def _auto_tour(context):
    """Nav2 + Wegpunkt-Runde, nur mit auto:=true."""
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

    # Nur die Nav2-Server, KEIN Map Server und KEIN AMCL: Die Karte (/map)
    # und map -> odom kommen während der Runde von SLAM Toolbox.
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

    # SLAM Toolbox ist in Jazzy ein Lifecycle-Node. Das offizielle Launch-File
    # übernimmt configure/activate, deshalb binden wir es ein statt den Node
    # selbst zu starten.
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

    # Gleich wie in teambot_navigation/navigation.launch.py: Die Ladestation
    # aus dem TB4-Spawn wird entfernt. So ist die Welt beim Kartieren dieselbe
    # wie beim Navigieren, und Nav2 fährt in der Auto-Runde nicht in das Dock
    # (das Lidar sieht es nicht, es ist zu niedrig). Ist es schon weg, passiert nichts.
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
            description='Ladestation aus Gazebo entfernen (wie im Navigations-Launch)'),
        DeclareLaunchArgument(
            'auto', default_value='false',
            description='true: automatische Kartierrunde mit Nav2 und Wegpunkten, '
                        'Karte wird am Ende selbst gespeichert'),
        DeclareLaunchArgument(
            'tour_file',
            default_value=os.path.join(pkg, 'config', 'mapping_tour.yaml'),
            description='Wegpunkte der Auto-Runde'),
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
        # Erst starten, wenn Roboter, TF und /scan da sind – sonst viele
        # "Message Filter dropping message"-Warnungen am Anfang.
        TimerAction(period=LaunchConfiguration('slam_delay'), actions=[slam, rviz]),
        TimerAction(period=12.0, actions=[remove_dock]),
        # Nav2 + Runde erst nach dem Dock-Entfernen; mapping_tour.py wartet
        # zusätzlich selbst auf SLAM (TF map -> base_link) und Nav2.
        TimerAction(period=15.0, actions=[OpaqueFunction(function=_auto_tour)]),
    ])
