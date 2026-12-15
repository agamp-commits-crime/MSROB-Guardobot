#!/usr/bin/env python3
"""Automatische Kartierrunde: Museum mit Nav2 abfahren, danach Karte speichern.

Läuft in mapping.launch.py auto:=true zusammen mit SLAM Toolbox und den
Nav2-Servern (ohne Map Server und AMCL). Parameter: config/mapping_tour.yaml.

Strategien (Parameter strategy):
  explore    Frontier-Exploration: Der Roboter wählt seine Ziele selbst auf der
             wachsenden SLAM-Karte (siehe frontier_search.py), bis keine
             erreichbare Frontier mehr übrig ist.
  waypoints  Feste Wegpunkte aus der Config abfahren.

Ablauf:
  1. warten, bis SLAM (TF map -> base_link) und Nav2 bereit sind
  2. erkunden bzw. Wegpunkte abfahren
  3. zurück zum Nullpunkt der Karte (= Startpunkt)
  4. save_map.sh aufrufen

Status auf /mapping/status (std_msgs/String, transient local):
  MAPPING_STARTED, FRONTIER <i> ..., EXPLORATION_DONE ..., WAYPOINT <i>/<n> <name>,
  SAVING, MAP_READY, MAP_FAILED: <grund>
Exit-Code 0 = Karte gespeichert, 1 = Fehler.
"""
import math
import subprocess
import sys
import time

from action_msgs.msg import GoalStatus
from frontier_search import FrontierSearch
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class MappingTour(Node):

    def __init__(self):
        super().__init__('mapping_tour')
        self.declare_parameter('strategy', 'explore')

        # Wegpunkte
        self.declare_parameter('spawn_x', 13.38)
        self.declare_parameter('spawn_y', -7.11)
        self.declare_parameter('spawn_yaw', 0.0)
        self.declare_parameter('waypoints', [0.0])
        self.declare_parameter('waypoint_names', [''])
        self.declare_parameter('retry_failed', True)
        self.declare_parameter('goal_timeout', 240.0)

        # Exploration
        self.declare_parameter('travel_clearance', 0.22)
        self.declare_parameter('goal_clearance', 0.5)
        self.declare_parameter('min_frontier_size', 0.5)
        self.declare_parameter('gain_scale', 0.3)
        self.declare_parameter('unknown_opening', 0.1)
        self.declare_parameter('blacklist_radius', 0.6)
        self.declare_parameter('max_range_from_start', 0.0)
        self.declare_parameter('replan_period', 2.0)
        self.declare_parameter('progress_timeout', 30.0)
        self.declare_parameter('frontier_goal_timeout', 300.0)
        self.declare_parameter('max_explore_time', 3600.0)
        self.declare_parameter('max_frontier_goals', 60)
        self.declare_parameter('done_confirmations', 3)
        self.declare_parameter('skip_tight_goals', True)
        self.declare_parameter('recovery_timeout', 60.0)

        # Allgemein
        self.declare_parameter('return_to_start', True)
        self.declare_parameter('startup_timeout', 180.0)
        self.declare_parameter('nav2_retry_after', 45.0)
        self.declare_parameter('nav2_max_retries', 2)
        self.declare_parameter('settle_time', 3.0)
        self.declare_parameter('save_map', True)
        self.declare_parameter('map_name', 'museum_map')
        self.declare_parameter('map_dir', '')

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.status_pub = self.create_publisher(String, '/mapping/status', qos)

        # SLAM Toolbox schickt die Karte etwa einmal pro Sekunde.
        # VOLATILE funktioniert mit jedem Publisher.
        self.map_msg = None
        self.map_count = 0
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.lm_client = self.create_client(
            ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
        self.safe_poses = [(0.0, 0.0)]   # Posen, von denen aus Nav2 sicher weiterkam
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    # Hilfsfunktionen
    def p(self, name):
        return self.get_parameter(name).value

    def on_map(self, msg):
        self.map_msg = msg
        self.map_count += 1

    def status(self, text, error=False):
        self.status_pub.publish(String(data=text))
        # info und error getrennt aufrufen: rclpy erlaubt pro Codezeile nur eine Severity
        if error:
            self.get_logger().error(f'[Status] {text}')
        else:
            self.get_logger().info(f'[Status] {text}')

    def wait(self, seconds):
        """Warten und dabei Callbacks (TF, Karte) weiter abarbeiten."""
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def waypoints_in_map(self):
        """Wegpunkte aus Gazebo-Koordinaten in den map-Frame umrechnen."""
        flat = [float(v) for v in self.p('waypoints')]
        if len(flat) % 3 != 0 or len(flat) < 3:
            raise ValueError('waypoints muss x, y, Grad je Wegpunkt enthalten')
        names = list(self.p('waypoint_names'))
        sx, sy, syaw = self.p('spawn_x'), self.p('spawn_y'), self.p('spawn_yaw')
        c, s = math.cos(-syaw), math.sin(-syaw)
        result = []
        for i in range(0, len(flat), 3):
            dx, dy = flat[i] - sx, flat[i + 1] - sy
            name = names[i // 3] if i // 3 < len(names) and names[i // 3] else f'WP {i // 3 + 1}'
            result.append((name, c * dx - s * dy, s * dx + c * dy,
                           math.radians(flat[i + 2]) - syaw))
        return result

    def wait_for_slam(self, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.tf_buffer.can_transform('map', 'base_link', Time()):
                return True
        return False

    def lm_command(self, command, timeout):
        """Lifecycle-Manager-Kommando senden (0 = STARTUP, 3 = RESET)."""
        if not self.lm_client.wait_for_service(timeout_sec=5.0):
            return False
        fut = self.lm_client.call_async(ManageLifecycleNodes.Request(command=command))
        end = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.2)
        return fut.done() and fut.result() is not None and fut.result().success

    def wait_for_nav2(self, timeout):
        """Auf Nav2 warten. Kommt es nicht hoch (verlorene change_state-Antwort beim
        Start), wird es per RESET + STARTUP neu angestossen."""
        end = time.monotonic() + timeout
        retry_after = self.p('nav2_retry_after')
        retries = 0
        while rclpy.ok() and time.monotonic() < end:
            left = max(end - time.monotonic(), 0.1)
            if retries >= self.p('nav2_max_retries'):
                return self.nav.wait_for_server(timeout_sec=left)
            if self.nav.wait_for_server(timeout_sec=min(retry_after, left)):
                return True
            retries += 1
            self.get_logger().warn(f'Nav2 nicht bereit, starte neu (Versuch {retries}) ...')
            self.lm_command(3, 30.0)
            ok = self.lm_command(0, 60.0)
            self.get_logger().info(f'Nav2-Neustart: {"ok" if ok else "keine Bestaetigung"}')
        return False

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except Exception:  # noqa: BLE001
            return None
        return t.transform.translation.x, t.transform.translation.y

    # Nav2
    def send(self, name, x, y, yaw):
        """Ziel an Nav2 schicken, liefert das Goal-Handle oder None."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'          # Zeitstempel 0 = neueste TF
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        handle = None
        for _ in range(10):                         # Nav2 ist evtl. noch nicht aktiv
            fut = self.nav.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=30.0)
            handle = fut.result() if fut.done() else None
            if handle is not None and handle.accepted:
                break
            self.get_logger().warn(
                f'{name}: Ziel abgelehnt, Nav2 noch nicht bereit? Neuer Versuch ...')
            self.wait(3.0)
        else:
            return None
        return handle

    def cancel(self, handle):
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, cancel, timeout_sec=10.0)

    def go(self, name, x, y, yaw, timeout=None):
        """Ziel anfahren und auf das Ergebnis warten. True = erreicht."""
        timeout = self.p('goal_timeout') if timeout is None else timeout
        handle = self.send(name, x, y, yaw)
        if handle is None:
            return False

        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=timeout)
        if not result.done():
            self.get_logger().warn(f'{name}: Zeitlimit {timeout:.0f} s, breche ab')
            self.cancel(handle)
            return False
        ok = result.result().status == GoalStatus.STATUS_SUCCEEDED
        pose = self.robot_pose()
        where = f' (Roboter bei {pose[0]:.2f}, {pose[1]:.2f})' if pose else ''
        self.get_logger().info(f'{name}: {"erreicht" if ok else "NICHT erreicht"}{where}')
        return ok

    # Exploration
    def frontier_search(self):
        return FrontierSearch(
            travel_clearance=self.p('travel_clearance'),
            goal_clearance=self.p('goal_clearance'),
            min_frontier_size=self.p('min_frontier_size'),
            gain_scale=self.p('gain_scale'),
            unknown_opening=self.p('unknown_opening'),
            max_range_from_start=self.p('max_range_from_start'),
            skip_tight_goals=self.p('skip_tight_goals'))

    def recover(self):
        """Nach einem Fehlschlag zu zuletzt sicheren Posen zurückfahren.

        True = eine davon erreicht, False = der Roboter steckt fest.
        """
        for x, y in reversed(self.safe_poses[-4:]):
            self.status(f'RECOVERY zurueck nach ({x:.2f}, {y:.2f})')
            if self.go('Rueckzug', x, y, 0.0, timeout=self.p('recovery_timeout')):
                return True
        return False

    def wait_for_map(self, newer_than, timeout):
        """Warten, bis eine Karte nach Nummer newer_than angekommen ist."""
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end and self.map_count <= newer_than:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.map_msg is not None

    def go_frontier(self, n, f, search):
        """Frontier anfahren. Ist sie unterwegs schon kartiert, wird abgebrochen.

        Ergebnis: 'explored', 'reached', 'failed', 'stuck', 'timeout' oder 'rejected'.
        """
        name = f'Frontier {n}'
        handle = self.send(name, f.goal_x, f.goal_y, f.yaw)
        if handle is None:
            return 'rejected'
        result = handle.get_result_async()
        start = last_check = last_move = time.monotonic()
        last_pos = self.robot_pose()
        seen_map = self.map_count
        while rclpy.ok() and not result.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            now = time.monotonic()
            if now - start > self.p('frontier_goal_timeout'):
                self.cancel(handle)
                return 'timeout'
            pos = self.robot_pose()
            if pos is not None and (last_pos is None or
                                    math.hypot(pos[0] - last_pos[0], pos[1] - last_pos[1]) > 0.1):
                last_pos, last_move = pos, now
            if now - last_move > self.p('progress_timeout'):
                self.cancel(handle)
                return 'stuck'
            if now - last_check > self.p('replan_period') and self.map_count > seen_map:
                last_check, seen_map = now, self.map_count
                search.set_map_msg(self.map_msg)
                if search.explored(f.front_x, f.front_y):
                    self.cancel(handle)
                    return 'explored'
        if not result.done():
            return 'failed'
        return 'reached' if result.result().status == GoalStatus.STATUS_SUCCEEDED else 'failed'

    def explore(self):
        """Frontiers anfahren, bis keine mehr erreichbar ist.

        True = vollständig erkundet, False = Limit erreicht, None = keine Karte.
        """
        if not self.wait_for_map(0, self.p('startup_timeout')):
            self.status('MAP_FAILED: keine Karte auf /map (läuft SLAM Toolbox?)', error=True)
            return None
        search = self.frontier_search()
        blacklist = []
        t0 = time.monotonic()
        goals = 0
        empty = 0
        fail_streak = 0
        last_map = 0
        while rclpy.ok():
            if time.monotonic() - t0 > self.p('max_explore_time'):
                self.get_logger().warn('Zeitlimit max_explore_time erreicht, beende Erkundung.')
                return False
            if goals >= self.p('max_frontier_goals'):
                self.get_logger().warn('max_frontier_goals erreicht, beende Erkundung.')
                return False
            self.wait_for_map(last_map, 3.0)       # auf der neuesten Karte planen
            last_map = self.map_count
            pose = self.robot_pose()
            if pose is None:
                self.wait(1.0)
                continue
            search.set_map_msg(self.map_msg)
            frontiers = search.find(pose[0], pose[1], blacklist, self.p('blacklist_radius'))
            if not frontiers:
                # erst nach mehreren leeren Suchen aufhören, die Karte hinkt etwas nach
                empty += 1
                if empty >= self.p('done_confirmations'):
                    self.status(f'EXPLORATION_DONE nach {goals} Zielen, '
                                f'{time.monotonic() - t0:.0f} s')
                    return True
                self.wait(2.0)
                continue
            empty = 0
            f = frontiers[0]
            goals += 1
            self.status(f'FRONTIER {goals} ({f.goal_x:.2f}, {f.goal_y:.2f}), '
                        f'Länge {f.size_m:.1f} m, Weg {f.path_m:.1f} m, {len(frontiers)} offen')
            outcome = self.go_frontier(goals, f, search)
            pos = self.robot_pose()
            where = f', Roboter bei ({pos[0]:.2f}, {pos[1]:.2f})' if pos else ''
            self.get_logger().info(f'Frontier {goals}: {outcome}{where}')
            # Eine Frontier, die nach dem Anfahren noch da ist, kann man von dort
            # nicht einsehen. Sie kommt auf die Sperrliste, genauso wie gescheiterte.
            if outcome != 'explored':
                blacklist.append((f.front_x, f.front_y))
                blacklist.append((f.goal_x, f.goal_y))
            if outcome in ('explored', 'reached'):
                fail_streak = 0
                if pos is not None:
                    self.safe_poses.append((pos[0], pos[1]))
            else:
                # ein einzelner Abbruch ist normal, zwei hintereinander deuten auf Festfahren hin
                fail_streak += 1
                if fail_streak >= 2:
                    if not self.recover():
                        self.get_logger().error('Roboter steckt fest, beende Erkundung.')
                        return False
                    fail_streak = 0
        return False

    # Wegpunkte
    def run_waypoints(self, wps):
        failed = []
        for i, (name, x, y, yaw) in enumerate(wps, start=1):
            self.status(f'WAYPOINT {i}/{len(wps)} {name}')
            if not self.go(name, x, y, yaw):
                failed.append((name, x, y, yaw))

        if failed and self.p('retry_failed'):
            self.get_logger().info(f'Wiederhole {len(failed)} nicht erreichte Wegpunkte')
            failed = [wp for wp in failed if not self.go(*wp)]
        return failed

    def save(self):
        cmd = ['ros2', 'run', 'teambot_bringup', 'save_map.sh', self.p('map_name')]
        if self.p('map_dir'):
            cmd.append(self.p('map_dir'))
        self.get_logger().info('Speichere Karte: ' + ' '.join(cmd))
        try:
            done = subprocess.run(cmd, timeout=180, check=False)
        except subprocess.TimeoutExpired:
            return False
        return done.returncode == 0

    # Ablauf
    def run(self):
        strategy = str(self.p('strategy')).strip().lower()
        if strategy not in ('explore', 'waypoints'):
            self.status(f'MAP_FAILED: unbekannte strategy "{strategy}" '
                        '(explore oder waypoints)', error=True)
            return False
        wps = []
        if strategy == 'waypoints':
            try:
                wps = self.waypoints_in_map()
            except ValueError as e:
                self.status(f'MAP_FAILED: {e}', error=True)
                return False
        self.status('MAPPING_STARTED')
        self.get_logger().info(f'Strategie: {strategy}')

        startup = self.p('startup_timeout')
        if not self.wait_for_slam(startup):
            self.status('MAP_FAILED: kein TF map -> base_link (läuft SLAM Toolbox?)', error=True)
            return False
        if not self.wait_for_nav2(startup):
            self.status('MAP_FAILED: Nav2 (navigate_to_pose) nicht erreichbar', error=True)
            return False

        failed = []
        if strategy == 'explore':
            done = self.explore()
            if done is None:
                return False
            if not done:
                self.get_logger().warn('Erkundung nicht vollständig. Karte wird trotzdem '
                                       'gespeichert, bitte in RViz prüfen.')
        else:
            failed = self.run_waypoints(wps)

        if self.p('return_to_start'):
            self.status('WAYPOINT Start (0, 0, 0)')
            reached = self.go('Startpunkt', 0.0, 0.0, 0.0)
            if not reached and self.recover():
                reached = self.go('Startpunkt', 0.0, 0.0, 0.0)
            if not reached:
                self.get_logger().warn('Startpunkt nicht erreicht. save_map.sh speichert die '
                                       'echte Pose, use_saved_pose:=true nimmt sie.')

        if failed:
            self.get_logger().warn('Nicht erreicht: ' + ', '.join(f[0] for f in failed)
                                   + '. Karte dort ggf. lückenhaft, bitte in RViz prüfen.')

        self.wait(self.p('settle_time'))
        if not self.p('save_map'):
            self.status('MAP_READY (nicht gespeichert, save_map:=false)')
            return True
        self.status('SAVING')
        if self.save():
            self.status('MAP_READY')
            self.wait(1.0)        # damit späte Abonnenten den Status noch bekommen
            return True
        self.status('MAP_FAILED: save_map.sh fehlgeschlagen', error=True)
        self.wait(1.0)
        return False


def main(args=None):
    rclpy.init(args=args)
    node = MappingTour()
    try:
        ok = node.run()
    except KeyboardInterrupt:
        ok = False
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
