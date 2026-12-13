#!/usr/bin/env python3
"""Automatische Kartierrunde: Wegpunkte mit Nav2 abfahren, dann Karte speichern.

Läuft in mapping.launch.py auto:=true, zusammen mit SLAM Toolbox und den
Nav2-Servern (ohne Map Server und AMCL). Wegpunkte und Einstellungen:
config/mapping_tour.yaml.

Ablauf:
  1. warten, bis SLAM läuft (TF map -> base_link) und Nav2 Ziele annimmt
  2. Wegpunkte nacheinander anfahren (nicht erreichte am Ende einmal wiederholen)
  3. zurück zum Nullpunkt der Karte (= Spawnpunkt), kurz warten
  4. save_map.sh aufrufen (Karte + Pose + feste Hindernisse, alte Karte ins Archiv)

Status auf /mapping/status (std_msgs/String, transient local):
  MAPPING_STARTED, WAYPOINT <i>/<n> <name>, SAVING, MAP_READY, MAP_FAILED: <grund>
Exit-Code 0 = Karte gespeichert, 1 = Fehler.
"""
import math
import subprocess
import sys
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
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
        self.declare_parameter('spawn_x', 13.38)
        self.declare_parameter('spawn_y', -7.11)
        self.declare_parameter('spawn_yaw', 0.0)
        self.declare_parameter('waypoints', [0.0])
        self.declare_parameter('waypoint_names', [''])
        self.declare_parameter('return_to_start', True)
        self.declare_parameter('retry_failed', True)
        self.declare_parameter('goal_timeout', 240.0)
        self.declare_parameter('startup_timeout', 180.0)
        self.declare_parameter('settle_time', 3.0)
        self.declare_parameter('save_map', True)
        self.declare_parameter('map_name', 'museum_map')
        self.declare_parameter('map_dir', '')

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.status_pub = self.create_publisher(String, '/mapping/status', qos)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    # ---------------------------------------------------------------- Hilfen
    def p(self, name):
        return self.get_parameter(name).value

    def status(self, text, error=False):
        self.status_pub.publish(String(data=text))
        (self.get_logger().error if error else self.get_logger().info)(f'[Status] {text}')

    def wait(self, seconds):
        """Echtzeit warten und dabei TF & Co. weiter verarbeiten."""
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def waypoints_in_map(self):
        """Weltkoordinaten aus der Config -> map-Frame (Nullpunkt = Spawnpunkt)."""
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

    # ------------------------------------------------------------- Bausteine
    def wait_for_slam(self, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.tf_buffer.can_transform('map', 'base_link', Time()):
                return True
        return False

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except Exception:  # noqa: BLE001  (TF noch nicht da)
            return None
        return t.transform.translation.x, t.transform.translation.y

    def go(self, name, x, y, yaw):
        """Ein Ziel anfahren. True = erreicht."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'          # Stempel 0 = neueste TF
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        handle = None
        for _ in range(10):                         # Nav2 evtl. noch nicht aktiv
            fut = self.nav.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=30.0)
            handle = fut.result() if fut.done() else None
            if handle is not None and handle.accepted:
                break
            self.get_logger().warn(
                f'{name}: Ziel abgelehnt, Nav2 noch nicht bereit? Neuer Versuch ...')
            self.wait(3.0)
        else:
            return False

        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=self.p('goal_timeout'))
        if not result.done():
            self.get_logger().warn(f'{name}: Zeitlimit {self.p("goal_timeout"):.0f} s, breche ab')
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel, timeout_sec=10.0)
            return False
        ok = result.result().status == GoalStatus.STATUS_SUCCEEDED
        pose = self.robot_pose()
        where = f' (Roboter bei {pose[0]:.2f}, {pose[1]:.2f})' if pose else ''
        self.get_logger().info(f'{name}: {"erreicht" if ok else "NICHT erreicht"}{where}')
        return ok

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

    # ------------------------------------------------------------------ Ablauf
    def run(self):
        try:
            wps = self.waypoints_in_map()
        except ValueError as e:
            self.status(f'MAP_FAILED: {e}', error=True)
            return False
        self.status('MAPPING_STARTED')

        startup = self.p('startup_timeout')
        if not self.wait_for_slam(startup):
            self.status('MAP_FAILED: kein TF map -> base_link (läuft SLAM Toolbox?)', error=True)
            return False
        if not self.nav.wait_for_server(timeout_sec=startup):
            self.status('MAP_FAILED: Nav2 (navigate_to_pose) nicht erreichbar', error=True)
            return False

        failed = []
        for i, (name, x, y, yaw) in enumerate(wps, start=1):
            self.status(f'WAYPOINT {i}/{len(wps)} {name}')
            if not self.go(name, x, y, yaw):
                failed.append((name, x, y, yaw))

        if failed and self.p('retry_failed'):
            self.get_logger().info(f'Wiederhole {len(failed)} nicht erreichte Wegpunkte')
            failed = [wp for wp in failed if not self.go(*wp)]

        if self.p('return_to_start'):
            self.status('WAYPOINT Start (0, 0, 0)')
            if not self.go('Startpunkt', 0.0, 0.0, 0.0):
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
            self.wait(1.0)        # Status noch an späte Abonnenten ausliefern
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
