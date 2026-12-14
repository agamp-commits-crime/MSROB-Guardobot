import itertools
import math
import re
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection3DArray

from teambot_interfaces.msg import (
    NavigationGoal,
    NavigationStatus
)

# Fuenf feste Ausstellungsplaetze (Gazebo-Weltkoordinaten, MUSEUM_INTERFACE.md).
# stand = ArUco-Staender, view = Blickpunkt ca. 1 m davor (aus config/mapping_tour.yaml,
# gegen Museum3collision geprueft), yaw = Blickrichtung in Grad. Platz n gehoert zu Kaefig n.
PLACES = {
    1: {'stand': (14.37, -2.43), 'view': (14.38, -3.36), 'yaw': 90.0},
    2: {'stand': (20.95, -2.89), 'view': (20.38, -3.81), 'yaw': 50.0},
    3: {'stand': (16.86, -7.99), 'view': (16.98, -6.96), 'yaw': -90.0},
    4: {'stand': (4.94, -8.04), 'view': (6.08, -7.41), 'yaw': -153.0},
    5: {'stand': (7.56, -2.92), 'view': (7.56, -3.91), 'yaw': 90.0},
}

# Werte je Marker-ID (teambot_bringup/config/exhibit_values.yaml), falls die Datei fehlt
DEFAULT_MARKER_VALUES = {
    0: 5000, 1: 10000, 2: 15000, 3: 20000, 4: 25000,
    5: 30000, 6: 40000, 7: 50000, 8: 75000, 9: 100000,
}


class MissionController(Node):
    """Mission: Plaetze erkunden (Marker sehen), nach Wert sortiert anfahren, Kaefig senken."""

    def __init__(self):
        super().__init__('mission_controller')

        self.goal_publisher = self.create_publisher(
            NavigationGoal, '/navigation/goal', 10)
        self.status_publisher = self.create_publisher(
            String, '/mission/status', 10)

        self.create_subscription(
            NavigationStatus, '/navigation/status',
            self.navigation_status_callback, 10)
        self.create_subscription(
            Detection3DArray, '/perception/exhibits',
            self.perception_callback, 10)

        # Dummy-Perception (Klassen statt Marker-IDs), nur wenn dummy_perception:=true
        self.declare_parameter('class_names', ['vase', 'statue', 'painting'])
        self.declare_parameter('class_values', [100, 80, 60])
        self.class_values = dict(zip(
            self.get_parameter('class_names').value,
            self.get_parameter('class_values').value))

        self.declare_parameter('approach_distance', 1.0)
        self.declare_parameter('min_clearance', 0.45)
        self.declare_parameter('spawn_x', 13.38)
        self.declare_parameter('spawn_y', -7.11)
        self.declare_parameter('scout', True)          # erst alle Plaetze ansehen
        self.declare_parameter('expected_stands', 5)
        self.declare_parameter('dwell_time', 5.0)      # s (Simzeit) am Blickpunkt stehen
        self.declare_parameter('lower_cage', True)
        self.declare_parameter('cage_down', -4.8)
        self.declare_parameter('max_attempts', 3)
        self.declare_parameter('start_delay', 3.0)
        # Erkundungsreihenfolge: 'optimal' (kuerzeste Gesamtstrecke) oder 'nearest' (naechster Platz)
        self.declare_parameter('scout_order', 'optimal')
        # Sichern auf dem Weg: Objekt mit Umweg < detour_limit (m) vorziehen, 0 = aus (klassisch)
        self.declare_parameter(
            'detour_limit', 2.0, ParameterDescriptor(dynamic_typing=True))
        # Perception beim Missionsstart zuruecksetzen (false = Erkennungen aus der
        # Kartierrunde behalten, dann entfaellt das Erkunden fuer bereits gesehene Marker)
        self.declare_parameter('reset_perception', True)
        # Anfahrpunkt immer aus der Markerposition berechnen statt feste Blickpunkte
        self.declare_parameter('view_from_marker', False)

        self.max_attempts = self.get_parameter('max_attempts').value
        self.marker_values = self.load_marker_values()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.map_msg = None
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)

        self.cage_publishers = {
            n: self.create_publisher(Float64, f'/museum/cage_{n:02d}/cmd_pos', 10)
            for n in PLACES}
        self.reset_client = self.create_client(Trigger, '/perception/reset')

        self.phase = 'WAIT_START'      # WAIT_START, WAIT_DETECT, SCOUT, SECURE, DONE
        self.known = {}                # Name -> Objekt-Dict
        self.visited = set()           # besuchte Plaetze (Scouting)
        self.current_task = None
        self.current_attempt = 0
        self.next_goal_id = 1
        self.current_goal_id = None
        self.reset_requested = False
        self.reset_done = False
        self.wait_since = self.get_clock().now()
        self._dwell_timer = None
        self._cage_timers = []
        self.t_start = None
        self.w_start = None
        self.t_scout = None

        self.create_timer(1.0, self.startup_tick)

        self.get_logger().info('Mission Controller gestartet.')
        self.get_logger().info(
            'Warte auf Karte und Perception (/perception/exhibits) ...')

    # ------------------------------------------------------------------ Hilfen
    def load_marker_values(self):
        values = dict(DEFAULT_MARKER_VALUES)
        try:
            path = get_package_share_directory('teambot_bringup') + \
                '/config/exhibit_values.yaml'
            with open(path) as f:
                data = yaml.safe_load(f)
            values = {int(k): int(v) for k, v in data['marker_values'].items()}
            self.get_logger().info(f'Marker-Werte aus {path} geladen.')
        except Exception as e:
            self.get_logger().warn(
                f'exhibit_values.yaml nicht lesbar ({e}), nehme Standardwerte.')
        return values

    def to_map(self, wx, wy):
        return (wx - self.get_parameter('spawn_x').value,
                wy - self.get_parameter('spawn_y').value)

    def place_view(self, n):
        p = PLACES[n]
        vx, vy = self.to_map(*p['view'])
        return vx, vy, math.radians(p['yaw'])

    def place_stand(self, n):
        return self.to_map(*PLACES[n]['stand'])

    def nearest_place(self, x, y):
        best = None
        for n in PLACES:
            sx, sy = self.place_stand(n)
            d = math.hypot(sx - x, sy - y)
            if best is None or d < best[0]:
                best = (d, n)
        return best[1], best[0]

    def robot_xy(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return 0.0, 0.0

    def publish_status(self, status):
        msg = String()
        msg.data = status
        self.status_publisher.publish(msg)
        self.get_logger().info(f'Missionsstatus: {status}')

    def map_callback(self, msg):
        self.map_msg = msg

    # ------------------------------------------------------------------ Start
    def startup_tick(self):
        """Wartet auf Karte, setzt Perception zurueck und beginnt dann die Mission."""
        if self.phase != 'WAIT_START':
            return
        if self.map_msg is None:
            return
        waited = (self.get_clock().now() - self.wait_since).nanoseconds / 1e9
        if waited < self.get_parameter('start_delay').value:
            return

        if not self.reset_requested:
            if not self.get_parameter('reset_perception').value:
                self.get_logger().info(
                    'Kein Perception-Reset, bereits erkannte Marker bleiben erhalten.')
                self.reset_requested = True
                self.reset_done = True
            elif self.reset_client.service_is_ready():
                self.reset_requested = True
                fut = self.reset_client.call_async(Trigger.Request())
                fut.add_done_callback(self.on_reset_done)
                self.get_logger().info('Setze Perception zurueck (/perception/reset) ...')
            elif waited > 10.0:
                self.get_logger().warn(
                    '/perception/reset nicht verfuegbar, starte ohne Reset.')
                self.reset_requested = True
                self.reset_done = True
            return

        if not self.reset_done:
            return

        self.begin_mission()

    def on_reset_done(self, future):
        try:
            self.get_logger().info(f'Perception-Reset: {future.result().message}')
        except Exception as e:
            self.get_logger().warn(f'Perception-Reset fehlgeschlagen: {e}')
        self.reset_done = True

    def elapsed(self):
        sim = (self.get_clock().now() - self.t_start).nanoseconds / 1e9
        return sim, time.monotonic() - self.w_start

    def begin_mission(self):
        self.t_start = self.get_clock().now()
        self.w_start = time.monotonic()
        self.publish_status('MISSION_STARTED')
        if self.get_parameter('scout').value:
            self.phase = 'SCOUT'
            self.get_logger().info('Phase 1: Plaetze ansehen, damit Perception alle Staender kennt.')
            self.scout_next()
        else:
            self.phase = 'WAIT_DETECT'
            self.get_logger().info('Warte auf Objekterkennungen ...')

    # ------------------------------------------------------------------ Perception
    def parse_detection(self, det):
        if not det.results:
            return None
        hyp = det.results[0].hypothesis
        pos = det.results[0].pose.pose.position
        name = det.id
        value = None
        m = re.fullmatch(r'stand(\d+)', name)
        if m:
            value = self.marker_values.get(int(m.group(1)))
        if value is None:
            value = self.class_values.get(hyp.class_id)
        if value is None:
            self.get_logger().warn(
                f'{name}: kein Wert bekannt (Klasse {hyp.class_id}), wird ignoriert.',
                throttle_duration_sec=5.0)
            return None
        return {'name': name, 'class': hyp.class_id, 'value': value,
                'x': pos.x, 'y': pos.y, 'secured': False, 'skipped': False}

    def perception_callback(self, msg):
        if self.phase in ('WAIT_START', 'DONE'):
            return
        if not msg.detections:
            return
        if msg.header.frame_id != 'map':
            self.get_logger().error(
                f'Erwartet wurde frame_id "map", erhalten: "{msg.header.frame_id}"',
                throttle_duration_sec=5.0)
            return

        for det in msg.detections:
            info = self.parse_detection(det)
            if info is None:
                continue
            old = self.known.get(info['name'])
            if old is None:
                self.known[info['name']] = info
                self.get_logger().info(
                    f"Neues Objekt: {info['name']} ({info['value']}) "
                    f"bei ({info['x']:.2f}, {info['y']:.2f})")
            elif not old['secured']:
                old['x'], old['y'] = info['x'], info['y']

        if self.phase == 'WAIT_DETECT' and self.known:
            self.begin_secure()

    # ------------------------------------------------------------------ Phase 1: Scouting
    def covered(self, n):
        sx, sy = self.place_stand(n)
        return any(math.hypot(o['x'] - sx, o['y'] - sy) < 1.0
                   for o in self.known.values())

    def best_first_place(self, cand, rx, ry):
        """Erster Platz der kuerzesten Rundreise (Luftlinie) durch alle uebrigen Plaetze."""
        best = None
        for perm in itertools.permutations(cand):
            px, py, total = rx, ry, 0.0
            for n in perm:
                vx, vy, _ = self.place_view(n)
                total += math.hypot(vx - px, vy - py)
                px, py = vx, vy
            if best is None or total < best[0]:
                best = (total, perm[0])
        return best[1]

    def scout_next(self):
        if len(self.known) >= self.get_parameter('expected_stands').value:
            self.begin_secure()
            return
        rx, ry = self.robot_xy()
        cand = [n for n in PLACES if n not in self.visited and not self.covered(n)]
        if not cand:
            missing = len(PLACES) - len(self.known)
            if missing > 0:
                self.get_logger().warn(
                    f'Alle Plaetze besucht, aber {missing} Staender nicht erkannt. '
                    'Weiter mit den erkannten.')
            self.begin_secure()
            return
        if self.get_parameter('scout_order').value == 'optimal':
            n = self.best_first_place(cand, rx, ry)
        else:
            n = min(cand, key=lambda k: math.hypot(
                self.place_view(k)[0] - rx, self.place_view(k)[1] - ry))
        vx, vy, vyaw = self.place_view(n)
        self.get_logger().info(f'Erkunde Platz {n}.')
        self.publish_status('SCOUTING')
        self.start_task({'kind': 'scout', 'place': n, 'x': vx, 'y': vy, 'yaw': vyaw,
                         'label': f'Platz {n} ansehen'})

    def after_dwell(self):
        if self._dwell_timer is not None:
            self._dwell_timer.cancel()
            self.destroy_timer(self._dwell_timer)
            self._dwell_timer = None
        self.scout_next()

    # ------------------------------------------------------------------ Phase 2: Sichern
    def begin_secure(self):
        self.phase = 'SECURE'
        self.t_scout = self.elapsed()
        objs = sorted(self.known.values(), key=lambda o: o['value'], reverse=True)
        self.get_logger().info('Phase 2: Objekte nach Wert sichern. Reihenfolge:')
        for o in objs:
            self.get_logger().info(
                f"  {o['name']}: {o['value']} bei ({o['x']:.2f}, {o['y']:.2f})")
        self.secure_next()

    def target_pose(self, obj):
        """Anfahrpunkt (x, y, yaw) und Platznummer (oder None) fuer ein Objekt."""
        n, d = self.nearest_place(obj['x'], obj['y'])
        near = d < 1.5      # Kaefig n gehoert zum Platz n (feste Zuordnung der Welt)
        if near and not self.get_parameter('view_from_marker').value:
            gx, gy, gyaw = self.place_view(n)
            return gx, gy, gyaw, n
        gx, gy, gyaw = self.standoff_pose(obj['x'], obj['y'])
        return gx, gy, gyaw, (n if near else None)

    def secure_next(self):
        todo = [o for o in self.known.values() if not o['secured'] and not o['skipped']]
        if not todo:
            self.finish_mission()
            return
        main = max(todo, key=lambda o: o['value'])
        obj = main
        limit = float(self.get_parameter('detour_limit').value)
        if limit > 0.0 and len(todo) > 1:
            rx, ry = self.robot_xy()
            ax, ay, _, _ = self.target_pose(main)
            best = None
            for o in todo:
                if o is main:
                    continue
                bx, by, _, _ = self.target_pose(o)
                detour = (math.hypot(bx - rx, by - ry) + math.hypot(ax - bx, ay - by)
                          - math.hypot(ax - rx, ay - ry))
                if detour < limit and (best is None or detour < best[0]):
                    best = (detour, o)
            if best is not None:
                obj = best[1]
                self.get_logger().info(
                    f"Zwischenziel: {obj['name']} ({obj['value']}) liegt auf dem Weg zu "
                    f"{main['name']} ({main['value']}), Umweg {best[0]:.1f} m.")
        gx, gy, gyaw, n = self.target_pose(obj)
        self.get_logger().info(
            f"Neues Ziel: {obj['name']} (Wert {obj['value']}), Platz {n}")
        self.start_task({'kind': 'secure', 'obj': obj, 'place': n,
                         'x': gx, 'y': gy, 'yaw': gyaw, 'label': obj['name']})

    def lower_cage(self, n):
        if not self.get_parameter('lower_cage').value or n not in self.cage_publishers:
            return
        msg = Float64()
        msg.data = float(self.get_parameter('cage_down').value)
        self.cage_publishers[n].publish(msg)
        self.get_logger().info(f'Kaefig {n:02d} wird abgesenkt.')
        # nach kurzer Zeit nochmal senden, falls die Bridge die erste Nachricht verpasst hat
        holder = {}

        def again():
            holder['t'].cancel()
            self.destroy_timer(holder['t'])
            self.cage_publishers[n].publish(msg)

        holder['t'] = self.create_timer(1.5, again)

    # ------------------------------------------------------------------ Navigation
    def start_task(self, task):
        self.current_task = task
        self.current_attempt = 0
        self.send_navigation_goal()

    def send_navigation_goal(self):
        task = self.current_task
        if task is None:
            return
        self.current_attempt += 1
        goal_id = self.next_goal_id
        self.next_goal_id += 1
        self.current_goal_id = goal_id

        self.get_logger().info(
            f"Navigationsversuch {self.current_attempt}/{self.max_attempts} "
            f"fuer {task['label']}. Goal ID: {goal_id}")

        goal = NavigationGoal()
        goal.goal_id = goal_id
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = task['x']
        goal.pose.pose.position.y = task['y']
        goal.pose.pose.orientation.z = math.sin(task['yaw'] / 2.0)
        goal.pose.pose.orientation.w = math.cos(task['yaw'] / 2.0)
        self.goal_publisher.publish(goal)
        if task['kind'] == 'secure':
            self.publish_status('NAVIGATING')

    def navigation_status_callback(self, msg):
        if self.phase not in ('SCOUT', 'SECURE') or self.current_task is None:
            return
        if msg.goal_id != self.current_goal_id:
            self.get_logger().warn(
                f'Statusmeldung fuer fremdes Ziel ignoriert: {msg.goal_id}')
            return

        self.get_logger().info(
            f'Navigation meldet: {msg.status}, Goal ID: {msg.goal_id}')

        task = self.current_task
        if msg.status == 'SUCCEEDED':
            self.current_goal_id = None
            if task['kind'] == 'scout':
                self.visited.add(task['place'])
                self.current_task = None
                self.get_logger().info(
                    f"Platz {task['place']} erreicht, warte "
                    f"{self.get_parameter('dwell_time').value:.0f} s auf Erkennung.")
                self._dwell_timer = self.create_timer(
                    self.get_parameter('dwell_time').value, self.after_dwell)
            else:
                obj = task['obj']
                obj['secured'] = True
                self.get_logger().info(f"{obj['name']} gesichert.")
                if task['place'] is not None:
                    self.lower_cage(task['place'])
                self.publish_status('OBJECT_SECURED')
                self.current_task = None
                self.secure_next()

        elif msg.status in ['FAILED', 'REJECTED']:
            if self.current_attempt < self.max_attempts:
                self.get_logger().warn(
                    f'Navigation fehlgeschlagen. Starte Versuch {self.current_attempt + 1}.')
                self.send_navigation_goal()
                return
            self.current_goal_id = None
            self.current_task = None
            if task['kind'] == 'scout':
                self.get_logger().error(
                    f"Platz {task['place']} nicht erreichbar, wird uebersprungen.")
                self.visited.add(task['place'])
                self.scout_next()
            else:
                self.get_logger().error(
                    f"{task['label']} konnte nach {self.max_attempts} Versuchen "
                    'nicht erreicht werden. Objekt wird uebersprungen.')
                task['obj']['skipped'] = True
                self.publish_status('OBJECT_SKIPPED')
                self.secure_next()

    def finish_mission(self):
        self.phase = 'DONE'
        self.current_task = None
        self.current_goal_id = None
        secured = sum(1 for o in self.known.values() if o['secured'])
        skipped = sum(1 for o in self.known.values() if o['skipped'])
        self.get_logger().info('Mission abgeschlossen!')
        self.get_logger().info(f'Gesicherte Objekte: {secured}')
        self.get_logger().info(f'Uebersprungene Objekte: {skipped}')
        sim_t, wall_t = self.elapsed()
        scout_sim = self.t_scout[0] if self.t_scout else 0.0
        scout_wall = self.t_scout[1] if self.t_scout else 0.0
        self.get_logger().info(
            f'ZEIT: Erkunden {scout_sim:.0f} s / Sichern {sim_t - scout_sim:.0f} s / '
            f'gesamt {sim_t:.0f} s (Simzeit); Echtzeit: {scout_wall:.0f} / '
            f'{wall_t - scout_wall:.0f} / {wall_t:.0f} s '
            f"[scout_order={self.get_parameter('scout_order').value}, "
            f"detour_limit={self.get_parameter('detour_limit').value}]")
        self.publish_status('MISSION_COMPLETED')

    # ------------------------------------------------------------------ Anfahrpunkt (Rueckfall)
    def clearance(self, x, y, limit=0.6):
        m = self.map_msg
        res = m.info.resolution
        w, h = m.info.width, m.info.height
        cx = int((x - m.info.origin.position.x) / res)
        cy = int((y - m.info.origin.position.y) / res)
        if not (0 <= cx < w and 0 <= cy < h):
            return 0.0
        k = int(limit / res)
        best = limit
        for j in range(max(0, cy - k), min(h, cy + k + 1)):
            for i in range(max(0, cx - k), min(w, cx + k + 1)):
                v = m.data[j * w + i]
                if v >= 65 or v < 0:
                    best = min(best, math.hypot((i - cx) * res, (j - cy) * res))
        return best

    def standoff_pose(self, ox, oy):
        base = self.get_parameter('approach_distance').value
        min_clear = self.get_parameter('min_clearance').value
        rx, ry = self.robot_xy()
        if self.map_msg is None:
            dx, dy = ox - rx, oy - ry
            n = math.hypot(dx, dy) or 1e-6
            return ox - base * dx / n, oy - base * dy / n, math.atan2(dy, dx)
        best = None
        fallback = None
        for step in range(4):
            r = base + 0.2 * step
            for k in range(24):
                a = 2.0 * math.pi * k / 24
                px = ox + r * math.cos(a)
                py = oy + r * math.sin(a)
                c = self.clearance(px, py)
                score = math.hypot(px - rx, py - ry) + 3.0 * (r - base)
                if c >= min_clear and (best is None or score < best[0]):
                    best = (score, px, py)
                if fallback is None or c > fallback[0]:
                    fallback = (c, px, py)
        if best is not None:
            px, py = best[1], best[2]
        else:
            px, py = fallback[1], fallback[2]
            self.get_logger().warn('Kein ausreichend freier Anfahrpunkt, nehme den freiesten.')
        self.get_logger().info(
            f'Anfahrpunkt ({px:.2f}, {py:.2f}) fuer Objekt bei ({ox:.2f}, {oy:.2f})')
        return px, py, math.atan2(oy - py, ox - px)


def main(args=None):
    rclpy.init(args=args)
    node = MissionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
