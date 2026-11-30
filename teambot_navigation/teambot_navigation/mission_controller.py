import rclpy
import math

from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import String
from vision_msgs.msg import Detection3DArray

from teambot_interfaces.msg import (
    NavigationGoal,
    NavigationStatus
)


class MissionController(Node):

    def __init__(self):
        super().__init__('mission_controller')

        self.goal_publisher = self.create_publisher(
            NavigationGoal,
            '/navigation/goal',
            10
        )

        self.status_publisher = self.create_publisher(
            String,
            '/mission/status',
            10
        )

        self.navigation_subscription = self.create_subscription(
            NavigationStatus,
            '/navigation/status',
            self.navigation_status_callback,
            10
        )

        self.perception_subscription = self.create_subscription(
            Detection3DArray,
            '/perception/exhibits',
            self.perception_callback,
            10
        )

        self.declare_parameter(
            'class_names',
            ['vase', 'statue', 'painting']
        )
        self.declare_parameter(
            'class_values',
            [100, 80, 60]
        )

        self.class_values = dict(zip(
            self.get_parameter('class_names').value,
            self.get_parameter('class_values').value
        ))

        self.declare_parameter('approach_distance', 1.0)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.declare_parameter('min_clearance', 0.45)
        self.map_msg = None
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.objects = []
        self.mission_active = False
        self.mission_started = False
        self.current_target = None

        self.max_attempts = 3
        self.current_attempt = 0

        self.skipped_objects = []

        self.next_goal_id = 1
        self.current_goal_id = None

        self.get_logger().info('Mission Controller gestartet.')
        self.get_logger().info(
            'Warte auf Objekterkennungen auf /perception/exhibits ...'
        )

    def publish_status(self, status):

        msg = String()
        msg.data = status
        self.status_publisher.publish(msg)

        self.get_logger().info(
            f'Missionsstatus: {status}'
        )

    def perception_callback(self, msg):

        # Die Mission wird nur einmal automatisch gestartet.
        if self.mission_started:
            return

        if self.map_msg is None:
            return

        if not msg.detections:
            return

        if msg.header.frame_id != 'map':
            self.get_logger().error(
                f'Erwartet wurde frame_id "map", '
                f'erhalten: "{msg.header.frame_id}"'
            )
            return

        detected_objects = []

        for detection in msg.detections:

            if not detection.results:
                continue

            hypothesis = detection.results[0].hypothesis
            class_name = hypothesis.class_id

            if class_name not in self.class_values:
                self.get_logger().warn(
                    f'Unbekannte Objektklasse: {class_name}. '
                    'Objekt wird ignoriert.'
                )
                continue

            position = detection.results[0].pose.pose.position

            detected_objects.append({
                'name': detection.id,
                'class': class_name,
                'value': self.class_values[class_name],
                'x': position.x,
                'y': position.y,
                'secured': False
            })

        if not detected_objects:
            return

        self.objects = detected_objects
        self.mission_started = True

        self.get_logger().info(
            f'{len(self.objects)} Objekte von Perception empfangen.'
        )

        self.start_mission()

    def start_mission(self):

        self.objects.sort(
            key=lambda obj: obj['value'],
            reverse=True
        )

        self.get_logger().info('Objekte nach Wert sortiert:')

        for obj in self.objects:
            self.get_logger().info(
                f"{obj['name']}: {obj['value']} Punkte "
                f"bei ({obj['x']:.2f}, {obj['y']:.2f})"
            )

        self.mission_active = True
        self.publish_status('MISSION_STARTED')

        self.select_next_target()

    def select_next_target(self):

        for obj in self.objects:

            if (
                not obj['secured']
                and obj not in self.skipped_objects
            ):

                self.current_target = obj
                self.current_attempt = 0

                self.get_logger().info(
                    f"Neues Ziel: {obj['name']} "
                    f"(Wert: {obj['value']})"
                )

                self.send_navigation_goal()
                return

        self.finish_mission()

    def map_callback(self, msg):
        self.map_msg = msg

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
                    d = math.hypot((i - cx) * res, (j - cy) * res)
                    best = min(best, d)
        return best

    def standoff_pose(self, ox, oy):
        base = self.get_parameter('approach_distance').value
        min_clear = self.get_parameter('min_clearance').value
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            rx = t.transform.translation.x
            ry = t.transform.translation.y
        except Exception:
            rx, ry = 0.0, 0.0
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
            self.get_logger().warn(
                'Kein ausreichend freier Anfahrpunkt, nehme den freiesten.')
        self.get_logger().info(
            f'Anfahrpunkt ({px:.2f}, {py:.2f}) fuer Objekt bei ({ox:.2f}, {oy:.2f})')
        return px, py, math.atan2(oy - py, ox - px)

    def send_navigation_goal(self):

        if self.current_target is None:
            return

        self.current_attempt += 1

        goal_id = self.next_goal_id
        self.next_goal_id += 1

        self.current_goal_id = goal_id

        obj = self.current_target

        self.get_logger().info(
            f"Navigationsversuch {self.current_attempt}/"
            f"{self.max_attempts} für {obj['name']}. "
            f"Goal ID: {goal_id}"
        )

        goal = NavigationGoal()
        goal.goal_id = goal_id

        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        gx, gy, gyaw = self.standoff_pose(obj['x'], obj['y'])
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation.z = math.sin(gyaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(gyaw / 2.0)

        self.goal_publisher.publish(goal)

        self.publish_status('NAVIGATING')

    def navigation_status_callback(self, msg):

        if not self.mission_active:
            return

        if self.current_target is None:
            return

        if msg.goal_id != self.current_goal_id:
            self.get_logger().warn(
                f'Statusmeldung für fremdes Ziel ignoriert: '
                f'{msg.goal_id}'
            )
            return

        self.get_logger().info(
            f'Navigation meldet: {msg.status}, '
            f'Goal ID: {msg.goal_id}'
        )

        if msg.status == 'SUCCEEDED':

            self.current_target['secured'] = True

            self.get_logger().info(
                f"{self.current_target['name']} gesichert."
            )

            self.publish_status('OBJECT_SECURED')

            self.current_target = None
            self.current_goal_id = None

            self.select_next_target()

        elif msg.status in ['FAILED', 'REJECTED']:

            if self.current_attempt < self.max_attempts:

                self.get_logger().warn(
                    f"Navigation fehlgeschlagen. "
                    f"Starte Versuch {self.current_attempt + 1}."
                )

                self.send_navigation_goal()

            else:

                self.get_logger().error(
                    f"{self.current_target['name']} konnte "
                    f"nach {self.max_attempts} Versuchen "
                    'nicht erreicht werden. Objekt wird übersprungen.'
                )

                self.skipped_objects.append(self.current_target)

                self.publish_status('OBJECT_SKIPPED')

                self.current_target = None
                self.current_goal_id = None

                self.select_next_target()

    def finish_mission(self):

        self.mission_active = False
        self.current_target = None
        self.current_goal_id = None

        secured_count = sum(
            1 for obj in self.objects if obj['secured']
        )

        skipped_count = len(self.skipped_objects)

        self.get_logger().info('Mission abgeschlossen!')
        self.get_logger().info(
            f'Gesicherte Objekte: {secured_count}'
        )
        self.get_logger().info(
            f'Übersprungene Objekte: {skipped_count}'
        )

        self.publish_status('MISSION_COMPLETED')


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
