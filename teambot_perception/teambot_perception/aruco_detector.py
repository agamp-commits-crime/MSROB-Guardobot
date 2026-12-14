import os

import cv2
import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  (macht PointStamped fuer tf2 bekannt)
import tf2_ros
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray


def make_detector(dict_id, min_perimeter_rate, error_correction_rate):
    """ArUco-Detektor fuer OpenCV < 4.7 (alte API) und >= 4.7 (ArucoDetector)."""
    if hasattr(cv2.aruco, 'ArucoDetector'):
        dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
        params = cv2.aruco.DetectorParameters()
    else:
        dictionary = cv2.aruco.Dictionary_get(dict_id)
        params = cv2.aruco.DetectorParameters_create()
    params.minMarkerPerimeterRate = min_perimeter_rate
    params.errorCorrectionRate = error_correction_rate
    if hasattr(cv2.aruco, 'ArucoDetector'):
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        return detector.detectMarkers
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)


def marker_positions(corners, size, K, D):
    """Position jedes Markers relativ zur Kamera (N x 3, in m)."""
    if hasattr(cv2.aruco, 'estimatePoseSingleMarkers'):
        _, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, size, K, D)
        return tvecs.reshape(-1, 3)
    h = size / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)
    out = []
    for c in corners:
        _, _, t = cv2.solvePnP(obj, c.reshape(4, 2).astype(np.float32), K, D,
                               flags=cv2.SOLVEPNP_IPPE_SQUARE)
        out.append(t.reshape(3))
    return np.array(out)


class ArucoDetector(Node):
    """Erkennt ArUco-Marker, merkt sich ihre Position im map-Frame und
    veroeffentlicht die Liste im selben Format wie der Dummy-Publisher."""

    def __init__(self):
        super().__init__('aruco_detector')
        self.declare_parameter('image_topic', '/oakd/rgb/preview/image_raw')
        self.declare_parameter('camera_info_topic', '/oakd/rgb/preview/camera_info')
        self.declare_parameter('target_frame', 'map')
        self.declare_parameter('marker_size', 0.10)
        self.declare_parameter('dictionary', 'DICT_4X4_50')
        self.declare_parameter('max_distance', 3.0)
        self.declare_parameter('min_detections', 3)
        self.declare_parameter('tf_wait', 3.0)
        self.declare_parameter('save_snapshots', True)
        self.declare_parameter('marker_ids', Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter('exhibit_ids', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('classes', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('class_names', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('class_values', Parameter.Type.INTEGER_ARRAY)

        # Marker-ID -> (Exponat-ID, Klasse) und Klasse -> Wert
        self.lookup = {int(m): (e, c) for m, e, c in zip(
            self.plist('marker_ids'), self.plist('exhibit_ids'), self.plist('classes'))}
        self.values = dict(zip(self.plist('class_names'), self.plist('class_values')))

        name = self.get_parameter('dictionary').value
        # 0.1: winzige Quadrate (Architektur) ignorieren
        # 0.3: unklare Muster nicht zu falscher ID machen
        self.detect = make_detector(getattr(cv2.aruco, name), 0.1, 0.3)

        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.objects = {}   # Marker-ID -> {'sum': np.array(3), 'n': int}
        self.pending = []   # (Marker-ID, PointStamped) warten auf passende TF-Daten

        self.snapshot_dir = os.path.expanduser('~/perception_snapshots')
        os.makedirs(self.snapshot_dir, exist_ok=True)
        self.snapshotted = set()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(Detection3DArray, '/perception/exhibits', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/perception/exhibits_markers', 10)
        self.debug_pub = self.create_publisher(Image, '/perception/debug_image', 10)
        self.create_service(Trigger, '/perception/reset', self.on_reset)
        self.create_timer(0.1, self.process_pending)
        self.create_timer(1.0, self.publish_objects)

        allowed = sorted(self.lookup) if self.lookup else 'alle'
        self.get_logger().info(f'aruco_detector gestartet ({name}, '
                               f'{self.get_parameter("marker_size").value} m), '
                               f'erlaubte IDs: {allowed}')

    def plist(self, name):
        try:
            return list(self.get_parameter(name).value or [])
        except Exception:
            return []

    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=float).reshape(3, 3)
            self.D = np.array(msg.d, dtype=float)
            self.get_logger().info(f'Kamera-Kalibrierung erhalten ({msg.width}x{msg.height})')

    def on_image(self, msg):
        if self.K is None:
            return
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detect(gray)

        if ids is not None:
            size = self.get_parameter('marker_size').value
            tvecs = marker_positions(corners, size, self.K, self.D)
            cv2.aruco.drawDetectedMarkers(img, corners, ids)

            if self.get_parameter('save_snapshots').value:
                for snap_id in ids.flatten():
                    if int(snap_id) not in self.snapshotted:
                        self.snapshotted.add(int(snap_id))
                        cv2.imwrite(os.path.join(self.snapshot_dir, f'id_{int(snap_id)}.png'), img)

            max_d = self.get_parameter('max_distance').value
            for mid, t in zip(ids.flatten(), tvecs.reshape(-1, 3)):
                mid = int(mid)
                if self.lookup and mid not in self.lookup:
                    self.get_logger().info(f'ID {mid} verworfen: nicht in marker_ids',
                                           throttle_duration_sec=2.0)
                    continue
                dist = float(np.linalg.norm(t))
                if dist > max_d:
                    self.get_logger().info(f'ID {mid} verworfen: {dist:.1f} m > max_distance',
                                           throttle_duration_sec=2.0)
                    continue
                p = PointStamped()
                p.header = msg.header
                p.point.x, p.point.y, p.point.z = (float(v) for v in t)
                self.pending.append((mid, p))

        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8', header=msg.header))

    def process_pending(self):
        """Rechnet wartende Erkennungen nach map um, sobald TF fuer ihre Zeit da ist."""
        target = self.get_parameter('target_frame').value
        max_wait = self.get_parameter('tf_wait').value
        now = self.get_clock().now()
        still_waiting = []
        for mid, p in self.pending:
            try:
                p_map = self.tf_buffer.transform(p, target)
            except tf2_ros.ExtrapolationException:
                age = (now - Time.from_msg(p.header.stamp)).nanoseconds / 1e9
                if age < max_wait:
                    still_waiting.append((mid, p))  # TF kommt noch -> spaeter nochmal
                else:
                    self.get_logger().warn(f'ID {mid} verworfen: TF kam nicht rechtzeitig',
                                           throttle_duration_sec=2.0)
                continue
            except Exception as e:
                self.get_logger().warn(f'ID {mid} verworfen: TF {p.header.frame_id} -> '
                                       f'{target}: {e}', throttle_duration_sec=2.0)
                continue
            if mid not in self.objects:
                self.objects[mid] = {'sum': np.zeros(3), 'n': 0}
                self.get_logger().info(f'Neuer Marker gesehen: ID {mid}')
            o = self.objects[mid]
            o['sum'] += [p_map.point.x, p_map.point.y, p_map.point.z]
            o['n'] += 1
        self.pending = still_waiting[-500:]

    def on_reset(self, request, response):
        n = len(self.objects)
        self.objects.clear()
        self.pending.clear()
        response.success = True
        response.message = f'{n} Marker vergessen'
        self.get_logger().info(response.message)
        return response

    def publish_objects(self):
        arr = Detection3DArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.header.frame_id = self.get_parameter('target_frame').value
        markers = MarkerArray()
        min_n = self.get_parameter('min_detections').value

        for i, (mid, o) in enumerate(sorted(self.objects.items())):
            if o['n'] < min_n:
                continue
            x, y, z = o['sum'] / o['n']
            eid, cls = self.lookup.get(mid, (f'stand{mid:02d}', 'exhibit'))

            det = Detection3D()
            det.header = arr.header
            det.id = eid
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = cls
            hyp.hypothesis.score = min(1.0, o['n'] / 10.0)
            hyp.pose.pose.position.x = float(x)
            hyp.pose.pose.position.y = float(y)
            hyp.pose.pose.position.z = float(z)
            hyp.pose.pose.orientation.w = 1.0
            det.results.append(hyp)
            det.bbox.center = hyp.pose.pose
            det.bbox.size.x = det.bbox.size.y = det.bbox.size.z = 0.3
            arr.detections.append(det)

            body = Marker()
            body.header = arr.header
            body.ns, body.id = 'exhibits', i
            body.type, body.action = Marker.CYLINDER, Marker.ADD
            body.pose = hyp.pose.pose
            body.scale.x = body.scale.y = 0.3
            body.scale.z = 0.5
            body.color.g, body.color.b, body.color.a = 0.8, 1.0, 0.9
            markers.markers.append(body)

            label = Marker()
            label.header = arr.header
            label.ns, label.id = 'exhibit_labels', i
            label.type, label.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            label.pose.position.x, label.pose.position.y = float(x), float(y)
            label.pose.position.z = float(z) + 0.6
            label.pose.orientation.w = 1.0
            label.scale.z = 0.25
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f'{eid} [ID {mid}] ({self.values.get(cls, 0)})'
            markers.markers.append(label)

        self.pub.publish(arr)
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ArucoDetector())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
