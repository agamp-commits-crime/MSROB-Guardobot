import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray


class ExhibitPublisher(Node):
    """Dummy-Perception: veroeffentlicht bekannte Exponate im map-Frame.

    Gleiches Format wie die spaetere echte Erkennung, damit die
    Missionslogik schon jetzt damit arbeiten kann.
    """

    def __init__(self):
        super().__init__('exhibit_publisher')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_yaw', 0.0)
        self.declare_parameter('ids', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('classes', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('x', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('y', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('z', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('class_names', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('class_values', Parameter.Type.INTEGER_ARRAY)

        self.pub = self.create_publisher(Detection3DArray, '/perception/exhibits', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/perception/exhibits_markers', 10)
        self.timer = self.create_timer(1.0, self.tick)
        self.get_logger().info('exhibit_publisher gestartet -> /perception/exhibits')

    def p(self, name):
        return self.get_parameter(name).value

    def world_to_map(self, x, y):
        dx = x - self.p('spawn_x')
        dy = y - self.p('spawn_y')
        yaw = self.p('spawn_yaw')
        mx = math.cos(-yaw) * dx - math.sin(-yaw) * dy
        my = math.sin(-yaw) * dx + math.cos(-yaw) * dy
        return mx, my

    def tick(self):
        values = dict(zip(self.p('class_names'), self.p('class_values')))

        arr = Detection3DArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.header.frame_id = self.p('frame_id')
        markers = MarkerArray()

        objects = zip(self.p('ids'), self.p('classes'), self.p('x'), self.p('y'), self.p('z'))
        for i, (oid, cls, x, y, z) in enumerate(objects):
            mx, my = self.world_to_map(x, y)

            det = Detection3D()
            det.header = arr.header
            det.id = oid
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = cls
            hyp.hypothesis.score = 1.0
            hyp.pose.pose.position.x = mx
            hyp.pose.pose.position.y = my
            hyp.pose.pose.position.z = z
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
            body.color.r, body.color.g, body.color.a = 1.0, 0.8, 0.9
            markers.markers.append(body)

            label = Marker()
            label.header = arr.header
            label.ns, label.id = 'exhibit_labels', i
            label.type, label.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            label.pose.position.x, label.pose.position.y = mx, my
            label.pose.position.z = z + 0.6
            label.pose.orientation.w = 1.0
            label.scale.z = 0.25
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f'{oid} ({values.get(cls, 0)})'
            markers.markers.append(label)

        self.pub.publish(arr)
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ExhibitPublisher())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
