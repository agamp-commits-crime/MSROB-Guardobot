import rclpy
import time

from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


class NavigationTest(Node):

    def __init__(self):
        super().__init__('navigation_test')

        self.publisher = self.create_publisher(
            PoseStamped,
            '/navigation/goal',
            10
        )

        self.timer = self.create_timer(2.0, self.send_goal)

        self.goal_published = False

    def send_goal(self):
        goal = PoseStamped()

        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()

        goal.pose.position.x = 2.0
        goal.pose.position.y = 1.0

        goal.pose.orientation.w = 1.0

        self.publisher.publish(goal)

        self.get_logger().info(
            'Testziel veröffentlicht: x=2.0, y=1.0'
        )

        self.goal_published = True
        self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)

    node = NavigationTest()

    start_time = time.monotonic()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

            # Nach Veröffentlichung noch eine Sekunde aktiv bleiben
            if node.goal_published:
                if time.monotonic() - start_time >= 3.0:
                    break

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
