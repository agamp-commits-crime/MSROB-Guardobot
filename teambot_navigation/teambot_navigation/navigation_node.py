import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient

from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State

from teambot_interfaces.msg import NavigationGoal, NavigationStatus


class NavigationNode(Node):

    def __init__(self):
        super().__init__('navigation_node')

        self._action_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )

        self._goal_active = False
        self._pending_goal = None
        self._server_wait_timer = None
        self._active = {'bt_navigator': False, 'amcl': False}
        self._state_clients = {
            name: self.create_client(GetState, f'/{name}/get_state')
            for name in self._active
        }
        self.create_timer(1.0, self._poll_nav2)

        # Publisher für Navigationsergebnisse
        self._status_publisher = self.create_publisher(
            NavigationStatus,
            '/navigation/status',
            10
        )

        # Subscriber für Navigationsziele
        self._goal_subscription = self.create_subscription(
            NavigationGoal,
            '/navigation/goal',
            self.goal_callback,
            10
        )

        self.get_logger().info(
            'Guardobot Navigation Node gestartet.'
        )

        self.get_logger().info(
            'Warte auf Ziele auf /navigation/goal ...'
        )

    def publish_status(self, goal_id, status):

        msg = NavigationStatus()

        msg.goal_id = goal_id
        msg.status = status

        self._status_publisher.publish(msg)

        self.get_logger().info(
            f'Navigationsstatus: {status}, Goal ID: {goal_id}'
        )

    def _poll_nav2(self):
        for name, client in self._state_clients.items():
            if not client.service_is_ready():
                self._active[name] = False
                continue
            future = client.call_async(GetState.Request())
            future.add_done_callback(
                lambda fut, n=name: self._on_state(n, fut)
            )

    def _on_state(self, name, future):
        try:
            self._active[name] = (
                future.result().current_state.id
                == State.PRIMARY_STATE_ACTIVE
            )
        except Exception:
            self._active[name] = False

    def _nav2_ready(self):
        return (
            self._action_client.server_is_ready()
            and all(self._active.values())
        )

    def goal_callback(self, msg):

        if self._goal_active:
            self.get_logger().warn(
                f'Navigation läuft bereits. '
                f'Goal {msg.goal_id} wird abgelehnt.'
            )

            self.publish_status(msg.goal_id, 'REJECTED')
            return

        if msg.pose.header.frame_id != 'map':
            self.get_logger().error(
                'Ungültiges Frame. Erwartet wird: map'
            )

            self.publish_status(msg.goal_id, 'REJECTED')
            return

        self.get_logger().info(
            f'Neues Ziel empfangen: ID={msg.goal_id}, '
            f'x={msg.pose.pose.position.x:.2f}, '
            f'y={msg.pose.pose.position.y:.2f}'
        )

        self._pending_goal = msg
        self._goal_active = True

        self._try_send_goal()

    def _try_send_goal(self):

        if not self._nav2_ready():
            if self._server_wait_timer is None:
                self.get_logger().info(
                    'Nav2 Action Server noch nicht bereit. '
                    'Prüfe erneut ...'
                )

                self._server_wait_timer = self.create_timer(
                    0.5,
                    self._try_send_goal
                )

            return

        if self._server_wait_timer is not None:
            self._server_wait_timer.cancel()
            self.destroy_timer(self._server_wait_timer)
            self._server_wait_timer = None

        goal_msg = self._pending_goal
        self._pending_goal = None

        goal_id = goal_msg.goal_id

        goal = NavigateToPose.Goal()
        goal.pose = goal_msg.pose

        self.get_logger().info(
            f'Sende Navigationsziel mit ID {goal_id} an Nav2.'
        )

        send_goal_future = self._action_client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback
        )

        send_goal_future.add_done_callback(
            lambda future: self.goal_response_callback(
                future, goal_id
            )
        )

    def goal_response_callback(self, future, goal_id):

        try:
            goal_handle = future.result()

        except Exception as error:
            self.get_logger().error(
                f'Fehler beim Senden des Ziels: {error}'
            )

            self.publish_status(goal_id, 'FAILED')
            self._goal_active = False
            return

        if not goal_handle.accepted:
            self.get_logger().error(
                f'Nav2 hat Ziel {goal_id} abgelehnt.'
            )

            self.publish_status(goal_id, 'REJECTED')
            self._goal_active = False
            return

        self.get_logger().info(
            f'Navigationsziel {goal_id} angenommen.'
        )

        self.publish_status(goal_id, 'ACTIVE')

        result_future = goal_handle.get_result_async()

        result_future.add_done_callback(
            lambda future: self.result_callback(
                future, goal_id
            )
        )

    def feedback_callback(self, feedback_msg):

        feedback = feedback_msg.feedback

        self.get_logger().info(
            f'Noch {feedback.distance_remaining:.2f} m '
            f'bis zum Ziel.',
            throttle_duration_sec=2.0
        )

    def result_callback(self, future, goal_id):

        try:
            result = future.result()

        except Exception as error:
            self.get_logger().error(
                f'Fehler beim Abrufen des Ergebnisses: {error}'
            )

            self.publish_status(goal_id, 'FAILED')
            self._goal_active = False
            return

        if result.status == GoalStatus.STATUS_SUCCEEDED:

            self.get_logger().info(
                f'Ziel {goal_id} erfolgreich erreicht!'
            )

            self.publish_status(goal_id, 'SUCCEEDED')

        else:
            self.get_logger().error(
                f'Navigation für Ziel {goal_id} fehlgeschlagen. '
                f'Status: {result.status}'
            )

            self.publish_status(goal_id, 'FAILED')

        self._goal_active = False


def main(args=None):

    rclpy.init(args=args)

    node = NavigationNode()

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
