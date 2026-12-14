import time

import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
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

        # Nav2 erst starten, wenn AMCL map->base_link liefert (sonst scheitert die
        # Costmap-Aktivierung beim Hochfahren, siehe Nav2-Startfehler nach dem Mapping).
        # Voraussetzung: Nav2 mit autostart:=false gestartet (navigation.launch.py).
        self.declare_parameter('start_nav2_when_ready', False)
        self.declare_parameter('tf_wait_timeout', 90.0)     # s Echtzeit
        self.declare_parameter('nav2_start_timeout', 60.0)  # s bis Nav2 aktiv sein muss
        self._manual_start = self.get_parameter('start_nav2_when_ready').value
        self._start_state = 'DONE'
        if self._manual_start:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self._lm_client = self.create_client(
                ManageLifecycleNodes,
                '/lifecycle_manager_navigation/manage_nodes')
            self._start_state = 'WAIT_TF'
            self._start_t0 = time.monotonic()
            self._state_since = time.monotonic()
            self._tf_ok = 0
            self._start_attempts = 0
            self.create_timer(1.0, self._nav2_start_tick)
            self.get_logger().info(
                'Nav2 wird erst gestartet, wenn die Lokalisierung (map->base_link) laeuft.')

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

    # ------------------------------------------------------------------ Nav2-Start
    def _lm_command(self, command, name):
        """Kommando an lifecycle_manager_navigation senden. False, wenn Dienst fehlt."""
        if not self._lm_client.service_is_ready():
            return False
        request = ManageLifecycleNodes.Request()
        request.command = command
        future = self._lm_client.call_async(request)
        self._start_state = 'CALLING'
        self._state_since = time.monotonic()
        self.get_logger().info(f'Nav2: Kommando {name} gesendet.')
        future.add_done_callback(
            lambda fut, c=command, n=name: self._on_lm_done(fut, c, n))
        return True

    def _on_lm_done(self, future, command, name):
        try:
            ok = bool(future.result().success)
        except Exception as error:
            self.get_logger().warn(f'Nav2: Kommando {name} fehlgeschlagen: {error}')
            ok = False
        self.get_logger().info(f'Nav2: {name} -> {"ok" if ok else "FEHLER"}')
        self._state_since = time.monotonic()
        if command == ManageLifecycleNodes.Request.RESET:
            # nach dem Zuruecksetzen sofort neu starten
            self._start_state = 'START_NOW'
        else:
            self._start_state = 'STARTED'

    def _nav2_start_tick(self):
        if self._start_state in ('DONE', 'CALLING'):
            return
        now = time.monotonic()

        if self._start_state == 'WAIT_TF':
            if self._tf_buffer.can_transform('map', 'base_link', Time()):
                self._tf_ok += 1
            else:
                self._tf_ok = 0
            timeout = self.get_parameter('tf_wait_timeout').value
            if self._tf_ok >= 2 or (now - self._start_t0) > timeout:
                if self._tf_ok < 2:
                    self.get_logger().warn(
                        'map->base_link nach Zeitlimit nicht verfuegbar, starte Nav2 trotzdem.')
                self._start_state = 'START_NOW'

        if self._start_state == 'START_NOW':
            self._start_attempts += 1
            self._lm_command(ManageLifecycleNodes.Request.STARTUP, 'STARTUP')
            return

        if self._start_state == 'STARTED':
            if self._nav2_ready():
                self.get_logger().info('Nav2 ist aktiv.')
                self._start_state = 'DONE'
            elif now - self._state_since > self.get_parameter('nav2_start_timeout').value:
                if self._start_attempts >= 3:
                    self.get_logger().error('Nav2 kam nach 3 Versuchen nicht hoch.')
                    self._start_state = 'DONE'
                else:
                    self.get_logger().warn(
                        'Nav2 nicht aktiv, setze zurueck und starte erneut ...')
                    self._lm_command(ManageLifecycleNodes.Request.RESET, 'RESET')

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
