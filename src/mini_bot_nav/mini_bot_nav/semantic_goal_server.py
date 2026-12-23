#!/usr/bin/env python3
"""Semantic goal resolution action server for mini_bot (ROS 2 Humble).

Serves ``mini_bot_interfaces/action/ResolveSemanticGoal`` on
``/bot_1/resolve_semantic_goal``. The latest semantic map received on
``/bot_1/semantic_map`` (transient local) is queried by label or free-text
query, the best candidate object is selected (nearest to the robot or most
confident), converted to a collision-free approach pose ``goal_standoff_m`` in
front of the object, and sent to Nav2's ``NavigateToPose`` action
(``/bot_1/navigate_to_pose``). Nav2 feedback is forwarded as action feedback
and the odometry-integrated travel distance is returned as ``path_length_m``.
"""

import math
import re
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from mini_bot_interfaces.action import ResolveSemanticGoal
from mini_bot_interfaces.msg import SemanticMap

STOPWORDS = {
    'a', 'an', 'and', 'at', 'bring', 'by', 'closest', 'find', 'for', 'go',
    'me', 'move', 'nearest', 'next', 'navigate', 'object', 'of', 'over',
    'please', 'robot', 'stop', 'the', 'then', 'to', 'toward', 'towards',
}


class SemanticGoalServer(Node):
    """Resolve semantic goals against the semantic map and drive Nav2."""

    def __init__(self) -> None:
        super().__init__('semantic_goal_server')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('default_min_confidence', 0.30)
        self.declare_parameter('goal_standoff_m', 0.45)
        self.declare_parameter('navigation_timeout_sec', 120.0)
        self.declare_parameter('nav2_wait_timeout_sec', 10.0)
        self.declare_parameter('odom_topic', 'odom')
        self.declare_parameter('feedback_period_sec', 0.2)

        self._map_frame = str(self.get_parameter('map_frame').value)
        self._robot_base_frame = str(self.get_parameter('robot_base_frame').value)
        self._default_min_confidence = float(
            self.get_parameter('default_min_confidence').value
        )
        self._goal_standoff = float(self.get_parameter('goal_standoff_m').value)
        self._navigation_timeout = float(
            self.get_parameter('navigation_timeout_sec').value
        )
        self._nav2_wait_timeout = float(
            self.get_parameter('nav2_wait_timeout_sec').value
        )
        self._odom_topic = str(self.get_parameter('odom_topic').value)
        self._feedback_period = float(self.get_parameter('feedback_period_sec').value)

        self._cb_group = ReentrantCallbackGroup()
        self._map_lock = threading.Lock()
        self._latest_map = None

        self._busy_lock = threading.Lock()
        self._goal_busy = False

        self._state_lock = threading.Lock()
        self._path_active = False
        self._path_length_m = 0.0
        self._last_odom_xy = None

        self._nav_lock = threading.Lock()
        self._active_nav_goal_handle = None
        self._last_nav_feedback_mono = 0.0

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        semantic_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._map_sub = self.create_subscription(
            SemanticMap,
            'semantic_map',
            self._on_semantic_map,
            semantic_qos,
            callback_group=self._cb_group,
        )
        self._odom_sub = self.create_subscription(
            Odometry,
            self._odom_topic,
            self._on_odom,
            20,
            callback_group=self._cb_group,
        )

        self._nav_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose',
            callback_group=self._cb_group,
        )
        self._action_server = ActionServer(
            self,
            ResolveSemanticGoal,
            'resolve_semantic_goal',
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            "semantic_goal_server ready: action='resolve_semantic_goal' -> "
            "Nav2 'navigate_to_pose'"
        )

    # ---------------------------------------------------------- subscriptions
    def _on_semantic_map(self, msg: SemanticMap) -> None:
        with self._map_lock:
            self._latest_map = msg

    def _on_odom(self, msg: Odometry) -> None:
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        with self._state_lock:
            if self._path_active:
                if self._last_odom_xy is not None:
                    step = math.hypot(x - self._last_odom_xy[0], y - self._last_odom_xy[1])
                    # Ignore localisation jumps / teleports.
                    if step < 1.0:
                        self._path_length_m += step
                self._last_odom_xy = (x, y)
            else:
                self._last_odom_xy = (x, y)

    # ------------------------------------------------------------- action API
    def _goal_callback(self, _goal_request):
        with self._busy_lock:
            if self._goal_busy:
                self.get_logger().warning(
                    'Rejecting ResolveSemanticGoal: another semantic goal is active.'
                )
                return GoalResponse.REJECT
            self._goal_busy = True
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle):
        # Cancellation is handled cooperatively inside _execute_callback.
        return CancelResponse.ACCEPT

    def _release_busy(self) -> None:
        with self._busy_lock:
            self._goal_busy = False

    @staticmethod
    def _wait_future(future, timeout_sec: float) -> bool:
        if future.done():
            return True
        event = threading.Event()
        future.add_done_callback(lambda _fut: event.set())
        return event.wait(timeout=max(0.0, timeout_sec)) or future.done()

    def _publish_feedback(self, goal_handle, stage: str, object_id: str,
                          distance_remaining_m: float, candidates) -> None:
        try:
            feedback = ResolveSemanticGoal.Feedback()
            feedback.current_stage = str(stage)
            feedback.object_id = str(object_id)
            feedback.distance_remaining_m = float(max(0.0, distance_remaining_m))
            feedback.candidates = list(candidates)
            goal_handle.publish_feedback(feedback)
        except Exception as exc:
            self.get_logger().warning(f'Could not publish feedback: {exc}')

    def _on_nav_feedback(self, goal_handle, feedback_msg, target, candidates) -> None:
        now = time.monotonic()
        distance = float(getattr(feedback_msg.feedback, 'distance_remaining', 0.0))
        if not math.isfinite(distance):
            distance = 0.0
        if (now - self._last_nav_feedback_mono) < self._feedback_period and distance > 0.1:
            return
        self._last_nav_feedback_mono = now
        self._publish_feedback(goal_handle, 'navigating', target.id, distance, candidates)

    # --------------------------------------------------------- goal resolution
    def _robot_pose(self):
        try:
            tf = self._tf_buffer.lookup_transform(
                self._map_frame,
                self._robot_base_frame,
                Time(),
                timeout=Duration(seconds=0.2),
            )
        except Exception:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        return float(t.x), float(t.y), float(yaw)

    @staticmethod
    def _match_label(label: str, label_filter: str, query_info):
        if label_filter:
            if label == label_filter:
                return 3.0
            if label_filter in label or label in label_filter:
                return 2.0
            return None
        if query_info is None:
            return 1.0
        text, tokens = query_info
        label_norm = label[:-1] if len(label) > 3 and label.endswith('s') else label
        for token in tokens:
            token_norm = token[:-1] if len(token) > 3 and token.endswith('s') else token
            if token == label or token_norm == label_norm:
                return 3.0
            if len(token_norm) >= 3 and (
                token_norm in label_norm or label_norm in token_norm
            ):
                return 2.5
        if len(label_norm) >= 3 and label_norm in text:
            return 2.0
        return None

    def _resolve_candidates(self, request, robot_pose):
        with self._map_lock:
            msg = self._latest_map
        objects = list(msg.objects) if msg is not None else []
        if not objects:
            return []

        threshold = float(request.min_confidence)
        if threshold <= 0.0:
            threshold = self._default_min_confidence

        label_filter = str(request.label).strip().lower()
        query = str(request.query).strip().lower()
        query_info = None
        if not label_filter:
            tokens = [
                token for token in re.findall(r'[a-z0-9_]+', query)
                if token not in STOPWORDS
            ]
            if tokens:
                query_info = (query, tokens)

        rx, ry = robot_pose[0], robot_pose[1]
        entries = []
        for obj in objects:
            label = str(obj.label).strip().lower()
            if not label:
                continue
            confidence = float(obj.confidence)
            if confidence + 1e-6 < threshold:
                continue
            score = self._match_label(label, label_filter, query_info)
            if score is None:
                continue
            distance = math.hypot(
                float(obj.position.x) - rx, float(obj.position.y) - ry
            )
            entries.append((score, distance, confidence, obj))

        if not entries:
            return []

        if bool(request.nearest_to_robot):
            entries.sort(key=lambda e: (e[1], -e[0], -e[2]))
        else:
            entries.sort(key=lambda e: (-e[2], -e[0], e[1]))
        return [entry[3] for entry in entries]

    def _no_match_message(self, request) -> str:
        with self._map_lock:
            msg = self._latest_map
        threshold = float(request.min_confidence)
        if threshold <= 0.0:
            threshold = self._default_min_confidence
        if msg is None:
            return (
                'No semantic map has been received yet on semantic_map '
                '(expected transient-local /bot_1/semantic_map).'
            )
        labels = sorted({str(obj.label) for obj in msg.objects})
        wanted = str(request.label).strip() or str(request.query).strip() or '<any>'
        return (
            f"No semantic object matched '{wanted}' with confidence >= {threshold:.2f}. "
            f'Available labels: {labels}'
        )

    def _compute_target_pose(self, target, robot_pose) -> PoseStamped:
        ox = float(target.position.x)
        oy = float(target.position.y)
        rx, ry, ryaw = robot_pose
        dx = rx - ox
        dy = ry - oy
        distance = math.hypot(dx, dy)
        if distance > 1e-3:
            ux, uy = dx / distance, dy / distance
        else:
            ux, uy = -math.cos(ryaw), -math.sin(ryaw)

        standoff = max(0.25, self._goal_standoff)
        gx = ox + standoff * ux
        gy = oy + standoff * uy
        yaw_towards_object = math.atan2(oy - gy, ox - gx)

        pose = PoseStamped()
        pose.header.frame_id = self._map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(gx)
        pose.pose.position.y = float(gy)
        pose.pose.position.z = 0.0
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(yaw_towards_object / 2.0)
        pose.pose.orientation.w = math.cos(yaw_towards_object / 2.0)
        return pose

    # ------------------------------------------------------- execute callback
    def _execute_callback(self, goal_handle):
        request = goal_handle.request
        result = ResolveSemanticGoal.Result()
        result.success = False
        result.message = ''
        result.object_id = ''
        result.label = ''
        result.path_length_m = 0.0
        started = time.monotonic()
        nav_goal_handle = None
        cancel_sent = False

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.message = 'Semantic goal canceled before execution.'
            self._release_busy()
            return result

        try:
            self._publish_feedback(goal_handle, 'resolving', '', 0.0, [])
            robot_pose = self._robot_pose()
            if robot_pose is None:
                self.get_logger().warning(
                    f'TF {self._map_frame} -> {self._robot_base_frame} unavailable; '
                    'assuming robot at map origin.'
                )
                robot_pose = (0.0, 0.0, 0.0)

            candidates = self._resolve_candidates(request, robot_pose)
            if not candidates:
                result.message = self._no_match_message(request)
                goal_handle.abort()
                return result

            target = candidates[0]
            top_candidates = candidates[:5]
            target_pose = self._compute_target_pose(target, robot_pose)
            self._publish_feedback(
                goal_handle, 'goal_resolved', target.id, 0.0, top_candidates
            )

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.message = 'Semantic goal canceled during resolution.'
                return result

            if not self._nav_client.wait_for_server(timeout_sec=self._nav2_wait_timeout):
                result.message = 'Nav2 NavigateToPose action server is not available.'
                goal_handle.abort()
                return result

            with self._state_lock:
                self._path_length_m = 0.0
                self._last_odom_xy = None
                self._path_active = True

            nav_goal = NavigateToPose.Goal()
            nav_goal.pose = target_pose

            def _feedback_cb(feedback_msg):
                self._on_nav_feedback(
                    goal_handle, feedback_msg, target, top_candidates
                )

            send_future = self._nav_client.send_goal_async(
                nav_goal, feedback_callback=_feedback_cb
            )
            if not self._wait_future(send_future, 10.0):
                result.message = 'Timed out waiting for Nav2 to accept the goal.'
                goal_handle.abort()
                return result

            try:
                nav_goal_handle = send_future.result()
            except Exception as exc:
                result.message = f'Failed to send NavigateToPose goal: {exc}'
                goal_handle.abort()
                return result

            if nav_goal_handle is None or not nav_goal_handle.accepted:
                result.message = 'Nav2 rejected the NavigateToPose goal.'
                goal_handle.abort()
                return result

            with self._nav_lock:
                self._active_nav_goal_handle = nav_goal_handle

            self._publish_feedback(
                goal_handle, 'navigating', target.id, 0.0, top_candidates
            )

            result_future = nav_goal_handle.get_result_async()
            result_event = threading.Event()
            result_future.add_done_callback(lambda _fut: result_event.set())

            deadline = started + self._navigation_timeout
            cancel_deadline = None
            while not result_event.wait(timeout=0.1):
                if goal_handle.is_cancel_requested:
                    if not cancel_sent:
                        cancel_sent = True
                        cancel_deadline = time.monotonic() + 5.0
                        nav_goal_handle.cancel_goal_async()
                        self._publish_feedback(
                            goal_handle, 'cancelling', target.id, 0.0, top_candidates
                        )
                    elif (
                        cancel_deadline is not None
                        and time.monotonic() > cancel_deadline
                    ):
                        break
                    continue
                now = time.monotonic()
                if now > deadline and not cancel_sent:
                    cancel_sent = True
                    cancel_deadline = now + 5.0
                    self.get_logger().warning(
                        f"Semantic goal to '{target.id}' timed out after "
                        f'{self._navigation_timeout:.1f}s; cancelling Nav2 goal.'
                    )
                    nav_goal_handle.cancel_goal_async()
                elif (
                    cancel_sent
                    and cancel_deadline is not None
                    and now > cancel_deadline
                ):
                    break

            status = None
            if result_event.is_set():
                try:
                    status = result_future.result().status
                except Exception as exc:
                    self.get_logger().error(f'NavigateToPose result error: {exc}')

            with self._state_lock:
                path_length = float(self._path_length_m)

            result.object_id = target.id
            result.label = target.label
            result.target_pose = target_pose
            result.path_length_m = path_length

            if goal_handle.is_cancel_requested:
                self._publish_feedback(
                    goal_handle, 'canceled', target.id, 0.0, top_candidates
                )
                result.success = False
                result.message = 'Semantic goal canceled by client.'
                goal_handle.canceled()
            elif status == GoalStatus.STATUS_SUCCEEDED:
                self._publish_feedback(
                    goal_handle, 'succeeded', target.id, 0.0, top_candidates
                )
                result.success = True
                result.message = f"Reached '{target.label}' ({target.id})."
                goal_handle.succeed()
            else:
                if cancel_sent:
                    result.message = (
                        f"Navigation to '{target.label}' ({target.id}) timed out "
                        f'or was canceled (status={status}).'
                    )
                else:
                    result.message = (
                        f"Nav2 failed to reach '{target.label}' ({target.id}) "
                        f'(status={status}).'
                    )
                self._publish_feedback(
                    goal_handle, 'failed', target.id, 0.0, top_candidates
                )
                goal_handle.abort()
            return result
        finally:
            with self._state_lock:
                self._path_active = False
            with self._nav_lock:
                self._active_nav_goal_handle = None
            self._release_busy()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SemanticGoalServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        with node._nav_lock:
            active = node._active_nav_goal_handle
        if active is not None:
            try:
                active.cancel_goal_async()
            except Exception:
                pass
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
