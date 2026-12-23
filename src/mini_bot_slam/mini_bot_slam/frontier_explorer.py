#!/usr/bin/env python3
"""Frontier exploration node for mini_bot (ROS 2 Humble).

The node subscribes to the occupancy grid produced by SLAM Toolbox
(``/bot_1/map`` by default, transient-local) and periodically sends
``nav2_msgs/action/NavigateToPose`` goals (``/bot_1/navigate_to_pose``) to the
nearest frontier cluster (free space adjacent to unknown space). Failed,
rejected, timed-out or preempted goals are blacklisted for a while so that the
explorer does not loop on unreachable frontiers.

This node is optional: the launch files only start it when ``explore:=true``
is passed, because the semantic goal server (``resolve_semantic_goal``)
competes for the same Nav2 NavigateToPose action server.
"""

from collections import deque
import json
import math
import threading
import time

import numpy as np

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class FrontierExplorer(Node):
    """Occupancy-grid frontier explorer using Nav2 NavigateToPose."""

    def __init__(self) -> None:
        super().__init__('frontier_explorer')

        self.declare_parameter('map_topic', 'map')
        self.declare_parameter('navigate_action', 'navigate_to_pose')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('status_topic', 'frontier_explorer/status')
        self.declare_parameter('min_frontier_size', 8)
        self.declare_parameter('min_goal_distance_m', 0.30)
        self.declare_parameter('blacklist_radius_m', 0.35)
        self.declare_parameter('blacklist_ttl_sec', 60.0)
        self.declare_parameter('goal_timeout_sec', 30.0)
        self.declare_parameter('replan_period_sec', 4.0)
        self.declare_parameter('exploration_enabled', True)

        self._map_topic = str(self.get_parameter('map_topic').value)
        self._navigate_action = str(self.get_parameter('navigate_action').value)
        self._map_frame = str(self.get_parameter('map_frame').value)
        self._robot_base_frame = str(self.get_parameter('robot_base_frame').value)
        self._min_frontier_size = int(self.get_parameter('min_frontier_size').value)
        self._min_goal_distance = float(self.get_parameter('min_goal_distance_m').value)
        self._blacklist_radius = float(self.get_parameter('blacklist_radius_m').value)
        self._blacklist_ttl = float(self.get_parameter('blacklist_ttl_sec').value)
        self._goal_timeout = float(self.get_parameter('goal_timeout_sec').value)
        self._replan_period = float(self.get_parameter('replan_period_sec').value)
        self._enabled = bool(self.get_parameter('exploration_enabled').value)

        self._lock = threading.Lock()
        self._grid = None  # dict with width, height, resolution, origin, data
        self._last_map_mono = 0.0

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._map_sub = self.create_subscription(
            OccupancyGrid, self._map_topic, self._on_map, map_qos
        )
        self._status_pub = self.create_publisher(
            String, str(self.get_parameter('status_topic').value), 10
        )

        self._nav_client = ActionClient(self, NavigateToPose, self._navigate_action)

        # Goal state (only one NavigateToPose goal in flight at a time).
        self._goal_active = False
        self._goal_handle = None
        self._pending_goal = None  # (x, y)
        self._goal_start_mono = 0.0
        self._cancel_sent = False
        self._last_goal_xy = None

        # Blacklist: list of (x, y, expiry_monotonic)
        self._blacklist = []

        self._timer = self.create_timer(self._replan_period, self._on_timer)
        self.get_logger().info(
            f"Frontier explorer ready: map='{self._resolve_topic(self._map_topic)}', "
            f"action='{self._navigate_action}' (namespace '{self.get_namespace()}')"
        )

    # ------------------------------------------------------------------ utils
    def _resolve_topic(self, name: str) -> str:
        if name.startswith('/'):
            return name
        ns = self.get_namespace().rstrip('/')
        return f"{ns}/{name}" if ns else f"/{name}"

    @staticmethod
    def _publish_json(pub, payload: dict) -> None:
        msg = String()
        msg.data = json.dumps(payload, sort_keys=True)
        pub.publish(msg)

    def _status_payload(self, state: str, extra: dict = None) -> dict:
        payload = {
            'state': state,
            'enabled': self._enabled,
            'goal_active': self._goal_active,
            'pending_goal': list(self._pending_goal) if self._pending_goal else None,
            'blacklisted': len(self._blacklist),
            'stamp_sec': time.time(),
        }
        if extra:
            payload.update(extra)
        return payload

    # ------------------------------------------------------------- map input
    def _on_map(self, msg: OccupancyGrid) -> None:
        if msg.info.width == 0 or msg.info.height == 0:
            return
        data = np.asarray(msg.data, dtype=np.int8).reshape(
            (msg.info.height, msg.info.width)
        )
        grid = {
            'width': int(msg.info.width),
            'height': int(msg.info.height),
            'resolution': float(msg.info.resolution),
            'origin_x': float(msg.info.origin.position.x),
            'origin_y': float(msg.info.origin.position.y),
            'origin_yaw': self._yaw_from_quaternion(msg.info.origin.orientation),
            'data': data.copy(),
        }
        with self._lock:
            self._grid = grid
            self._last_map_mono = time.monotonic()

    @staticmethod
    def _yaw_from_quaternion(q) -> float:
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _get_grid(self):
        with self._lock:
            if self._grid is None:
                return None
            return {
                **self._grid,
                'data': self._grid['data'].copy(),
            }

    def _robot_pose(self):
        """Return (x, y, yaw_maybe_none) of the robot in the map frame."""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._map_frame,
                self._robot_base_frame,
                Time(),
                timeout=Duration(seconds=0.1),
            )
        except Exception:  # tf2 raises several lookup/extrapolation exceptions
            return None
        t = tf.transform.translation
        yaw = self._yaw_from_quaternion(tf.transform.rotation)
        return float(t.x), float(t.y), yaw

    # ------------------------------------------------------- frontier finding
    def _cell_to_world(self, grid: dict, gx: float, gy: float):
        """Convert cell coordinates (cell centres) to world x, y."""
        res = grid['resolution']
        lx = (gx + 0.5) * res
        ly = (gy + 0.5) * res
        cy = math.cos(grid['origin_yaw'])
        sy = math.sin(grid['origin_yaw'])
        wx = grid['origin_x'] + cy * lx - sy * ly
        wy = grid['origin_y'] + sy * lx + cy * ly
        return wx, wy

    def _find_frontier_goals(self, grid: dict, robot_xy):
        """Return list of (distance, x, y, size) nearest-first."""
        data = grid['data']
        height, width = data.shape
        free = data == 0
        unknown = data < 0

        # Unknown 8-neighbourhood (without scipy): OR of shifted padded masks.
        padded = np.pad(unknown, 1, mode='constant', constant_values=False)
        unknown_adj = np.zeros_like(unknown)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                unknown_adj |= padded[1 + dy:1 + dy + height, 1 + dx:1 + dx + width]

        frontier = free & unknown_adj
        if not frontier.any():
            return []

        visited = np.zeros((height, width), dtype=bool)
        seeds = np.argwhere(frontier)
        goals = []
        rx, ry = robot_xy

        for seed_gy, seed_gx in seeds:
            sy = int(seed_gy)
            sx = int(seed_gx)
            if visited[sy, sx]:
                continue
            queue = deque([(sx, sy)])
            visited[sy, sx] = True
            cells = []
            while queue:
                cx, cy = queue.popleft()
                cells.append((cx, cy))
                for ny in range(max(0, cy - 1), min(height, cy + 2)):
                    for nx in range(max(0, cx - 1), min(width, cx + 2)):
                        if not visited[ny, nx] and frontier[ny, nx]:
                            visited[ny, nx] = True
                            queue.append((nx, ny))

            size = len(cells)
            if size < self._min_frontier_size:
                continue

            # Choose the frontier cell closest to the cluster centroid so the
            # goal always lands on a known free cell.
            mean_x = sum(c[0] for c in cells) / size
            mean_y = sum(c[1] for c in cells) / size
            best_cell = min(
                cells,
                key=lambda c: (c[0] - mean_x) ** 2 + (c[1] - mean_y) ** 2,
            )
            wx, wy = self._cell_to_world(grid, best_cell[0], best_cell[1])
            dist = math.hypot(wx - rx, wy - ry)
            if dist < self._min_goal_distance:
                continue
            goals.append((dist, wx, wy, size))

        goals.sort(key=lambda item: item[0])
        return goals

    # -------------------------------------------------------------- blacklist
    def _purge_blacklist(self) -> None:
        now = time.monotonic()
        self._blacklist = [b for b in self._blacklist if b[2] > now]

    def _is_blacklisted(self, x: float, y: float) -> bool:
        self._purge_blacklist()
        return any(
            math.hypot(x - bx, y - by) <= self._blacklist_radius
            for bx, by, _ in self._blacklist
        )

    def _blacklist_goal(self, x: float, y: float) -> None:
        self._purge_blacklist()
        if not self._is_blacklisted(x, y):
            self._blacklist.append((x, y, time.monotonic() + self._blacklist_ttl))
            self.get_logger().warning(
                f"Blacklisting frontier ({x:.2f}, {y:.2f}) for "
                f"{self._blacklist_ttl:.0f}s"
            )

    # ------------------------------------------------------------ goal logic
    def _on_timer(self) -> None:
        self._check_goal_timeout()
        if not self._enabled or self._goal_active:
            return

        grid = self._get_grid()
        if grid is None:
            self.get_logger().info(
                f"Waiting for occupancy grid on '{self._resolve_topic(self._map_topic)}'...",
                throttle_duration_sec=10.0,
            )
            return

        pose = self._robot_pose()
        if pose is None:
            self.get_logger().warning(
                f"TF {self._map_frame} -> {self._robot_base_frame} unavailable; cannot explore yet.",
                throttle_duration_sec=10.0,
            )
            return

        if not self._nav_client.server_is_ready():
            self.get_logger().info(
                f"Waiting for Nav2 action server '{self._resolve_topic(self._navigate_action)}'...",
                throttle_duration_sec=10.0,
            )
            return

        robot_xy = (pose[0], pose[1])
        goals = self._find_frontier_goals(grid, robot_xy)
        candidates = [
            g for g in goals if not self._is_blacklisted(g[1], g[2])
        ]
        if not candidates:
            self.get_logger().info(
                f"No reachable frontiers ({len(goals)} found, "
                f"{len(self._blacklist)} blacklisted).",
                throttle_duration_sec=10.0,
            )
            self._publish_json(
                self._status_pub,
                self._status_payload('idle', {'frontiers': len(goals)}),
            )
            return

        # Prefer a nearby frontier, lightly biased towards larger clusters.
        best = min(candidates, key=lambda g: g[0] - 0.02 * min(g[3], 50))
        dist, gx, gy, size = best
        self._send_goal(gx, gy, robot_xy, pose[2])
        self.get_logger().info(
            f"Selected frontier ({gx:.2f}, {gy:.2f}) size={size} dist={dist:.2f}m"
        )

    def _send_goal(self, gx: float, gy: float, robot_xy, robot_yaw: float) -> None:
        dx = gx - robot_xy[0]
        dy = gy - robot_xy[1]
        yaw = math.atan2(dy, dx) if (abs(dx) + abs(dy)) > 1e-6 else robot_yaw

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = self._map_frame
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(gx)
        goal_msg.pose.pose.position.y = float(gy)
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self._goal_active = True
        self._goal_handle = None
        self._pending_goal = (float(gx), float(gy))
        self._goal_start_mono = time.monotonic()
        self._cancel_sent = False

        future = self._nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self._on_goal_response)
        self._publish_json(
            self._status_pub,
            self._status_payload('goal_sent', {'target': [gx, gy]}),
        )

    def _on_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"NavigateToPose send failed: {exc}")
            self._finish_goal(success=False, reason=f'send_failed: {exc}')
            return

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warning('Nav2 rejected the frontier goal.')
            self._finish_goal(success=False, reason='rejected')
            return

        if not self._goal_active:
            # The goal was abandoned (e.g. timeout before acceptance).
            goal_handle.cancel_goal_async()
            return

        self._goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_goal_result)

    def _on_goal_result(self, future) -> None:
        status = None
        try:
            status = future.result().status
        except Exception as exc:
            self.get_logger().warning(f"NavigateToPose result error: {exc}")
        success = status == GoalStatus.STATUS_SUCCEEDED
        self._finish_goal(success=success, reason=f'status={status}')

    def _finish_goal(self, success: bool, reason: str) -> None:
        pending = self._pending_goal
        if not success and pending is not None:
            self._blacklist_goal(pending[0], pending[1])
        state = 'goal_succeeded' if success else 'goal_failed'
        self.get_logger().info(
            f"Frontier goal finished: success={success} ({reason})"
        )
        self._publish_json(
            self._status_pub,
            self._status_payload(state, {'reason': reason}),
        )
        self._goal_active = False
        self._goal_handle = None
        self._pending_goal = None
        self._cancel_sent = False

    def _check_goal_timeout(self) -> None:
        if not self._goal_active or self._cancel_sent:
            return
        if time.monotonic() - self._goal_start_mono <= self._goal_timeout:
            return
        self.get_logger().warning(
            f"Frontier goal timed out after {self._goal_timeout:.1f}s; cancelling."
        )
        self._cancel_sent = True
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        else:
            self._finish_goal(success=False, reason='timeout_before_accept')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node._goal_handle is not None:
            try:
                node._goal_handle.cancel_goal_async()
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
