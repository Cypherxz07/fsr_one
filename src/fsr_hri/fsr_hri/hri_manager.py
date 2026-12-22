#!/usr/bin/env python3
"""
FSR One — Human-Robot Interaction (HRI) Order & State Manager.

Coordinates the three front-facing web views (Robot Face, Customer Phone,
Kitchen Display) over ROS 2 topics (bridged via rosbridge_websocket) and
dispatches real table deliveries via Nav2's `navigate_to_pose` action server
(provided by `fsr_navigation`), with an optional `mock_nav:=true` fallback.

  Subscriptions (Web -> ROS):
    /fsr/order        (std_msgs/String JSON) : New customer order
    /fsr/kitchen_cmd  (std_msgs/String JSON) : Kitchen actions (start_preparing, dispatch, cancel, return_home, reset_idle)
    /fsr/confirmed    (std_msgs/String JSON) : Delivery receipt confirmation (phone or robot touchscreen)

  Subscriptions (Existing fsr_one topics, read-only):
    /safety_stop          (std_msgs/Bool)      : LiDAR obstacle danger lock
    /fsr_controller/odom  (nav_msgs/Odometry)  : Robot velocity for gaze/motion legibility cues

  Action Client (Nav2):
    navigate_to_pose      (nav2_msgs/action/NavigateToPose)

  Publications (ROS -> Web):
    /fsr/status        (std_msgs/String JSON, TRANSIENT_LOCAL) : Live robot HRI state + ETA/progress + nav_ready
    /fsr/orders_state  (std_msgs/String JSON, TRANSIENT_LOCAL) : Full order list snapshot for refresh resilience
    /fsr/motion_cue    (std_msgs/String JSON)                  : Throttled motion/gaze cue (~10 Hz)
"""

from datetime import datetime
import json
import math
import os
import yaml

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String


class FsrHriManager(Node):

    def __init__(self):
        super().__init__('fsr_hri_manager')

        pkg_share = get_package_share_directory('fsr_hri')
        default_tables = os.path.join(pkg_share, 'config', 'tables.yaml')

        self.declare_parameter('tables_config', default_tables)
        self.declare_parameter('mock_nav', False)
        self.declare_parameter('mock_travel_seconds', 8.0)
        self.declare_parameter('nav_action_name', 'navigate_to_pose')
        self.declare_parameter('nominal_speed', 0.22)
        self.declare_parameter('odom_topic', '/fsr_controller/odom')
        self.declare_parameter('safety_stop_topic', '/safety_stop')

        self.mock_nav = bool(self.get_parameter('mock_nav').value)
        self.mock_travel_seconds = max(1.0, float(self.get_parameter('mock_travel_seconds').value))
        self.nav_action_name = str(self.get_parameter('nav_action_name').value)
        self.nominal_speed = max(0.05, float(self.get_parameter('nominal_speed').value))
        tables_path = str(self.get_parameter('tables_config').value)
        odom_topic = str(self.get_parameter('odom_topic').value)
        safety_topic = str(self.get_parameter('safety_stop_topic').value)

        self.home_pose, self.table_waypoints = self._load_tables(tables_path)

        # Transient-local QoS ensures browsers joining late or refreshing receive the latest state.
        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        # Publishers (ROS -> Web)
        self.status_pub = self.create_publisher(String, '/fsr/status', latched_qos)
        self.orders_pub = self.create_publisher(String, '/fsr/orders_state', latched_qos)
        self.motion_pub = self.create_publisher(String, '/fsr/motion_cue', 10)

        # Subscribers (Web -> ROS)
        self.create_subscription(String, '/fsr/order', self._on_order, 10)
        self.create_subscription(String, '/fsr/kitchen_cmd', self._on_kitchen_cmd, 10)
        self.create_subscription(String, '/fsr/confirmed', self._on_confirmed, 10)

        # Read-only hooks into existing fsr_one topics
        self.create_subscription(Bool, safety_topic, self._on_safety_stop, 10)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)

        # Nav2 action client (used when mock_nav is False)
        self.nav_client = ActionClient(self, NavigateToPose, self.nav_action_name)
        self._active_goal_handle = None
        self._nav_seq = 0
        self._nav_initial_dist = None
        self._last_feedback_pub_time = 0.0
        self._last_recoveries = 0
        self.nav_ready = True if self.mock_nav else False

        # Robot & order state
        self.robot_state = 'idle'
        self.pre_block_state = None
        self.blocked = False
        self.active_order_id = None
        self.active_table = None
        self.distance_remaining = 0.0
        self.progress = 0.0
        self.eta_seconds = 0
        self.status_message = 'Ready for the next order.'

        # Ordered dictionary of orders (preserves FIFO insertion order)
        self.orders = {}

        # Motion cue throttling
        self._latest_linear_x = 0.0
        self._latest_angular_z = 0.0
        self._last_odom_time = 0.0

        # Mock navigation state
        self._mock_active = False
        self._mock_elapsed = 0.0
        self._mock_total_dist = 4.0
        self._mock_on_arrive = 'idle'
        self._mock_target_label = 'home'

        # 10 Hz timer for Nav2 server readiness polling, mock nav progression, and motion cues
        self.create_timer(0.1, self._tick)

        # Publish initial latched state
        self._publish_all()
        mode_str = 'MOCK navigation' if self.mock_nav else f'Nav2 ({self.nav_action_name})'
        self.get_logger().info(
            f'FSR HRI Manager ready ({mode_str}, {len(self.table_waypoints)} tables loaded).'
        )

    # ------------------------------------------------------------------
    # Config loading
    # ------------------------------------------------------------------
    def _load_tables(self, path):
        home_pose = (0.0, 0.0, 0.0)
        waypoints = {}
        try:
            with open(path, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
            home = data.get('home', {}).get('pose', [0.0, 0.0, 0.0])
            home_pose = (float(home[0]), float(home[1]), float(home[2]))
            for entry in data.get('tables', []):
                num = int(entry['number'])
                pose = entry.get('pose', [0.0, 0.0, 0.0])
                waypoints[num] = (float(pose[0]), float(pose[1]), float(pose[2]))
        except Exception as exc:
            self.get_logger().warn(f'Could not load tables config ({path}): {exc}. Using defaults.')
            waypoints = {1: (2.0, 0.5, 0.0), 2: (3.5, 0.5, 0.0), 3: (5.0, 0.5, 0.0)}
        return home_pose, waypoints

    # ------------------------------------------------------------------
    # State publishing
    # ------------------------------------------------------------------
    def _publish_status(self):
        queue_len = sum(
            1 for o in self.orders.values() if o['status'] in ('incoming', 'preparing')
        )
        payload = {
            'state': self.robot_state,
            'table': self.active_table,
            'order_id': self.active_order_id,
            'distance_remaining': round(self.distance_remaining, 2),
            'progress': round(self.progress, 2),
            'eta_seconds': int(round(self.eta_seconds)),
            'queue_length': queue_len,
            'blocked': self.blocked,
            'message': self.status_message,
            'mock_nav': self.mock_nav,
            'nav_ready': self.nav_ready,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.status_pub.publish(msg)

    def _publish_orders(self):
        ordered = []
        queue_idx = 0
        for order in self.orders.values():
            entry = dict(order)
            if entry['status'] in ('incoming', 'preparing'):
                queue_idx += 1
                entry['queue_position'] = queue_idx
            else:
                entry['queue_position'] = 0
            ordered.append(entry)

        payload = {
            'robot_state': self.robot_state,
            'active_order_id': self.active_order_id,
            'nav_ready': self.nav_ready,
            'orders': ordered,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.orders_pub.publish(msg)

    def _publish_all(self):
        self._publish_status()
        self._publish_orders()

    # ------------------------------------------------------------------
    # Web -> ROS callbacks
    # ------------------------------------------------------------------
    def _on_order(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error('Invalid JSON on /fsr/order')
            return

        order_id = str(data.get('order_id') or f'ORD-{len(self.orders) + 1001}')
        table = int(data.get('table', 1))
        items = data.get('items', [])
        total = data.get('total', 0)

        now_str = datetime.now().strftime('%I:%M %p').lstrip('0')
        self.orders[order_id] = {
            'order_id': order_id,
            'table': table,
            'items': items,
            'total': total,
            'status': 'incoming',
            'created_at': now_str,
        }
        self.get_logger().info(f'New order {order_id} for Table {table} ({len(items)} item types)')
        self._publish_all()

    def _on_kitchen_cmd(self, msg: String):
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error('Invalid JSON on /fsr/kitchen_cmd')
            return

        action = cmd.get('action')
        order_id = cmd.get('order_id')

        if action == 'start_preparing' and order_id in self.orders:
            order = self.orders[order_id]
            if order['status'] == 'incoming':
                order['status'] = 'preparing'
                self.get_logger().info(f'Kitchen preparing {order_id} (Table {order["table"]})')
                self._publish_all()

        elif action == 'cancel' and order_id in self.orders:
            order = self.orders[order_id]
            if order['status'] in ('incoming', 'preparing'):
                order['status'] = 'cancelled'
                self.get_logger().info(f'Order {order_id} cancelled by kitchen')
                self._publish_all()

        elif action == 'dispatch' and order_id in self.orders:
            if self.robot_state != 'idle':
                self.get_logger().warn(
                    f'Cannot dispatch {order_id}: robot is currently "{self.robot_state}"'
                )
                return
            order = self.orders[order_id]
            table = order['table']
            if table not in self.table_waypoints:
                self.get_logger().error(f'No waypoint configured for Table {table}')
                self.robot_state = 'error'
                self.status_message = f'No waypoint configured for Table {table}.'
                self._publish_all()
                return

            order['status'] = 'delivering'
            self.active_order_id = order_id
            self.active_table = table
            self.get_logger().info(f'Dispatching robot with {order_id} -> Table {table}')
            self._start_navigation(
                label=f'Table {table}',
                waypoint=self.table_waypoints[table],
                on_arrive='await_confirmation',
            )

        elif action == 'return_home':
            self.get_logger().info('Kitchen requested manual return to base')
            if self.active_order_id and self.active_order_id in self.orders:
                if self.orders[self.active_order_id]['status'] in ('delivering', 'arrived'):
                    self.orders[self.active_order_id]['status'] = 'delivered'
            self._cancel_active_nav()
            self._start_navigation(label='home', waypoint=self.home_pose, on_arrive='idle')

        elif action == 'reset_idle':
            self.get_logger().info('Kitchen reset robot state to idle')
            self._cancel_active_nav()
            self.robot_state = 'idle'
            self.blocked = False
            self.pre_block_state = None
            self.active_order_id = None
            self.active_table = None
            self.distance_remaining = 0.0
            self.progress = 0.0
            self.eta_seconds = 0
            self.status_message = 'Ready for the next order.'
            self._publish_all()

    def _on_confirmed(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error('Invalid JSON on /fsr/confirmed')
            return

        if self.robot_state != 'arrived':
            self.get_logger().warn(f'Ignoring confirmation while robot state is "{self.robot_state}"')
            return

        order_id = data.get('order_id') or self.active_order_id
        source = data.get('source', 'unknown')
        self.get_logger().info(f'Delivery confirmed for {order_id} via {source}')

        if self.active_order_id and self.active_order_id in self.orders:
            self.orders[self.active_order_id]['status'] = 'delivered'

        self._start_navigation(label='home', waypoint=self.home_pose, on_arrive='idle')

    # ------------------------------------------------------------------
    # Read-only robot telemetry hooks
    # ------------------------------------------------------------------
    def _on_safety_stop(self, msg: Bool):
        is_danger = bool(msg.data)
        if is_danger == self.blocked:
            return

        self.blocked = is_danger
        if is_danger:
            if self.robot_state in ('navigating', 'returning'):
                self.pre_block_state = self.robot_state
                self.robot_state = 'blocked'
                self.status_message = 'Excuse me! Path blocked — please make way.'
                self._publish_status()
        else:
            if self.robot_state == 'blocked' and self.pre_block_state:
                self.robot_state = self.pre_block_state
                self.pre_block_state = None
                self.status_message = (
                    f'Resuming delivery to Table {self.active_table}.'
                    if self.robot_state == 'navigating'
                    else 'Resuming return to kitchen base.'
                )
                self._publish_status()

    def _on_odom(self, msg: Odometry):
        self._latest_linear_x = float(msg.twist.twist.linear.x)
        self._latest_angular_z = float(msg.twist.twist.angular.z)
        self._last_odom_time = self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------
    # Navigation (Nav2 or Mock)
    # ------------------------------------------------------------------
    def _make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def _cancel_active_nav(self):
        self._nav_seq += 1
        self._mock_active = False
        if self._active_goal_handle is not None:
            try:
                self._active_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._active_goal_handle = None

    def _handle_nav_failure(self, message, on_arrive):
        """Handle Nav2 goal rejection/abort without stranding an active order."""
        self.robot_state = 'error'
        self.status_message = message
        if on_arrive == 'await_confirmation' and self.active_order_id in self.orders:
            # Return the order to 'preparing' so staff can re-dispatch once clear
            if self.orders[self.active_order_id]['status'] == 'delivering':
                self.orders[self.active_order_id]['status'] = 'preparing'
            self.active_order_id = None
            self.active_table = None
        self._publish_all()

    def _start_navigation(self, label, waypoint, on_arrive='idle'):
        self._nav_seq += 1
        seq = self._nav_seq
        is_home = label == 'home'
        self.robot_state = 'returning' if is_home else 'navigating'
        self.progress = 0.0
        self._nav_initial_dist = None
        self._last_recoveries = 0
        self._last_feedback_pub_time = 0.0
        self.status_message = (
            'Heading back to the kitchen.' if is_home else f'On my way to {label}!'
        )

        if self.mock_nav:
            dx = waypoint[0] - self.home_pose[0]
            dy = waypoint[1] - self.home_pose[1]
            self._mock_total_dist = max(2.0, math.hypot(dx, dy))
            self.distance_remaining = self._mock_total_dist
            self.eta_seconds = int(round(self.mock_travel_seconds))
            self._mock_elapsed = 0.0
            self._mock_on_arrive = on_arrive
            self._mock_target_label = label
            self._mock_active = True
            self._publish_all()
            return

        # Real Nav2 NavigateToPose
        if not self.nav_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error(f'Nav2 action server ({self.nav_action_name}) not available!')
            self.nav_ready = False
            self._handle_nav_failure('Navigation server unavailable.', on_arrive)
            return

        self.nav_ready = True
        goal = NavigateToPose.Goal()
        goal.pose = self._make_pose(*waypoint)
        self._publish_all()

        future = self.nav_client.send_goal_async(
            goal,
            feedback_callback=lambda fb: self._nav_feedback_cb(fb, seq, label),
        )
        future.add_done_callback(lambda f: self._goal_response_cb(f, seq, label, on_arrive))

    def _nav_feedback_cb(self, feedback_msg, seq, label):
        if seq != self._nav_seq:
            return

        fb = feedback_msg.feedback
        dist = max(0.0, float(fb.distance_remaining))
        self.distance_remaining = dist

        # Capture initial path distance for live 0..1 progress bar
        if dist > 0.05:
            if self._nav_initial_dist is None or dist > self._nav_initial_dist:
                self._nav_initial_dist = dist
            self.progress = max(0.0, min(0.99, 1.0 - (dist / self._nav_initial_dist)))

        # Prefer Nav2's estimated_time_remaining if populated, else estimate from nominal_speed
        est_sec = int(fb.estimated_time_remaining.sec) + fb.estimated_time_remaining.nanosec * 1e-9
        if est_sec > 0.5:
            self.eta_seconds = int(round(est_sec))
        else:
            self.eta_seconds = int(round(dist / self.nominal_speed)) if dist > 0.05 else 0

        # Surface Nav2 recovery behaviors (e.g., Wait / BackUp in navigate_serving.xml)
        recoveries = int(fb.number_of_recoveries)
        recovery_triggered = recoveries > self._last_recoveries
        if recovery_triggered:
            self._last_recoveries = recoveries
            self.status_message = 'Adjusting route around an obstacle — please give me a moment.'
        elif not self.blocked and self.robot_state in ('navigating', 'returning'):
            self.status_message = (
                'Heading back to the kitchen.'
                if self.robot_state == 'returning'
                else f'On my way to {label}!'
            )

        # Throttle feedback publishes to ~2.5 Hz so rosbridge stays responsive
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        if recovery_triggered or (now_sec - self._last_feedback_pub_time) >= 0.4:
            self._last_feedback_pub_time = now_sec
            self._publish_status()

    def _goal_response_cb(self, future, seq, label, on_arrive):
        if seq != self._nav_seq:
            return
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'Nav2 rejected goal to {label}')
            self._handle_nav_failure(f'Could not plan a route to {label}.', on_arrive)
            return

        self._active_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda f: self._nav_result_cb(f, seq, label, on_arrive))

    def _nav_result_cb(self, future, seq, label, on_arrive):
        if seq != self._nav_seq:
            return
        self._active_goal_handle = None
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._handle_arrival(label, on_arrive)
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info(f'Navigation to {label} canceled')
        else:
            self.get_logger().warn(f'Navigation to {label} failed (status={status})')
            self._handle_nav_failure(f'Navigation to {label} failed.', on_arrive)

    def _handle_arrival(self, label, on_arrive):
        self.distance_remaining = 0.0
        self.progress = 1.0
        self.eta_seconds = 0

        if on_arrive == 'await_confirmation':
            self.robot_state = 'arrived'
            self.status_message = f'Arrived at {label}! Please collect your meal.'
            if self.active_order_id and self.active_order_id in self.orders:
                self.orders[self.active_order_id]['status'] = 'arrived'
            self.get_logger().info(f'Arrived at {label} — awaiting customer confirmation')
        else:
            self.robot_state = 'idle'
            self.active_order_id = None
            self.active_table = None
            self.status_message = 'Ready for the next order.'
            self.get_logger().info('Returned to kitchen base (idle)')

        self._publish_all()

    # ------------------------------------------------------------------
    # 10 Hz tick: Nav2 readiness check + mock navigation + motion cues
    # ------------------------------------------------------------------
    def _tick(self):
        # 1. Monitor Nav2 action server availability when running in real mode
        if not self.mock_nav:
            ready_now = self.nav_client.server_is_ready()
            if ready_now != self.nav_ready:
                self.nav_ready = ready_now
                if ready_now:
                    self.get_logger().info(f'Connected to Nav2 action server ({self.nav_action_name})')
                else:
                    self.get_logger().warn(f'Nav2 action server ({self.nav_action_name}) offline')
                self._publish_all()

        # 2. Advance mock navigation if active and not blocked by /safety_stop
        if self._mock_active and not self.blocked:
            self._mock_elapsed += 0.1
            frac = min(1.0, self._mock_elapsed / self.mock_travel_seconds)
            self.progress = frac
            self.distance_remaining = self._mock_total_dist * (1.0 - frac)
            self.eta_seconds = max(0, int(round(self.mock_travel_seconds - self._mock_elapsed)))

            if frac >= 1.0:
                self._mock_active = False
                self._handle_arrival(self._mock_target_label, self._mock_on_arrive)
            elif int(round(self._mock_elapsed * 10)) % 5 == 0:
                self._publish_status()

        # 3. Publish throttled motion cue for robot face eye-gaze legibility
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        if now_sec - self._last_odom_time < 0.5:
            lin_x = self._latest_linear_x
            ang_z = self._latest_angular_z
            moving = abs(lin_x) > 0.01 or abs(ang_z) > 0.03
        elif self._mock_active and not self.blocked:
            lin_x = 0.15
            ang_z = 0.35 * math.sin(self._mock_elapsed * 1.4)
            moving = True
        else:
            lin_x = 0.0
            ang_z = 0.0
            moving = False

        cue = String()
        cue.data = json.dumps({
            'linear_x': round(lin_x, 3),
            'angular_z': round(ang_z, 3),
            'moving': moving,
        })
        self.motion_pub.publish(cue)


def main(args=None):
    rclpy.init(args=args)
    node = FsrHriManager()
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
