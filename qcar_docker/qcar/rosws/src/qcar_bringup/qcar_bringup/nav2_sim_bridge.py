#!/usr/bin/env python3
# =============================================================================
# nav2_sim_bridge.py
# -----------------------------------------------------------------------------
# Glue between the browser (Rapier/Three.js) simulator and a real ROS 2 Nav2
# stack running in the container.
#
# WHY THIS NODE EXISTS
# --------------------
# The browser publishes /odom and /scan over rosbridge, but:
#   1. It stamps every message with `performance.now()` — SECONDS SINCE PAGE
#      LOAD, not wall-clock epoch. Nav2 (use_sim_time:=false) uses the system
#      clock, so those stamps look decades in the past → every TF/costmap
#      lookup fails with "extrapolation into the past". Fatal for Nav2.
#   2. It publishes NO /tf. Nav2 needs a real map->odom->base_link->lidar_link
#      tree.
#   3. Its /odom twist is all zeros, so controllers that need velocity feedback
#      get nothing.
#   4. Its topics are namespaced per canvas (/ws_<id>/odom, /ws_<id>/scan,
#      /ws_<id>/cmd_vel).
#
# This node fixes all four:
#   * Subscribes  {sim_ns}/odom, {sim_ns}/scan  (browser, bad stamps).
#   * Republishes /nav2_odom, /nav2_scan        (fresh wall-clock stamps,
#                                                 standard frame_ids), which the
#                                                 Nav2 params file consumes.
#   * Broadcasts the TF tree with the node's own (wall) clock:
#         map -> odom          (static identity — browser /odom is ground truth)
#         odom -> base_link     (dynamic, from the browser pose)
#         base_link -> lidar_link (static, LiDAR sits +0.18 m up on the QCar)
#   * Estimates linear/angular velocity from pose deltas → real odom twist.
#   * Relays Nav2's /cmd_vel back to the sim's {sim_ns}/cmd_vel.
#
# FRAME CONTRACT (matches OdomPathPublisher.jsx / pure_pursuit.js):
# QCAR MODE (physical QCar, digital twin — nav2_lanelet.launch.py qcar:=true):
#   sim_ns is '' (the twin publishes root /odom on the QCar's rosbridge), so:
#   * use_scan:=false  — the real lidar's /scan doesn't match the twin's pose;
#     costmaps use the Lanelet2 grid only.
#   * Nav2's controller/behaviors publish /cmd_vel_nav (cmd_in_topic), not
#     /cmd_vel — the Vehicle Interface block already owns /cmd_vel there.
#   * motor_topic:=/qcar2_motor_speed_cmd — Nav2's Twist becomes
#     qcar2_interfaces/MotorCommands (δ = atan(ω·L / v), throttle = v), which the
#     car's hardware node drives the motors from and the twin mirrors.
#
#   world_x = sim_x, world_y = -sim_z, theta = yaw about +Z. angular.z is a yaw
#   rate; the sim consumes /cmd_vel as (linear.x = speed, angular.z = yaw rate).
#   Because the browser pose is ground truth, we treat odom == map (identity
#   map->odom, no AMCL). Goals in the "map" frame are therefore plain world
#   coordinates.
# =============================================================================

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

from qcar_bringup.sim_ns import normalize_sim_ns


def _yaw_from_quat(z, w):
    """Planar yaw about +Z from the (z, w) components of a quaternion."""
    return 2.0 * math.atan2(z, w)


class Nav2SimBridge(Node):
    def __init__(self):
        super().__init__('nav2_sim_bridge')

        # ── Parameters ───────────────────────────────────────────────────────
        # sim_ns: the browser workspace namespace, e.g. "/ws_1a2b". Empty = root.
        self.declare_parameter('sim_ns', '')
        self.declare_parameter('odom_out_topic', '/nav2_odom')
        self.declare_parameter('scan_out_topic', '/nav2_scan')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('lidar_frame', 'lidar_link')
        # LiDAR mount: +0.18 m up on the QCar. yaw_offset rotates the scan into
        # base_link if angle-0 of the sim scan does not point straight forward
        # (tune at runtime if obstacles look rotated in the costmap).
        self.declare_parameter('lidar_z', 0.18)
        self.declare_parameter('lidar_yaw_offset', 0.0)
        # QCar mode (see header): no scan, Nav2 output on its own topic, → MotorCommands.
        self.declare_parameter('use_scan', True)
        self.declare_parameter('cmd_in_topic', '/cmd_vel')
        self.declare_parameter('motor_topic', '')
        self.declare_parameter('wheelbase', 0.26)
        self.declare_parameter('max_steer', 0.5)

        ns = normalize_sim_ns(self.get_parameter('sim_ns').value)
        self._map_frame = self.get_parameter('map_frame').value
        self._odom_frame = self.get_parameter('odom_frame').value
        self._base_frame = self.get_parameter('base_frame').value
        self._lidar_frame = self.get_parameter('lidar_frame').value
        self._lidar_z = float(self.get_parameter('lidar_z').value)
        self._lidar_yaw = float(self.get_parameter('lidar_yaw_offset').value)

        in_odom = f'{ns}/odom' if ns else '/odom'
        in_scan = f'{ns}/scan' if ns else '/scan'
        out_odom = self.get_parameter('odom_out_topic').value
        out_scan = self.get_parameter('scan_out_topic').value
        self._sim_cmd_vel = f'{ns}/cmd_vel' if ns else '/cmd_vel'
        self._in_odom = in_odom
        use_scan = bool(self.get_parameter('use_scan').value)
        cmd_in = self.get_parameter('cmd_in_topic').value
        motor_topic = self.get_parameter('motor_topic').value
        self._L = float(self.get_parameter('wheelbase').value)
        self._max_steer = abs(float(self.get_parameter('max_steer').value))

        # ── State for velocity estimation ────────────────────────────────────
        self._last_x = None
        self._last_y = None
        self._last_yaw = None
        self._last_t = None

        # ── QoS ──────────────────────────────────────────────────────────────
        # Browser publishers via rosbridge default to VOLATILE/RELIABLE; sensor
        # data is fine best-effort. Match generously so we never drop the link.
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ── Publishers ───────────────────────────────────────────────────────
        self._odom_pub = self.create_publisher(Odometry, out_odom, reliable_qos)
        self._scan_pub = self.create_publisher(LaserScan, out_scan, sensor_qos)
        self._cmd_pub = self.create_publisher(Twist, self._sim_cmd_vel, reliable_qos)
        self._motor_pub = None
        if motor_topic:
            from qcar2_interfaces.msg import MotorCommands
            self._MotorCommands = MotorCommands
            self._motor_pub = self.create_publisher(MotorCommands, motor_topic, 10)
            self._last_cmd_t = None
            self.create_timer(0.1, self._motor_watchdog)

        # ── TF broadcasters ──────────────────────────────────────────────────
        self._tf = TransformBroadcaster(self)
        self._static_tf = StaticTransformBroadcaster(self)
        self._publish_static_tf()

        # ── Subscribers ──────────────────────────────────────────────────────
        # Subscribe to both reliable and best-effort by using a permissive
        # profile; rosbridge publishes reliable by default.
        self.create_subscription(Odometry, in_odom, self._odom_cb, reliable_qos)
        if use_scan:
            self.create_subscription(LaserScan, in_scan, self._scan_cb, sensor_qos)
        self.create_subscription(Twist, cmd_in, self._cmd_cb, reliable_qos)
        self._cmd_in = cmd_in

        self.get_logger().info(
            f'nav2_sim_bridge up | sim_ns="{ns or "(root)"}"\n'
            f'  in : {in_odom}, {in_scan if use_scan else "(no scan)"}, {cmd_in}\n'
            f'  out: {out_odom}, {out_scan if use_scan else "-"}, '
            f'{motor_topic + " (MotorCommands)" if motor_topic else self._sim_cmd_vel}\n'
            f'  tf : {self._map_frame}->{self._odom_frame}->{self._base_frame}'
            f'->{self._lidar_frame}'
        )

        # Without odometry there is no odom->base_link TF and Nav2 waits forever.
        self._odom_watch = self.create_timer(5.0, self._warn_no_odom)

    def _warn_no_odom(self):
        self.get_logger().warning(
            f'No odometry on {self._in_odom} yet, so Nav2 cannot activate. Is the simulation '
            f'running, and is sim_ns your workspace? Check: ros2 topic list | grep odom')

    # ── Static TF: map->odom (identity) and base_link->lidar_link ────────────
    def _publish_static_tf(self):
        now = self.get_clock().now().to_msg()

        map_odom = TransformStamped()
        map_odom.header.stamp = now
        map_odom.header.frame_id = self._map_frame
        map_odom.child_frame_id = self._odom_frame
        map_odom.transform.rotation.w = 1.0

        base_lidar = TransformStamped()
        base_lidar.header.stamp = now
        base_lidar.header.frame_id = self._base_frame
        base_lidar.child_frame_id = self._lidar_frame
        base_lidar.transform.translation.z = self._lidar_z
        base_lidar.transform.rotation.z = math.sin(self._lidar_yaw / 2.0)
        base_lidar.transform.rotation.w = math.cos(self._lidar_yaw / 2.0)

        self._static_tf.sendTransform([map_odom, base_lidar])

    # ── Odom: re-stamp, estimate twist, broadcast odom->base_link ────────────
    def _odom_cb(self, msg: Odometry):
        self._odom_watch.cancel()
        now = self.get_clock().now()
        stamp = now.to_msg()

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = _yaw_from_quat(q.z, q.w)

        # Estimate velocity from pose deltas on the wall clock (the browser sends
        # a zero twist). Guards against the first sample and zero dt.
        vx = wz = 0.0
        t = now.nanoseconds * 1e-9
        if self._last_t is not None:
            dt = t - self._last_t
            if dt > 1e-3:
                dx = p.x - self._last_x
                dy = p.y - self._last_y
                # Body-frame forward speed (projected onto heading).
                vx = (dx * math.cos(yaw) + dy * math.sin(yaw)) / dt
                dyaw = math.atan2(math.sin(yaw - self._last_yaw),
                                  math.cos(yaw - self._last_yaw))
                wz = dyaw / dt
        self._last_x, self._last_y, self._last_yaw, self._last_t = p.x, p.y, yaw, t

        # Corrected odometry for Nav2 (controller velocity feedback).
        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = self._odom_frame
        out.child_frame_id = self._base_frame
        out.pose.pose = msg.pose.pose
        out.twist.twist.linear.x = vx
        out.twist.twist.angular.z = wz
        self._odom_pub.publish(out)

        # odom -> base_link TF, freshly stamped.
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self._odom_frame
        tf.child_frame_id = self._base_frame
        tf.transform.translation.x = p.x
        tf.transform.translation.y = p.y
        tf.transform.translation.z = 0.0
        tf.transform.rotation = q
        self._tf.sendTransform(tf)

    # ── Scan: re-stamp only (frame_id already lidar_link) ────────────────────
    def _scan_cb(self, msg: LaserScan):
        msg.header.stamp = self.get_clock().now().to_msg()
        if not msg.header.frame_id:
            msg.header.frame_id = self._lidar_frame
        self._scan_pub.publish(msg)

    # ── cmd_vel: relay Nav2 output to the sim's namespaced topic ─────────────
    def _cmd_cb(self, msg: Twist):
        if self._motor_pub is not None:
            self._publish_motor(msg.linear.x, msg.angular.z)
            self._last_cmd_t = self.get_clock().now()
            return
        # Only meaningful when the sim is namespaced; if sim_ns is empty the
        # publish target equals the source and we skip to avoid a self-loop.
        if self._sim_cmd_vel != self._cmd_in:
            self._cmd_pub.publish(msg)

    # ── QCar mode: Nav2 Twist → MotorCommands ────────────────────────────────
    def _publish_motor(self, v, w):
        # Bicycle model: ω = v·tan(δ)/L. No steering at standstill (the car
        # can't turn in place; RPP has rotate-to-heading off in nav2_lanelet.yaml).
        delta = math.atan(w * self._L / v) if abs(v) > 1e-3 else 0.0
        delta = max(-self._max_steer, min(self._max_steer, delta))
        m = self._MotorCommands()
        m.motor_names = ['steering_angle', 'motor_throttle']
        m.values = [float(delta), float(v)]
        self._motor_pub.publish(m)

    def _motor_watchdog(self):
        # Nav2 went quiet (goal done/cancelled, node died): stop the car once.
        if self._last_cmd_t is None:
            return
        if (self.get_clock().now() - self._last_cmd_t).nanoseconds > 5e8:
            self._publish_motor(0.0, 0.0)
            self._last_cmd_t = None


def main(args=None):
    rclpy.init(args=args)
    node = Nav2SimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
