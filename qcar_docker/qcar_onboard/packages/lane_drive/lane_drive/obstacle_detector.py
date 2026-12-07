#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Obstacle Detector Node
# Scan input  : /scan  (sensor_msgs/LaserScan)
# Sector      : front  (-20° .. 20° from the car's front, CCW)
# Front       : scan angle 180° (QCar 2: 180°, its lidar is mounted turned around)
# Threshold   : 0.35 m
# Distance out: /obstacle/distance  (Float32)
# Detected out: /obstacle/detected  (Bool)
# =============================================================================

import math
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Bool


def live_choice(*options):
    """Converter for string parameters that only accept a fixed set of values."""
    def conv(v):
        if str(v) not in options:
            raise ValueError(f"must be one of {', '.join(options)}")
        return str(v)
    return conv


def live_params(node, bindings):
    """Make `ros2 param set` (and the Params widget) retune a running node.

    bindings: {param_name: (target, converter)} — the new value goes through
    converter and is then written to the node attribute named by target (or
    passed to target when it is a callable). Unlisted parameters are only read
    at startup, so changing them is refused with a reason instead of silently
    having no effect.
    """
    def on_set(params):
        staged = []
        for p in params:
            if p.name in bindings:
                target, conv = bindings[p.name]
                try:
                    staged.append((p.name, target, conv(p.value)))
                except (TypeError, ValueError) as e:
                    return SetParametersResult(successful=False, reason=f'{p.name}: {e}')
            elif p.name != 'use_sim_time' and not p.name.startswith('qos_overrides.'):
                return SetParametersResult(
                    successful=False,
                    reason=f"'{p.name}' is only read at startup - restart the node to apply it")
        for name, target, value in staged:
            if callable(target):
                target(value)
            else:
                setattr(node, target, value)
            node.get_logger().info(f'[live param] {name} = {value}')
        return SetParametersResult(successful=True)
    return on_set


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')

        self.declare_parameter('scan_topic',     '/scan')
        self.declare_parameter('output_topic',   '/obstacle/distance')
        self.declare_parameter('detected_topic', '/obstacle/detected')
        self.declare_parameter('threshold',      0.35)
        self.declare_parameter('front_angle_deg', 180.0)   # scan angle of the car's front
        self.declare_parameter('sector_centre_deg', 0.0)   # from the front, CCW
        self.declare_parameter('sector_half_deg', 20.0)
        self.declare_parameter('min_range',      0.08)    # m: ignore the car itself

        scan_topic     = self.get_parameter('scan_topic').value
        output_topic   = self.get_parameter('output_topic').value
        detected_topic = self.get_parameter('detected_topic').value
        self._threshold = self.get_parameter('threshold').value
        self._front = float(self.get_parameter('front_angle_deg').value)
        self._centre = float(self.get_parameter('sector_centre_deg').value)
        self._half = float(self.get_parameter('sector_half_deg').value)
        self._min_range = float(self.get_parameter('min_range').value)
        # Live tuning: `ros2 param set` / the Params widget update these in place.
        self.add_on_set_parameters_callback(live_params(self, {
            'threshold': ('_threshold', float),
            'front_angle_deg': ('_front', float),
            'sector_centre_deg': ('_centre', float),
            'sector_half_deg': ('_half', lambda v: min(180.0, abs(float(v)))),
            'min_range': ('_min_range', float),
        }))

        self._pub_dist     = self.create_publisher(Float32, output_topic,   10)
        self._pub_detected = self.create_publisher(Bool,    detected_topic, 10)

        self._sub = self.create_subscription(
            LaserScan, scan_topic, self._scan_cb, 10)

        self.get_logger().info(
            f'Obstacle Detector ready — scan: {scan_topic}'
            f' | sector: {self._centre:.0f} ± {self._half:.0f}° from the front (scan {self._front:.0f}°)'
            f' | threshold: {self._threshold} m'
        )

    def _scan_cb(self, msg):
        angle_min = msg.angle_min
        angle_inc = msg.angle_increment
        ranges    = msg.ranges
        r_min     = msg.range_min
        r_max     = msg.range_max

        centre = math.radians(self._front + self._centre)
        half = math.radians(self._half)
        lo = max(r_min, self._min_range)

        valid_ranges = []
        for i, r in enumerate(ranges):
            angle = angle_min + i * angle_inc
            # Angle from the sector's centre, wrapped to [-pi, pi): scans may run 0..2pi.
            off = math.atan2(math.sin(angle - centre), math.cos(angle - centre))
            if abs(off) <= half and math.isfinite(r) and lo <= r <= r_max:
                valid_ranges.append(r)

        if valid_ranges:
            min_dist = min(valid_ranges)
        else:
            min_dist = float('inf')

        detected = min_dist < self._threshold

        dist_msg = Float32()
        dist_msg.data = float(min_dist) if math.isfinite(min_dist) else self._threshold * 10.0
        self._pub_dist.publish(dist_msg)

        det_msg = Bool()
        det_msg.data = bool(detected)
        self._pub_detected.publish(det_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
