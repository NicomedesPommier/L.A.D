# Usage (inside lad_qcar on the car): python3 bag2json.py <bag dir> <out.json>
# Then on the PC: python scripts/lane_bench/analyze_drive.py <out.json>
"""Read a ROS 2 bag (in lad_qcar) and write the series needed to diagnose a lane_drive run as JSON."""
import json, math, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag = sys.argv[1]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = {'/odom_raw', '/odom_est', '/lane_obs', '/lane_localizer/status', '/lane_localizer/lost', '/tracking',
        '/steer_cmd', '/speed_cmd', '/qcar2_motor_speed_cmd', '/qcar2_joint', '/planned_path', '/initialpose',
        '/obstacle/distance', '/qcar2_imu'}
r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in want if t in types]))
cls = {t: get_message(types[t]) for t in want if t in types}
out = {k: [] for k in want}
last = {}
def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def every(topic, t, dt):
    if t - last.get(topic, -1e9) < dt:
        return False
    last[topic] = t
    return True
t0 = None
while r.has_next():
    topic, data, ts = r.read_next()
    t = ts * 1e-9
    t0 = t if t0 is None else t0
    t -= t0
    m = deserialize_message(data, cls[topic])
    if topic in ('/odom_raw', '/odom_est'):
        if every(topic, t, 0.05):
            p = m.pose.pose
            out[topic].append([round(t, 3), round(p.position.x, 4), round(p.position.y, 4), round(yaw(p.orientation), 4),
                               round(m.twist.twist.linear.x, 4), round(m.twist.twist.angular.z, 4)])
    elif topic in ('/lane_obs', '/lane_localizer/status', '/tracking'):
        try:
            d = json.loads(m.data)
        except ValueError:
            continue
        if topic == '/tracking':
            if not every(topic, t, 0.1):
                continue
            d = {k: d.get(k) for k in ('s', 'length', 'remaining', 'x', 'y', 'yaw', 'v', 'cte', 'heading_error',
                                       'curvature', 'goal_reached', 'stop', 'speed_limit')}
        out[topic].append([round(t, 3), d])
    elif topic in ('/steer_cmd', '/speed_cmd', '/obstacle/distance', '/lane_localizer/lost'):
        if topic == '/obstacle/distance' and not every(topic, t, 0.1):
            continue
        out[topic].append([round(t, 3), float(m.data) if not isinstance(m.data, bool) else bool(m.data)])
    elif topic == '/qcar2_motor_speed_cmd':
        if every(topic, t, 0.05):
            out[topic].append([round(t, 3), list(m.motor_names), [round(v, 4) for v in m.values]])
    elif topic == '/qcar2_joint':
        if every(topic, t, 0.05) and m.velocity:
            out[topic].append([round(t, 3), float(m.velocity[0])])
    elif topic == '/qcar2_imu':
        if every(topic, t, 0.05):
            out[topic].append([round(t, 3), round(m.angular_velocity.z, 4)])
    elif topic == '/planned_path':
        pts = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)] for p in m.poses]
        out[topic].append([round(t, 3), pts])
    elif topic == '/initialpose':
        p = m.pose.pose
        out[topic].append([round(t, 3), round(p.position.x, 4), round(p.position.y, 4), round(yaw(p.orientation), 4)])
out['_t0_epoch'] = t0
json.dump(out, open(sys.argv[2], 'w'))
print({k: len(v) for k, v in out.items() if isinstance(v, list)})
