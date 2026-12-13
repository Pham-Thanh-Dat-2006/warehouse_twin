#!/usr/bin/env python3
"""Read-only ROS measurement: distinguish APF, bridge, motion and wall time."""
import argparse
import json
import math
import statistics
import time
from collections import defaultdict


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=20.)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be positive and finite')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState, LaserScan
    from std_msgs.msg import Bool
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src'))
    from fleet_config import ROBOT_IDS

    rclpy.init()
    node = rclpy.create_node('measure_agv_performance_readonly')
    data = defaultdict(lambda: defaultdict(list))
    clocks, subscriptions = [], []

    def subscribe(typ, topic, callback):
        subscriptions.append(node.create_subscription(typ, topic, callback, qos_profile_sensor_data))

    def pose(msg, robot_id):
        p = msg.pose.pose.position
        data[robot_id]['poses'].append((msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9, p.x, p.y))

    def scan(msg, robot_id):
        ranges = [r for r in msg.ranges if math.isfinite(r) and msg.range_min < r < msg.range_max]
        if ranges:
            data[robot_id]['scan_min_m'].append(min(ranges))

    subscribe(Clock, '/clock', lambda m: clocks.append((time.monotonic(), m.clock.sec+m.clock.nanosec*1e-9)))
    for robot_id in ROBOT_IDS:
        prefix = f'/robot{robot_id}/'
        subscribe(Twist, prefix+'cmd_vel', lambda m, i=robot_id: data[i]['apf_mps'].append(m.linear.x))
        subscribe(JointState, prefix+'joint_command', lambda m, i=robot_id: data[i]['bridge_mps'].append(math.hypot(*m.velocity[:2])) if len(m.velocity) >= 2 else None)
        subscribe(Bool, prefix+'motion_enabled', lambda m, i=robot_id: data[i]['gate_open_fraction'].append(float(m.data)))
        subscribe(Odometry, prefix+'warehouse_pose', lambda m, i=robot_id: pose(m, i))
        subscribe(LaserScan, prefix+'scan_fixed', lambda m, i=robot_id: scan(m, i))
    try:
        started = time.monotonic()
        while time.monotonic()-started < args.seconds:
            rclpy.spin_once(node, timeout_sec=.02)
        rtf = None
        if len(clocks) > 1 and clocks[-1][0] > clocks[0][0]:
            rtf = (clocks[-1][1]-clocks[0][1])/(clocks[-1][0]-clocks[0][0])
        result = {'rtf': rtf, 'robots': {}}
        for robot_id, values in sorted(data.items()):
            report = {key: {'samples': len(v), 'mean': statistics.mean(v), 'min': min(v), 'max': max(v)}
                      for key, v in values.items() if key != 'poses' and v}
            poses = values['poses']
            if len(poses) > 1:
                distance = sum(math.hypot(b[1]-a[1], b[2]-a[2]) for a, b in zip(poses, poses[1:]))
                sim_dt = poses[-1][0]-poses[0][0]
                if sim_dt > 0:
                    report['actual_sim_mps'] = distance/sim_dt
                    report['actual_wall_mps_estimate'] = distance/sim_dt*rtf if rtf is not None else None
            result['robots'][str(robot_id)] = report
        print(json.dumps(result, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
