#!/usr/bin/env python3
"""
Compare the downward rangefinder with the true distance to whatever is below. Simulation only.

ros2 run drone_description check_range.py [seconds] [world]
"""
import sys

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from sim_truth import seconds, Truth


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
    truth = Truth(sys.argv[2] if len(sys.argv) > 2 else 'house', 'lidar_sensor')
    rclpy.init()
    node = rclpy.create_node('check_range')
    scans = []
    node.create_subscription(LaserScan, '/range', scans.append, qos_profile_sensor_data)
    truth.record(node, duration)
    rclpy.try_shutdown()

    beam = np.array([[1.0, 0.0, 0.0]])      # the link's x axis points down
    readings = np.array([(s.ranges[0], truth.distances(seconds(s.header.stamp), beam)[0])
                         for s in scans if truth.covers(seconds(s.header.stamp))])
    if len(readings) < 2:
        sys.exit(f'FAIL: got {len(scans)} readings. Is everything running?')

    seen = np.isfinite(readings[:, 0])
    if not seen.any():
        sys.exit('FAIL: the rangefinder sees nothing')
    error = np.abs(readings[seen, 0] - readings[seen, 1]) * 100
    typical, high = np.percentile(error, [50, 95])
    rate = (len(scans) - 1) / (seconds(scans[-1].header.stamp) - seconds(scans[0].header.stamp))
    print(f'Readings     {len(readings)}, {rate:.1f} per simulated second')
    print(f'Frame        {scans[-1].header.frame_id}')
    print(f'Distance     {readings[seen, 0].min():.2f} to {readings[seen, 0].max():.2f} m')
    print(f'Error        typical {typical:.1f} cm, 95% within {high:.1f} cm')
    print(f'Missing      {(~seen).sum()}')
    good = high < 5 and (~seen).sum() < 0.01 * len(readings)
    print('PASS' if good else 'FAIL')
    sys.exit(0 if good else 1)


if __name__ == '__main__':
    main()
