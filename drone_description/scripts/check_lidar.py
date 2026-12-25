#!/usr/bin/env python3
"""
Compare the lidar with the true distances in the simulated world. Simulation only.

ros2 run drone_description check_lidar.py [seconds] [world]

It takes the drone's exact position from Gazebo, works out what every beam should
read, and compares. PX4's position estimate is not used, so its drift does not count.
"""
import math
import sys

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from sim_truth import seconds, Truth


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
    truth = Truth(sys.argv[2] if len(sys.argv) > 2 else 'house', 'lidar')
    rclpy.init()
    node = rclpy.create_node('check_lidar')
    scans = []
    node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
    truth.record(node, duration)
    rclpy.try_shutdown()

    errors, near, missing, beams, used = [], [], 0, 0, 0
    for scan in scans:
        stamp = seconds(scan.header.stamp)
        if not truth.covers(stamp):
            continue
        used += 1
        angles = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
        expected = truth.distances(
            stamp, np.c_[np.cos(angles), np.sin(angles), np.zeros(len(angles))])
        measured = np.array(scan.ranges)
        wanted = expected < scan.range_max
        seen = np.isfinite(measured)
        beams += wanted.sum()
        missing += (wanted & ~seen).sum()
        near.append(seen & (measured < 0.5) & (expected > 0.6))
        errors.append((measured - expected)[wanted & seen])
    if used < 2:
        sys.exit(f'FAIL: got {len(scans)} scans, {used} of them at a known position. '
                 'Is everything running, and on the same clock?')

    # A part of the drone blocks the same beam every time. One-off hits are just wall edges.
    blocked = (np.mean(near, axis=0) > 0.5).sum()
    typical, high = np.percentile(np.abs(np.concatenate(errors)), [50, 95]) * 100
    rate = (len(scans) - 1) / (seconds(scans[-1].header.stamp) - seconds(scans[0].header.stamp))
    view = math.degrees(scans[-1].angle_increment * len(scans[-1].ranges))
    print(f'Scans        {used}, {rate:.1f} per simulated second')
    print(f'Frame        {scans[-1].header.frame_id}')
    print(f'View         {view:.1f} deg')
    print(f'Error        typical {typical:.1f} cm, 95% of beams within {high:.1f} cm')
    print(f'Missing      {missing} of {beams} beams')
    print(f'Blocked      {blocked} of {len(near[0])} directions, by the drone itself')
    good = high < 5 and missing < 0.01 * beams and blocked == 0
    print('PASS' if good else 'FAIL')
    sys.exit(0 if good else 1)


if __name__ == '__main__':
    main()
