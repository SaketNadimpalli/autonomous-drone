#!/usr/bin/env python3
"""
Compare the lidar with the true distances in the simulated world. Simulation only.

ros2 run drone_description check_lidar.py [seconds] [world]

It takes the drone's exact position from Gazebo, works out what every beam should
read, and compares. PX4's position estimate is not used, so its drift does not count.
"""
import json
import math
import os
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

SHARE = get_package_share_directory('drone_description')
MODEL = 'x500_explorer'


def pose_matrix(x, y, z, roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
        [-sp, cp * sr, cp * cr, z],
        [0, 0, 0, 1]])


def read_pose(element):
    """Turn an SDF <pose> into a matrix. A missing pose means zero."""
    text = element.findtext('pose') if element is not None else None
    return pose_matrix(*map(float, text.split())) if text else np.eye(4)


def load_boxes(path):
    """List every box in the world as (world-to-box matrix, half size)."""
    boxes = []
    for model in ET.parse(path).getroot().find('world').findall('model'):
        for link in model.findall('link'):
            for visual in link.findall('visual'):
                size = visual.findtext('geometry/box/size')
                if size:
                    pose = read_pose(model) @ read_pose(link) @ read_pose(visual)
                    boxes.append((np.linalg.inv(pose), np.array(size.split(), float) / 2))
    return boxes


def cast(origin, directions, boxes):
    """Distance along each beam to the nearest box, or to the floor at z = 0."""
    with np.errstate(divide='ignore', invalid='ignore'):
        floor = -origin[2] / directions[:, 2]
        nearest = np.where(floor > 0, floor, np.inf)
        for inverse, half in boxes:
            start = inverse[:3, :3] @ origin + inverse[:3, 3]
            along = directions @ inverse[:3, :3].T
            a, b = (-half - start) / along, (half - start) / along
            enter = np.minimum(a, b).max(axis=1)
            leave = np.maximum(a, b).min(axis=1)
            hit = (enter <= leave) & (enter > 0)
            nearest = np.where(hit & (enter < nearest), enter, nearest)
    return nearest


def true_poses(lines):
    """Read Gazebo's pose messages as rows of time, x, y, z, qw, qx, qy, qz of base_link."""
    rows = []
    for line in lines:
        try:
            message = json.loads(line)
        except json.JSONDecodeError:
            continue        # cut off when the recording stopped
        poses = {p['name']: p for p in message['pose']}
        if f'{MODEL}_0' not in poses:
            continue
        stamp = message['header']['stamp']
        position, turn = (poses[f'{MODEL}_0'].get(k, {}) for k in ('position', 'orientation'))
        rows.append([float(stamp.get('sec', 0)) + stamp.get('nsec', 0) * 1e-9]
                    + [position.get(k, 0.0) for k in 'xyz']
                    + [turn.get(k, 0.0) for k in 'wxyz'])
    return np.array(rows)


def quaternion_matrix(w, x, y, z):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
    world = sys.argv[2] if len(sys.argv) > 2 else 'house'
    boxes = load_boxes(os.path.join(SHARE, 'worlds', f'{world}.sdf'))
    model = ET.parse(os.path.join(SHARE, 'models', MODEL, 'model.sdf')).getroot().find('model')
    mount = read_pose(model.find("frame[@name='lidar_mount']"))
    # PX4's x500 puts base_link 24 cm above the model's own origin.
    mount[2, 3] += 0.24

    rclpy.init()
    node = rclpy.create_node('check_lidar')
    scans = []
    node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
    with tempfile.TemporaryFile('w+') as file:
        recorder = subprocess.Popen(
            ['gz', 'topic', '-e', '--json-output', '-t', f'/world/{world}/dynamic_pose/info'],
            stdout=file, stderr=subprocess.DEVNULL)
        end = time.monotonic() + seconds + 1.0      # one second to connect
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        recorder.terminate()
        recorder.wait()
        file.seek(0)
        truth = true_poses(file)
    rclpy.try_shutdown()
    if not scans or len(truth) < 2:
        sys.exit(f'FAIL: got {len(scans)} scans and {len(truth)} true positions. Is it running?')

    errors, missing, blocked, beams, used = [], 0, 0, 0, 0
    for scan in scans:
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if not truth[0, 0] <= stamp <= truth[-1, 0]:
            continue
        used += 1
        pose = [np.interp(stamp, truth[:, 0], truth[:, k]) for k in range(1, 8)]
        turn = quaternion_matrix(*np.array(pose[3:]) / np.linalg.norm(pose[3:]))
        origin = turn @ mount[:3, 3] + pose[:3]
        angles = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
        flat = np.c_[np.cos(angles), np.sin(angles), np.zeros(len(angles))]
        expected = cast(origin, flat @ mount[:3, :3].T @ turn.T, boxes)
        measured = np.array(scan.ranges)
        wanted = expected < scan.range_max
        seen = np.isfinite(measured)
        beams += wanted.sum()
        missing += (wanted & ~seen).sum()
        blocked += (seen & (measured < 0.5) & (expected > 0.6)).sum()
        errors.append((measured - expected)[wanted & seen])
    if not used:
        sys.exit('FAIL: scan and Gazebo times do not overlap. Are they on the same clock?')

    errors = np.abs(np.concatenate(errors))
    first, last = (s.header.stamp.sec + s.header.stamp.nanosec * 1e-9
                   for s in (scans[0], scans[-1]))
    middle, high = np.percentile(errors, [50, 95])
    print(f'Scans        {used}, {(len(scans) - 1) / (last - first):.1f} per simulated second')
    print(f'Frame        {scans[-1].header.frame_id}')
    view = math.degrees(scans[-1].angle_increment * len(scans[-1].ranges))
    print(f'View         {view:.1f} deg')
    print(f'Error        typical {middle * 100:.1f} cm, 95% of beams within {high * 100:.1f} cm')
    print(f'Missing      {missing} of {beams} beams')
    print(f'Blocked      {blocked} beams hit something on the drone')
    good = high < 0.05 and missing < 0.01 * beams and blocked == 0
    print('PASS' if good else 'FAIL')
    sys.exit(0 if good else 1)


if __name__ == '__main__':
    main()
