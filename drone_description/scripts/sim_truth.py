"""Shared by the check scripts: the simulated world, and the drone's exact place in it."""
import json
import math
import os
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy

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


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Truth:
    """Records the drone's exact position from Gazebo, and predicts what a sensor should see."""

    def __init__(self, world, sensor):
        self.world = world
        self.boxes = load_boxes(os.path.join(SHARE, 'worlds', f'{world}.sdf'))
        model = ET.parse(os.path.join(SHARE, 'models', MODEL, 'model.sdf')).getroot().find('model')
        self.mount = read_pose(model.find(f"frame[@name='{sensor}_mount']"))
        # PX4's x500 puts base_link 24 cm above the model's own origin.
        self.mount[2, 3] += 0.24
        self.poses = None

    def record(self, node, duration):
        """Run the node for a while, so its subscriptions fill up, and record the truth."""
        topic = f'/world/{self.world}/dynamic_pose/info'
        with tempfile.TemporaryFile('w+') as file:
            recorder = subprocess.Popen(['gz', 'topic', '-e', '--json-output', '-t', topic],
                                        stdout=file, stderr=subprocess.DEVNULL)
            end = time.monotonic() + duration + 1.0     # one second to connect
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            recorder.terminate()
            recorder.wait()
            file.seek(0)
            self.poses = true_poses(file)

    def covers(self, time_):
        return len(self.poses) > 1 and self.poses[0, 0] <= time_ <= self.poses[-1, 0]

    def distances(self, time_, directions):
        """Predict the distance along each direction, given in the sensor's own axes."""
        pose = [np.interp(time_, self.poses[:, 0], self.poses[:, k]) for k in range(1, 8)]
        turn = quaternion_matrix(*np.array(pose[3:]) / np.linalg.norm(pose[3:]))
        origin = turn @ self.mount[:3, 3] + pose[:3]
        return cast(origin, directions @ self.mount[:3, :3].T @ turn.T, self.boxes)
