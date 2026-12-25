#!/usr/bin/env python3
"""
Compare the depth camera with the true distances in the simulated world. Simulation only.

ros2 run drone_description check_camera.py [seconds] [world]

It checks the depth image and the 3D points separately, in the frame each one claims
to be in. PX4's position estimate is not used, so its drift does not count.
"""
import sys

import numpy as np
import rclpy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sim_truth import seconds, Truth

STEP = 8            # check every 8th pixel, to stay quick
# Turns image axes (x right, y down, z forward) into camera_link axes.
OPTICAL_TO_LINK = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
FRAMES = {'camera_link': np.eye(3), 'camera_optical_link': OPTICAL_TO_LINK}


def depth_error(message, info, truth):
    """Return measured minus true depth for a grid of pixels, using the camera's own numbers."""
    depth = np.frombuffer(message.data, '<f4').reshape(message.height, message.width)
    v, u = np.mgrid[STEP // 2:message.height:STEP, STEP // 2:message.width:STEP]
    fx, cx, fy, cy = info.k[0], info.k[2], info.k[4], info.k[5]
    rays = np.stack([(u + 0.5 - cx) / fx, (v + 0.5 - cy) / fy, np.ones(u.shape)], axis=-1)
    rays = rays.reshape(-1, 3) @ FRAMES[message.header.frame_id].T
    # The rays are 1 long in the forward direction, so this distance is the depth.
    true = truth.distances(seconds(message.header.stamp), rays)
    return depth[v, u].ravel(), true


def point_error(message, truth):
    """Return the measured and true distance of a grid of points."""
    points = np.frombuffer(message.data, np.uint8).reshape(message.height, message.width, -1)
    points = points[::STEP // 2, ::STEP // 2, :12].copy().view('<f4').reshape(-1, 3)
    points = points[np.isfinite(points).all(axis=1)] @ FRAMES[message.header.frame_id].T
    length = np.linalg.norm(points, axis=1)
    return length, truth.distances(seconds(message.header.stamp), points / length[:, None])


def report(name, messages, results, limit):
    """Print one line for a topic, and return whether it is good."""
    if len(messages) < 2 or not results:
        print(f'{name:<13}FAIL: got {len(messages)} messages. Is it running?')
        return False
    measured, true = (np.concatenate(r) for r in zip(*results))
    inside = (true > 0.2) & (true < limit)
    seen = np.isfinite(measured)
    both = inside & seen
    typical, high = np.percentile(np.abs(measured[both] - true[both]), [50, 95]) * 100
    missing = (inside & ~seen).sum()
    blocked = (seen & (measured < 0.5) & (true > 0.6)).sum()
    good = high < 5 and missing < 0.01 * inside.sum() and blocked == 0
    rate = (len(messages) - 1) / (seconds(messages[-1].header.stamp)
                                  - seconds(messages[0].header.stamp))
    print(f'{name:<13}{"PASS" if good else "FAIL"}: typical error {typical:.1f} cm, '
          f'95% within {high:.1f} cm, {missing} of {inside.sum()} missing, {blocked} blocked, '
          f'{rate:.1f} Hz, {messages[-1].header.frame_id}')
    return good


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
    truth = Truth(sys.argv[2] if len(sys.argv) > 2 else 'house', 'camera')
    rclpy.init()
    node = rclpy.create_node('check_camera')
    topics = {'image': Image, 'depth_image': Image, 'points': PointCloud2,
              'camera_info': CameraInfo}
    got = {name: [] for name in topics}
    for name, kind in topics.items():
        # Reliable, with a queue of 10: images are big, and best effort loses some of them.
        node.create_subscription(kind, f'/camera/{name}', got[name].append, 10)
    truth.record(node, duration)
    rclpy.try_shutdown()
    if not got['camera_info'] or not got['image']:
        sys.exit('FAIL: no colour image or camera_info. Is everything running?')

    def known(name):
        return [m for m in got[name] if truth.covers(seconds(m.header.stamp))]

    info, image = got['camera_info'][-1], got['image'][-1]
    pixels = np.frombuffer(image.data, np.uint8)
    good = [
        report('Depth image', got['depth_image'],
               [depth_error(m, info, truth) for m in known('depth_image')], 19.0),
        report('Points', got['points'], [point_error(m, truth) for m in known('points')], 19.0),
        pixels.std() > 1,
    ]
    print(f'Colour image {"PASS" if good[2] else "FAIL: blank"}: '
          f'{image.width}x{image.height} {image.encoding}, {image.header.frame_id}')
    print('PASS' if all(good) else 'FAIL')
    sys.exit(0 if all(good) else 1)


if __name__ == '__main__':
    main()
