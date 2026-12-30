"""
Build a 3D map from the depth camera. The maths is in voxels.py.

In:   camera/depth_image (sensor_msgs/Image) and camera/camera_info (sensor_msgs/CameraInfo)
      flying (std_msgs/Bool). It only maps in flight, as the height is reset during takeoff
      the map -> camera_optical_link transform, for where each image was taken
Out:  voxel_grid (drone_msgs/VoxelGrid), every solid and free voxel, for planning
      voxels (sensor_msgs/PointCloud2), the middle of every solid voxel, for RViz. Those far
      above or below the drone are left out, or else the ceiling would hide everything
"""
from array import array
from collections import deque

from drone_msgs.msg import VoxelGrid as VoxelGridMsg
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from drone_voxels.voxels import VoxelGrid


def rotation(q):
    """Turn a quaternion into a 3 x 3 matrix."""
    w, x, y, z = q.w, q.x, q.y, q.z
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class VoxelMapper(Node):

    def __init__(self):
        super().__init__('voxel_mapper')
        self.step = self.declare_parameter('pixel_step', 2).value
        self.grid = VoxelGrid(
            self.declare_parameter('voxel_size', 0.05).value,
            self.declare_parameter('nearest', 0.25).value,
            self.declare_parameter('farthest', 4.0).value)
        self.show_above = self.declare_parameter('show_above', 0.9).value
        self.show_below = self.declare_parameter('show_below', 2.3).value
        self.lens = None
        self.flying = False
        self.images = deque(maxlen=10)      # waiting for their transform
        self.changed = False

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(PointCloud2, 'voxels', kept)
        self.grid_pub = self.create_publisher(VoxelGridMsg, 'voxel_grid', kept)
        # Reliable, not best effort: images are big, and best effort loses some of them.
        self.create_subscription(Image, 'camera/depth_image', self.on_image, 10)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info, 10)
        self.create_subscription(Bool, 'flying', self.on_flying, kept)
        self.create_timer(1.0 / self.declare_parameter('rate', 5.0).value, self.add_image)
        self.create_timer(self.declare_parameter('publish_every', 1.0).value, self.publish)

    def on_flying(self, msg):
        self.flying = msg.data
        self.images.clear()

    def on_info(self, msg):
        self.lens = msg.k[0], msg.k[4], msg.k[2], msg.k[5]

    def on_image(self, msg):
        if self.flying:
            self.images.append(msg)

    def add_image(self):
        """Use the newest image whose place on the map is known, and drop the older ones."""
        for i in reversed(range(len(self.images))):
            msg = self.images[i]
            try:
                found = self.tf.lookup_transform(
                    'map', msg.header.frame_id, Time.from_msg(msg.header.stamp)).transform
            except TransformException:
                continue
            for _ in range(i + 1):
                self.images.popleft()
            if self.lens is None:
                return
            if msg.encoding != '32FC1':
                self.get_logger().error(
                    f'Depth must be 32FC1, in metres, not {msg.encoding}.', once=True)
                return
            depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)
            # Fewer pixels, taken from the middle of each little square.
            depth = depth[self.step // 2::self.step, self.step // 2:msg.width:self.step]
            t = found.translation
            self.grid.update(depth, self.small_lens(), rotation(found.rotation), (t.x, t.y, t.z))
            self.changed = True
            return

    def small_lens(self):
        """Return the lens numbers for the image with fewer pixels."""
        fx, fy, cx, cy = self.lens
        # Pixel i of the small image was pixel i * step + step // 2, and middles must match.
        shift = self.step // 2 + 0.5
        return (fx / self.step, fy / self.step,
                (cx - shift) / self.step + 0.5, (cy - shift) / self.step + 0.5)

    def publish(self):
        if not self.changed:
            return
        self.changed = False
        self.publish_grid()
        points = self.grid.solid()
        height = self.height()
        if height is not None:
            points = points[(points[:, 2] < height + self.show_above)
                            & (points[:, 2] > height - self.show_below)]
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        msg.height, msg.width = 1, len(points)
        msg.point_step, msg.row_step = 12, 12 * len(points)
        msg.is_dense = True
        msg.data = points.tobytes()
        self.pub.publish(msg)

    def height(self):
        """Return the height of the drone on the map, or None if that is not known."""
        try:
            return self.tf.lookup_transform('map', 'base_link', Time()).transform.translation.z
        except TransformException:
            return None

    def publish_grid(self):
        grid = self.grid
        msg = VoxelGridMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        corner = grid.first * grid.size
        msg.corner.x, msg.corner.y, msg.corner.z = (float(v) for v in corner)
        msg.size = grid.size
        msg.shape = [int(n) for n in grid.score.shape]
        # An array is copied in one go. A list would be checked number by number.
        msg.solid = array('B', np.packbits(grid.score > 0).tobytes())
        msg.free = array('B', np.packbits(grid.score < 0).tobytes())
        self.grid_pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(VoxelMapper())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
