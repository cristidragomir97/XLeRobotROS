"""Hide free cells under the robot in the published map while it is there."""

from array import array
import json
import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def rotation(quaternion):
    """Return the planar rotation represented by a ROS quaternion."""
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def free_footprint_cells(grid, polygon):
    """Find free cells overlapping the convex footprint in grid coordinates."""
    height, width = grid.shape
    left, bottom = np.maximum(0, np.floor(polygon.min(axis=0)).astype(int))
    right, top = np.minimum((width, height), np.ceil(polygon.max(axis=0)).astype(int))
    if left >= right or bottom >= top:
        return np.empty(0, dtype=int)

    y, x = np.ogrid[bottom:top, left:right]
    covered = grid[bottom:top, left:right] == 0
    # Grid-axis overlap is handled by the bounds above. Test each polygon
    # edge normal too, expanding its projection by half a cell on each axis.
    for dx, dy in np.roll(polygon, -1, axis=0) - polygon:
        normal = np.array([-dy, dx])
        bounds = polygon @ normal
        centers = (x + .5) * normal[0] + (y + .5) * normal[1]
        half_cell = .5 * np.abs(normal).sum()
        covered &= (centers + half_cell > bounds.min()) & (centers - half_cell < bounds.max())
    return (width * y + x)[covered]


class FootprintMap(Node):
    def __init__(self):
        super().__init__('footprint_map')
        self.declare_parameter('footprint', '[]')
        self.footprint = np.asarray(json.loads(self.get_parameter('footprint').value))
        if self.footprint.ndim != 2 or self.footprint.shape[0] < 3 or self.footprint.shape[1] != 2:
            raise ValueError('footprint must contain at least three [x, y] points')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.raw = self.last_raw = None
        self.last_cells = np.empty(0, dtype=int)
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(OccupancyGrid, '/mapping/raw_grid', self.receive_map, qos)
        self.publisher = self.create_publisher(OccupancyGrid, '/map', qos)
        self.create_timer(.1, self.publish_map)

    def receive_map(self, raw):
        self.raw = raw

    def publish_map(self):
        raw = self.raw
        if raw is None or raw.info.resolution <= 0. or not raw.data:
            return
        try:
            base = self.buffer.lookup_transform(raw.header.frame_id, 'base_footprint', Time()).transform
        except TransformException:
            return

        origin = raw.info.origin
        offset = np.array([base.translation.x - origin.position.x,
                           base.translation.y - origin.position.y])
        polygon = (self.footprint @ rotation(base.rotation).T + offset) @ rotation(origin.orientation)
        polygon /= raw.info.resolution
        grid = np.frombuffer(raw.data, dtype=np.int8).reshape(raw.info.height, raw.info.width)
        cells = free_footprint_cells(grid, polygon)
        if raw is self.last_raw and np.array_equal(cells, self.last_cells):
            return
        data = array('b', raw.data)
        np.frombuffer(data, dtype=np.int8)[cells] = -1
        self.publisher.publish(OccupancyGrid(header=raw.header, info=raw.info, data=data))
        self.last_raw, self.last_cells = raw, cells


def main(args=None):
    rclpy.init(args=args)
    node = FootprintMap()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
