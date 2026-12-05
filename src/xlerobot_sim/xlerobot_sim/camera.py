"""Render simulated RGB-D sensors and publish ROS images inside Docker."""
import math
from pathlib import Path

import cv2
import rclpy
from builtin_interfaces.msg import Time
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan

from .renderer import Renderer
from .mapping_scan import SCAN_ANGLES, SCAN_FRAME, SCAN_RANGE, SCAN_TOPIC
from .camera_streams import encode_rgb_jpeg


def stamp(seconds):
    ns = round(seconds * 1e9)
    return Time(sec=ns // 1000000000, nanosec=ns % 1000000000)


class CameraPublisher(Node):
    def __init__(self):
        super().__init__('xlerobot_camera')
        self.declare_parameter('runtime', '/workspace/xlerobot/.runtime')
        self.declare_parameter('io_runtime', '/workspace/xlerobot/.runtime')
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('depth_width', 320)
        self.declare_parameter('depth_height', 240)
        self.declare_parameter('rate', 15.0)
        self.declare_parameter('jpeg_quality', 75)
        self.declare_parameter('mapping_scan', False)
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)
        if not 1 <= self.jpeg_quality <= 100:
            raise ValueError('jpeg_quality must be between 1 and 100')
        self.runtime = Path(self.get_parameter('runtime').value)
        self.io_runtime = Path(self.get_parameter('io_runtime').value)
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.depth_width = int(self.get_parameter('depth_width').value)
        self.depth_height = int(self.get_parameter('depth_height').value)
        self.rgb_pub = self.create_publisher(Image, '/camera/color/image_raw', 1)
        self.mapping_rgb_pub = self.create_publisher(Image, '/camera/mapping/image_raw', 1)
        self.rgb_compressed_pub = self.create_publisher(
            CompressedImage, '/camera/color/image_raw/compressed', 1)
        self.depth_pub = self.create_publisher(Image, '/camera/aligned_depth_to_color/image_raw', 1)
        self.filtered_pub = self.create_publisher(Image, '/camera/depth_filtered/image_raw', 1)
        self.scan_pub = None
        mapping_scan = self.get_parameter('mapping_scan').value
        if mapping_scan:
            self.scan_pub = self.create_publisher(LaserScan, SCAN_TOPIC, 1)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/color/camera_info', 1)
        self.mapping_info_pub = self.create_publisher(CameraInfo, '/camera/mapping/camera_info', 1)
        rate = float(self.get_parameter('rate').value)
        self.sensor = Renderer(self.runtime, rate=rate, width=self.width, height=self.height,
                               depth_width=self.depth_width, depth_height=self.depth_height,
                               io_runtime=self.io_runtime, mapping_scan=mapping_scan)
        self.get_logger().info('RGB-D rendering and ROS publication run in the container.')
        self.create_timer(1. / rate, self.publish_frames)

    def publish_frames(self):
        if not self.sensor.step():
            return
        timestamp, rgb, depth, filtered = self.sensor.frame
        header = stamp(timestamp)
        frames = [(self.rgb_pub, rgb, 'rgb8', 3),
                  (self.depth_pub, depth, '32FC1', 4),
                  (self.filtered_pub, filtered, '32FC1', 4)]
        if self.mapping_rgb_pub.get_subscription_count():
            mapping_rgb = cv2.resize(rgb, (self.depth_width, self.depth_height),
                                     interpolation=cv2.INTER_AREA)
            frames.append((self.mapping_rgb_pub, mapping_rgb, 'rgb8', 3))
        for pub, pixels, encoding, bpp in frames:
            if not pub.get_subscription_count():
                continue
            image = Image()
            image.header.stamp, image.header.frame_id = header, 'head_camera_rgb_optical_frame'
            image.height, image.width = pixels.shape[:2]
            image.encoding, image.is_bigendian, image.step = encoding, 0, image.width * bpp
            image.data = pixels.tobytes()
            pub.publish(image)
        if self.rgb_compressed_pub.get_subscription_count():
            preview = CompressedImage()
            preview.header.stamp = header
            preview.header.frame_id = 'head_camera_rgb_optical_frame'
            preview.format = 'rgb8; jpeg compressed bgr8'
            preview.data = encode_rgb_jpeg(rgb, self.jpeg_quality)
            self.rgb_compressed_pub.publish(preview)
        self.info_pub.publish(self.camera_info(header, self.width, self.height))
        self.mapping_info_pub.publish(self.camera_info(header, self.depth_width, self.depth_height))
        if self.scan_pub is not None and self.scan_pub.get_subscription_count():
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = header, SCAN_FRAME
            scan.angle_min, scan.angle_max = SCAN_ANGLES[0], SCAN_ANGLES[-1]
            scan.angle_increment = SCAN_ANGLES[1] - SCAN_ANGLES[0]
            scan.range_min, scan.range_max = .01, SCAN_RANGE
            scan.ranges = self.sensor.scan.ranges().tolist()
            self.scan_pub.publish(scan)

    @staticmethod
    def camera_info(header, width, height):
        info = CameraInfo()
        info.header.stamp, info.header.frame_id = header, 'head_camera_rgb_optical_frame'
        info.height, info.width = height, width
        f = height / (2 * math.tan(math.radians(60) / 2))
        cx, cy = (width - 1) / 2, (height - 1) / 2
        info.distortion_model, info.d = 'plumb_bob', [0.] * 5
        info.k = [f, 0., cx, 0., f, cy, 0., 0., 1.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [f, 0., cx, 0., 0., f, cy, 0., 0., 0., 1., 0.]
        return info


def main(args=None):
    rclpy.init(args=args)
    node = CameraPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sensor.renderer.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
