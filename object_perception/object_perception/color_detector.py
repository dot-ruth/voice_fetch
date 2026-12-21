import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_point

# OpenCV HSV: H 0-179, S and V 0-255. First-guess ranges, to be tuned.
COLOR_RANGES = {
    "red":    [((0, 120, 70), (6, 255, 255)), ((174, 120, 70), (179, 255, 255))],
    "yellow": [((25, 120, 70), (35, 255, 255))],
    "green":  [((45, 120, 40), (80, 255, 255))],
    "blue":   [((100, 120, 40), (130, 255, 255))],
}
OBJECT_COLOR = {"cup": "red", "bottle": "green", "book": "blue", "box": "yellow"}


class ColorDetector(Node):
    def __init__(self):
        super().__init__("color_detector")
        self.declare_parameter("target", "bottle")
        self.declare_parameter("min_pixels", 30)
        self.bridge = CvBridge()
        self.depth = None
        self.k = None

        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, 10)
        self.create_subscription(Image, "/camera/depth_image", self.on_depth, 10)
        self.create_subscription(Image, "/camera/image", self.on_image, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(PointStamped, "/perception/object_position", 10)
        self.get_logger().info("color_detector ready")

    def on_info(self, msg):
        self.k = msg.k

    def on_depth(self, msg):
        self.depth = self.bridge.imgmsg_to_cv2(msg, "32FC1")

    def on_image(self, msg):
        if self.depth is None or self.k is None:
            return
        target = self.get_parameter("target").value
        color = OBJECT_COLOR.get(target)
        if color is None:
            self.get_logger().error(f"Unknown target '{target}'", throttle_duration_sec=5.0)
            return

        rgb = self.bridge.imgmsg_to_cv2(msg, "rgb8")
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lo, hi in COLOR_RANGES[color]:
            mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))

        count = int(cv2.countNonZero(mask))
        if count < self.get_parameter("min_pixels").value:
            self.get_logger().info(f"{target}: not found ({count} px)", throttle_duration_sec=2.0)
            return

        ys, xs = np.nonzero(mask)
        u, v = float(xs.mean()), float(ys.mean())
        if self.depth.shape != mask.shape:
            self.get_logger().error("depth and image sizes differ", throttle_duration_sec=5.0)
            return
        d = self.depth[mask > 0]
        d = d[np.isfinite(d) & (d > 0)]
        if d.size == 0:
            self.get_logger().info(f"{target}: seen but no valid depth", throttle_duration_sec=2.0)
            return
        z = float(np.median(d))
        fx, cx, fy, cy = self.k[0], self.k[2], self.k[4], self.k[5]
        x = (u - cx) * z / fx
        y = (v - cy) * z / fy
        pt = PointStamped()
        pt.header.frame_id = "camera_optical_frame"
        pt.header.stamp = msg.header.stamp  # time the image was captured
        pt.point.x, pt.point.y, pt.point.z = float(x), float(y), z
        try:
            tf = self.tf_buffer.lookup_transform("map", "camera_optical_frame", Time())
            out = do_transform_point(pt, tf)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f"TF to map failed: {e}", throttle_duration_sec=2.0)
            return
        out.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(out)
        self.get_logger().info(
            f"{target}: depth={z:.2f}m camera=({x:.2f}, {y:.2f}, {z:.2f}) "
            f"-> map=({out.point.x:.2f}, {out.point.y:.2f}, {out.point.z:.2f})",
            throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
