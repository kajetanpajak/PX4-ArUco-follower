"""Detect an ArUco marker in a camera image and publish its pose.

The pose is published in the camera optical frame (x right, y down, z out of
the lens), stamped with the image's header. Converting it to the vehicle or
world frame is the consumer's job.
"""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


def rotation_matrix_to_quaternion(r: np.ndarray) -> tuple[float, float, float, float]:
    """Return (x, y, z, w) for a 3x3 rotation matrix."""
    trace = np.trace(r)
    if trace > 0:
        s = 2.0 * np.sqrt(trace + 1.0)
        return ((r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s,
                (r[1, 0] - r[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(r)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * np.sqrt(1.0 + r[i, i] - r[j, j] - r[k, k])
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (r[j, i] + r[i, j]) / s
    q[k] = (r[k, i] + r[i, k]) / s
    q[3] = (r[k, j] - r[j, k]) / s
    return tuple(q)


class ArucoDetector(Node):

    def __init__(self):
        super().__init__('aruco_detector')
        self.declare_parameter('dictionary', 'DICT_4X4_50')
        self.declare_parameter('marker_id', -1)          # -1: take the largest marker seen
        self.declare_parameter('marker_size', 0.5)       # edge length [m]
        self.declare_parameter('publish_debug_image', True)

        dictionary_name = self.get_parameter('dictionary').value
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
        self._marker_id = self.get_parameter('marker_id').value
        size = self.get_parameter('marker_size').value
        self._publish_debug = self.get_parameter('publish_debug_image').value

        # OpenCV changed the ArUco API in 4.7; Ubuntu 24.04 ships 4.6.
        if hasattr(cv2.aruco, 'ArucoDetector'):
            detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
            self._detect = detector.detectMarkers
        else:
            params = cv2.aruco.DetectorParameters_create()
            self._detect = lambda img: cv2.aruco.detectMarkers(img, dictionary, parameters=params)

        # Corner order expected by SOLVEPNP_IPPE_SQUARE, matching ArUco's
        # top-left, top-right, bottom-right, bottom-left.
        h = size / 2.0
        self._object_points = np.array(
            [[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]], dtype=np.float64)

        self._bridge = CvBridge()
        self._camera_matrix = None
        self._dist_coeffs = None

        self.create_subscription(CameraInfo, '/camera/camera_info', self._on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self._on_imdont add age,
                                 qos_profile_sensor_data)
        self._pose_pub = self.create_publisher(PoseStamped, '/aruco/pose', 10)
        self._debug_pub = self.create_publisher(Image, '/aruco/debug_image', 1)

        self.get_logger().info(
            f'Looking for {dictionary_name} id={self._marker_id} size={size} m')

    def _on_info(self, msg: CameraInfo):
        if self._camera_matrix is None:
            self.get_logger().info('Got camera intrinsics')
        self._camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self._dist_coeffs = np.array(msg.d, dtype=np.float64)

    def _on_image(self, msg: Image):
        if self._camera_matrix is None:
            self.get_logger().warn('No camera_info yet', throttle_duration_sec=5.0)
            return

        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self._detect(gray)

        target = self._select_marker(corners, ids)
        if target is not None:
            ok, rvec, tvec = cv2.solvePnP(self._object_points, target, self._camera_matrix,
                                          self._dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                self._publish_pose(msg.header, rvec, tvec)
                if self._publish_debug:
                    cv2.drawFrameAxes(frame, self._camera_matrix, self._dist_coeffs,
                                      rvec, tvec, self._object_points[1, 0])

        if self._publish_debug and self._debug_pub.get_subscription_count() > 0:
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            debug = self._bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            debug.header = msg.header
            self._debug_pub.publish(debug)

    def _select_marker(self, corners, ids):
        if ids is None:
            return None
        candidates = [c.reshape(4, 2) for c, i in zip(corners, ids.flatten())
                      if self._marker_id < 0 or i == self._marker_id]
        if not candidates:
            self.get_logger().info(f'Ignoring markers {ids.flatten().tolist()}',
                                   throttle_duration_sec=5.0)
            return None
        return max(candidates, key=lambda c: cv2.contourArea(c.astype(np.float32)))

    def _publish_pose(self, header, rvec, tvec):
        rot, _ = cv2.Rodrigues(rvec)
        qx, qy, qz, qw = rotation_matrix_to_quaternion(rot)
        pose = PoseStamped()
        pose.header = header
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = \
            (float(v) for v in tvec.flatten())
        pose.pose.orientation.x = float(qx)
        pose.pose.orientation.y = float(qy)
        pose.pose.orientation.z = float(qz)
        pose.pose.orientation.w = float(qw)
        self._pose_pub.publish(pose)


def main():
    rclpy.init()
    node = ArucoDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
