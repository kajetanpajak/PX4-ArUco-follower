#!/usr/bin/env python3
"""RViz view of the simulation: world, drone, target, camera footprint, trails.

Ground truth comes straight from Gazebo (/world/<world>/pose/info over
gz-transport), not from PX4's estimate, so what RViz shows is where things
really are. Published, all in frame 'map' (= the Gazebo world frame, ENU):

  TF        map -> drone -> camera_link (optical frame, as in the camera's
            images), map -> target
  /viz/world    MarkerArray, latched: the static models of the world SDF
  /viz/scene    MarkerArray: drone, target, camera footprint, line of sight,
                where the detector puts the marker
  /viz/drone_path, /viz/target_path    nav_msgs/Path trails
"""

import math
import threading
import xml.etree.ElementTree as ET

import rclpy
from aruco_opencv_msgs.msg import ArucoDetection
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

# --- Small quaternion helpers, (x, y, z, w) -------------------------------


def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def q_rot(q, v):
    x, y, z, _ = q_mul(q_mul(q, (v[0], v[1], v[2], 0.0)), (-q[0], -q[1], -q[2], q[3]))
    return (x, y, z)


def q_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def compose(a, b):
    """Pose a then b, poses as (position, quaternion)."""
    p = q_rot(a[1], b[0])
    return ((a[0][0] + p[0], a[0][1] + p[1], a[0][2] + p[2]), q_mul(a[1], b[1]))


# Gazebo camera link (x along the lens) -> optical frame (z along the lens,
# x right, y down in the image): the frame the camera images are stamped with.
Q_LINK_TO_OPTICAL = (-0.5, 0.5, -0.5, 0.5)

PX4_MODELS = '/home/ubuntu/px4/PX4-Autopilot/Tools/simulation/gz/models'


def color(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


# --- World SDF -> markers ---------------------------------------------------


def sdf_pose(element):
    pose = element.find('pose')
    if pose is None or not pose.text:
        return ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    v = [float(x) for x in pose.text.split()] + [0.0] * 6
    return (tuple(v[:3]), q_rpy(*v[3:6]))


def world_markers(sdf_path, skip_models):
    """Box/cylinder/sphere/ellipsoid/plane visuals of the world's models.

    Includes (model:// URIs) are not resolved: they are drawn by nothing.
    """
    markers = []
    root = ET.parse(sdf_path).getroot()
    for model in root.iter('model'):
        if model.get('name') in skip_models:
            continue
        model_pose = sdf_pose(model)
        for link in model.findall('link'):
            link_pose = compose(model_pose, sdf_pose(link))
            for visual in link.findall('visual'):
                geometry = visual.find('geometry')
                if geometry is None or len(geometry) == 0:
                    continue
                shape = geometry[0]
                m = Marker()
                pos, q = compose(link_pose, sdf_pose(visual))
                if shape.tag == 'box':
                    m.type = Marker.CUBE
                    sx, sy, sz = (float(v) for v in shape.findtext('size').split())
                elif shape.tag == 'cylinder':
                    m.type = Marker.CYLINDER
                    r = float(shape.findtext('radius'))
                    sx, sy, sz = 2 * r, 2 * r, float(shape.findtext('length'))
                elif shape.tag == 'sphere':
                    m.type = Marker.SPHERE
                    sx = sy = sz = 2 * float(shape.findtext('radius'))
                elif shape.tag == 'ellipsoid':
                    m.type = Marker.SPHERE
                    sx, sy, sz = (2 * float(v) for v in shape.findtext('radii').split())
                elif shape.tag == 'plane':
                    m.type = Marker.CUBE
                    sx, sy = (float(v) for v in shape.findtext('size').split())
                    sz = 0.001
                else:
                    continue  # meshes etc.
                m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
                m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
                (m.pose.orientation.x, m.pose.orientation.y,
                 m.pose.orientation.z, m.pose.orientation.w) = q
                diffuse = visual.findtext('material/diffuse')
                rgba = [float(v) for v in diffuse.split()] if diffuse else [0.7, 0.7, 0.7, 1]
                m.color = color(*rgba[:3])
                markers.append(m)
    return markers


# --- Node -------------------------------------------------------------------


class SimViz(Node):
    def __init__(self):
        super().__init__('sim_viz')
        self.declare_parameter('world', 'town')
        self.declare_parameter('world_sdf', '')
        self.declare_parameter('drone', 'x500_mono_cam_down_0')
        self.declare_parameter('target', 'moving_target')
        self.declare_parameter('marker_id', 0)
        self.declare_parameter('trail_seconds', 60.0)
        self.declare_parameter('camera_hfov', 1.74)        # mono_cam model
        self.declare_parameter('camera_aspect', 960 / 1280)

        self.world = self.get_parameter('world').value
        self.drone = self.get_parameter('drone').value
        self.target = self.get_parameter('target').value
        # Live (ros2 param set): marker_id, trail_seconds, camera_hfov,
        # camera_aspect. The rest is read once at start.
        self.load_parameters()
        self.add_on_set_parameters_callback(self.on_set_parameters)
        self.add_post_set_parameters_callback(lambda params: self.load_parameters())

        self.tf = TransformBroadcaster(self)
        self.scene_pub = self.create_publisher(MarkerArray, '/viz/scene', 10)
        self.drone_path_pub = self.create_publisher(Path, '/viz/drone_path', 10)
        self.target_path_pub = self.create_publisher(Path, '/viz/target_path', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.world_pub = self.create_publisher(MarkerArray, '/viz/world', latched)

        # Image frame: optical frame under the Gazebo camera link.
        self.static_tf = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.frame_id = 'drone/camera_mount'
        t.child_frame_id = 'camera_link'
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = Q_LINK_TO_OPTICAL
        self.static_tf.sendTransform(t)

        self.publish_world()

        self.lock = threading.Lock()
        self.poses = None          # latest (stamp, drone, camera link, target)
        self.drone_path = Path()
        self.target_path = Path()
        self.detection = None      # (time, pose in map) of the last detection
        self.last_pose = {}

        self.create_subscription(ArucoDetection, '/aruco_detections', self.on_detection, 10)

        self.gz = GzNode()
        topic = f'/world/{self.world}/pose/info'
        if not self.gz.subscribe(Pose_V, topic, self.on_gz_poses):
            raise RuntimeError(f'Could not subscribe to {topic}')
        self.create_timer(1.0 / 30.0, self.publish)

    def load_parameters(self):
        self.marker_id = self.get_parameter('marker_id').value
        self.trail_seconds = self.get_parameter('trail_seconds').value
        self.tan_h = math.tan(self.get_parameter('camera_hfov').value / 2)
        self.tan_v = self.tan_h * self.get_parameter('camera_aspect').value

    @staticmethod
    def on_set_parameters(params):
        for p in params:
            if p.name in ('world', 'world_sdf', 'drone', 'target'):
                return SetParametersResult(
                    successful=False, reason=f'{p.name} cannot be changed at runtime')
            if p.name in ('trail_seconds', 'camera_aspect') and p.value <= 0:
                return SetParametersResult(successful=False, reason=f'{p.name} must be > 0')
            if p.name == 'camera_hfov' and not 0 < p.value < math.pi:
                return SetParametersResult(
                    successful=False, reason='camera_hfov must be in (0, pi)')
        return SetParametersResult(successful=True)

    # -- inputs --

    def on_gz_poses(self, msg):
        """gz-transport thread. Keep the poses we need, relative to the world."""
        drone = link = target = None
        for p in msg.pose:
            pose = ((p.position.x, p.position.y, p.position.z),
                    (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))
            # Model poses are world-relative, link poses model-relative. The
            # message lists all models, then all links, and links carry no
            # parent: match the camera link by name (only the drone has one).
            if p.name == self.drone:
                drone = pose
            elif p.name == self.target:
                target = pose
            elif p.name == 'camera_link':
                link = pose
        stamp = Time(sec=msg.header.stamp.sec, nanosec=msg.header.stamp.nsec)
        with self.lock:
            prev = self.poses or (None, None, None, None)
            self.poses = (stamp, drone or prev[1], link or prev[2], target or prev[3])

    def on_detection(self, msg):
        with self.lock:
            poses = self.poses
        if poses is None or poses[1] is None or poses[2] is None:
            return
        for marker in msg.markers:
            if marker.marker_id != self.marker_id:
                continue
            camera = compose(compose(poses[1], poses[2]), ((0.0, 0.0, 0.0), Q_LINK_TO_OPTICAL))
            p, o = marker.pose.position, marker.pose.orientation
            seen = compose(camera, ((p.x, p.y, p.z), (o.x, o.y, o.z, o.w)))
            self.detection = (self.get_clock().now(), seen)

    # -- outputs --

    def publish_world(self):
        sdf = self.get_parameter('world_sdf').value
        if not sdf:
            return
        try:
            markers = world_markers(sdf, skip_models={self.drone, self.target})
        except (OSError, ET.ParseError) as error:
            self.get_logger().warning(f'Could not read the world {sdf}: {error}')
            return
        for i, m in enumerate(markers):
            m.header.frame_id = 'map'
            m.ns, m.id = 'world', i
        self.world_pub.publish(MarkerArray(markers=markers))
        self.get_logger().info(f'World: {len(markers)} shapes from {sdf}')

    def transform(self, stamp, parent, child, pose):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        (t.transform.translation.x, t.transform.translation.y,
         t.transform.translation.z) = pose[0]
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = pose[1]
        return t

    def append_trail(self, path, stamp, pose, key):
        last = self.last_pose.get(key)
        if last is not None and math.dist(last, pose[0]) < 0.2:
            return
        self.last_pose[key] = pose[0]
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = stamp, 'map'
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = pose[0]
        path.poses.append(ps)
        oldest = stamp.sec + stamp.nanosec * 1e-9 - self.trail_seconds
        while path.poses and (path.poses[0].header.stamp.sec
                              + path.poses[0].header.stamp.nanosec * 1e-9) < oldest:
            path.poses.pop(0)
        path.header.stamp, path.header.frame_id = stamp, 'map'

    def publish(self):
        with self.lock:
            poses = self.poses
        if poses is None:
            self.get_logger().info('Waiting for Gazebo poses...', throttle_duration_sec=5.0)
            return
        stamp, drone, link, target = poses
        transforms, markers = [], []

        seen_recently = (self.detection is not None and
                         (self.get_clock().now() - self.detection[0]).nanoseconds < 0.5e9)

        if drone is not None:
            transforms.append(self.transform(stamp, 'map', 'drone', drone))
            markers += self.drone_markers(stamp)
            self.append_trail(self.drone_path, stamp, drone, 'drone')
            self.drone_path_pub.publish(self.drone_path)
            if link is not None:
                transforms.append(self.transform(stamp, 'drone', 'drone/camera_mount', link))
                camera = compose(compose(drone, link), ((0.0, 0.0, 0.0), Q_LINK_TO_OPTICAL))
                markers.append(self.footprint_marker(stamp, camera, seen_recently))

        if target is not None:
            transforms.append(self.transform(stamp, 'map', 'target', target))
            markers += self.target_markers(stamp)
            self.append_trail(self.target_path, stamp, target, 'target')
            self.target_path_pub.publish(self.target_path)

        if drone is not None and target is not None:
            markers += self.sight_markers(stamp, drone, target, seen_recently)

        markers.append(self.detection_marker(stamp, seen_recently))

        self.tf.sendTransform(transforms)
        self.scene_pub.publish(MarkerArray(markers=markers))

    # -- scene markers --

    def marker(self, stamp, ns, mid, mtype, frame='map'):
        m = Marker()
        m.header.stamp, m.header.frame_id = stamp, frame
        m.ns, m.id, m.type = ns, mid, mtype
        m.pose.orientation.w = 1.0
        return m

    def drone_markers(self, stamp):
        m = self.marker(stamp, 'drone', 0, Marker.MESH_RESOURCE, 'drone')
        m.mesh_resource = f'file://{PX4_MODELS}/x500_base/meshes/NXP-HGD-CF.dae'
        m.mesh_use_embedded_materials = True
        m.pose.position.z = 0.24 + 0.025         # base_link + visual offset
        m.pose.orientation.z, m.pose.orientation.w = 1.0, 0.0   # yaw pi
        m.scale.x = m.scale.y = m.scale.z = 1.0
        # A bigger, bright disc so the drone is visible when zoomed out.
        halo = self.marker(stamp, 'drone', 1, Marker.CYLINDER, 'drone')
        halo.pose.position.z = 0.25
        halo.scale.x, halo.scale.y, halo.scale.z = 1.4, 1.4, 0.02
        halo.color = color(0.1, 0.5, 1.0, 0.5)
        label = self.marker(stamp, 'drone', 2, Marker.TEXT_VIEW_FACING, 'drone')
        label.pose.position.z = 1.2
        label.scale.z = 0.8
        label.text = 'drone'
        label.color = color(0.3, 0.7, 1.0)
        return [m, halo, label]

    def target_markers(self, stamp):
        body = self.marker(stamp, 'target', 0, Marker.CUBE, 'target')
        body.pose.position.z = 0.15   # models/moving_target/model.sdf
        body.scale.x, body.scale.y, body.scale.z = 1.5, 1.5, 0.3
        body.color = color(1.0, 0.25, 0.2)
        arrow = self.marker(stamp, 'target', 1, Marker.ARROW, 'target')
        arrow.pose.position.z = 0.35
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 1.6, 0.15, 0.15
        arrow.color = color(1.0, 0.8, 0.2)
        label = self.marker(stamp, 'target', 2, Marker.TEXT_VIEW_FACING, 'target')
        label.pose.position.z = 1.2
        label.scale.z = 0.8
        label.text = 'target'
        label.color = color(1.0, 0.4, 0.3)
        return [body, arrow, label]

    def footprint_marker(self, stamp, camera, seen):
        """Where the camera's view meets the ground: frustum edges and outline."""
        m = self.marker(stamp, 'camera', 0, Marker.LINE_LIST)
        m.scale.x = 0.06
        m.color = color(0.2, 1.0, 0.3, 0.9) if seen else color(1.0, 1.0, 1.0, 0.6)
        origin = camera[0]
        corners = []
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            d = q_rot(camera[1], (sx * self.tan_h, sy * self.tan_v, 1.0))
            t = -origin[2] / d[2] if d[2] < -1e-3 else 60.0
            t = min(t, 60.0)
            corners.append(Point(x=origin[0] + t * d[0], y=origin[1] + t * d[1],
                                 z=max(origin[2] + t * d[2], 0.05)))
        o = Point(x=origin[0], y=origin[1], z=origin[2])
        for i, c in enumerate(corners):
            m.points += [o, c, c, corners[(i + 1) % 4]]
        return m

    def sight_markers(self, stamp, drone, target, seen):
        line = self.marker(stamp, 'sight', 0, Marker.LINE_STRIP)
        line.scale.x = 0.05
        line.color = color(0.2, 1.0, 0.3, 0.9) if seen else color(1.0, 0.3, 0.3, 0.5)
        line.points = [Point(x=drone[0][0], y=drone[0][1], z=drone[0][2]),
                       Point(x=target[0][0], y=target[0][1], z=target[0][2] + 0.3)]
        text = self.marker(stamp, 'sight', 1, Marker.TEXT_VIEW_FACING)
        horizontal = math.dist(drone[0][:2], target[0][:2])
        text.pose.position.x = (drone[0][0] + target[0][0]) / 2
        text.pose.position.y = (drone[0][1] + target[0][1]) / 2
        text.pose.position.z = (drone[0][2] + target[0][2]) / 2 + 0.5
        text.scale.z = 0.6
        text.color = line.color
        text.color.a = 1.0
        text.text = f'{horizontal:.1f} m' + ('' if seen else '  (not seen)')
        return [line, text]

    def detection_marker(self, stamp, seen):
        """Where the detector puts the marker, using the true camera pose."""
        m = self.marker(stamp, 'detection', 0, Marker.CUBE)
        if not seen:
            m.action = Marker.DELETE
            return m
        pos, q = self.detection[1]
        m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
        m.scale.x, m.scale.y, m.scale.z = 0.5, 0.5, 0.05
        m.color = color(1.0, 0.9, 0.1, 0.8)
        return m


def main(args=None):
    rclpy.init(args=args)
    node = SimViz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
