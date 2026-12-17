#!/usr/bin/env python3
"""Drive the target model around its route in Gazebo.

Two kinds of route:
  - waypoints (per world, see config/worlds/<world>.yaml): a smooth closed
    curve through the points, the target turned along its direction of travel;
  - otherwise a rectangle given by start_x/start_y/length/width.

The target is a physical body (models/moving_target/model.sdf), driven by
velocity commands, so whatever stands on it (a landed drone) rides along. A
reference point moves along the route at `speed`; the command is the
reference's velocity plus a correction proportional to the target's distance
from it (closed loop: target/odometry in, target/cmd_vel out). Only at the
start, after a simulation reset or when the target is more than
snap_distance off (e.g. a new route) is it teleported onto the reference.

All parameters except world can be changed at runtime (ros2 param set).
"""

import bisect
import math
import signal
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose


class SmoothLoop:
    """Closed centripetal Catmull-Rom curve through 2D points, by arc length.

    Centripetal parameterisation: no cusps or loops at sharp corners.
    """

    def __init__(self, points, step=0.05):
        self.samples = []
        n = len(points)
        for i in range(n):
            p0, p1, p2, p3 = (points[(i + k) % n] for k in (-1, 0, 1, 2))
            count = max(2, int(math.dist(p1, p2) / step))
            self.samples += [self._point(p0, p1, p2, p3, k / count) for k in range(count)]
        self.distances = [0.0]
        for a, b in zip(self.samples, self.samples[1:] + self.samples[:1]):
            self.distances.append(self.distances[-1] + math.dist(a, b))
        self.length = self.distances[-1]

    @staticmethod
    def _point(p0, p1, p2, p3, u):
        def knot(t, a, b):
            return t + max(math.dist(a, b), 1e-6) ** 0.5

        t0 = 0.0
        t1 = knot(t0, p0, p1)
        t2 = knot(t1, p1, p2)
        t3 = knot(t2, p2, p3)
        t = t1 + (t2 - t1) * u

        def lerp(a, b, ta, tb):
            wa, wb = (tb - t) / (tb - ta), (t - ta) / (tb - ta)
            return (wa * a[0] + wb * b[0], wa * a[1] + wb * b[1])

        a1, a2, a3 = lerp(p0, p1, t0, t1), lerp(p1, p2, t1, t2), lerp(p2, p3, t2, t3)
        b1, b2 = lerp(a1, a2, t0, t2), lerp(a2, a3, t1, t3)
        return lerp(b1, b2, t1, t2)

    def pose(self, distance):
        """x, y, yaw at a distance along the loop."""
        d = distance % self.length
        i = bisect.bisect_right(self.distances, d) - 1
        n = len(self.samples)
        a, b = self.samples[i % n], self.samples[(i + 1) % n]
        seg = self.distances[i + 1] - self.distances[i]
        w = (d - self.distances[i]) / seg if seg > 0 else 0.0
        x, y = a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1])
        return x, y, math.atan2(b[1] - a[1], b[0] - a[0])


class MoveTarget(Node):
    def __init__(self):
        super().__init__('move_target')

        self.declare_parameter('world', 'aruco')
        self.declare_parameter('entity', 'moving_target')
        self.declare_parameter('length', 4.0)
        self.declare_parameter('width', 3.0)
        self.declare_parameter('speed', 0.2)
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('z', 0.0)
        self.declare_parameter('start_delay', 5.0)
        self.declare_parameter('max_acceleration', 1.0)  # [m/s^2] towards a new speed
        self.declare_parameter('position_gain', 2.0)    # [1/s] correction per m off
        self.declare_parameter('max_correction', 1.0)   # [m/s] cap on the correction
        self.declare_parameter('snap_distance', 3.0)    # [m] teleport when further off
        # Flat list x0, y0, x1, y1, ...: if set, used instead of the rectangle.
        self.declare_parameter('waypoints', Parameter.Type.DOUBLE_ARRAY)

        world = self.get_parameter('world').value
        assert world is not None, 'Parameter "world" is not set'
        self.world: str = world

        # waypoints via get_parameter_or: unset in worlds without a route
        # (get_parameter raises for an uninitialized parameter).
        error = self.check_parameters(self.get_parameters(
            ['length', 'width', 'speed', 'max_acceleration', 'position_gain',
             'max_correction', 'snap_distance']) + [self.get_parameter_or('waypoints')])
        if error:
            raise ValueError(error)
        self.load_parameters()
        self.add_on_set_parameters_callback(self.on_set_parameters)
        self.add_post_set_parameters_callback(self.on_parameters_set)

        self.client = self.create_client(
            SetEntityPose,
            f'/world/{self.world}/set_pose',
        )

        self.cmd_pub = self.create_publisher(Twist, 'target/cmd_vel', 10)
        self.create_subscription(Odometry, 'target/odometry', self.on_odometry, 10)
        self.odometry = None       # latest target/odometry message

        self.start_time = None
        self.previous_time = None
        self.distance = 0.0        # of the reference, along the route
        self.current_speed = 0.0   # of the reference: ramps to speed
        self.pending = None        # teleport request in flight
        self.snapped_at = None     # time of the last teleport [s]

        # Uses simulation time when use_sim_time:=true.
        self.timer = self.create_timer(1.0 / 60.0, self.update)

    @staticmethod
    def check_parameters(params):
        """Reason why these values are not usable, or None if they are."""
        for p in params:
            if p.name == 'world':
                return 'world cannot be changed at runtime'
            if p.name in ('length', 'width') and p.value <= 0:
                return f'{p.name} must be > 0'
            if p.name == 'speed' and p.value < 0:
                return 'speed must be >= 0'
            if p.name in ('max_acceleration', 'position_gain', 'max_correction',
                          'snap_distance') and p.value <= 0:
                return f'{p.name} must be > 0'
            if p.name == 'waypoints' and p.value is not None and len(p.value) and (
                    len(p.value) % 2 or len(p.value) < 6):
                return 'waypoints must be x, y pairs, at least 3 of them'
        return None

    def on_set_parameters(self, params):
        error = self.check_parameters(params)
        return SetParametersResult(successful=error is None, reason=error or '')

    def on_parameters_set(self, params):
        self.load_parameters()
        for p in params:
            self.get_logger().info(f'Parameter {p.name} = {p.value}')

    def load_parameters(self):
        self.entity: str = self.get_parameter('entity').value
        self.length: float = self.get_parameter('length').value
        self.width: float = self.get_parameter('width').value
        self.speed: float = self.get_parameter('speed').value
        self.x0: float = self.get_parameter('start_x').value
        self.y0: float = self.get_parameter('start_y').value
        self.z: float = self.get_parameter('z').value
        self.delay: float = self.get_parameter('start_delay').value
        self.max_acceleration: float = self.get_parameter('max_acceleration').value
        self.gain: float = self.get_parameter('position_gain').value
        self.max_correction: float = self.get_parameter('max_correction').value
        self.snap_distance: float = self.get_parameter('snap_distance').value

        waypoints = self.get_parameter_or('waypoints').value
        self.loop: SmoothLoop | None = None
        if waypoints is not None and len(waypoints):
            points = list(zip(waypoints[0::2], waypoints[1::2]))
            self.loop = SmoothLoop(points)
            self.get_logger().info(
                f'Route: {len(points)} waypoints, {self.loop.length:.0f} m, '
                f'{self.loop.length / self.speed if self.speed else math.inf:.0f} s per lap')

    def rectangle_position(self, distance):
        """Convert distance around the perimeter to an x/y position."""
        length, width = self.length, self.width
        d = distance % (2.0 * (length + width))

        if d < length:
            return self.x0 + d, self.y0
        d -= length

        if d < width:
            return self.x0 + length, self.y0 + d
        d -= width

        if d < length:
            return self.x0 + length - d, self.y0 + width
        d -= length

        return self.x0, self.y0 + width - d

    def reference(self, distance):
        """x, y, yaw of the reference point at a distance along the route."""
        if self.loop is not None:
            return self.loop.pose(distance)
        x, y = self.rectangle_position(distance)
        return x, y, 0.0

    def on_odometry(self, msg):
        self.odometry = msg

    def update(self):
        now = self.get_clock().now().nanoseconds / 1e9

        # Start on the first update and restart after a simulation reset.
        if self.start_time is None or (
            self.previous_time is not None and now < self.previous_time
        ):
            self.start_time = now
            self.previous_time = now
            self.distance = 0.0
            self.current_speed = 0.0
            self.snapped_at = None

        # Integrate the distance (instead of speed * elapsed time), so a speed
        # change at runtime does not make the target jump along the route.
        # Speed changes (start included) ramp at max_acceleration, like a
        # vehicle, so whatever rides on top does not slide.
        dt = now - self.previous_time
        self.previous_time = now
        goal = self.speed if now - self.start_time > self.delay else 0.0
        step = self.max_acceleration * dt
        self.current_speed += max(-step, min(step, goal - self.current_speed))
        self.distance += self.current_speed * dt

        if self.odometry is None:
            self.get_logger().info(
                'Waiting for target/odometry...', throttle_duration_sec=5.0)
            return
        # Odometry from before the last teleport still shows the old place.
        stamp = Time.from_msg(self.odometry.header.stamp).nanoseconds / 1e9
        if self.pending is not None or (
                self.snapped_at is not None and stamp <= self.snapped_at):
            return

        pose = self.odometry.pose.pose
        x, y, z = pose.position.x, pose.position.y, pose.position.z
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        ref_x, ref_y, ref_yaw = self.reference(self.distance)
        error_x, error_y, error_z = ref_x - x, ref_y - y, self.z - z
        if self.snapped_at is None or math.hypot(error_x, error_y) > self.snap_distance:
            self.snap(ref_x, ref_y, ref_yaw)
            return

        # Reference velocity and turn rate, from a small step along the route.
        if self.current_speed > 0:
            step = 0.05
            ahead_x, ahead_y, ahead_yaw = self.reference(self.distance + step)
            scale = self.current_speed / step
            vx, vy = (ahead_x - ref_x) * scale, (ahead_y - ref_y) * scale
            yaw_rate = wrap(ahead_yaw - ref_yaw) * scale
        else:
            vx = vy = yaw_rate = 0.0

        # Correction towards the reference, capped so a big error does not
        # turn into a sprint.
        cx, cy = self.gain * error_x, self.gain * error_y
        c = math.hypot(cx, cy)
        if c > self.max_correction:
            cx, cy = cx * self.max_correction / c, cy * self.max_correction / c
        vx, vy = vx + cx, vy + cy

        # VelocityControl takes the twist in the body frame.
        cmd = Twist()
        cmd.linear.x = math.cos(yaw) * vx + math.sin(yaw) * vy
        cmd.linear.y = -math.sin(yaw) * vx + math.cos(yaw) * vy
        cmd.linear.z = self.gain * error_z
        cmd.angular.z = yaw_rate + self.gain * wrap(ref_yaw - yaw)
        self.cmd_pub.publish(cmd)

    def snap(self, x, y, yaw):
        """Teleport the target onto the reference and stop it there."""
        if not self.client.service_is_ready():
            self.get_logger().info(
                'Waiting for the pose service...', throttle_duration_sec=5.0)
            return
        if self.snapped_at is not None:
            self.get_logger().warning(
                f'Target more than {self.snap_distance:g} m off its route, '
                'teleporting it back')
        self.stop()

        request = SetEntityPose.Request()
        request.entity.name = self.entity
        request.entity.type = Entity.MODEL
        request.pose.position.x = float(x)
        request.pose.position.y = float(y)
        request.pose.position.z = float(self.z)
        request.pose.orientation.z = math.sin(yaw / 2.0)
        request.pose.orientation.w = math.cos(yaw / 2.0)

        self.pending = self.client.call_async(request)
        self.pending.add_done_callback(self.on_snapped)

    def on_snapped(self, future):
        self.pending = None
        try:
            if not future.result().success:
                raise RuntimeError('Gazebo rejected the pose request')
            # Done once Gazebo answers: odometry stamped before that can
            # still show the old place.
            self.snapped_at = self.get_clock().now().nanoseconds / 1e9
        except Exception as error:
            self.get_logger().warning(
                f'Could not move {self.entity}: {error}',
                throttle_duration_sec=5.0,
            )

    def stop(self):
        self.cmd_pub.publish(Twist())


def wrap(angle):
    """Angle in [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def main(args=None):
    # Own Ctrl+C / kill handling: rclpy's would shut the context down before
    # the stop command below could be sent. Set explicitly, as a process
    # started in the background inherits SIGINT ignored.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = MoveTarget()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # VelocityControl keeps the last command: without this the target
        # would drive off in a straight line.
        node.stop()
        time.sleep(0.2)   # let the message go out before the process ends
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()