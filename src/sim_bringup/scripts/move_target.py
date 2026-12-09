#!/usr/bin/env python3
"""Move the target model around in Gazebo.

Two kinds of route:
  - waypoints (per world, see config/worlds/<world>.yaml): a smooth closed
    curve through the points, the target turned along its direction of travel;
  - otherwise a rectangle given by start_x/start_y/length/width.
"""

import bisect
import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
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
        # Flat list x0, y0, x1, y1, ...: if set, used instead of the rectangle.
        self.declare_parameter('waypoints', Parameter.Type.DOUBLE_ARRAY)

        world = self.get_parameter('world').value
        assert world is not None, 'Parameter "world" is not set'
        self.world: str = world
        entity = self.get_parameter('entity').value
        assert entity is not None, 'Parameter "entity" is not set'
        self.entity: str = entity
        length = self.get_parameter('length').value
        assert length is not None, 'Parameter "length" is not set'
        self.length: float = length
        width = self.get_parameter('width').value
        assert width is not None, 'Parameter "width" is not set'
        self.width: float = width
        speed = self.get_parameter('speed').value
        assert speed is not None, 'Parameter "speed" is not set'
        self.speed: float = speed
        x0 = self.get_parameter('start_x').value
        assert x0 is not None, 'Parameter "start_x" is not set'
        self.x0: float = x0
        y0 = self.get_parameter('start_y').value
        assert y0 is not None, 'Parameter "start_y" is not set'
        self.y0: float = y0
        z = self.get_parameter('z').value
        assert z is not None, 'Parameter "z" is not set'
        self.z: float = z
        delay = self.get_parameter('start_delay').value
        assert delay is not None, 'Parameter "start_delay" is not set'
        self.delay: float = delay

        if self.length <= 0 or self.width <= 0 or self.speed < 0:
            raise ValueError('Dimensions must be positive and speed nonnegative')

        waypoints = self.get_parameter('waypoints').value
        self.loop: SmoothLoop | None = None
        if waypoints:
            if len(waypoints) % 2 or len(waypoints) < 6:
                raise ValueError('waypoints must be x, y pairs, at least 3 of them')
            points = list(zip(waypoints[0::2], waypoints[1::2]))
            self.loop = SmoothLoop(points)
            self.get_logger().info(
                f'Route: {len(points)} waypoints, {self.loop.length:.0f} m, '
                f'{self.loop.length / self.speed if self.speed else math.inf:.0f} s per lap')

        self.client = self.create_client(
            SetEntityPose,
            f'/world/{self.world}/set_pose',
        )

        self.start_time = None
        self.previous_time = None
        self.pending = None

        # Uses simulation time when use_sim_time:=true.
        self.timer = self.create_timer(1.0 / 60.0, self.update)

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

    def update(self):
        if not self.client.service_is_ready():
            self.get_logger().info(
                'Waiting for the pose service...',
                throttle_duration_sec=5.0,
            )
            return

        # Avoid accumulating requests if Gazebo responds slowly.
        if self.pending is not None:
            return

        now = self.get_clock().now().nanoseconds / 1e9

        # Start on the first update and restart after a simulation reset.
        if self.start_time is None or (
            self.previous_time is not None and now < self.previous_time
        ):
            self.start_time = now

        self.previous_time = now
        elapsed = max(0.0, now - self.start_time - self.delay)
        if self.loop is not None:
            x, y, yaw = self.loop.pose(self.speed * elapsed)
        else:
            (x, y), yaw = self.rectangle_position(self.speed * elapsed), 0.0

        request = SetEntityPose.Request()
        request.entity.name = self.entity
        request.entity.type = Entity.MODEL
        request.pose.position.x = float(x)
        request.pose.position.y = float(y)
        request.pose.position.z = float(self.z)
        request.pose.orientation.z = math.sin(yaw / 2.0)
        request.pose.orientation.w = math.cos(yaw / 2.0)

        self.pending = self.client.call_async(request)
        self.pending.add_done_callback(self.on_response)

    def on_response(self, future):
        self.pending = None
        try:
            if not future.result().success:
                raise RuntimeError('Gazebo rejected the pose request')
        except Exception as error:
            self.start_time = None
            self.get_logger().warning(
                f'Could not move {self.entity}: {error}',
                throttle_duration_sec=5.0,
            )


def main(args=None):
    rclpy.init(args=args)
    node = MoveTarget()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()