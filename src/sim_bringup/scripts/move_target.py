#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose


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

        self.world = self.get_parameter('world').value
        self.entity = self.get_parameter('entity').value
        self.length = self.get_parameter('length').value
        self.width = self.get_parameter('width').value
        self.speed = self.get_parameter('speed').value
        self.x0 = self.get_parameter('start_x').value
        self.y0 = self.get_parameter('start_y').value
        self.z = self.get_parameter('z').value
        self.delay = self.get_parameter('start_delay').value

        if self.length <= 0 or self.width <= 0 or self.speed < 0:
            raise ValueError('Dimensions must be positive and speed nonnegative')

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
        x, y = self.rectangle_position(self.speed * elapsed)

        request = SetEntityPose.Request()
        request.entity.name = self.entity
        request.entity.type = Entity.MODEL
        request.pose.position.x = float(x)
        request.pose.position.y = float(y)
        request.pose.position.z = float(self.z)
        request.pose.orientation.w = 1.0  # No rotation.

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