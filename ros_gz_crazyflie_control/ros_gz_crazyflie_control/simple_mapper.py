#!/usr/bin/env python3
"""
Simple Mapper for Crazyflie drone (Multi-Ranger based).

Builds an OccupancyGrid map using:
  - Horizontal multi-ranger LaserScan (/crazyflie/scan)
  - Odometry (/crazyflie/odom) for drone position
"""

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from tf_transformations import euler_from_quaternion


class SimpleMapper(Node):

    def __init__(self):
        super().__init__('simple_mapper')

        self.declare_parameter('map_size_x', 20.0)
        self.declare_parameter('map_size_y', 20.0)
        self.declare_parameter('map_resolution', 0.05)
        self.declare_parameter('map_origin_x', -10.0)
        self.declare_parameter('map_origin_y', -10.0)
        self.declare_parameter('range_max', 3.49)

        self.map_size_x  = self.get_parameter('map_size_x').value
        self.map_size_y  = self.get_parameter('map_size_y').value
        self.resolution  = self.get_parameter('map_resolution').value
        self.origin_x    = self.get_parameter('map_origin_x').value
        self.origin_y    = self.get_parameter('map_origin_y').value
        self.range_max   = self.get_parameter('range_max').value

        self.width  = int(self.map_size_x / self.resolution)
        self.height = int(self.map_size_y / self.resolution)
        self.log_odds = np.zeros((self.height, self.width), dtype=np.float32)

        self.l_occ  =  0.85
        self.l_free = -0.40
        self.l_min  = -2.0
        self.l_max  =  3.5

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.odom_received = False

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', map_qos)

        self.create_subscription(Odometry,   '/crazyflie/odom', self.odom_callback, 10)
        self.create_subscription(LaserScan,  '/crazyflie/scan', self.scan_callback, 10)

        self.create_timer(0.5, self.publish_map)

        self.get_logger().info(
            f'SimpleMapper started — grid {self.width}x{self.height} '
            f'({self.resolution} m/cell), range_max={self.range_max} m')

    def odom_callback(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, self.yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.odom_received = True

    def scan_callback(self, msg: LaserScan):
        if not self.odom_received:
            return
        for i, r in enumerate(msg.ranges):
            if math.isinf(r) or math.isnan(r):
                continue
            beam_angle = msg.angle_min + i * msg.angle_increment
            world_angle = self.yaw + beam_angle
            if r < msg.range_min or r > self.range_max:
                self._trace_ray(self.x, self.y, world_angle,
                                min(r, self.range_max), hit=False)
            else:
                self._trace_ray(self.x, self.y, world_angle, r, hit=True)

    def _world_to_grid(self, wx, wy):
        gx = int((wx - self.origin_x) / self.resolution)
        gy = int((wy - self.origin_y) / self.resolution)
        return gx, gy

    def _in_bounds(self, gx, gy):
        return 0 <= gx < self.width and 0 <= gy < self.height

    def _trace_ray(self, x0, y0, angle, distance, hit):
        x_end = x0 + distance * math.cos(angle)
        y_end = y0 + distance * math.sin(angle)
        gx0, gy0 = self._world_to_grid(x0, y0)
        gx1, gy1 = self._world_to_grid(x_end, y_end)
        cells = self._bresenham(gx0, gy0, gx1, gy1)
        for gx, gy in cells[:-1]:
            if self._in_bounds(gx, gy):
                self.log_odds[gy, gx] = np.clip(
                    self.log_odds[gy, gx] + self.l_free, self.l_min, self.l_max)
        if cells:
            gx, gy = cells[-1]
            if self._in_bounds(gx, gy):
                update = self.l_occ if hit else self.l_free
                self.log_odds[gy, gx] = np.clip(
                    self.log_odds[gy, gx] + update, self.l_min, self.l_max)

    @staticmethod
    def _bresenham(x0, y0, x1, y1):
        cells = []
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        while True:
            cells.append((x0, y0))
            if x0 == x1 and y0 == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy
        return cells

    def publish_map(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'crazyflie/odom'
        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0

        data = np.full(self.height * self.width, -1, dtype=np.int8)
        flat = self.log_odds.ravel()
        data[flat >= 0.5] = 100
        data[flat <= -0.5] = 0
        msg.data = data.tolist()
        self.map_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimpleMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
