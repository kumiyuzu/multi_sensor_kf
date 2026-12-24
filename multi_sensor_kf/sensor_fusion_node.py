#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Yuzuki KUMITA
# SPDX-License-Identifier: BSD-3-Clause

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Float64
from std_srvs.srv import Trigger


class SensorFusionNode(Node):
    """1D Kalman filter node for fusing two range sensors."""

    def __init__(self):
        super().__init__('sensor_fusion_node')

        self.declare_parameter('q', 0.01)
        self.declare_parameter('r_a', 1.0)
        self.declare_parameter('r_b', 0.2)

        q = float(self.get_parameter('q').value)
        r_a = float(self.get_parameter('r_a').value)
        r_b = float(self.get_parameter('r_b').value)

        if math.isnan(q) or math.isinf(q) or q < 0.0:
            raise ValueError('Parameter q must be a finite number >= 0')
        if math.isnan(r_a) or math.isinf(r_a) or r_a <= 0.0:
            raise ValueError('Parameter r_a must be a finite number > 0')
        if math.isnan(r_b) or math.isinf(r_b) or r_b <= 0.0:
            raise ValueError('Parameter r_b must be a finite number > 0')

        self.q = q
        self.r_a = r_a
        self.r_b = r_b

        self.x = None
        self.p = max(self.r_a, self.r_b)

        self.sub_a = self.create_subscription(
            Range, 'sensor_a/range', self.sensor_a_callback, 10
        )
        self.sub_b = self.create_subscription(
            Range, 'sensor_b/range', self.sensor_b_callback, 10
        )
        self.pub_range = self.create_publisher(Range, 'fused/range', 10)
        self.pub_variance = self.create_publisher(
            Float64, 'fused/variance', 10
        )
        self.srv_reset = self.create_service(
            Trigger, 'reset_filter', self.reset_callback
        )

    def sensor_a_callback(self, msg: Range):
        self._update_filter(msg, self.r_a, 'sensor_a')

    def sensor_b_callback(self, msg: Range):
        self._update_filter(msg, self.r_b, 'sensor_b')

    def _update_filter(self, msg: Range, r: float, sensor_name: str):
        z = msg.range
        if math.isnan(z) or math.isinf(z):
            self.get_logger().warn(
                f'Ignored invalid range from {sensor_name}: {z}'
            )
            return

        if msg.min_range < msg.max_range:
            if z < msg.min_range or z > msg.max_range:
                self.get_logger().warn(
                    f'Ignored out-of-range value from {sensor_name}: {z}'
                )
                return

        if self.x is None:
            self.x = z
            self.p = r
        else:
            p_pred = self.p + self.q
            k = p_pred / (p_pred + r)
            self.x = self.x + k * (z - self.x)
            self.p = (1.0 - k) * p_pred

        out_range = Range()
        out_range.header = msg.header
        out_range.radiation_type = msg.radiation_type
        out_range.field_of_view = msg.field_of_view
        out_range.min_range = msg.min_range
        out_range.max_range = msg.max_range
        out_range.range = float(self.x)
        self.pub_range.publish(out_range)

        out_var = Float64()
        out_var.data = float(self.p)
        self.pub_variance.publish(out_var)

    def reset_callback(self, request, response):
        del request
        self.x = None
        self.p = max(self.r_a, self.r_b)
        response.success = True
        response.message = 'Kalman filter state has been reset.'
        return response


def main():
    rclpy.init()
    node = None
    try:
        node = SensorFusionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ValueError) as e:
        if isinstance(e, ValueError):
            print(f'Error: {e}')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
