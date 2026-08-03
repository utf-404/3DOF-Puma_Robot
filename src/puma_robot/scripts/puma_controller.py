#!/usr/bin/env python3
# Copyright 2026 utf-404
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState


class PumaController(Node):
    JOINT_NAMES = ["joint1", "joint2", "joint3"]
    JOINT_LOWER_LIMITS = [-math.pi / 2] * 3
    JOINT_UPPER_LIMITS = [math.pi / 2] * 3

    def __init__(self):
        super().__init__('puma_controller')

        # /joint_commands 토픽 구독 (웹에서 값 수신)
        self.subscription = self.create_subscription(
            Float64MultiArray,
            '/joint_commands',
            self.command_callback,
            10,
        )

        # /joint_states 토픽 퍼블리시 (URDF 반영)
        self.publisher_ = self.create_publisher(JointState, '/joint_states', 10)

        # 초기 조인트 상태 설정 (초기 상태 유지)
        self.current_joint_state = JointState()
        self.current_joint_state.position = [0.0, 0.0, 0.0]
        self.current_joint_state.name = self.JOINT_NAMES

        # 100ms마다 현재 상태를 퍼블리시 (RViz2 반영)
        self.timer = self.create_timer(0.1, self.publish_joint_states)

    def command_callback(self, msg):
        """Apply a valid joint command received from the web bridge."""
        if len(msg.data) != len(self.JOINT_NAMES):
            self.get_logger().warn(f"❌ Invalid joint command received: {msg.data}")
            return

        if not all(math.isfinite(value) for value in msg.data):
            self.get_logger().warn(f"❌ Non-finite joint command rejected: {msg.data}")
            return

        clamped = [
            min(max(value, lower), upper)
            for value, lower, upper in zip(
                msg.data, self.JOINT_LOWER_LIMITS, self.JOINT_UPPER_LIMITS
            )
        ]
        if clamped != list(msg.data):
            self.get_logger().warn(
                f"Joint command exceeded URDF limits and was clamped: {clamped}"
            )

        self.current_joint_state.position = clamped
        self.get_logger().info(f"✅ Applied joint command: {clamped}")

    def publish_joint_states(self):
        """Publish the current joint state for RViz and other consumers."""
        self.current_joint_state.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(self.current_joint_state)


def main(args=None):
    rclpy.init(args=args)
    node = PumaController()

    try:
        rclpy.spin(node)  # 지속 실행하여 상태 유지
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
