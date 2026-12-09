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

from dataclasses import dataclass

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

from puma_command import (
    JOINT_LOWER_LIMITS,
    JOINT_NAMES,
    JOINT_UPPER_LIMITS,
    validate_and_clamp_joint_command,
)


MIN_MOTION_SECONDS = 0.8
JOINT_SPEED_LIMIT = 1.0  # rad/s, as specified by the URDF
QUINTIC_PEAK_SLOPE = 1.875
STATE_PERIOD = 0.02


@dataclass
class JointMotion:
    start: list
    goal: list
    started_at: float
    duration: float


class PumaController(Node):
    JOINT_NAMES = JOINT_NAMES
    JOINT_LOWER_LIMITS = JOINT_LOWER_LIMITS
    JOINT_UPPER_LIMITS = JOINT_UPPER_LIMITS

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
        self.stop_service = self.create_service(Trigger, '/stop_joint_motion', self.stop_motion)

        # 초기 조인트 상태 설정 (초기 상태 유지)
        self.current_joint_state = JointState()
        self.current_joint_state.position = [0.0, 0.0, 0.0]
        self.current_joint_state.name = list(self.JOINT_NAMES)
        self.motion = None
        self.motion_clock = Clock(clock_type=ClockType.STEADY_TIME)

        self.timer = self.create_timer(
            STATE_PERIOD, self.publish_joint_states, clock=self.motion_clock
        )

    def command_callback(self, msg):
        """Move from the current pose to a validated joint target."""
        try:
            clamped = validate_and_clamp_joint_command(msg.data)
        except ValueError as exc:
            self.get_logger().warn(f"Invalid joint command rejected: {exc}")
            return

        if clamped != list(msg.data):
            self.get_logger().warn(
                f"Joint command exceeded URDF limits and was clamped: {clamped}"
            )

        if self.motion is not None and clamped == self.motion.goal:
            return

        now = self.motion_clock.now().nanoseconds / 1e9
        self.advance_motion(now)
        start = list(self.current_joint_state.position)
        distance = max(abs(goal - angle) for angle, goal in zip(start, clamped))
        if distance == 0.0:
            self.motion = None
            return

        duration = max(MIN_MOTION_SECONDS, QUINTIC_PEAK_SLOPE * distance / JOINT_SPEED_LIMIT)
        self.motion = JointMotion(start=start, goal=clamped, started_at=now, duration=duration)
        self.get_logger().info(f"Moving to joint target {clamped} in {duration:.2f} s")

    def advance_motion(self, now):
        if self.motion is None:
            return

        motion = self.motion
        progress = (now - motion.started_at) / motion.duration
        if progress >= 1.0:
            self.current_joint_state.position = motion.goal
            self.motion = None
            return

        # The quintic has zero velocity and acceleration at both endpoints.
        blend = progress ** 3 * (10.0 + progress * (-15.0 + 6.0 * progress))
        self.current_joint_state.position = [
            angle + (goal - angle) * blend for angle, goal in zip(motion.start, motion.goal)
        ]

    def stop_motion(self, _request, response):
        self.advance_motion(self.motion_clock.now().nanoseconds / 1e9)
        self.motion = None
        response.success = True
        return response

    def publish_joint_states(self):
        """Publish the current joint state for RViz and other consumers."""
        self.advance_motion(self.motion_clock.now().nanoseconds / 1e9)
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
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
