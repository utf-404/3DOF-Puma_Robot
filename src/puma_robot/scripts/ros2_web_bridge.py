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

import asyncio
import json
import math
import threading

import rclpy
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


app = FastAPI()
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=False,
    allow_methods=["*"],
    allow_headers=["*"],
)

ros_node = None


class ROS2WebBridge(Node):
    JOINT_NAMES = ("joint1", "joint2", "joint3")

    def __init__(self):
        super().__init__("ros2_web_bridge")
        self.publisher_ = self.create_publisher(
            Float64MultiArray, "/joint_commands", 10
        )
        self.subscription = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 10
        )
        self.log_clients = set()
        self.web_loop = None
        self.last_joint_state = None

    async def send_log_to_clients(self, data):
        """Send state updates from the web server's own event loop."""
        disconnected = []
        for websocket in tuple(self.log_clients):
            try:
                await websocket.send_text(json.dumps(data))
            except Exception:
                disconnected.append(websocket)

        for websocket in disconnected:
            self.log_clients.discard(websocket)

    def joint_state_callback(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if not all(name in positions for name in self.JOINT_NAMES):
            self.get_logger().warn("JointState is missing one or more PUMA joints")
            return

        joint_data = {
            name: round(float(positions[name]), 3) for name in self.JOINT_NAMES
        }
        if joint_data == self.last_joint_state:
            return

        self.last_joint_state = joint_data
        self.get_logger().info(f"Updated joint state: {joint_data}")
        if self.web_loop is not None and self.web_loop.is_running():
            asyncio.run_coroutine_threadsafe(
                self.send_log_to_clients(joint_data), self.web_loop
            )


@app.get("/")
def read_root():
    return {"message": "PUMA Robot WebSocket Server Running"}


@app.websocket("/ws")
async def websocket_command_endpoint(websocket: WebSocket):
    await websocket.accept()
    if ros_node is None:
        await websocket.close(code=1013, reason="ROS node is not ready")
        return

    try:
        while True:
            parsed_data = json.loads(await websocket.receive_text())
            valid = (
                isinstance(parsed_data, list)
                and len(parsed_data) == len(ROS2WebBridge.JOINT_NAMES)
                and all(
                    isinstance(value, (int, float)) and math.isfinite(value)
                    for value in parsed_data
                )
            )
            if not valid:
                await websocket.send_json(
                    {"error": "Expected three finite joint angles in radians"}
                )
                continue

            message = Float64MultiArray()
            message.data = [float(value) for value in parsed_data]
            ros_node.publisher_.publish(message)
    except (WebSocketDisconnect, json.JSONDecodeError):
        pass


@app.websocket("/ws_log")
async def websocket_log_endpoint(websocket: WebSocket):
    await websocket.accept()
    if ros_node is None:
        await websocket.close(code=1013, reason="ROS node is not ready")
        return

    ros_node.web_loop = asyncio.get_running_loop()
    ros_node.log_clients.add(websocket)
    if ros_node.last_joint_state is not None:
        await websocket.send_json(ros_node.last_joint_state)

    try:
        while True:
            # Detect a client close while state updates are sent by the ROS callback.
            await websocket.receive_text()
    except WebSocketDisconnect:
        pass
    finally:
        ros_node.log_clients.discard(websocket)


def spin_ros(node):
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()


def main():
    global ros_node
    rclpy.init()
    ros_node = ROS2WebBridge()
    ros_thread = threading.Thread(target=spin_ros, args=(ros_node,), daemon=True)
    ros_thread.start()

    try:
        uvicorn.run(app, host="0.0.0.0", port=8005, log_level="info")
    finally:
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        ros_thread.join(timeout=2.0)


if __name__ == "__main__":
    main()
