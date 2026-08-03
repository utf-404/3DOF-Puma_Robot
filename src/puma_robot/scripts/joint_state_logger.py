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
import threading

import rclpy
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState


app = FastAPI()
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=False,
    allow_methods=["*"],
    allow_headers=["*"],
)

logger_node = None


class JointStateLogger(Node):
    JOINT_NAMES = ("joint1", "joint2", "joint3")

    def __init__(self):
        super().__init__("joint_state_logger")
        self.subscription = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 10
        )
        self.log_clients = set()
        self.web_loop = None
        self.last_joint_state = None

    def joint_state_callback(self, msg):
        """Forward changed PUMA joint states to connected clients."""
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
        if self.web_loop is not None and self.web_loop.is_running():
            asyncio.run_coroutine_threadsafe(
                self.send_log_to_clients(joint_data), self.web_loop
            )

    async def send_log_to_clients(self, data):
        """Send joint data and discard disconnected clients."""
        disconnected = []
        for websocket in tuple(self.log_clients):
            try:
                await websocket.send_text(json.dumps(data))
            except Exception:
                disconnected.append(websocket)

        for websocket in disconnected:
            self.log_clients.discard(websocket)


@app.get("/")
def read_root():
    return {"message": "Joint State Logger Running"}


@app.websocket("/ws_log")
async def websocket_log_endpoint(websocket: WebSocket):
    """Stream joint states to one WebSocket client."""
    await websocket.accept()
    if logger_node is None:
        await websocket.close(code=1013, reason="ROS node is not ready")
        return

    logger_node.web_loop = asyncio.get_running_loop()
    logger_node.log_clients.add(websocket)
    if logger_node.last_joint_state is not None:
        await websocket.send_json(logger_node.last_joint_state)

    try:
        while True:
            await websocket.receive_text()
    except WebSocketDisconnect:
        pass
    finally:
        logger_node.log_clients.discard(websocket)


def spin_ros(node):
    """Spin the ROS executor in its background thread."""
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()


def main():
    global logger_node
    rclpy.init()
    logger_node = JointStateLogger()
    ros_thread = threading.Thread(
        target=spin_ros, args=(logger_node,), daemon=True
    )
    ros_thread.start()

    try:
        uvicorn.run(app, host="0.0.0.0", port=8010, log_level="info")
    finally:
        logger_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        ros_thread.join(timeout=2.0)


if __name__ == "__main__":
    main()
