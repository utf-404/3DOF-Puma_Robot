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
from pathlib import Path
import threading

import rclpy
import uvicorn
from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, PlainTextResponse
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

from puma_command import JOINT_NAMES, validate_and_clamp_joint_command


WEB_HOST = "127.0.0.1"
WEB_PORT = 8005
LOCAL_HOST_HEADERS = {WEB_HOST, "localhost", f"{WEB_HOST}:{WEB_PORT}", f"localhost:{WEB_PORT}"}

app = FastAPI()
web_dir = Path(get_package_share_directory("puma_robot")) / "web"
ros_node = None


@app.middleware("http")
async def require_local_host(request: Request, call_next):
    if request.headers.get("host", "").lower() not in LOCAL_HOST_HEADERS:
        return PlainTextResponse("Invalid host", status_code=400)
    return await call_next(request)


async def accept_local_websocket(websocket: WebSocket):
    host = websocket.headers.get("host", "").lower()
    origin = websocket.headers.get("origin")
    if host not in LOCAL_HOST_HEADERS or origin not in (None, f"http://{host}"):
        await websocket.close(code=1008)
        return False
    await websocket.accept()
    return True


class ROS2WebBridge(Node):
    JOINT_NAMES = JOINT_NAMES

    def __init__(self):
        super().__init__("ros2_web_bridge")
        self.publisher_ = self.create_publisher(
            Float64MultiArray, "/joint_commands", 10
        )
        self.subscription = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 10
        )
        self.stop_motion_client = self.create_client(Trigger, "/stop_joint_motion")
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

        joint_data = {name: float(positions[name]) for name in self.JOINT_NAMES}
        if joint_data == self.last_joint_state:
            return

        self.last_joint_state = joint_data
        if self.web_loop is not None and self.web_loop.is_running():
            asyncio.run_coroutine_threadsafe(
                self.send_log_to_clients(joint_data), self.web_loop
            )

    async def stop_motion(self):
        if not self.stop_motion_client.service_is_ready():
            return False

        loop = asyncio.get_running_loop()
        completed = asyncio.Event()
        future = self.stop_motion_client.call_async(Trigger.Request())
        future.add_done_callback(lambda _: loop.call_soon_threadsafe(completed.set))
        try:
            await asyncio.wait_for(completed.wait(), timeout=1.0)
            return future.result().success
        except asyncio.TimeoutError:
            future.cancel()
            return False


@app.get("/")
def read_root():
    return FileResponse(web_dir / "index.html")


@app.get("/web/puma-kinematics.mjs")
def read_kinematics_module():
    return FileResponse(web_dir / "puma-kinematics.mjs", media_type="text/javascript")


@app.get("/web/target-view.mjs")
def read_target_view_module():
    return FileResponse(web_dir / "target-view.mjs", media_type="text/javascript")


@app.get("/api/health")
def read_health():
    """Return a lightweight readiness response for the web UI and tests."""
    return {"status": "ok", "ros_ready": ros_node is not None}


@app.websocket("/ws")
async def websocket_command_endpoint(websocket: WebSocket):
    if not await accept_local_websocket(websocket):
        return
    if ros_node is None:
        await websocket.close(code=1013, reason="ROS node is not ready")
        return

    try:
        while True:
            try:
                parsed_data = json.loads(await websocket.receive_text())
                if parsed_data == {"type": "stop_motion"}:
                    if await ros_node.stop_motion():
                        await websocket.send_json({"type": "motion_stopped"})
                    else:
                        await websocket.send_json({
                            "type": "error", "message": "모션을 정지하지 못했습니다."
                        })
                    continue
                if not isinstance(parsed_data, list):
                    raise ValueError("Command must be a JSON array")
                command = validate_and_clamp_joint_command(parsed_data)
            except (json.JSONDecodeError, ValueError) as exc:
                await websocket.send_json(
                    {"type": "error", "message": str(exc)}
                )
                continue

            message = Float64MultiArray()
            message.data = command
            ros_node.publisher_.publish(message)
            await websocket.send_json({"type": "command_ack", "command": command})
    except WebSocketDisconnect:
        pass


@app.websocket("/ws_log")
async def websocket_log_endpoint(websocket: WebSocket):
    if not await accept_local_websocket(websocket):
        return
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
        # Jammy's websockets 9.1 backend uses asyncio APIs removed in Python 3.10.
        uvicorn.run(app, host=WEB_HOST, port=WEB_PORT, log_level="info", ws="wsproto")
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        ros_thread.join(timeout=2.0)
        ros_node.destroy_node()
        ros_node = None


if __name__ == "__main__":
    main()
