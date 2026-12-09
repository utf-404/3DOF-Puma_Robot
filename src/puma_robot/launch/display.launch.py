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

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory("puma_robot")
    urdf_path = os.path.join(package_share, "urdf", "puma_3dof.urdf.xacro")
    rviz_config_path = os.path.join(package_share, "rviz", "puma_config.rviz")

    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", urdf_path]),
        value_type=str,
    )

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description, "publish_frequency": 60.0}],
        ),
        Node(
            package="puma_robot",
            executable="puma_controller.py",
            name="puma_controller",
            output="screen",
        ),
        Node(
            package="puma_robot",
            executable="ros2_web_bridge.py",
            name="ros2_web_bridge",
            output="screen",
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="static_tf_publisher",
            arguments=["--frame-id", "world", "--child-frame-id", "base_link"],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config_path],
        ),
        LogInfo(msg="PUMA web control: http://localhost:8005"),
    ])
