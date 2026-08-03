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

"""Shared validation rules for PUMA joint commands."""

import math


JOINT_NAMES = ("joint1", "joint2", "joint3")
JOINT_LOWER_LIMITS = (-math.pi / 2,) * len(JOINT_NAMES)
JOINT_UPPER_LIMITS = (math.pi / 2,) * len(JOINT_NAMES)


def validate_and_clamp_joint_command(values):
    """Return finite joint values clamped to the robot's configured limits."""
    if len(values) != len(JOINT_NAMES):
        raise ValueError(f"Expected {len(JOINT_NAMES)} joint values")

    try:
        command = [float(value) for value in values]
    except (TypeError, ValueError) as exc:
        raise ValueError("Joint values must be numbers") from exc

    if not all(math.isfinite(value) for value in command):
        raise ValueError("Joint values must be finite")

    return [
        min(max(value, lower), upper)
        for value, lower, upper in zip(
            command, JOINT_LOWER_LIMITS, JOINT_UPPER_LIMITS
        )
    ]
