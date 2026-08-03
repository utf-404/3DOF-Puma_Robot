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

"""Tests for validation shared by the ROS controller and web bridge."""

import math
from pathlib import Path
import sys

import pytest


sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))

from puma_command import validate_and_clamp_joint_command  # noqa: E402


def test_accepts_finite_three_joint_command():
    assert validate_and_clamp_joint_command([0.1, -0.2, 0.3]) == [0.1, -0.2, 0.3]


def test_clamps_command_to_joint_limits():
    assert validate_and_clamp_joint_command([-10, 0, 10]) == [
        -math.pi / 2,
        0.0,
        math.pi / 2,
    ]


@pytest.mark.parametrize(
    "command",
    ([0.0, 0.0], [0.0, 0.0, math.nan], [0.0, "invalid", 0.0]),
)
def test_rejects_invalid_command(command):
    with pytest.raises(ValueError):
        validate_and_clamp_joint_command(command)
