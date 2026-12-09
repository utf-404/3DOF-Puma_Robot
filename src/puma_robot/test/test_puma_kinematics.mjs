// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 utf-404

import assert from "node:assert/strict";
import test from "node:test";

import {
    forwardKinematics,
    inverseKinematics,
    POSITION_TOLERANCE
} from "../web/puma-kinematics.mjs";

const limit = Math.PI / 2;
const home = [0, 0, 0];

function assertPoseReaches(result, target) {
    assert.equal(result.status, "ok", JSON.stringify({ target, result }));
    assert.ok(result.joints.every(angle => Math.abs(angle) <= limit));
    const position = forwardKinematics(result.joints).tool;
    assert.deepEqual(result.position, position);
    assert.ok(Math.hypot(...position.map((value, i) => value - target[i])) <= POSITION_TOLERANCE);
    assert.ok(result.error <= POSITION_TOLERANCE);
}

test("FK agrees with key tool0 positions in the URDF chain", () => {
    const poses = [
        [home, [0, 0, 0.97]],
        [[0, limit, 0], [0.59, 0, 0.38]],
        [[limit, limit, limit], [0, 0.32, 0.11]],
        [[-limit, 0, -limit], [0, 0.27, 0.70]]
    ];
    for (const [joints, expected] of poses) {
        const actual = forwardKinematics(joints).tool;
        assert.ok(Math.hypot(...actual.map((value, i) => value - expected[i])) < 1e-12);
    }
});

test("in-limit poses round trip through FK and IK, including limit boundaries", () => {
    const angles = [-limit, -1, -0.1, 0, 0.1, 1, limit];
    for (const yaw of angles) {
        for (const shoulder of angles) {
            for (const elbow of angles) {
                const source = [yaw, shoulder, elbow];
                const target = forwardKinematics(source).tool;
                assertPoseReaches(inverseKinematics(target, home), target);
            }
        }
    }
});

test("the current joint pose selects between valid elbow branches", () => {
    const target = [0.25, 0, 0.85];
    const first = inverseKinematics(target, [0, 0, 1]);
    const second = inverseKinematics(target, [0, 1, -1]);
    assertPoseReaches(first, target);
    assertPoseReaches(second, target);
    assert.ok(first.joints[2] > 0);
    assert.ok(second.joints[2] < 0);
});

test("the shoulder stop stays reachable near full extension", () => {
    const source = [0.4, limit, 2.343232782477535e-7];
    const target = forwardKinematics(source).tool;
    assertPoseReaches(inverseKinematics(target, source), target);
});

test("negative radius and free yaw on the yaw axis remain valid", () => {
    const negativeRadius = [-0.25, 0, 0.85];
    assertPoseReaches(inverseKinematics(negativeRadius, home), negativeRadius);
    const vertical = [0, 0, 0.97];
    const result = inverseKinematics(vertical, [limit, 0, 0]);
    assertPoseReaches(result, vertical);
    assert.equal(result.joints[0], limit);
});

test("invalid coordinates, geometric reach, and joint limits produce distinct results", () => {
    for (const target of [[NaN, 0, 0], ["", 0, 0], [0, Infinity, 0], [0, 0]]) {
        assert.deepEqual(inverseKinematics(target, home), { status: "invalid_target" });
    }
    for (const target of [[1, 0, 0.38], [0, 0, 0.38]]) {
        assert.deepEqual(inverseKinematics(target, home), { status: "outside_workspace" });
    }
    for (const target of [[0, 0, 0.60], [0, 0, -0.10], [0, 0, 0.7986]]) {
        assert.deepEqual(inverseKinematics(target, home), { status: "joint_limits" });
    }
});
