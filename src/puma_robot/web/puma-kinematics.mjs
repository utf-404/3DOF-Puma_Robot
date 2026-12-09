// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 utf-404

// Fixed chain in urdf/puma_3dof.urdf.xacro. All lengths are in metres.
const baseHeight = 0.13;
const shoulderHeight = baseHeight + 0.25;
const upperArmLength = 0.32;
const forearmLength = 0.27;
const flangeLength = 0.014;
export const jointLimit = Math.PI / 2;
const roundoff = 16 * Number.EPSILON;

export const POSITION_TOLERANCE = 1e-6;

export function forwardKinematics([yaw, shoulder, elbow]) {
    const sinYaw = Math.sin(yaw);
    const cosYaw = Math.cos(yaw);
    const elbowRadius = upperArmLength * Math.sin(shoulder);
    const elbowZ = shoulderHeight + upperArmLength * Math.cos(shoulder);
    const forearmPitch = shoulder + elbow;
    const toolRadius = elbowRadius + forearmLength * Math.sin(forearmPitch);
    const toolZ = elbowZ + forearmLength * Math.cos(forearmPitch);
    const flangeRadius = toolRadius + flangeLength * Math.sin(forearmPitch);

    return {
        base: [0, 0, baseHeight],
        shoulder: [0, 0, shoulderHeight],
        elbow: [elbowRadius * cosYaw, elbowRadius * sinYaw, elbowZ],
        tool: [toolRadius * cosYaw, toolRadius * sinYaw, toolZ],
        flange: [
            flangeRadius * cosYaw,
            flangeRadius * sinYaw,
            toolZ + flangeLength * Math.cos(forearmPitch)
        ]
    };
}

export function inverseKinematics(target, current) {
    if (!Array.isArray(target) || target.length !== 3 ||
        !Array.from(target).every(Number.isFinite)) {
        return { status: "invalid_target" };
    }

    const [x, y, z] = target;
    const radius = Math.hypot(x, y);
    const height = z - shoulderHeight;
    const reach = Math.hypot(radius, height);
    const minReach = upperArmLength - forearmLength;
    const maxReach = upperArmLength + forearmLength;
    if (reach < minReach - roundoff || reach > maxReach + roundoff) {
        return { status: "outside_workspace" };
    }

    // Both signs of the planar radius are possible. On the yaw axis, keep current yaw.
    const planes = radius === 0
        ? [[0, current[0]]]
        : [[radius, Math.atan2(y, x)], [-radius, Math.atan2(-y, -x)]];

    // The difference of squares keeps the cosine accurate near full extension.
    const cosine = 1 + (reach - maxReach) * (reach + maxReach) /
        (2 * upperArmLength * forearmLength);

    // Normalize trig inputs at floating-point boundaries. Joint angles still
    // have to pass the mechanical limits and an independent FK check.
    const elbowMagnitude = Math.acos(
        Math.abs(cosine) <= roundoff ? 0 : Math.max(-1, Math.min(1, cosine))
    );
    let best = null;
    let bestDistance = Infinity;
    let numericalFailure = false;
    for (const [planarRadius, yaw] of planes) {
        const pitchPairs = [elbowMagnitude, -elbowMagnitude].map(elbow => {
            const along = upperArmLength + forearmLength * Math.cos(elbow);
            const across = forearmLength * Math.sin(elbow);
            const shoulderSin = along * planarRadius - across * height;
            const shoulderCos = along * height + across * planarRadius;
            const shoulder = Math.atan2(shoulderSin,
                Math.abs(shoulderCos) <= roundoff ? 0 : shoulderCos);
            return [shoulder, elbow];
        });

        // Near full extension, tiny length errors can put the general solution
        // beyond the shoulder stop. Solve the two stop poses from their geometry.
        for (const sign of [-1, 1]) {
            const forearmAlong = sign * planarRadius - upperArmLength;
            const forearmAcross = -sign * height;
            if (Math.abs(Math.hypot(forearmAlong, forearmAcross) - forearmLength) <= roundoff) {
                pitchPairs.push([sign * jointLimit, Math.atan2(forearmAcross, forearmAlong)]);
            }
        }

        for (const [shoulder, elbow] of pitchPairs) {
            const joints = [yaw, shoulder, elbow];
            if (!joints.every(Number.isFinite)) {
                numericalFailure = true;
                continue;
            }
            if (joints.some(angle => Math.abs(angle) > jointLimit)) continue;

            const position = forwardKinematics(joints).tool;
            const error = Math.hypot(...position.map((value, i) => value - target[i]));
            if (!Number.isFinite(error) || error > POSITION_TOLERANCE) {
                numericalFailure = true;
                continue;
            }

            const distance = Math.hypot(...joints.map((angle, i) => angle - current[i]));
            if (distance < bestDistance) {
                best = { status: "ok", joints, position, error };
                bestDistance = distance;
            }
        }
    }
    return best ?? { status: numericalFailure ? "numerical_failure" : "joint_limits" };
}
