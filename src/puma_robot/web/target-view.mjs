// Copyright 2026 utf-404
// SPDX-License-Identifier: Apache-2.0

// Orthographic camera basis (45° azimuth, 30° elevation).
const screenRight = [Math.SQRT1_2, -Math.SQRT1_2, 0];
const screenDown = [Math.SQRT1_2 / 2, Math.SQRT1_2 / 2, -Math.sqrt(3) / 2];
const gridMin = -0.6;
const gridMax = 0.6;
const gridStep = 0.2;
const targetColor = "#70e1ec";
const axes = [
    ["X", [0.68, 0, 0], "#f28d75", 0],
    ["Y", [0, 0.68, 0], "#8cd0a1", 0],
    ["Z", [0, 0, 1.0], "#a0b9ed", -16],
];

function dot(a, b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function createTargetView(canvas, onTargetChange) {
    const ctx = canvas.getContext("2d");
    let scene = { current: null, preview: null, target: null, plane: "xy" };
    if (!ctx) return { update() {} };
    let viewport = null;
    let activePointer = null;

    function project(point) {
        return [
            viewport.x + viewport.scale * dot(point, screenRight),
            viewport.y + viewport.scale * dot(point, screenDown),
        ];
    }

    function line(points, color, width = 1) {
        const [start, ...remaining] = points.map(project);
        ctx.beginPath();
        ctx.moveTo(...start);
        for (const point of remaining) ctx.lineTo(...point);
        ctx.lineWidth = width;
        ctx.strokeStyle = color;
        ctx.stroke();
    }

    function joint(point, radius, color) {
        ctx.beginPath();
        ctx.arc(...project(point), viewport.scale * radius, 0, 2 * Math.PI);
        ctx.fillStyle = color;
        ctx.fill();
    }

    function grid(pointAt, low, high, color) {
        for (let i = -3; i <= 3; i++) {
            const u = i * gridStep;
            line([pointAt(u, low), pointAt(u, high)], color);
        }
        for (let i = Math.round(low / gridStep); i <= Math.round(high / gridStep); i++) {
            const v = i * gridStep;
            line([pointAt(gridMin, v), pointAt(gridMax, v)], color);
        }
    }

    function labelAxes() {
        ctx.font = "600 12px system-ui, sans-serif";
        ctx.textAlign = "center";
        for (const [label, end, color, offset] of axes) {
            const [x, y] = project(end);
            ctx.fillStyle = color;
            ctx.fillText(label, x + offset, Math.max(13, y - 5));
        }
    }

    function fixedCoordinate() {
        const isXZ = scene.plane === "xz";
        const coordinate = scene.target?.[isXZ ? 1 : 2];
        if (Number.isFinite(coordinate)) return coordinate;
        return isXZ ? 0 : 0.65;
    }

    function drawPickingPlane() {
        const fixed = fixedCoordinate();
        if (scene.plane === "xz" && Math.abs(fixed) > 1.2) return;
        if (scene.plane === "xy" && (fixed < -0.5 || fixed > 1.3)) return;
        ctx.setLineDash([3, 4]);
        if (scene.plane === "xz") {
            grid((x, z) => [x, fixed, z], -0.2, 1, "#33535c");
        } else {
            grid((x, y) => [x, y, fixed], gridMin, gridMax, "#33535c");
        }
        ctx.setLineDash([]);
    }

    function pedestalLayer(bottom, top, radius, wall, surface) {
        const [x, y] = project([0, 0, top]);
        const [, yBottom] = project([0, 0, bottom]);
        const r = radius * viewport.scale;
        ctx.fillStyle = wall;
        ctx.beginPath();
        ctx.ellipse(x, y, r, r / 2, 0, Math.PI, 2 * Math.PI);
        ctx.ellipse(x, yBottom, r, r / 2, 0, 0, Math.PI);
        ctx.closePath();
        ctx.fill();
        ctx.fillStyle = surface;
        ctx.beginPath();
        ctx.ellipse(x, y, r, r / 2, 0, 0, 2 * Math.PI);
        ctx.fill();
    }

    function drawRobot({ base, shoulder, elbow, tool, flange }) {
        pedestalLayer(0, 0.05, 0.16, "#26313c", "#485565");
        pedestalLayer(0.04, 0.12, 0.12, "#637181", "#8897a7");
        pedestalLayer(0.10, 0.14, 0.095, "#624037", "#a45d46");
        line([base, shoulder], "#bf5e39", 0.15 * viewport.scale);
        line([shoulder, elbow], "#f18050", 0.11 * viewport.scale);
        line([elbow, tool], "#dc6940", 0.088 * viewport.scale);
        line([tool, flange], "#aebcc9", 0.082 * viewport.scale);
        joint(shoulder, 0.072, "#8394a6");
        joint(elbow, 0.058, "#8394a6");
        joint(tool, 0.042, "#445461");
    }

    function drawPreview({ shoulder, elbow, tool, flange }) {
        ctx.setLineDash([5, 4]);
        line([shoulder, elbow, tool, flange], "#93e5ec", 2);
        ctx.setLineDash([]);
        joint(elbow, 0.016, "#9ae5ea");
    }

    function drawTarget(point) {
        const [x, y] = project(point);
        if (x < 0 || x > viewport.width || y < 0 || y > viewport.height) return;
        ctx.beginPath();
        ctx.arc(x, y, 8, 0, 2 * Math.PI);
        ctx.strokeStyle = targetColor;
        ctx.lineWidth = 1.5;
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(x - 12, y);
        ctx.lineTo(x + 12, y);
        ctx.moveTo(x, y - 12);
        ctx.lineTo(x, y + 12);
        ctx.stroke();
    }

    function draw() {
        const { width, height } = canvas.getBoundingClientRect();
        if (width <= 0 || height <= 0) {
            viewport = null;
            return;
        }
        const density = window.devicePixelRatio || 1;
        const pixelWidth = Math.round(width * density);
        const pixelHeight = Math.round(height * density);
        if (canvas.width !== pixelWidth) canvas.width = pixelWidth;
        if (canvas.height !== pixelHeight) canvas.height = pixelHeight;

        const scale = Math.min(width / 1.9, height / 1.35);
        viewport = { x: width / 2, y: height / 2 + scale * 0.32, scale, width, height };
        ctx.setTransform(density, 0, 0, density, 0, 0);
        ctx.clearRect(0, 0, width, height);
        ctx.lineCap = "round";
        ctx.lineJoin = "round";

        grid((x, y) => [x, y, 0], gridMin, gridMax, "#263744");
        drawPickingPlane();
        for (const [, end, color] of axes) line([[0, 0, 0], end], color);
        if (scene.current) drawRobot(scene.current);
        if (scene.preview) drawPreview(scene.preview);
        if (scene.target?.every(Number.isFinite)) drawTarget(scene.target);
        labelAxes();
    }

    function setTargetFromPointer(event) {
        if (!viewport) return;
        const bounds = canvas.getBoundingClientRect();
        const isXZ = scene.plane === "xz";
        const fixedAxis = isXZ ? 1 : 2;
        const planeAxis = isXZ ? 2 : 1;
        const fixed = fixedCoordinate();
        const u = (event.clientX - bounds.left - viewport.x) / viewport.scale -
            screenRight[fixedAxis] * fixed;
        const v = (event.clientY - bounds.top - viewport.y) / viewport.scale -
            screenDown[fixedAxis] * fixed;
        // Invert the camera projection along the two axes of the active plane.
        const determinant = screenRight[0] * screenDown[planeAxis] -
            screenRight[planeAxis] * screenDown[0];
        const x = (u * screenDown[planeAxis] - v * screenRight[planeAxis]) / determinant;
        const other = (screenRight[0] * v - screenDown[0] * u) / determinant;
        const point = isXZ ? [x, fixed, other] : [x, other, fixed];
        if (point.every(Number.isFinite)) onTargetChange(point);
    }

    canvas.addEventListener("pointerdown", event => {
        if (!event.isPrimary || event.button !== 0) return;
        activePointer = event.pointerId;
        canvas.setPointerCapture(activePointer);
        setTargetFromPointer(event);
    });
    canvas.addEventListener("pointermove", event => {
        if (event.pointerId === activePointer) setTargetFromPointer(event);
    });
    canvas.addEventListener("lostpointercapture", event => {
        if (event.pointerId === activePointer) activePointer = null;
    });

    new ResizeObserver(draw).observe(canvas);
    return {
        update(nextScene) {
            scene = nextScene;
            draw();
        },
    };
}
