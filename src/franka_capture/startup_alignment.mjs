import { translate as t } from "./operator_language.mjs";

// Joint origins and X rotations from libfranka's FR3 URDF, joint1 through joint7.
// The leader is drawn in the same normalized kinematic coordinates as the FR3.
const FR3_JOINTS = [
  [[0, 0, 0.333], 0],
  [[0, 0, 0], -Math.PI / 2],
  [[0, -0.316, 0], Math.PI / 2],
  [[0.0825, 0, 0], Math.PI / 2],
  [[-0.0825, 0.384, 0], -Math.PI / 2],
  [[0, 0, 0], Math.PI / 2],
  [[0.088, 0, 0], Math.PI / 2],
];
const BASE = [0, 0, 0];
const VIEWS = {
  oblique: [-Math.PI / 5, Math.PI / 7],
  front: [0, 0],
  side: [Math.PI / 2, 0],
  top: [0, Math.PI / 2],
};
const DEG = Math.PI / 180;
const CLAW = 7;
const MIN_ZOOM = 0.6;
const MAX_ZOOM = 2.8;
const colors = {leader: "#15758f", follower: "#415967", target: "#8a9faa", guide: "#ad481c"};
const add = (a, b) => a.map((value, index) => value + b[index]);
const mul = (v, s) => v.map(value => value * s);
const dot = (a, b) => a.reduce((sum, value, index) => sum + value * b[index], 0);
const fmt = n => Math.abs(n).toFixed(1);
const signed = n => (n < 0 ? "−" : "+") + fmt(n);
const jointName = i => i === CLAW ? t("夹爪手柄") : "J" + (i + 1);

function transform(frame, vector) {
  return frame.reduce((point, axis, i) => add(point, mul(axis, vector[i])), BASE);
}

function rotateX([x, y, z], angle) {
  const s = Math.sin(angle), c = Math.cos(angle);
  return [x, add(mul(y, c), mul(z, s)), add(mul(y, -s), mul(z, c))];
}

function rotateZ([x, y, z], angle) {
  const s = Math.sin(angle), c = Math.cos(angle);
  return [add(mul(x, c), mul(y, s)), add(mul(x, -s), mul(y, c)), z];
}

export function armPose(angles, opening) {
  let position = BASE, frame = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const joints = FR3_JOINTS.map(([offset, roll], i) => {
    position = add(position, transform(frame, offset));
    frame = rotateZ(rotateX(frame, roll), angles[i] * DEG);
    return {position, frame};
  });
  // Draw a stylized flange and fingers. The opening is a normalized scalar.
  const flange = add(position, mul(frame[2], 0.107));
  const gap = 0.008 + 0.044 * opening;
  const fingers = [-1, 1].map(sign => [
    add(flange, mul(frame[0], gap * sign)),
    add(flange, transform(frame, [gap * sign, 0, 0.065])),
  ]);
  return {joints, flange, fingers};
}

export function adjustment(error, limit, gripper = false) {
  const close = Math.abs(error) <= (gripper ? 2 : 1);
  return {
    direction: close ? 0 : -Math.sign(error),
    level: close ? "close" : Math.abs(error) > limit ? "over" : "within",
    label: close ? "已接近" : gripper ? (error > 0 ? "捏拢手柄" : "放开手柄")
      : error > 0 ? "往负方向转" : "往正方向转",
  };
}

export function comparisonTrend(previous, current, gripper = false) {
  const gain = Math.abs(previous) - Math.abs(current);
  if (!Number.isFinite(gain) || Math.abs(gain) < (gripper ? 0.8 : 0.35)) return "";
  return gain > 0 ? "更接近" : "更远";
}

export function alignmentDifferences(data) {
  if (!data?.leader_online) return [];
  const joints = data.target_joints_deg.map((target, i) => {
    const follower = data.return_phase === "awaiting_leader" ? data.follower_joints_deg?.[i] : null;
    return Math.abs(follower) > Math.abs(target) ? follower : target;
  });
  return [...joints, data.target_gripper_pp];
}

export function orbitView([azimuth, elevation], dx, dy) {
  const radiansPerPixel = 0.009;
  return [
    azimuth + dx * radiansPerPixel,
    Math.max(-Math.PI / 2, Math.min(Math.PI / 2, elevation - dy * radiansPerPixel)),
  ];
}

export function zoomView(scale, steps) {
  return Math.max(MIN_ZOOM, Math.min(MAX_ZOOM, scale * 1.2 ** steps));
}

function viewProjection(canvas, [a, e], zoom) {
  const horizontal = [Math.cos(a), Math.sin(a), 0];
  const vertical = [-Math.sin(a) * Math.sin(e), Math.cos(a) * Math.sin(e), Math.cos(e)];
  const verticality = Math.abs(Math.sin(e));
  const scale = 175 - 60 * verticality ** 4;
  const floor = canvas.height * (0.84 - 0.34 * verticality ** 3);
  const midX = canvas.width / 2, midY = canvas.height / 2;
  return p => [
    midX + zoom * scale * dot(p, horizontal),
    midY + zoom * (floor - midY - scale * dot(p, vertical)),
  ];
}

function stroke(ctx, points, color, width, dash = []) {
  ctx.beginPath();
  ctx.moveTo(...points[0]);
  points.slice(1).forEach(p => ctx.lineTo(...p));
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.setLineDash(dash);
  ctx.stroke();
  ctx.setLineDash([]);
}

function circle(ctx, [x, y], radius, fill) {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, 2 * Math.PI);
  ctx.fillStyle = fill;
  ctx.fill();
}

function drawPose(ctx, project, pose, color, dashed, selected) {
  const points = pose.joints.map(j => project(j.position));
  const dash = dashed ? [4, 5] : [];
  stroke(ctx, [project(BASE), ...points, project(pose.flange)], color, dashed ? 2.5 : 9, dash);
  stroke(ctx, pose.fingers.map(pair => project(pair[0])), color, dashed ? 2 : 4, dash);
  pose.fingers.forEach(pair => stroke(ctx, pair.map(project), color, dashed ? 2 : 4, dash));
  if (dashed) return;
  const labelPoints = [];
  points.forEach((point, i) => {
    const nearby = points.slice(0, i).filter(q => Math.hypot(q[0] - point[0], q[1] - point[1]) < 15);
    const [x, y] = point;
    const highlight = selected === i;
    const label = [x + 12, y - 5 - nearby.length * 14];
    labelPoints.push(label);
    circle(ctx, point, highlight ? 7 : 4.5, highlight ? colors.guide : "#ffffff");
  });
  points.forEach((point, i) => {
    const highlight = selected === i, label = labelPoints[i];
    stroke(ctx, [point, label], highlight ? colors.guide : "#b8c7cf", 1);
    ctx.font = highlight ? "bold 13px system-ui" : "12px system-ui";
    ctx.fillStyle = highlight ? colors.guide : "#344b58";
    ctx.fillText(jointName(i), ...label);
  });
}

function drawAxisArrow(ctx, project, joint, direction) {
  // Screen rotation depends on the view. Rotate in the selected joint's local XY plane.
  const {position, frame} = joint;
  const radii = [0.10, 0.125];
  const paths = radii.map(r => Array.from({length: 22}, (_, i) => {
    const t = 0.25 + direction * i * Math.PI / 31;
    return project(add(position, transform(frame, [r * Math.cos(t), r * Math.sin(t), 0])));
  }));
  const path = paths[0], tip = path.at(-1), last = path.at(-4);
  const angle = Math.atan2(tip[1] - last[1], tip[0] - last[0]);
  const wing = a => [tip[0] - 10 * Math.cos(a), tip[1] - 10 * Math.sin(a)];
  stroke(ctx, paths[1].filter((_, i) => i <= 19), "#f6e0ce", 2);
  stroke(ctx, path, colors.guide, 2.4);
  stroke(ctx, [wing(angle + 0.48), tip, wing(angle - 0.48)], colors.guide, 2.4);
}

function draw(canvas, view, zoom, measured, target, selected, direction, demo) {
  const ctx = canvas.getContext("2d");
  const project = viewProjection(canvas, view, zoom);
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.lineCap = "round";
  for (let i = -4; i <= 4; i++) {
    const v = i * 0.15, limit = 0.60;
    stroke(ctx, [[v, -limit, 0], [v, limit, 0]].map(project), "#ebf1f4", 1);
    stroke(ctx, [[-limit, v, 0], [limit, v, 0]].map(project), "#ebf1f4", 1);
  }
  circle(ctx, project(BASE), 6, "#526974");
  if (target) drawPose(ctx, project, target, colors.target, true);
  if (!measured) {
    ctx.font = "14px system-ui";
    ctx.fillStyle = "#546771";
    ctx.fillText(t("等待实时读数"), 14, 24);
    return;
  }
  const {pose, color} = measured;
  drawPose(ctx, project, pose, color, false, selected);
  if (selected < CLAW && direction) drawAxisArrow(ctx, project, pose.joints[selected], direction);
  if (demo) drawPose(ctx, project, demo, colors.guide, true);
}

export function createAlignmentPanel(root) {
  const element = id => root.querySelector("#alignment-" + id);
  const view = element("view"), guide = element("guide"), message = element("guidance");
  const title = element("title");
  const zoomIn = element("zoom-in"), zoomOut = element("zoom-out"), zoomLabel = element("zoom");
  const leader = element("leader"), follower = element("follower"), table = element("joints");
  let selected = null, feedback = null, trends = [], differences = [], animation = null;
  let camera = VIEWS.oblique, zoom = 1, drag = null;
  const rows = Array.from({length: 8}, (_, i) => {
    const row = table.insertRow();
    const button = document.createElement("button");
    button.type = "button";
    button.textContent = jointName(i);
    button.onclick = () => {
      selected = i;
      animation = null;
      render();
    };
    row.insertCell().append(button);
    return {row, button, cells: Array.from({length: 4}, () => row.insertCell())};
  });

  const latestGuide = () => {
    const limits = [feedback?.joint_limit_deg, feedback?.gripper_limit_pp];
    const scores = differences.map((e, i) => Math.abs(e) / limits[Number(i === CLAW)]);
    const active = selected ?? scores.indexOf(Math.max(...scores));
    return [active, adjustment(differences[active], limits[Number(active === CLAW)], active === CLAW)];
  };

  function render(now = performance.now()) {
    const data = feedback;
    const valid = data?.leader_online;
    const phase = data?.return_phase;
    if (title) title.textContent = t(phase ? "实时对齐动画 · 示范起始位" : "实时对齐动画 · 启动前");
    if (root.hidden || !root.open) return;
    const automaticReturn = phase === "pending" || phase === "returning";
    const [active, move] = valid ? latestGuide() : [-1, {direction: 0}];
    const target = data ? armPose(data.target_angles_deg, data.target_opening) : null;
    const leaderPose = valid ? armPose(data.leader_angles_deg, data.leader_opening) : null;
    const followerPose = data?.follower_online
      ? armPose(data.follower_angles_deg, data.follower_opening) : null;
    let demo;
    if (animation && valid) {
      const elapsed = now - animation.start;
      if (elapsed < animation.duration) {
        const fraction = Math.sin(Math.PI * Math.min(1, elapsed / animation.duration));
        const angles = [...animation.angles];
        let opening = animation.opening;
        if (animation.joint === CLAW) opening += animation.step * fraction / 100;
        else angles[animation.joint] += animation.step * fraction;
        demo = armPose(angles, opening);
      } else animation = null;
    } else animation = null;
    draw(leader, camera, zoom, leaderPose && {pose: leaderPose, color: colors.leader},
      target, active, move.direction, demo);
    draw(follower, camera, zoom, followerPose && {pose: followerPose, color: colors.follower},
      target, -1, 0, null);
    zoomLabel.value = Math.round(zoom * 100) + "%";
    zoomOut.disabled = zoom <= MIN_ZOOM;
    zoomIn.disabled = zoom >= MAX_ZOOM;
    guide.disabled = !valid || !move.direction;
    const instruction = valid ? jointName(active) + " · " + t(move.label) +
      (move.level === "over" ? " · " + t("超出对齐范围") : "") : t("等待小主臂反馈");
    if (automaticReturn) {
      message.textContent = t("大臂正在回起始位，到位后再对齐小主臂");
    } else if (animation) {
      message.textContent = t("橙色虚线正在演示 {joint} 的方向", {joint:jointName(animation.joint)});
    } else {
      message.textContent = phase === "awaiting_leader" ? t("大臂已回位") + " · " + instruction
        : phase === "failed" ? t("请遥操回起始位") + " · " + instruction : instruction;
    }
    rows.forEach(({row, button, cells}, i) => {
      const grip = i === CLAW, unit = grip ? "%" : "°";
      const targetValue = grip ? 100 * data?.target_opening : data?.target_angles_deg[i];
      const value = grip ? 100 * data?.leader_opening : data?.leader_angles_deg?.[i];
      const hint = valid ? adjustment(differences[i],
        grip ? data.gripper_limit_pp : data.joint_limit_deg, grip) : null;
      row.dataset.level = hint?.level || "";
      button.textContent = jointName(i);
      button.setAttribute("aria-pressed", String(i === active));
      cells[0].textContent = (valid ? value.toFixed(1) + unit : "—") + " / " +
        (data ? targetValue.toFixed(1) + unit : "—");
      const axisError = valid ? grip ? data.target_gripper_pp : data.target_joints_deg[i] : null;
      const followerError = phase === "awaiting_leader" && !grip
        ? data.follower_joints_deg?.[i] : null;
      cells[1].textContent = valid ? signed(axisError) + (grip ? " pp" : "°") +
        (Number.isFinite(followerError) ? " / " + t("大臂") + " " + signed(followerError) + "°" : "") +
        (hint.level === "over" ? " " + t("超限") : "") : "—";
      cells[2].textContent = hint ? t(hint.label) : "—";
      cells[3].textContent = trends[i]?.until > now ? t(trends[i].label) : "—";
    });
  }

  function setView(name) {
    camera = VIEWS[name];
    view.value = name;
    render();
  }

  function turn(dx, dy) {
    camera = orbitView(camera, dx, dy);
    view.value = "custom";
    render();
  }

  function setZoom(steps) {
    zoom = zoomView(zoom, steps);
    render();
  }

  view.onchange = () => setView(view.value);
  element("view-reset").onclick = () => {
    zoom = 1;
    setView("oblique");
  };
  zoomOut.onclick = () => setZoom(-1);
  zoomIn.onclick = () => setZoom(1);
  const arrows = {ArrowLeft: [-12, 0], ArrowRight: [12, 0], ArrowUp: [0, -12], ArrowDown: [0, 12]};
  for (const canvas of [leader, follower]) {
    canvas.addEventListener("wheel", event => {
      if (!event.deltaY) return;
      event.preventDefault();
      const pixels = event.deltaY * (event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? 100 : 1);
      setZoom(-Math.max(-2, Math.min(2, pixels / 100)));
    }, {passive: false});
    canvas.addEventListener("pointerdown", event => {
      if (drag || !event.isPrimary || event.button !== 0) return;
      canvas.setPointerCapture(event.pointerId);
      drag = {id: event.pointerId, canvas, x: event.clientX, y: event.clientY};
      canvas.classList.add("dragging");
    });
    canvas.addEventListener("pointermove", event => {
      if (drag?.canvas !== canvas || drag.id !== event.pointerId) return;
      turn(event.clientX - drag.x, event.clientY - drag.y);
      drag.x = event.clientX;
      drag.y = event.clientY;
    });
    const endDrag = event => {
      if (drag?.canvas !== canvas || drag.id !== event.pointerId) return;
      drag = null;
      canvas.classList.remove("dragging");
    };
    for (const name of ["pointerup", "pointercancel", "lostpointercapture"]) {
      canvas.addEventListener(name, endDrag);
    }
    canvas.addEventListener("keydown", event => {
      const step = arrows[event.key];
      if (!step) return;
      event.preventDefault();
      turn(...step);
    });
  }
  root.addEventListener("toggle", () => render());
  document.addEventListener("franka-language-change", () => render());
  guide.onclick = () => {
    if (!feedback?.leader_online || animation) return;
    const [joint, move] = latestGuide();
    if (!move.direction) return;
    animation = {
      joint, start: performance.now(), duration: 1600,
      angles: feedback.leader_angles_deg, opening: feedback.leader_opening,
      step: move.direction * Math.min(Math.abs(differences[joint]), 24),
    };
    function frame(now) {
      render(now);
      if (animation && root.open && !root.hidden) requestAnimationFrame(frame);
    }
    requestAnimationFrame(frame);
  };

  return data => {
    if (root.hidden && data?.return_phase) root.open = true;
    root.hidden = !data;
    if (data?.return_phase !== feedback?.return_phase) {
      differences = [];
      trends = [];
      animation = null;
    }
    feedback = data;
    const next = alignmentDifferences(data);
    const now = performance.now();
    trends = next.map((v, i) => {
      const label = comparisonTrend(differences[i], v, i === CLAW);
      return label ? {label, until: now + 1100} : trends[i];
    });
    differences = next;
    if (!differences.length) animation = null;
    render(now);
  };
}

if (typeof document !== "undefined") {
  const root = document.querySelector("[data-live-alignment]");
  if (root) {
    const update = createAlignmentPanel(root);
    async function poll() {
      if (!document.hidden) {
        try {
          const response = await fetch("/api/follow/status", {
            cache: "no-store", signal: AbortSignal.timeout(900),
          });
          const follow = response.ok ? await response.json() : null;
          update(follow?.startup_feedback ?? follow?.episode_alignment ?? null);
        } catch {
          update(null);
        }
      }
      setTimeout(poll, 250);
    }
    poll();
  }
}
