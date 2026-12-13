import assert from "node:assert/strict";
import test from "node:test";

import {
  adjustment, alignmentDifferences, armPose, comparisonTrend, orbitView, zoomView,
} from "../src/franka_capture/startup_alignment.mjs";

test("FR3 origins and rotations preserve joint order and the direction of J1", () => {
  const q = [0, 0, 0, 0, 0, 0, 0];
  const open = armPose(q, 1);
  assert.deepEqual(open.joints[0].position, [0, 0, 0.333]);
  assert.ok(Math.abs(open.joints[2].position[2] - 0.649) < 1e-10);
  assert.ok(Math.abs(open.joints[3].position[0] - 0.0825) < 1e-10);
  const turned = armPose([90, ...q.slice(1)], 1);
  assert.ok(Math.abs(turned.joints[3].position[0]) < 1e-10);
  assert.ok(Math.abs(turned.joints[3].position[1] - 0.0825) < 1e-10);
  const closed = armPose(q, 0);
  assert.deepEqual(open.joints, closed.joints);
  const width = pose => Math.hypot(...pose.fingers[0][0].map((v, i) => v - pose.fingers[1][0][i]));
  assert.ok(width(open) > width(closed));
});

test("reported adjustments reduce signed joint and gripper errors", () => {
  assert.deepEqual(adjustment(50.7, 45.84), {
    direction: -1, level: "over", label: "往负方向转",
  });
  assert.deepEqual(adjustment(-69.1, 45.84), {
    direction: 1, level: "over", label: "往正方向转",
  });
  assert.equal(adjustment(-60, 50, true).label, "放开手柄");
  assert.equal(adjustment(60, 50, true).label, "捏拢手柄");
  assert.equal(adjustment(0.5, 45.84).direction, 0);
  assert.equal(comparisonTrend(-69.1, -61.5), "更接近");
  assert.equal(comparisonTrend(50.7, 55.1), "更远");
  assert.equal(comparisonTrend(50.7, 50.6), "");
});

test("orbit uses both drag axes and allows yaw through the top view", () => {
  const start = [0.6, 0.3];
  const [azimuth, elevation] = orbitView(start, 30, -20);
  assert.ok(azimuth > start[0] && elevation > start[1]);
  assert.deepEqual(orbitView(start, 0, 0), start);
  assert.equal(orbitView(start, 0, -10000)[1], Math.PI / 2);
  assert.equal(orbitView(start, 0, 10000)[1], -Math.PI / 2);
  assert.ok(orbitView([0, Math.PI / 2], 900, 0)[0] > 2 * Math.PI);
});

test("zoom steps are reversible and bounded", () => {
  assert.equal(zoomView(1, 1), 1.2);
  assert.ok(Math.abs(zoomView(zoomView(1, 1), -1) - 1) < 1e-10);
  assert.equal(zoomView(1, 100), 2.8);
  assert.equal(zoomView(1, -100), 0.6);
});

test("return handoff guides against the larger of target and follower joint errors", () => {
  const data = {
    return_phase: "awaiting_leader", leader_online: true, target_joints_deg: [-1, 4],
    follower_joints_deg: [-5, 2], target_gripper_pp: -6,
  };
  assert.deepEqual(alignmentDifferences(data), [-5, 4, -6]);
  assert.deepEqual(alignmentDifferences({...data, return_phase: "idle"}), [-1, 4, -6]);
  assert.deepEqual(alignmentDifferences({...data, leader_online: false}), []);
});
