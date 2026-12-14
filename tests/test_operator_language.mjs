import assert from "node:assert/strict";
import { test } from "node:test";
import { diagnostic, translate } from "../src/franka_capture/operator_language.mjs";

test("operator labels and counters are localized without changing their values", () => {
  assert.equal(translate("开始录制"), "开始录制");
  assert.equal(translate("开始录制", {}, "en"), "Start Recording");
  const counts = {saved:1, target:30};
  assert.equal(translate("已保存 {saved} / {target} 条", counts), "已保存 1 / 30 条");
  assert.equal(translate("已保存 {saved} / {target} 条", counts, "en"), "Saved: 1 / 30");
});

test("Desk and return diagnostics retain device-specific details in English", () => {
  assert.equal(
    diagnostic("无法确认 FCI 状态（Desk 返回 HTTP 503）", "en"),
    "Cannot verify FCI status (Desk returned HTTP 503)"
  );
  assert.equal(
    diagnostic("J3 距起始位 49.0°，超过 45.8° 的自动回位上限", "en"),
    "J3 is 49.0° from the initial pose, exceeding the 45.8° return limit"
  );
  assert.equal(diagnostic("return to the demonstration start pose before recording", "zh-CN"),
    "开始录制前请回到示范起始位");
});
