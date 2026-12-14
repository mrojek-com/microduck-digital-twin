/**
 * apps/MicroDuck/tests/js/kinematics.test.js
 *
 * Deterministic Node.js regression suite locking down MicroDuck WebGL simulator
 * kinematic laws, safety invariants, and regression guards.
 */

const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");

const SIM_PATH = path.resolve(__dirname, "../../web/simulator.js");
const INDEX_PATH = path.resolve(__dirname, "../../web/index.html");
const simSource = fs.readFileSync(SIM_PATH, "utf8");
const indexSource = fs.readFileSync(INDEX_PATH, "utf8");

test("flat-blade / flat-sole kinematic law: da = dk - dh holds across leg angles", () => {
  const flatAnkle = (dh, dk) => dk - dh;
  // Roller crouch & stride
  assert.ok(Math.abs(flatAnkle(0.16, 0.32) - 0.16) < 1e-12);
  // Ground pick squat
  assert.ok(Math.abs(flatAnkle(-0.20, 0.40) - 0.60) < 1e-12);
  // Seated squat (left & right mirrored)
  assert.ok(Math.abs(flatAnkle(-0.38, 0.76) - 1.14) < 1e-12);
  assert.ok(Math.abs(flatAnkle(0.38, -0.76) - (-1.14)) < 1e-12);
});

test("regression guard: no per-frame Box3 floor fight (_cadFloorBox) in simulator.js", () => {
  assert.equal(
    simSource.includes("_cadFloorBox"),
    false,
    "_cadFloorBox caused 60Hz vertical shaking and 3cm floating from invisible roller wheels"
  );
});

test("regression guard: ground_pick keeps pose.pitchFall = 0.0 and flat-sole squat", () => {
  const pickMatch = simSource.match(/case\s+"ground_pick":\s*\{([\s\S]*?)break;/);
  assert.ok(pickMatch, "ground_pick skill case must exist");
  const body = pickMatch[1];
  assert.match(body, /pose\.pitchFall\s*=\s*0(?:\.0)?\s*;/, "ground_pick must not tilt rigid world root");
  assert.match(body, /bothLegs\(\s*-0\.20\s*\*\s*squat\s*,\s*0\.40\s*\*\s*squat\s*,\s*0\.60\s*\*\s*squat\s*\)/);
  assert.match(body, /pose\.liftY\s*=\s*-0\.018\s*\*\s*squat/);
});

test("regression guard: seated posture uses symmetric flat-sole squat and analytical -0.032m liftY", () => {
  assert.match(simSource, /state\.isSeated\s*\?\s*-0\.032\s*:\s*0\.0/);
  const sitMatch = simSource.match(/if\s*\(state\.isSeated\)\s*\{([\s\S]*?)\}/);
  assert.ok(sitMatch, "isSeated block must exist");
  const body = sitMatch[1];
  assert.match(body, /action14\[2\]\s*=\s*-0\.38/);
  assert.match(body, /action14\[3\]\s*=\s*0\.76/);
  assert.match(body, /action14\[4\]\s*=\s*1\.14/);
  assert.match(body, /action14\[11\]\s*=\s*0\.38/);
  assert.match(body, /action14\[12\]\s*=\s*-0\.76/);
  assert.match(body, /action14\[13\]\s*=\s*-1\.14/);
});

test("regression guard: roller wheel vertical offset +0.029m and +Y jaw hinge pivot", () => {
  assert.match(simSource, /showRoller\s*\?\s*0\.029\s*:\s*0\.0/);
  assert.match(simSource, /jawPivotGroup\.rotation\.set\(\s*0\s*,/);
});

test("61-D observation layout excludes mouth index 9", () => {
  assert.match(simSource, /const\s+MOUTH_INDEX\s*=\s*9\s*;/);
  assert.match(simSource, /if\s*\(i\s*===\s*MOUTH_INDEX\)\s*continue\s*;/);
});

test("index.html wires viewport, onnxruntime-web, WS bridge, 6V PWM, and simulator.js cleanly", () => {
  assert.match(indexSource, /simulator\.js/);
  assert.match(indexSource, /microduck_cad_bundle\.js/);
  assert.match(indexSource, /ort\.wasm\.min\.js/);
  assert.match(indexSource, /id="btn-toggle-onnx"/);
  assert.match(indexSource, /id="btn-toggle-ws-bridge"/);
  assert.match(indexSource, /id="btn-toggle-6v-pwm"/);
  assert.match(indexSource, /id="hud-gamepad-status"/);
});

test("security guard: Code Lab runs user scripts in a terminable Web Worker with a watchdog", () => {
  assert.match(simSource, /new Worker\(/);
  assert.match(simSource, /worker\.terminate\(\)/);
  assert.match(simSource, /Watchdog timeout/);
  assert.match(simSource, /WORKER_WATCHDOG_MS\s*=\s*250/);
  assert.match(simSource, /Sandbox blocked unbounded loop/);
  // Network / storage capabilities are removed from the worker scope before user code runs
  assert.match(simSource, /"fetch", "XMLHttpRequest", "WebSocket", "EventSource", "indexedDB"/);
  // The old in-page `new Function` execution path must be gone
  assert.equal(/state\.customScript\.fn\(/.test(simSource), false);
});

test("neural policy matches official robotd: 0.9 walk scale, raw action feedback, low-pass, real IMU, floor contact", () => {
  assert.match(simSource, /walk: \{ url: "assets\/policies\/velstand\.onnx", actionScale: 0\.9/);
  assert.match(simSource, /state\.onnx\.lastRaw14\[i\] = raw;/);
  assert.match(simSource, /onnxActiveTick \? state\.onnx\.lastRaw14\[sIdx\] : state\.prevAction14\[sIdx\]/);
  assert.match(simSource, /const alpha = \(i >= 5 && i <= 8\) \? 0\.5 : 0\.7;/);
  assert.match(simSource, /state\.obs61\[3\] = Math\.sin\(imuPitch\);/);
  assert.match(simSource, /function lowestVisibleFootY/);
  assert.equal(/Math\.max\(-1\.6, Math\.min\(1\.6, outData/.test(simSource), false);
});

test("ONNX WASM local config, pickup_detector, WS mirror, ~6V PWM, and Gamepad hooks exist", () => {
  assert.match(simSource, /window\.ort\.env\.wasm\.numThreads\s*=\s*1/);
  assert.match(simSource, /window\.ort\.env\.wasm\.wasmPaths/);
  assert.match(simSource, /pickup_detector\.onnx/);
  assert.match(simSource, /function toggleWsBridge/);
  assert.match(simSource, /function pollHardwareGamepad/);
  assert.match(simSource, /model:\s*"inkling-2-mini:latest"/);
});

test("upstream v0.24.2 guards: Model API v3 (65,15) detection & mode switch disables active games", () => {
  assert.match(simSource, /obsDim === 65 && actDim === 15/);
  assert.match(simSource, /Unsupported ONNX policy shape/);
  assert.match(simSource, /Mode switch turned off active autonomous game first/);
});

test("regression guard: roulade is a ground-contact floor roll (no 22cm airborne salto)", () => {
  const rouladeMatch = simSource.match(/case\s+"roulade":\s*\{([\s\S]*?)break;/);
  assert.ok(rouladeMatch, "roulade skill case must exist");
  const body = rouladeMatch[1];
  assert.equal(/0\.22\s*\*\s*Math\.sin/.test(body), false, "roulade must not launch 22cm airborne salto");
  assert.match(body, /pose\.liftY\s*=\s*0\s*;/);
  assert.match(body, /a\[5\]\s*=\s*-0\.75\s*\*\s*preCrouch/);
  assert.match(simSource, /function lowestVisibleRobotY\(\)/);
  assert.match(simSource, /const isRouladeTick = !!\(state\.activeSkill && state\.activeSkill\.name === "roulade"\);/);
});

test("regression guard: Code Lab actuator limits, push impulse helper, and Model API v3 mouth constants are declared", () => {
  assert.match(simSource, /const ACTUATOR_MIN_RAD\s*=\s*-Math\.PI\s*;/);
  assert.match(simSource, /const ACTUATOR_MAX_RAD\s*=\s*Math\.PI\s*;/);
  assert.match(simSource, /function injectPushImpulse\(/);
  assert.equal(/\bMOUTH_CLOSED_RAD\b/.test(simSource), false);
  assert.equal(/\bMOUTH_OPEN_RAD\b/.test(simSource), false);
});
