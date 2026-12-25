// SPDX-License-Identifier: Apache-2.0
// Run with node test/test_web_stream.js. No network, ROS or WebXR device.
"use strict";
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const source = fs.readFileSync(path.join(__dirname, "../src/web/client.js"), "utf8");

async function test() {
  const noop = () => {};
  const elements = new Map();
  function element(id) {
    if (!elements.has(id)) elements.set(id, {
      classList: { toggle: noop }, parentElement: {}, prepend: noop,
      addEventListener(name, callback) { this[name] = callback; },
      getContext: () => ({ bindFramebuffer: noop, clearColor: noop, clear: noop }),
    });
    return elements.get(id);
  }
  const sent = [];
  let socket, now = 12345.625, closed = false, ended = false;
  class MockSocket {
    static OPEN = 1;
    constructor(url) {
      assert.equal(url, "wss://example.invalid/ws?ui=1");
      socket = this;
      this.readyState = 1;
      this.bufferedAmount = 0;
    }
    send(text) { assert(!closed); sent.push(JSON.parse(text)); }
    close() { closed = true; this.readyState = 3; }
  }
  const inputs = ["left", "right"].map(handedness => ({
    handedness, gripSpace: handedness,
    gamepad: {
      buttons: Array.from({ length: 6 }, (_, i) =>
        ({ pressed: i === 0, touched: i === 0, value: i === 0 ? 0.625 : 0 })),
      axes: [0, 0, 0.3, -0.4],
    },
  }));
  const session = {
    visibilityState: "visible", inputSources: inputs,
    updateRenderState(state) { this.renderState = state; },
    requestReferenceSpace: async () => ({}),
    addEventListener(name, callback) { this["on" + name] = callback; },
    requestAnimationFrame(callback) { this.draw = callback; },
    async end() { ended = true; this.onend(); },
  };
  const pose = { transform: {
    position: { x: 0.125179246068, y: 1.140108419678504, z: -0.3982855081558 },
    orientation: { x: 0.124033989071, y: -0.248067978142, z: 0.372101967213, w: 0.885925636 },
  }};
  const frame = {session, getPose: () => pose, getViewerPose: () => pose};
  vm.runInNewContext(source, {
    document: {body: element("body"), getElementById: element, createElement: () => ({})},
    location: new URL("https://example.invalid/"), URL, window: {addEventListener: noop},
    performance: {now: () => now}, WebSocket: MockSocket,
    setInterval: noop, setTimeout: noop, XRWebGLLayer: class {},
    navigator: { xr: { isSessionSupported: async () => true, requestSession: async () => session } },
  });
  await new Promise(setImmediate);
  socket.onopen();
  assert.equal(sent.shift().type, "ping");
  const state = {
    type: "ik_state", robot: "test_robot", ready: true, error: 0, real_control: true,
    left_enabled: true, right_enabled: true, left_home_enabled: true, right_home_enabled: true,
    gripper_enabled: true, engaged: false, echo: {t_client: now - 4},
  };
  const reply = () => socket.onmessage({data: JSON.stringify(state)});
  reply();
  assert.equal(element("enter-vr").disabled, false);
  await element("enter-vr").click();
  // A status transition within the 100 ms diagnostics interval is immediate.
  state.engaged = true;
  reply();
  assert.equal(element("clutch-state").textContent, "ENGAGED");
  for (let i = 0; i < 72; ++i) {
    now += 1000 / 72;
    const grip = i % 3 === 0, stick = i % 3 === 1;
    inputs[0].gamepad.buttons[1].pressed = grip;
    inputs[1].gamepad.buttons[3].pressed = stick;
    session.draw(now, frame);
    assert.equal(sent.length, i + 1);
    const sample = sent[i];
    assert(sample.real_control && sample.stick_home && sample.gripper_control);
    assert.equal(sample.t_client, now);
    assert.equal(sample.controllers.left.buttons[1].p, grip);
    assert.equal(sample.controllers.right.buttons[3].p, stick);
    assert.equal(sample.controllers.left.buttons[0].v, 0.625);
    assert.deepEqual(sample.controllers.right.axes, inputs[1].gamepad.axes);
    assert.equal(sample.viewer.orientation.length, 4);
  }
  const sizes = sent.map(sample => {
    const legacy = JSON.parse(JSON.stringify(sample));
    legacy.viewer.position = Object.values(pose.transform.position);
    for (const hand of Object.values(legacy.controllers)) {
      hand.buttons = hand.buttons.map(b => ({ p: b.p, t: b.p, v: b.v ?? Number(b.p) }));
    }
    const bytes = value => Buffer.byteLength(JSON.stringify(value));
    return [bytes(legacy), bytes(sample)];
  });
  const means = [0, 1].map(k => Math.round(sizes.reduce((sum, pair) => sum + pair[k], 0) / sizes.length));
  assert(means[0] > means[1]);
  frame.getPose = () => null;
  session.draw(now, frame);
  assert.equal(sent.at(-1).controllers.left.tracked, false);
  assert.equal(sent.at(-1).controllers.left.buttons[1].p, false);
  session.visibilityState = "hidden";
  session.onvisibilitychange();
  assert.deepEqual(sent.at(-1).controllers, {});
  session.draw(now, frame);
  assert.equal(sent.length, 74);
  session.visibilityState = "visible";
  frame.getPose = () => pose;
  socket.bufferedAmount = 8192;
  session.draw(now, frame);
  assert(!closed && sent.at(-1).controllers.left);
  now += 120;
  inputs[0].gamepad.buttons[1].pressed = false;
  session.draw(now, frame);
  assert.equal(sent.at(-1).controllers.left.buttons[1].p, false);
  assert(!closed);
  socket.bufferedAmount = 0;
  now += 14;
  session.draw(now, frame);
  socket.bufferedAmount = 8192;
  now += 14;
  session.draw(now, frame);
  assert(!closed);
  now += 151;
  session.draw(now, frame);
  assert.equal(sent.length, 79);
  assert.deepEqual(sent.at(-1).controllers, {});
  assert(closed && ended);
  session.draw(now, frame);
  assert.equal(sent.length, 79);
  console.log("OK: 72/72 XR frames, button edges, missing pose, hidden, congestion stop. Synthetic JSON mean bytes", means);
}
test().catch(error => {console.error(error); process.exitCode = 1;});
