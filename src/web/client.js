// SPDX-License-Identifier: Apache-2.0
// 改编自 vr-teleop-kit 的 client.js。modi_vr_teleop 贡献者移除了视频流并调整了头显通信、跟随状态和按键提示。

(() => {
  const $ = (id) => document.getElementById(id);
  const connPill = $("conn-pill"), calibPill = $("calib-pill");
  const wsStateEl = $("ws-state"), clutchEl = $("clutch-state");
  const sentEl = $("sent"), recvEl = $("recv"), rttEl = $("rtt");
  const timingFields = [
    ["input-hz", "input_hz"], ["servo-hz", "servo_hz"],
    ["input-jitter", "input_jitter_ms"], ["servo-jitter", "servo_jitter_ms"],
    ["input-age", "input_age_ms"], ["servo-age", "servo_input_age_ms"],
  ].map(([id, key]) => [$(id), key]);
  const log = $("log"), enterBtn = $("enter-vr");
  const calibBtn = $("calibrate"), clearCalibBtn = $("clear-calib");
  const calibStateEl = $("calib-state"), calibResult = $("calib-result");
  const showAxesToggle = $("show-axes-toggle");

  // ---- Latency measurement mode (opt-in: ?latency=1, or ?latency=<hz>) ----
  // Continuously pings the relay — *including during a VR session* — and
  // aggregates the round-trip time, so you can compare transports (USB vs LAN)
  // under real teleop load. RTT is measured on this device's clock (no clock
  // sync needed); one-way transport ≈ RTT/2. Stats print to the debug rail and
  // are refreshed locally every 2 seconds. Off by
  // default — normal use keeps the 1 Hz idle ping below.
  const _latParam = new URL(location.href).searchParams.get("latency");
  const LAT_ON = _latParam !== null && _latParam !== "0" && _latParam !== "false";
  const LAT_HZ = Math.max(1, Math.min(50, parseFloat(_latParam) || 10));  // ?latency=20 → 20 Hz
  const LAT_WIN = 200;            // rolling sample window
  const _latBuf = [];            // recent RTT samples (ms)
  const _latPush = (rtt) => {
    if (!LAT_ON) return;
    _latBuf.push(rtt);
    if (_latBuf.length > LAT_WIN) _latBuf.shift();
  };
  const _latStats = () => {
    if (!_latBuf.length) return null;
    const s = _latBuf.slice().sort((a, b) => a - b);
    const pct = (p) => s[Math.min(s.length - 1, Math.floor(p * s.length))];
    return {
      n: s.length,
      mean: s.reduce((a, b) => a + b, 0) / s.length,
      p50: pct(0.5), p95: pct(0.95), min: s[0], max: s[s.length - 1],
    };
  };
  const _latFmt = (st) =>
    `latency[${location.host}] n=${st.n} mean=${st.mean.toFixed(1)} p50=${st.p50.toFixed(1)} `
    + `p95=${st.p95.toFixed(1)} min=${st.min.toFixed(1)} max=${st.max.toFixed(1)} ms `
    + `(one-way≈${(st.p50 / 2).toFixed(1)})`;

  const debugLink = $("debug-link"), debugClose = $("debug-close");
  const recalibLink = $("recalib-link"), recalibClose = $("recalib-close");
  const recalibModal = $("recalib-modal");
  const canvas = $("xr-canvas");

  // ---- Surface toggles ----
  // Debug rail is a session-persisting side panel (operators may keep it open
  // for the log). Calibration is a transient modal — open it, recalibrate,
  // close it. No persistence for the modal; debug-rail state is in
  // localStorage so it survives reloads during a debugging session.
  const DEBUG_OPEN_KEY = "vrteleop:debug_open_v1";
  const setDebugOpen = (open) => {
    document.body.classList.toggle("show-debug", open);
    debugLink.classList.toggle("active", open);
    try { localStorage.setItem(DEBUG_OPEN_KEY, open ? "1" : "0"); } catch (_) {}
  };
  const setRecalibOpen = (open) => {
    document.body.classList.toggle("show-recalib", open);
    recalibModal.setAttribute("aria-hidden", open ? "false" : "true");
  };
  const readSetting = (key) => {
    try { return localStorage.getItem(key); } catch (_) { return null; }
  };
  setDebugOpen(readSetting(DEBUG_OPEN_KEY) === "1");
  debugLink.addEventListener("click", () => setDebugOpen(!document.body.classList.contains("show-debug")));
  debugClose.addEventListener("click", () => setDebugOpen(false));
  recalibLink.addEventListener("click", () => setRecalibOpen(true));
  recalibClose.addEventListener("click", () => setRecalibOpen(false));
  // Close modals by clicking the backdrop (outside the card) or pressing Esc.
  recalibModal.addEventListener("click",  (e) => { if (e.target === recalibModal)  setRecalibOpen(false); });
  window.addEventListener("keydown", (e) => {
    if (e.key !== "Escape") return;
    setRecalibOpen(false);
  });

  // Aggregate UI state: the pill reflects whichever signal is worst.
  // wsState: "connecting" | "open" | "closed" | "error"
  // xrState: "checking" | "ready" | "in-session" | "calibrating" | "unsupported"
  const ui = { robotReady: null, robotError: 0, wsState: "connecting", xrState: "checking", engaged: false };
  // Bind a real session to an explicit launch on the current socket.
  let realControl = false, realSocket = null, enabledArms = "", homeArms = "", robotModel = null, gripperEnabled = false;
  const realNotice = $("real-mode");
  const refreshPill = () => {
    let cls = "", text = "";
    if (ui.wsState === "closed" || ui.wsState === "error") {
      cls = "err"; text = ui.wsState === "error" ? "connection error" : "disconnected";
    } else if (ui.xrState === "unsupported") {
      cls = "warn"; text = "WebXR not supported";
    } else if (ui.xrState === "calibrating") {
      cls = "ok"; text = "手腕标定中";
    } else if (ui.xrState === "in-session") {
      cls = "ok"; text = ui.engaged ? "in VR · ENGAGED" : "in VR";
    } else if (ui.wsState === "open" && ui.xrState === "ready") {
      cls = ui.robotReady === false ? "warn" : "ok";
      text = ui.robotReady === false ? (ui.robotError === -303002 ? "Press sticks in VR to return home" : "Waiting for robot") : "ready";
    } else {
      cls = ""; text = "connecting…";
    }
    connPill.className = "pill" + (cls ? " " + cls : "");
    connPill.textContent = text;
    wsStateEl.textContent = ui.wsState;
    const real = realControl;
    realNotice.textContent = real
      ? "真机 " + (enabledArms || "未授权") + (gripperEnabled ? " · 侧握＋扳机控制夹爪 · " : " · 夹爪已禁用 · ") +
        (homeArms ? homeArms + "可回位，松开两侧握键并等停稳后按下对应摇杆，再按或侧握取消"
                  : "摇杆回位已禁用") : "";
    if (ui.xrState === "ready") {
      enterBtn.disabled = ui.wsState !== "open" || !robotModel ||
        (real && (!ui.robotReady || !enabledArms));
      enterBtn.textContent = real ? "开始真机遥操作 · " + enabledArms : "Start Teleop";
    }
  };
  refreshPill();

  // Per-hand controller-readout offset (3-vec in controller local frame).
  // WebXR gripSpace's origin is at the palm, but the operator's actual wrist
  // pivot is offset from the grip — typically backward and slightly off-axis.
  // Shifting the readout to coincide with the pivot makes pure wrist rotations
  // produce ~zero translation, to avoid spurious translation on
  // wrist twists. Default value below is a reasonable hand-tuned starting
  // point until the user runs the in-VR pivot calibration. The result
  // lives in localStorage. Legacy URL
  // override: `?offset=0.07` → applies to Z on both hands.
  const STORAGE_KEY = "vrteleop:readout_offset_v1";
  const offsetParam = parseFloat(new URL(location.href).searchParams.get("offset"));
  const fallbackZ = Number.isFinite(offsetParam) ? offsetParam : 0.05;
  const readoutOffset = { left: [0, 0, fallbackZ], right: [0, 0, fallbackZ] };

  // Quaternion (xyzw) to 3x3 rotation matrix, row-major nested arrays.
  // Same convention as rotateVecByQuat below: R · v == rotateVecByQuat(v, q).
  const quatToMat3 = (q) => {
    const [x, y, z, w] = q;
    const xx = x*x, yy = y*y, zz = z*z;
    const xy = x*y, xz = x*z, yz = y*z;
    const wx = w*x, wy = w*y, wz = w*z;
    return [
      [1 - 2*(yy + zz), 2*(xy - wz),     2*(xz + wy)],
      [2*(xy + wz),     1 - 2*(xx + zz), 2*(yz - wx)],
      [2*(xz - wy),     2*(yz + wx),     1 - 2*(xx + yy)],
    ];
  };

  // Solve M · x = v for 3-vector x via Cramer's rule. Returns {x, det}; x is
  // null if the system is too ill-conditioned to trust.
  const solve3x3 = (M, v) => {
    const [m00, m01, m02] = M[0];
    const [m10, m11, m12] = M[1];
    const [m20, m21, m22] = M[2];
    const det = m00*(m11*m22 - m12*m21)
              - m01*(m10*m22 - m12*m20)
              + m02*(m10*m21 - m11*m20);
    const tr = Math.abs(m00) + Math.abs(m11) + Math.abs(m22);
    if (!Number.isFinite(det) || Math.abs(det) < 1e-6 * Math.max(1, tr)**3) {
      return { x: null, det };
    }
    const dx = v[0]*(m11*m22 - m12*m21) - m01*(v[1]*m22 - m12*v[2]) + m02*(v[1]*m21 - m11*v[2]);
    const dy = m00*(v[1]*m22 - m12*v[2]) - v[0]*(m10*m22 - m12*m20) + m02*(m10*v[2] - v[1]*m20);
    const dz = m00*(m11*v[2] - v[1]*m21) - m01*(m10*v[2] - v[1]*m20) + v[0]*(m10*m21 - m11*m20);
    return { x: [dx/det, dy/det, dz/det], det };
  };

  // Pivot calibration: given samples of (p, R) where the wrist pivot was held
  // still, find the local-frame offset o so that p + R·o is constant. Solves
  //   o = -(Σ dRᵀ dR)⁻¹ (Σ dRᵀ dp)
  // with mean-centered dR, dp. Also returns RMS residual of the recovered
  // pivot path — small means the pivot was indeed held still.
  const MIN_CALIB_SAMPLES = 30;
  const solvePivot = (samples) => {
    const N = samples.length;
    if (N < MIN_CALIB_SAMPLES) return { ok: false, reason: `too few samples (${N})` };
    const pbar = [0, 0, 0];
    const Rbar = [[0,0,0],[0,0,0],[0,0,0]];
    for (const s of samples) {
      for (let i = 0; i < 3; i++) {
        pbar[i] += s.p[i];
        for (let j = 0; j < 3; j++) Rbar[i][j] += s.R[i][j];
      }
    }
    for (let i = 0; i < 3; i++) {
      pbar[i] /= N;
      for (let j = 0; j < 3; j++) Rbar[i][j] /= N;
    }
    const A = [[0,0,0],[0,0,0],[0,0,0]];
    const b = [0, 0, 0];
    for (const s of samples) {
      const dR = [[0,0,0],[0,0,0],[0,0,0]];
      for (let i = 0; i < 3; i++)
        for (let j = 0; j < 3; j++)
          dR[i][j] = s.R[i][j] - Rbar[i][j];
      const dp = [s.p[0]-pbar[0], s.p[1]-pbar[1], s.p[2]-pbar[2]];
      // A += dRᵀ · dR;  b += dRᵀ · dp
      for (let i = 0; i < 3; i++) {
        for (let j = 0; j < 3; j++) {
          let aij = 0;
          for (let k = 0; k < 3; k++) aij += dR[k][i] * dR[k][j];
          A[i][j] += aij;
        }
        let bi = 0;
        for (let k = 0; k < 3; k++) bi += dR[k][i] * dp[k];
        b[i] += bi;
      }
    }
    const sol = solve3x3(A, [-b[0], -b[1], -b[2]]);
    if (!sol.x) return { ok: false, reason: `ill-conditioned (det=${sol.det.toExponential(2)})` };
    const o = sol.x;
    // Residual: variance of p + R·o around its mean.
    const pivots = samples.map(s => [
      s.p[0] + s.R[0][0]*o[0] + s.R[0][1]*o[1] + s.R[0][2]*o[2],
      s.p[1] + s.R[1][0]*o[0] + s.R[1][1]*o[1] + s.R[1][2]*o[2],
      s.p[2] + s.R[2][0]*o[0] + s.R[2][1]*o[1] + s.R[2][2]*o[2],
    ]);
    const cm = [0, 0, 0];
    for (const pv of pivots) for (let i = 0; i < 3; i++) cm[i] += pv[i] / N;
    let sumSq = 0;
    for (const pv of pivots) {
      const dx = pv[0]-cm[0], dy = pv[1]-cm[1], dz = pv[2]-cm[2];
      sumSq += dx*dx + dy*dy + dz*dz;
    }
    const rms = Math.sqrt(sumSq / N);
    return { ok: true, o, rms, n: N };
  };

  // Rotate vector v by quaternion q (xyzw form) — standard formula:
  //   v' = v + 2·qw·(q × v) + 2·(q × (q × v)),  q here = vector part.
  const rotateVecByQuat = (v, q) => {
    const [qx, qy, qz, qw] = q;
    const [vx, vy, vz] = v;
    const c1x = qy * vz - qz * vy;
    const c1y = qz * vx - qx * vz;
    const c1z = qx * vy - qy * vx;
    const c2x = qy * c1z - qz * c1y;
    const c2y = qz * c1x - qx * c1z;
    const c2z = qx * c1y - qy * c1x;
    return [
      vx + 2 * qw * c1x + 2 * c2x,
      vy + 2 * qw * c1y + 2 * c2y,
      vz + 2 * qw * c1z + 2 * c2z,
    ];
  };

  let sent = 0, recv = 0;
  const append = (msg) => {
    const line = document.createElement("div");
    line.textContent = `${new Date().toLocaleTimeString()}  ${msg}`;
    log.prepend(line);
    while (log.childElementCount > 30) log.removeChild(log.lastChild);
  };

  const fmt3 = (v) => `(${v[0].toFixed(4)}, ${v[1].toFixed(4)}, ${v[2].toFixed(4)})`;
  // 当前生效的偏移与最近一次尝试的结果分开显示，重试失败不会清空已有标定。
  function showCalibrationResult(text, ok = false) {
    calibResult.textContent = text;
    calibResult.className = "calib-result" + (ok ? " ok" : "");
  }
  function setCalibStatus(calibrated, saved = false) {
    const mm = (v) => v.map(x => Math.round(x * 1000)).join(", ");
    calibStateEl.textContent = calibrated
      ? `当前偏移（mm）  左 (${mm(readoutOffset.left)})  右 (${mm(readoutOffset.right)})`
      : `当前使用默认偏移，Z 方向 ${Math.round(fallbackZ * 1000)} mm`;
    calibStateEl.className = "calib-state" + (calibrated ? " ok" : "");
    calibPill.textContent = calibrated ? (saved ? "手腕已标定" : "手腕标定仅本页生效") : "手腕未标定";
    calibPill.className = "pill" + (saved ? " ok" : " warn");
    recalibLink.textContent = calibrated ? "重新标定手腕" : "手腕标定";
  }

  setCalibStatus(false);
  try {
    const stored = JSON.parse(readSetting(STORAGE_KEY));
    const valid = v => Array.isArray(v) && v.length === 3 && v.every(Number.isFinite);
    if (valid(stored?.left) && valid(stored?.right)) {
      readoutOffset.left = stored.left;
      readoutOffset.right = stored.right;
      append(`loaded calibration: L=${fmt3(stored.left)}  R=${fmt3(stored.right)}`);
      setCalibStatus(true, true);
    }
  } catch (e) {
    append(`couldn't load calibration: ${e.message}`);
  }

  // ---- WebSocket ----
  const wsUrl = `${location.protocol === "https:" ? "wss:" : "ws:"}//${location.host}/ws?ui=1`;
  let pressureSince = null;
  let ws = null, retryDelay = 500, lastReply = 0;
  const hapticSeq = new Map();
  const lastPulse = new Map();

  // 首次连接和重连共用同一条消息路径。旧连接的回调和手柄帧不能进入新会话。
  function connect() {
    const socket = new WebSocket(wsUrl);
    ws = socket;
    pressureSince = null;
    lastReply = performance.now();
    ui.wsState = "connecting";
    refreshPill();
    socket.onopen = () => {
      if (socket !== ws) return;
      retryDelay = 500;
      lastReply = performance.now();
      hapticSeq.clear();
      lastPulse.clear();
      ui.wsState = "open";
      refreshPill();
      wsSend({ type: "ping", t_client: performance.now() });
      append("ws open · 松开握键和摇杆后重新握持");
    };
    socket.onclose = () => reconnect(socket);
    socket.onmessage = (event) => {
      if (socket !== ws) return;
      lastReply = performance.now();
      receive(event);
    };
  }

  function reconnect(socket) {
    if (socket !== ws) return;
    const wasReal = realSocket === socket;
    realControl = false; realSocket = null; enabledArms = ""; homeArms = ""; robotModel = null; gripperEnabled = false;
    // Detach first so a session end callback cannot write to the old socket.
    ws = null;
    socket.close();
    if (wasReal && xrSession && !calibration) xrSession.end().catch(() => {});
    ui.wsState = "closed";
    ui.robotReady = null;
    ui.engaged = false;
    clutchEl.textContent = "idle";
    for (const [element] of timingFields) element.textContent = "—";
    refreshPill();
    append("连接中断，正在重试。若持续失败，请刷新页面检查配对。");
    setTimeout(connect, retryDelay);
    retryDelay = Math.min(5000, retryDelay * 2);
  }

  // Only the diagnostic readouts are throttled. Handle every control state,
  // permission change, haptic sequence and RTT sample as it arrives.
  let lastReadout = -Infinity;
  function receive(e) {
    recv++;
    const displayTime = performance.now();
    const paint = displayTime - lastReadout >= 100;
    if (paint) {
      lastReadout = displayTime;
      recvEl.textContent = recv;
      sentEl.textContent = sent;
    }
    try {
      const data = JSON.parse(e.data);
      const t = data.echo && data.echo.t_client;
      if (typeof t === "number") {
        const rtt = performance.now() - t;
        if (paint) rttEl.textContent = rtt.toFixed(1);
        _latPush(rtt);            // feed the latency-mode aggregator (no-op when off)
      }
      if (data.type === "ik_state") {
        if (robotModel !== data.robot || realControl !== (data.real_control === true) ||
            gripperEnabled !== (data.gripper_enabled === true)) {
          if (robotModel !== null) { reconnect(ws); return; }
          robotModel = data.robot;
          realControl = data.real_control === true;
          enabledArms = data.left_enabled && data.right_enabled ? "双臂" :
            data.left_enabled ? "左臂" : data.right_enabled ? "右臂" : "";
          homeArms = data.left_home_enabled && data.right_home_enabled ? "双臂" :
            data.left_home_enabled ? "左臂" : data.right_home_enabled ? "右臂" : "";
          gripperEnabled = data.gripper_enabled === true;
          buttonHints = null;
          refreshPill();
        }
        if (ui.robotReady !== data.ready || ui.robotError !== data.error) {
          ui.robotReady = data.ready; ui.robotError = data.error; refreshPill();
        }
        const eng = !!data.engaged;
        if (eng !== ui.engaged) { ui.engaged = eng; refreshPill(); }
        if (paint) {
          for (const [element, key] of timingFields) {
            const value = data[key];
            element.textContent = Number.isFinite(value) && value >= 0 ? value.toFixed(2) : "—";
          }
        }
        const clutch = data.braking ? "制动中" : data.returning ? "回位中" : data.target_rejected ? "Adjust pose" : (eng ? "ENGAGED" : "idle");
        if (clutchEl.textContent !== clutch) clutchEl.textContent = clutch;
        for (const side of ["left", "right"]) {
          const tracking = paint && $(side + "-tracking");
          const lost = data[side + "_lost_frames"];
          if (tracking) {
            tracking.parentElement.hidden = !(lost > 0);
            if (lost > 0) {
              const state = data[side + "_tracking_lost"] ? "跟踪暂缺" :
                data[side + "_tracking_timeout"] ? "上次跟踪超时" : "上次缺失";
              tracking.textContent = `${state} ${lost} 帧，${data[side + "_lost_ms"]} ms · ${data[side + "_lost_reason"]}`;
            }
          }
          const seq = data[side + "_haptic_seq"];
          if (!Number.isSafeInteger(seq)) continue;
          const previous = hapticSeq.get(side);
          hapticSeq.set(side, seq);
          if (previous === undefined || seq <= previous || calibration ||
              ui.xrState !== "in-session" || xrSession?.visibilityState !== "visible") continue;
          const now = performance.now();
          if (now - (lastPulse.get(side) ?? -Infinity) < 350) continue;
          lastPulse.set(side, now);
          pulseControllers(xrSession, 0.8, 90, side);
        }
      }
    } catch {}
  }

  connect();
  // Wi-Fi 突然中断时浏览器可能长时间不触发 close。
  setInterval(() => {
    if (ws && performance.now() - lastReply > 5000) reconnect(ws);
  }, 1000);

  // Never queue a "latest" pose in JS. Send every XR frame including button
  // edges. bufferedAmount covers browser backlog only, not packets in flight.
  // At 72 Hz even a brief Wi-Fi stall can queue 4 KiB. Keep transmitting
  // button edges through transient backlog, but bound the age and size.
  const maxQueuedBytes = 16 * 1024;
  const wsSend = (obj) => {
    const socket = ws;
    if (socket?.readyState !== WebSocket.OPEN) return;
    const queued = socket.bufferedAmount;
    const now = performance.now();
    if (queued <= 4096) pressureSince = null;
    else if (pressureSince === null) pressureSince = now;
    const congested = queued >= maxQueuedBytes ||
      (pressureSince !== null && now - pressureSince >= 150);
    // A close handshake may wait behind pending writes. End tracking explicitly
    // first. The server watchdog stays independent of both messages.
    if (congested) obj = { type: "xr_frame", controllers: {}, viewer: null };
    if (obj.type === "xr_frame" && realSocket === socket) {
      obj.robot = robotModel;
      obj.real_control = true;
      obj.gripper_control = gripperEnabled;
      if (homeArms) obj.stick_home = true;
    }
    try {
      socket.send(JSON.stringify(obj));
      sent++;
    } catch {
      reconnect(socket);
      return;
    }
    if (congested) {
      reconnect(socket);
      append("浏览器发送队列积压，已退出跟随。请检查头显无线网络。");
    }
  };

  // Heartbeat ping. Normal: 1 Hz, idle-only (keeps the RTT widget live on the
  // launcher). Latency mode (?latency=1): ping at LAT_HZ even during a VR
  // session so RTT is sampled under teleop load, with a rolling-stats report
  // to the debug rail every 2 s.
  if (LAT_ON) {
    append(`latency mode: pinging ${LAT_HZ} Hz (incl. in VR), reporting every 2 s`);
    setInterval(() => wsSend({ type: "ping", t_client: performance.now() }), 1000 / LAT_HZ);
    setInterval(() => {
      const st = _latStats();
      if (!st) return;
      append(_latFmt(st));
    }, 2000);
  } else {
    setInterval(() => { if (!xrSession || calibration) wsSend({ type: "ping", t_client: performance.now() }); }, 1000);
  }

  // ---- WebXR ----
  let xrSession = null, xrRefSpace = null, gl = null;
  let xrMode = null;  // "immersive-ar" (passthrough) or "immersive-vr"

  // 标定使用独立的沉浸会话，头显内的交互由手柄驱动。
  let calibration = null, calibrationPanel = null;

  if (!navigator.xr) {
    ui.xrState = "unsupported"; refreshPill();
    enterBtn.textContent = "WebXR unavailable";
    append("WebXR API missing");
  } else {
    (async () => {
      // Prefer AR (passthrough) so the operator can see the real robot.
      for (const m of ["immersive-ar", "immersive-vr"]) {
        try { if (await navigator.xr.isSessionSupported(m)) { xrMode = m; break; } } catch {}
      }
      if (xrMode) {
        ui.xrState = "ready"; refreshPill();
        if (calibBtn) calibBtn.disabled = false;
      } else {
        ui.xrState = "unsupported"; refreshPill();
      }
    })();
  }

  enterBtn.addEventListener("click", async () => {
    if (xrSession) { await xrSession.end(); return; }
    if (!robotModel || enterBtn.disabled) return;
    realSocket = realControl ? ws : null;
    try {
      gl = canvas.getContext("webgl2", { xrCompatible: true });
      if (!gl) throw new Error("WebGL2 unavailable");
      xrSession = await navigator.xr.requestSession(xrMode, { optionalFeatures: ["local-floor"] });
      xrSession.updateRenderState({ baseLayer: new XRWebGLLayer(xrSession, gl) });
      xrRefSpace = await xrSession.requestReferenceSpace("local-floor")
        .catch(() => xrSession.requestReferenceSpace("local"));
      xrSession.addEventListener("visibilitychange", () => {
        buttonHints?.reset();
        if (xrSession && xrSession.visibilityState !== "visible")
          wsSend({type: "xr_frame", controllers: {}, viewer: null});
      });
      xrSession.addEventListener("end", () => {
        buttonHints?.reset();
        xrSession = null; xrRefSpace = null;
        wsSend({type: "xr_frame", controllers: {}, viewer: null});
        ui.xrState = xrMode ? "ready" : "unsupported"; ui.engaged = false; refreshPill();
        realSocket = null;
        if (calibBtn) calibBtn.disabled = !xrMode;
        append("xr session ended");
      });
      ui.xrState = "in-session"; refreshPill();
      enterBtn.textContent = "Stop Teleop";
      append("xr session started");
      try {
        buttonHints ??= createButtonHints();
      } catch (err) {
        append(`button hints unavailable: ${err.message}`);
      }
      xrSession.requestAnimationFrame(onXRFrame);
    } catch (err) {
      realSocket = null;
      append(`xr error: ${err.message}`);
      console.error(err);
    }
  });

  // ---- Wrist-pivot calibration ----
  const CALIB_HOLD_MS = 1000;
  const CALIB_PREP_MS = 3000;
  const CALIB_DIRECTION_MS = 5000;
  const prepSeconds = CALIB_PREP_MS / 1000;
  const turnSeconds = CALIB_DIRECTION_MS / 1000;
  const CALIB_TRACKING_GAP_MS = 500;
  const CALIB_GRIP_THRESHOLD = 0.7;
  const CALIB_RESIDUAL_MAX = 0.015;   // 15mm RMS — anything larger probably means the arm moved
  const CALIB_OFFSET_MAX   = 0.20;    // sanity cap; real wrist offset is a few cm

  $("calib-timing").textContent = `每次转腕前有 ${prepSeconds} 秒准备时间。短振后开始，每个方向转动 ${turnSeconds} 秒。`;

  // 标定时双手振动，跟随时仅提示参与指令的手柄。振动失败不影响位姿上报。
  const pulseControllers = (session, intensity, durationMs, side = null) => {
    if (!session) return;
    for (const src of session.inputSources) {
      if (side && src.handedness !== side) continue;
      const gp = src.gamepad;
      if (!gp) continue;
      try {
        const actuator = gp.hapticActuators?.[0];
        const pulse = actuator?.pulse
          ? actuator.pulse(intensity, durationMs)
          : gp.vibrationActuator?.playEffect?.("dual-rumble", {
              duration: durationMs, strongMagnitude: intensity, weakMagnitude: intensity,
            });
        pulse?.catch?.(() => {});
      } catch (_) {}
    }
  };

  function checkCalibration(hand, samples) {
    const fit = solvePivot(samples);
    if (!fit.ok) {
      append(`${hand} pivot fit failed: ${fit.reason}`);
      return { label: samples.length < MIN_CALIB_SAMPLES ? "样本不足" : "转动方向不足" };
    }
    const error = (fit.rms * 1000).toFixed(1);
    append(`${hand} pivot offset=${fmt3(fit.o)} RMS=${error}mm n=${fit.n}`);
    if (!Number.isFinite(fit.rms) || fit.rms > CALIB_RESIDUAL_MAX)
      return { label: "手腕移动过大" };
    if (fit.o.some(v => !Number.isFinite(v) || Math.abs(v) > CALIB_OFFSET_MAX))
      return { label: "偏移过大" };
    return { label: `通过  ${error} mm`, offset: fit.o, ok: true };
  }

  function finishCalibration(samples) {
    const left = checkCalibration("left", samples.left);
    const right = checkCalibration("right", samples.right);
    if (!left.ok || !right.ok) {
      return { left, right, title: "标定未通过",
        detail: "稳住前臂，手腕原地向两个方向来回转动" };
    }
    // 只有双手均通过才一起更新。浏览器禁用存储时仍可在当前页面使用。
    readoutOffset.left = left.offset;
    readoutOffset.right = right.offset;
    let saved = false;
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify(readoutOffset));
      saved = true;
    } catch (e) {
      append(`couldn't save calibration: ${e.message}`);
    }
    setCalibStatus(true, saved);
    return { left, right, ok: true, saved,
      title: saved ? "标定完成，已保存" : "标定完成，仅本页生效",
      detail: saved ? "松开侧握键，返回首页后可开始遥操作" : "浏览器保存失败，刷新页面后需重新标定" };
  }

  function createCalibration(session) {
    let samples = null, result = null, heldSince = null, lastTracked = null;
    let elapsed = 0, paused = false, requireRelease = false, previous = {};
    let preparing = false, horizontal = false;
    const hands = ["left", "right"];

    function showResult(verdict) {
      result = verdict;
      samples = null;
      if (session.visibilityState === "visible") pulseControllers(session, 1.0, 400);
      const summary = verdict.ok ? verdict.title :
        `${verdict.title}，左手${verdict.left.label}，右手${verdict.right.label}。原设置保留`;
      showCalibrationResult(summary, verdict.saved);
      append(summary);
    }

    function interrupt(detail, left = "已中断", right = "已中断") {
      showResult({ title: "采集已中断", detail, left: { label: left }, right: { label: right } });
    }

    session.addEventListener("visibilitychange", () => {
      previous = {};
      heldSince = null;
      if (samples && session.visibilityState !== "visible")
        interrupt("保持标定画面可见，再按 X 重试");
    });

    function update(time, frame, layer) {
      if (session.visibilityState !== "visible") return;
      const viewer = frame.getViewerPose(xrRefSpace);
      const poses = {}, buttons = {};
      for (const src of session.inputSources) {
        if (!hands.includes(src.handedness) || !src.gamepad || src.hand) continue;
        buttons[src.handedness] = src.gamepad.buttons;
        if (!src.gripSpace) continue;
        const pose = frame.getPose(src.gripSpace, xrRefSpace);
        if (pose && !pose.emulatedPosition) poses[src.handedness] = pose.transform;
      }

      // 只认新按下的按键。进入标定、恢复追踪或显示结果时，长按不会触发操作。
      const keys = { a: buttons.right?.[4]?.pressed, b: buttons.right?.[5]?.pressed,
                     x: buttons.left?.[4]?.pressed };
      const prev = previous;
      previous = keys;
      const pressed = k => keys[k] && prev[k] === false;
      if (result ? pressed("a") : pressed("b")) {
        session.end();
        return;
      }
      if (result && pressed("x")) {
        result = null;
        showCalibrationResult("");
        heldSince = null;
        requireRelease = true;
      }

      const tracked = hand => !!poses[hand] && !!buttons[hand]?.[1];
      const gripped = hand => buttons[hand]?.[1]?.value >= CALIB_GRIP_THRESHOLD;
      const ready = !!viewer && hands.every(tracked);
      if (!result && !samples) {
        if (ready && !hands.some(gripped)) requireRelease = false;
        if (!requireRelease && ready && hands.every(gripped)) heldSince ??= time;
        else heldSince = null;
        if (heldSince !== null && time - heldSince >= CALIB_HOLD_MS) {
          samples = { left: [], right: [] };
          elapsed = 0;
          paused = false;
          preparing = true;
          horizontal = false;
          lastTracked = time;
        }
      }

      if (samples) {
        // 只收双手同帧的原始握把位姿，追踪中断或帧长时间停顿时放弃本轮。
        if (time - lastTracked > CALIB_TRACKING_GAP_MS) {
          const state = hand => tracked(hand) ? "已中断" : "追踪丢失";
          interrupt("让两个手柄保持在头显前方，再按 X 重试", state("left"), state("right"));
        } else if (!ready) {
          paused = true;
        } else {
          if (!paused) elapsed += time - lastTracked;
          paused = false;
          lastTracked = time;
          // 每次换阶段都从当前显示帧开始计时，留足准备时间。准备和回正时不采样。
          if (preparing && elapsed >= CALIB_PREP_MS) {
            preparing = false;
            elapsed = 0;
            pulseControllers(session, 1.0, 200);
          } else if (!preparing && elapsed >= CALIB_DIRECTION_MS) {
            if (horizontal) {
              showResult(finishCalibration(samples));
            } else {
              horizontal = true;
              preparing = true;
              elapsed = 0;
            }
          }
          if (samples && !preparing) {
            for (const hand of hands) {
              const pose = poses[hand];
              samples[hand].push({ p: xyz(pose.position), R: quatToMat3(xyzw(pose.orientation)) });
            }
          }
        }
      }
      if (!viewer) return;

      const status = hand => {
        if (!tracked(hand)) return { label: "未追踪" };
        if (samples) return { label: "已追踪", ok: true };
        if (requireRelease) return gripped(hand) ? { label: "请松开" } : { label: "已松开", ok: true };
        if (gripped(hand)) return { label: "已握紧", ok: true };
        return { label: "等待握紧" };
      };
      let screen;
      if (result) {
        screen = { ...result, step: 3, progress: result.ok ? 1 : 0 };
      } else if (samples) {
        const base = horizontal ? 0.5 : 0;
        if (preparing) {
          screen = { step: horizontal ? 2 : 1, preparing: true, progress: base,
            title: horizontal ? "暂停，准备左右转腕" : "准备上下转腕",
            detail: horizontal ? "前臂保持不动，手腕回正，等短振再转" : "稳住前臂，等短振后再开始转动",
            remaining: CALIB_PREP_MS - elapsed };
        } else {
          screen = { step: 2, progress: base + 0.5 * elapsed / CALIB_DIRECTION_MS,
            title: horizontal ? "双手左右转腕" : "双手上下转腕",
            detail: horizontal ? "手腕中心不动，长振后查看结果" : `手腕中心不动，稍后暂停 ${prepSeconds} 秒换方向`,
            remaining: CALIB_DIRECTION_MS - elapsed };
        }
      } else {
        const holding = heldSince !== null;
        const duration = holding ? time - heldSince : 0;
        screen = { step: 1, progress: duration / CALIB_HOLD_MS,
          title: requireRelease ? "先松开两个侧握键" : holding ? "保持握紧，准备开始" : "同时握紧两个侧握键",
          detail: requireRelease ? "松开后重新握紧 1 秒，开始下一轮标定" : `用中指按住 1 秒，进入 ${prepSeconds} 秒准备倒计时`,
          remaining: holding ? CALIB_HOLD_MS - duration : 0 };
      }
      if (!result && !ready) {
        screen.title = "请将手柄移到视野内";
        screen.detail = samples ? "计时暂停，请让头显看到双手" : "轻动手柄唤醒，确保头显能看到双手";
      }
      screen.left ??= status("left");
      screen.right ??= status("right");
      calibrationPanel.draw(viewer, layer, screen);
    }
    return { update };
  }

  clearCalibBtn.addEventListener("click", () => {
    try { localStorage.removeItem(STORAGE_KEY); } catch (_) {}
    readoutOffset.left = [0, 0, fallbackZ];
    readoutOffset.right = [0, 0, fallbackZ];
    setCalibStatus(false);
    showCalibrationResult("");
  });

  function endCalibration() {
    if (!calibResult.textContent) showCalibrationResult("已取消标定，原设置保留");
    calibration = null;
    xrSession = null;
    xrRefSpace = null;
    ui.xrState = xrMode ? "ready" : "unsupported";
    refreshPill();
    calibBtn.disabled = !xrMode;
    if (!xrMode) enterBtn.disabled = true;
    clearCalibBtn.disabled = false;
  }

  function calibrationError(err) {
    append(`calibration error: ${err.message}`);
    showCalibrationResult("无法显示标定界面，请检查 VR 权限并重新打开页面");
    calibrationPanel = null;
    if (xrSession) xrSession.end();
    else endCalibration();
  }

  calibBtn.addEventListener("click", async () => {
    if (xrSession || !xrMode) return;
    calibBtn.disabled = enterBtn.disabled = clearCalibBtn.disabled = true;
    setRecalibOpen(false);
    showCalibrationResult("");
    try {
      gl = canvas.getContext("webgl2", { xrCompatible: true });
      if (!gl) throw new Error("WebGL2 unavailable");
      const session = await navigator.xr.requestSession(xrMode, { optionalFeatures: ["local-floor"] });
      xrSession = session;
      session.addEventListener("end", endCalibration);
      session.updateRenderState({ baseLayer: new XRWebGLLayer(session, gl) });
      const space = await session.requestReferenceSpace("local-floor")
        .catch(() => session.requestReferenceSpace("local"));
      if (xrSession !== session) return;
      xrRefSpace = space;
      calibrationPanel ??= createCalibrationPanel();
      calibration = createCalibration(session);
      ui.xrState = "calibrating";
      refreshPill();
      session.requestAnimationFrame(onXRFrame);
    } catch (err) {
      calibrationError(err);
    }
  });

  const xyz = (v) => [v.x, v.y, v.z];
  const xyzw = (v) => [v.x, v.y, v.z, v.w];

  // ---- Debug overlay toggle ----
  // Gates the per-controller readout-point balls drawn in onXRFrame (see
  // "Debug balls" below). Toggleable in the Debug section; persisted in
  // localStorage. URL param `?axes=1` is a one-shot override (handy for
  // shared links) — the "axes" naming is legacy from the old axis-triad
  // overlay, kept so stored prefs and shared links keep working. Default
  // OFF — operators shouldn't see the overlay during normal teleop.
  const AXES_KEY = "vrteleop:show_axes_v1";
  const axesParam = new URL(location.href).searchParams.get("axes");
  let showAxes = axesParam != null
    ? axesParam !== "0"
    : (readSetting(AXES_KEY) === "1");
  showAxesToggle.checked = showAxes;
  showAxesToggle.addEventListener("change", () => {
    showAxes = showAxesToggle.checked;
    try { localStorage.setItem(AXES_KEY, showAxes ? "1" : "0"); } catch (_) {}
  });

  // Multiply two 4×4 column-major matrices (Float32Array(16)).
  const mat4Mul = (a, b) => {
    const o = new Float32Array(16);
    for (let c = 0; c < 4; c++)
      for (let r = 0; r < 4; r++) {
        let s = 0;
        for (let k = 0; k < 4; k++) s += a[r + k*4] * b[k + c*4];
        o[r + c*4] = s;
      }
    return o;
  };

  // 4×4 column-major from position [x,y,z] and quaternion [x,y,z,w].
  const mat4FromPosQuat = (p, q) => {
    const [x, y, z, w] = q;
    return new Float32Array([
      1 - 2*(y*y + z*z), 2*(x*y + w*z),     2*(x*z - w*y),     0,
      2*(x*y - w*z),     1 - 2*(x*x + z*z), 2*(y*z + w*x),     0,
      2*(x*z + w*y),     2*(y*z - w*x),     1 - 2*(x*x + y*y), 0,
      p[0],              p[1],              p[2],              1,
    ]);
  };
  const createProgram = (vs, fs) => {
    const prog = gl.createProgram();
    const attach = (type, src) => {
      const shader = gl.createShader(type);
      gl.shaderSource(shader, src);
      gl.compileShader(shader);
      gl.attachShader(prog, shader);
      gl.deleteShader(shader);
    };
    attach(gl.VERTEX_SHADER, vs);
    attach(gl.FRAGMENT_SHADER, fs);
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
      const error = gl.getProgramInfoLog(prog);
      gl.deleteProgram(prog);
      throw new Error(error);
    }
    return prog;
  };

  // 头部坐标系中的双眼面板，画布每像素对应面板上的 1 mm。
  function createHeadPanel(atlas, rowCount = 1) {
    const prog = createProgram(`#version 300 es
      uniform mat4 uMvp;
      uniform float uRow, uY;
      out vec2 uv;
      void main() {
        vec2 p = vec2(gl_VertexID & 1, gl_VertexID >> 1);
        uv = vec2(p.x, (uRow + 1.0 - p.y) / ${rowCount}.0);
        vec2 xy = (p - 0.5) * vec2(${(atlas.width / 1000).toFixed(3)}, ${(atlas.height / rowCount / 1000).toFixed(3)}) + vec2(0.0, uY);
        gl_Position = uMvp * vec4(xy, -1.25, 1.0);
      }`, `#version 300 es
      precision highp float;
      uniform sampler2D uAtlas;
      uniform float uAlpha;
      in vec2 uv;
      out vec4 color;
      void main() {
        color = texture(uAtlas, uv);
        color.a *= uAlpha;
      }`);
    const mvp = gl.getUniformLocation(prog, "uMvp");
    const row = gl.getUniformLocation(prog, "uRow");
    const y = gl.getUniformLocation(prog, "uY");
    const alpha = gl.getUniformLocation(prog, "uAlpha");
    const texture = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, atlas.width, atlas.height, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);

    function upload() {
      gl.bindTexture(gl.TEXTURE_2D, texture);
      gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, gl.RGBA, gl.UNSIGNED_BYTE, atlas);
    }

    function drawRow(index, offset, opacity = 1) {
      gl.uniform1f(row, index);
      gl.uniform1f(y, offset);
      gl.uniform1f(alpha, opacity);
      gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    }

    function draw(viewer, layer, drawEye) {
      gl.useProgram(prog);
      gl.bindTexture(gl.TEXTURE_2D, texture);
      gl.enable(gl.BLEND);
      gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
      try {
        for (const view of viewer.views) {
          const rect = layer.getViewport(view);
          gl.viewport(rect.x, rect.y, rect.width, rect.height);
          const eyeFromHead = mat4Mul(view.transform.inverse.matrix, viewer.transform.matrix);
          gl.uniformMatrix4fv(mvp, false, mat4Mul(view.projectionMatrix, eyeFromHead));
          drawEye(drawRow);
        }
      } finally {
        gl.disable(gl.BLEND);
      }
    }
    return { draw, upload };
  }

  function createCalibrationPanel() {
    const surface = document.createElement("canvas");
    const w = surface.width = 980, h = surface.height = 476;
    const ctx = surface.getContext("2d");
    const panel = createHeadPanel(surface);
    const white = "#f8fbff", muted = "#bdd0e5", green = "#6becbf", amber = "#ffca71";
    let previous = "";

    function box(x, y, width, height, r, color) {
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.roundRect(x, y, width, height, r);
      ctx.fill();
    }
    function text(value, x, y, size, color, align = "left") {
      ctx.font = `bold ${size}px system-ui, "Noto Sans CJK SC", sans-serif`;
      ctx.textAlign = align;
      ctx.textBaseline = "middle";
      ctx.fillStyle = color;
      ctx.fillText(value, x, y);
    }
    function hand(name, status, x, color) {
      box(x, 276, 436, 86, 18, "#1d3048");
      text(name, x + 24, 317, 35, color);
      text(status.label, x + 412, 317, 35, status.ok ? green : amber, "right");
    }
    function paint(s, timer) {
      const done = s.step === 3;
      const accent = done ? (s.ok ? green : amber) : s.preparing ? amber : "#75ddff";
      ctx.clearRect(0, 0, w, h);
      box(2, 2, w - 4, h - 4, 36, "rgba(10, 20, 36, 0.96)");
      text("手腕标定", 42, 54, 36, white);
      ["1  准备", "2  采集", "3  结果"].forEach((name, i) => {
        const x = 560 + 150 * i, active = s.step === i + 1;
        if (active) box(x - 74, 24, 148, 60, 30, accent);
        text(name, x, 53, 32, active ? "#0a1424" : muted, "center");
      });
      text(s.title, 42, 138, 54, done ? accent : white);
      if (timer) text(`${timer} 秒`, 938, 138, 50, accent, "right");
      text(s.detail, 42, 206, 38, muted);
      box(42, 246, 896, 12, 6, "#30445f");
      if (s.progress) box(42, 246, 896 * s.progress, 12, 6, accent);
      if (s.step === 2) box(486, 243, 8, 18, 4, white);
      hand("左手", s.left, 42, "#62e1ef");
      hand("右手", s.right, 502, amber);
      if (done) {
        text(s.ok ? "双手通过" : "原设置保留", 42, 415, 36, accent);
        text("左 X  重试", 620, 415, 36, white, "right");
        text("右 A  返回", 938, 415, 36, white, "right");
      } else {
        const hint = s.preparing ? "准备中  ·  暂不采集" :
          s.step === 1 ? `先上下，再左右  ·  各 ${turnSeconds} 秒` : `采集进度  ${Math.floor(s.progress * 100)}%`;
        text(hint, 42, 415, 36, accent);
        text("右 B  取消", 938, 415, 36, white, "right");
      }
    }
    function draw(viewer, layer, screen) {
      // 准备时按整秒倒数，采集和握键时精确到 0.1 秒。静止时复用同一纹理。
      const timer = screen.preparing ? Math.ceil(screen.remaining / 1000) :
        screen.remaining ? (Math.ceil(screen.remaining / 100) / 10).toFixed(1) : "";
      const key = [screen.step, screen.title, screen.detail, screen.left.label, screen.right.label, timer].join("|");
      if (key !== previous) {
        paint(screen, timer);
        panel.upload();
        previous = key;
      }
      panel.draw(viewer, layer, drawRow => drawRow(0, -0.07));
    }
    return { draw };
  }

  // 沉浸模式不显示普通网页元素。进入遥操作时把所有提示画到一张纹理，
  // 按键时只选取对应行。左右眼共用头部坐标系下的同一块提示牌。
  let buttonHints = null;
  function createButtonHints() {
    const keys = [], rows = [], active = [];
    for (const side of ["left", "right"]) {
      const left = side === "left";
      const add = (index, name, action, blocked) => {
        const row = rows.length;
        rows.push({ left, name, action });
        if (blocked) rows.push({ left, name, action: blocked });
        keys.push({ side, index, row, blocked, down: null });
      };
      const real = realControl;
      const enabled = enabledArms === "双臂" || enabledArms === (left ? "左臂" : "右臂");
      add(0, "扳机", enabled && gripperEnabled ? "控制夹爪" : "夹爪已禁用");
      add(1, "侧握键", enabled ? (real ? "真机跟随" : "按住跟随") : "此臂已禁用");
      const canHome = enabled && (homeArms === "双臂" || homeArms === (left ? "左臂" : "右臂"));
      if (real && canHome) add(3, "按下摇杆", "回位 / 再按取消", "先松开双侧握键");
      else if (!canHome) add(3, "按下摇杆", "回位已禁用");
      else add(3, "按下摇杆", "请求回位", "先松开双侧握键");
      add(4, left ? "X 键" : "A 键", enabled ? "按住精细操作" : "此臂已禁用");
      add(5, left ? "Y 键" : "B 键", "未绑定");
    }

    const atlas = document.createElement("canvas");
    const width = 704, height = 112;
    atlas.width = width;
    atlas.height = height * rows.length;
    const ctx = atlas.getContext("2d");
    ctx.textBaseline = "middle";
    ctx.textAlign = "center";
    const box = (x, y, w, h, r, color) => {
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.roundRect(x, y, w, h, r);
      ctx.fill();
    };
    rows.forEach(({ left, name, action }, i) => {
      const y = i * height;
      const accent = left ? "#62e1ef" : "#ffca71";
      box(3, y + 3, width - 6, height - 6, 28, "rgba(10, 19, 34, 0.94)");
      box(19, y + 19, 126, 74, 17, accent);
      ctx.font = 'bold 40px system-ui, "Noto Sans CJK SC", sans-serif';
      ctx.fillStyle = "#0a1322";
      ctx.fillText(left ? "左手" : "右手", 82, y + 55);
      ctx.fillStyle = "#ffffff";
      ctx.fillText(name, 254, y + 55);
      ctx.fillStyle = "#586476";
      ctx.fillRect(359, y + 30, 3, 52);
      ctx.fillStyle = accent;
      ctx.fillText(action, 529, y + 55);
    });

    const panel = createHeadPanel(atlas, rows.length);
    panel.upload();

    function reset() {
      active.length = 0;
      for (const key of keys) key.down = null;
    }
    function draw(now, controllers, viewer, layer) {
      if (!viewer) return reset();
      const gripping = controllers.left?.buttons[1]?.p || controllers.right?.buttons[1]?.p;
      for (const key of keys) {
        const down = controllers[key.side]?.buttons[key.index]?.p;
        // 初次采样和追踪恢复时只记状态，长按不重复弹出。
        if (down && key.down === false) {
          const old = active.indexOf(key);
          if (old >= 0) active.splice(old, 1);
          key.showRow = key.row + (key.blocked && gripping ? 1 : 0);
          key.until = now + 1400;
          active.unshift(key);
        }
        key.down = down;
      }
      for (let i = active.length - 1; i >= 0; --i) {
        if (active[i].down == null || active[i].until <= now || i >= 3) active.splice(i, 1);
      }
      if (!active.length) return;

      panel.draw(viewer, layer, drawRow => {
        for (let i = 0; i < active.length; ++i) {
          drawRow(active[i].showRow, -0.245 - i * 0.12, Math.min(1, (active[i].until - now) / 240));
        }
      });
    }
    return { draw, reset };
  }

  // ---- Debug balls (controller readout-point markers) ----
  // The "show axes" debug overlay draws two balls per controller instead of
  // coordinate frames: RED at the raw WebXR gripSpace origin (the palm, where
  // the Quest reports the controller) and BLUE at the shifted wrist-pivot
  // point we actually stream (gripSpace origin + readoutOffset). Only the
  // position of the readout point matters here, so balls read clearer than
  // axis triads.
  //
  // Rendered as sphere-impostors: a gl.POINTS sprite shaded per-pixel as a lit
  // 3D ball (round mask + hemisphere normal + Lambert), with screen size that
  // shrinks with distance. Looks like a sphere but is robust in stereo VR —
  // no mesh winding / depth-order pitfalls, always faces the camera, always
  // draws on top (the debug pass disables depth test).
  let ballsGL = null;
  const _initBallsGL = () => {
    const vs = `attribute vec3 aPos; uniform mat4 uMvp; uniform float uSize;
                void main(){
                  vec4 clip = uMvp * vec4(aPos, 1.0);
                  gl_Position = clip;
                  gl_PointSize = clamp(uSize / max(clip.w, 0.05), 4.0, 64.0);
                }`;
    const fs = `precision mediump float; uniform vec3 uCol;
                void main(){
                  vec2 c = gl_PointCoord * 2.0 - 1.0;     // -1..1 across the sprite
                  float r2 = dot(c, c);
                  if (r2 > 1.0) discard;                  // round silhouette
                  vec3 n = vec3(c.x, -c.y, sqrt(1.0 - r2)); // hemisphere normal
                  float lit = 0.40 + 0.60 * max(0.0, dot(n, normalize(vec3(0.3, 0.5, 0.8))));
                  gl_FragColor = vec4(uCol * lit, 1.0);
                }`;
    const prog = createProgram(vs, fs);
    const vbo = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([0, 0, 0]), gl.STATIC_DRAW);
    ballsGL = {
      prog, vbo,
      aPos: gl.getAttribLocation(prog, "aPos"),
      uMvp: gl.getUniformLocation(prog, "uMvp"),
      uCol: gl.getUniformLocation(prog, "uCol"),
      uSize: gl.getUniformLocation(prog, "uSize"),
    };
  };

  // Draw one shaded ball at the origin of `modelMat` (orientation ignored).
  // `sizeAt1m` is the on-screen diameter in pixels at 1 m; the shader shrinks
  // it with distance so the ball holds a consistent real-world size.
  const _drawBallAt = (VP, modelMat, rgb, sizeAt1m = 11.0) => {
    const { prog, vbo, aPos, uMvp, uCol, uSize } = ballsGL;
    gl.useProgram(prog);
    gl.uniformMatrix4fv(uMvp, false, mat4Mul(VP, modelMat));
    gl.uniform3fv(uCol, rgb);
    gl.uniform1f(uSize, sizeAt1m);
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.enableVertexAttribArray(aPos);
    gl.vertexAttribPointer(aPos, 3, gl.FLOAT, false, 0, 0);
    gl.drawArrays(gl.POINTS, 0, 1);
  };

  function onXRFrame(time, frame) {
    if (!xrSession || frame.session !== xrSession) return;
    xrSession.requestAnimationFrame(onXRFrame);

    // Clear the framebuffer so the headset doesn't show flicker / undefined
    // image. In AR (passthrough) mode the alpha must be 0 so the camera feed
    // shows through; in VR mode use opaque dark grey.
    const layer = xrSession.renderState.baseLayer;
    gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
    if (xrMode === "immersive-ar") {
      gl.clearColor(0.0, 0.0, 0.0, 0.0);
    } else {
      gl.clearColor(0.08, 0.08, 0.10, 1.0);
    }
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

    // Debug overlay — runs regardless of clutch/calib mode. Two balls per
    // controller: RED at the raw gripSpace origin (where the Quest reads the
    // controller), BLUE at the shifted wrist-pivot point we actually stream.
    if (showAxes) {
      if (!ballsGL) _initBallsGL();
      gl.disable(gl.DEPTH_TEST);
      const vpose = frame.getViewerPose(xrRefSpace);
      if (vpose) {
        for (const view of vpose.views) {
          const vpRect = layer.getViewport(view);
          gl.viewport(vpRect.x, vpRect.y, vpRect.width, vpRect.height);
          const VP = mat4Mul(view.projectionMatrix, view.transform.inverse.matrix);
          for (const src of xrSession.inputSources) {
            if (src.handedness !== "left" && src.handedness !== "right") continue;
            const space = src.gripSpace || src.targetRaySpace;
            const pose = frame.getPose(space, xrRefSpace);
            if (!pose) continue;
            // RED: original readout (raw gripSpace origin = palm).
            _drawBallAt(VP, pose.transform.matrix, [1.0, 0.15, 0.15]);
            // BLUE: shifted readout (gripSpace origin + readoutOffset = wrist pivot).
            const q = xyzw(pose.transform.orientation);
            const off = readoutOffset[src.handedness] || [0, 0, 0];
            const offW = rotateVecByQuat(off, q);
            const wristPos = [
              pose.transform.position.x + offW[0],
              pose.transform.position.y + offW[1],
              pose.transform.position.z + offW[2],
            ];
            _drawBallAt(VP, mat4FromPosQuat(wristPos, q), [0.2, 0.45, 1.0]);
          }
        }
      }
    }

    // 标定按键与遥操作按键复用。无论处于哪一步，都不向机械臂发送标定动作。
    if (calibration) {
      try {
        calibration.update(time, frame, layer);
      } catch (err) {
        calibrationError(err);
      }
      return;
    }

    const controllers = {};
    for (const src of xrSession.inputSources) {
      if (src.handedness !== "left" && src.handedness !== "right") continue;
      const space = src.gripSpace || src.targetRaySpace;
      const pose = frame.getPose(space, xrRefSpace);
      const gp = src.gamepad;
      if (!pose) {
        // 位姿暂不可用时仍传递明确的松手，不向服务端合成位姿或握持状态。
        controllers[src.handedness] = {
          tracked: false,
          buttons: gp ? gp.buttons.map(b => ({ p: b.pressed })) : [],
        };
        continue;
      }
      const t = pose.transform;
      const orient = xyzw(t.orientation);
      const rawPos = xyz(t.position);
      // Shift the reported readout point in the controller's local frame so
      // it lines up with the operator's wrist pivot — pure wrist twists then
      // produce ~zero translation delta. Per-hand offset is set by the
      // calibration flow (or the legacy ?offset URL param as a fallback).
      const off = readoutOffset[src.handedness] || [0, 0, 0];
      const offsetWorld = rotateVecByQuat(off, orient);
      const posOut = [
        rawPos[0] + offsetWorld[0],
        rawPos[1] + offsetWorld[1],
        rawPos[2] + offsetWorld[2],
      ];
      controllers[src.handedness] = {
        emulated: !!pose.emulatedPosition,
        position: posOut,
        orientation: orient,
        // QuestProtocol reads only the trigger's analog value. Preserve
        // every button index and press/release transition for both hands.
        buttons: gp ? gp.buttons.map((b, i) =>
          i === 0 ? { p: b.pressed, v: b.value } : { p: b.pressed }) : [],
        axes:    gp ? Array.from(gp.axes) : [],
      };
    }

    // Headset pose so the server can yaw-correct the engage frame to
    // wherever the operator is currently facing.
    let viewer = null;
    const vp = frame.getViewerPose(xrRefSpace);
    if (vp) {
      const vt = vp.transform;
      viewer = {
        emulated: !!vp.emulatedPosition,
        orientation: xyzw(vt.orientation),
      };
    }

    if (xrSession.visibilityState === "visible") {
      wsSend({ type: "xr_frame", t_client: performance.now(), controllers, viewer });
      try {
        buttonHints?.draw(time, controllers, vp, layer);
      } catch (err) {
        buttonHints = null;
        append(`button hints disabled: ${err.message}`);
      }
    }
  }
})();
