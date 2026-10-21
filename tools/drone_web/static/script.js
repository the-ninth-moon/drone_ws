/** Drone Web Control Panel — frontend logic.
 *
 * Responsibilities:
 * - SSE stream for real-time flight state
 * - press-and-hold direction buttons with touch support
 * - one-click takeoff / land buttons
 * - maintenance actions: reboot flight controller, restart VINS estimator
 * - safety zero-velocity on page unload
 */

// DOM references (populated on DOMContentLoaded)
let els = {};
// Active velocity interval ID (null when stopped).
let cmdInterval = null;
// Latest direction held so mouseleave can stop it.
let activeDir = null;
// Command publish rate (ms).
const CMD_MS = 100;
// Track whether a server-side takeoff is already in progress so we don't
// double-tap arm+takeoff when the user clicks frantically.
let takeoffBusy = false;

// -----------------------------------------------------------------------
// Initialisation
// -----------------------------------------------------------------------

document.addEventListener("DOMContentLoaded", () => {
  els = {
    connDot:    document.getElementById("conn-indicator"),
    connText:   document.getElementById("conn-text"),
    modeText:   document.getElementById("mode-text"),
    altText:    document.getElementById("alt-text"),
    armText:    document.getElementById("arm-text"),
    readyText:  document.getElementById("ready-text"),
    battText:   document.getElementById("batt-text"),
    posX:       document.getElementById("pos-x"),
    posY:       document.getElementById("pos-y"),
    posZ:       document.getElementById("pos-z"),
    btnTakeoff: document.getElementById("btn-takeoff"),
    btnLand:    document.getElementById("btn-land"),
    btnReboot:  document.getElementById("btn-reboot"),
    btnVins:    document.getElementById("btn-vins"),
    dirButtons: document.querySelectorAll(".dir-btn"),
    mapCanvas:  document.getElementById("map-canvas"),
    yawText:    document.getElementById("yaw-text"),
    goalText:   document.getElementById("goal-text"),
    mapHint:    document.getElementById("map-hint"),
  };

  initSSE();
  initDirectionButtons();
  initActionButtons();
  initMap();
  window.addEventListener("beforeunload", onBeforeUnload);
});

// -----------------------------------------------------------------------
// SSE — real-time flight state
// -----------------------------------------------------------------------

function initSSE() {
  const source = new EventSource("/api/state/stream");
  source.onmessage = (evt) => {
    try {
      const state = JSON.parse(evt.data);
      updateStatusBar(state);
      updateButtonStates(state);
    } catch (_) { /* ignore malformed frames */ }
  };
  source.onerror = () => {
    els.connDot.className = "dot disconnected";
    els.connText.textContent = "stream lost";
  };
}

function updateStatusBar(s) {
  if (s.connected) {
    els.connDot.className = "dot connected";
    els.connText.textContent = "connected";
  } else {
    els.connDot.className = "dot disconnected";
    els.connText.textContent = s.status || "disconnected";
  }
  els.modeText.textContent = s.flight_mode || "--";
  els.altText.textContent = (s.relative_altitude_m || 0).toFixed(1);
  els.armText.textContent = s.armed ? "🔓" : "🔒";
  els.armText.title = s.armed ? "armed" : "disarmed";
  els.posX.textContent = (s.position_x || 0).toFixed(2);
  els.posY.textContent = (s.position_y || 0).toFixed(2);
  els.posZ.textContent = (s.position_z || 0).toFixed(2);
  els.battText.textContent = (s.battery_voltage_v || 0).toFixed(1) + " V";
  els.battText.style.color =
    (s.battery_remaining_percent || 0) < 25 ? "#e77a7a" : "";
  els.yawText.textContent = formatHeading(s.yaw_deg || 0);
  updateReadiness(s);
  updateMapState(s);
}

function updateReadiness(s) {
  if (s.armable) {
    els.readyText.textContent = "READY";
    els.readyText.className = "ready yes";
    els.readyText.title = "PX4 preflight checks passed";
    return;
  }
  const blockers = [];
  if (!s.local_position_ok) blockers.push("local position");
  if (!s.global_position_ok) blockers.push("global position");
  if (!s.home_position_ok) blockers.push("home position");
  els.readyText.textContent = "NOT READY";
  els.readyText.className = "ready no";
  els.readyText.title = blockers.length
    ? "Waiting for: " + blockers.join(", ")
    : "PX4 preflight checks not passed";
}

function updateButtonStates(s) {
  els.btnTakeoff.disabled = !s.connected || s.in_air || !s.armable;
  els.btnLand.disabled = !s.connected || s.landed;
  els.btnReboot.disabled = !s.connected || s.in_air || s.armed;
  // VINS is independent of the flight-controller link, so a disconnected PX4
  // must not lock the estimator recovery button; only an airborne vehicle does.
  els.btnVins.disabled = Boolean(s.in_air);
}

// -----------------------------------------------------------------------
// Direction buttons — press-and-hold with mouse + touch
// -----------------------------------------------------------------------

function initDirectionButtons() {
  els.dirButtons.forEach((btn) => {
    const dir = btn.dataset.dir;
    // Mouse
    btn.addEventListener("mousedown",  (e) => { e.preventDefault(); startDir(dir); });
    btn.addEventListener("mouseup",    () => stopDir());
    btn.addEventListener("mouseleave", () => stopDir());
    // Touch
    btn.addEventListener("touchstart", (e) => { e.preventDefault(); startDir(dir); });
    btn.addEventListener("touchend",   (e) => { e.preventDefault(); stopDir(); });
  });
}

function startDir(dir) {
  // Clear any previous interval.
  if (cmdInterval) clearInterval(cmdInterval);
  activeDir = dir;
  // Highlight the button.
  highlightBtn(dir, true);
  // Send the first command immediately, then every CMD_MS.
  sendVelocity(dir);
  cmdInterval = setInterval(() => sendVelocity(dir), CMD_MS);
}

function stopDir() {
  if (cmdInterval) {
    clearInterval(cmdInterval);
    cmdInterval = null;
  }
  if (activeDir) {
    highlightBtn(activeDir, false);
    activeDir = null;
  }
  sendStop();
}

function highlightBtn(dir, on) {
  const btn = document.querySelector(`.dir-btn[data-dir="${dir}"]`);
  if (btn) {
    btn.classList.toggle("pressed", on);
  }
}

// -----------------------------------------------------------------------
// HTTP helpers
// -----------------------------------------------------------------------

function sendVelocity(dir) {
  const speed = 0.5;   // linear m/s  — could be read from a slider in future
  const yawRate = 0.5; // rad/s
  let x = 0, y = 0, z = 0, yaw = 0;
  switch (dir) {
    case "forward":  x = speed;   break;
    case "backward": x = -speed;  break;
    case "left":     y = speed;   break;
    case "right":    y = -speed;  break;
    case "up":       z = speed;   break;
    case "down":     z = -speed;  break;
    case "cw":       yaw = -yawRate; break;
    case "ccw":      yaw = yawRate;  break;
  }
  fetch("/api/velocity", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ x, y, z, yaw }),
  }).catch(() => {}); // Fire-and-forget — network hiccup is fine.
}

function sendStop() {
  fetch("/api/velocity", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ x: 0, y: 0, z: 0, yaw: 0 }),
  }).catch(() => {});
}

// -----------------------------------------------------------------------
// Action buttons
// -----------------------------------------------------------------------

function initActionButtons() {
  els.btnTakeoff.addEventListener("click", () => {
    if (takeoffBusy) return;
    takeoffBusy = true;
    els.btnTakeoff.disabled = true;
    fetch("/api/takeoff", { method: "POST" })
      .then((r) => r.json())
      .then((data) => {
        if (!data.success) {
          alert("Takeoff failed: " + data.message);
          return;
        }
        // Hold at the takeoff point so YOPO does not fly off to its configured
        // default goal before the operator picks a point on the map.
        const p = mapState.latest;
        sendGoal(p.position_x || 0, p.position_y || 0);
      })
      .catch(() => alert("Takeoff request failed — check server"))
      .finally(() => { takeoffBusy = false; });
  });

  els.btnLand.addEventListener("click", () => {
    fetch("/api/land", { method: "POST" })
      .then((r) => r.json())
      .then((data) => {
        if (!data.success) alert("Land failed: " + data.message);
      })
      .catch(() => alert("Land request failed — check server"));
  });

  els.btnReboot.addEventListener("click", () => {
    if (!confirm("Reboot the flight controller? The link will drop briefly.")) return;
    els.btnReboot.disabled = true;
    fetch("/api/reboot", { method: "POST" })
      .then((r) => r.json())
      .then((data) => {
        if (!data.success) alert("Reboot failed: " + data.message);
      })
      .catch(() => alert("Reboot request failed — check server"));
  });

  els.btnVins.addEventListener("click", () => {
    if (!confirm(
      "Restart the VINS-Fusion estimator?\n\n" +
      "External vision stops until it re-aligns on the ground."
    )) return;
    els.btnVins.disabled = true;
    fetch("/api/vins/restart", { method: "POST" })
      .then((r) => r.json())
      .then((data) => {
        if (!data.success) alert("VINS restart failed: " + data.message);
      })
      .catch(() => alert("VINS restart request failed — check server"));
  });
}

// -----------------------------------------------------------------------
// Safety
// -----------------------------------------------------------------------

function onBeforeUnload() {
  // Send zero velocity synchronously via sendBeacon so the browser waits
  // for the request before tearing down the page.
  const body = JSON.stringify({ x: 0, y: 0, z: 0, yaw: 0 });
  navigator.sendBeacon("/api/velocity", new Blob([body], { type: "application/json" }));
}

// -----------------------------------------------------------------------
// Map / YOPO goal panel
//
// A lightweight north-up top-down view of the local ENU frame.  The view is
// centred on the drone, so clicking a point sends the YOPO policy node a goal
// relative to the current position.  East is +x (right), North is +y (up).
// -----------------------------------------------------------------------

const MAP_SPAN_M = 40;   // world metres visible across the canvas width
const MAP_STEP_M = 5;    // grid spacing

const mapState = {
  latest: { position_x: 0, position_y: 0, yaw_deg: 0 },
  goal: null,
  trail: [],
};

function initMap() {
  if (!els.mapCanvas || !els.mapCanvas.getContext) return;
  fitCanvas();
  window.addEventListener("resize", fitCanvas);
  els.mapCanvas.addEventListener("click", onMapClick);
}

function fitCanvas() {
  const c = els.mapCanvas;
  const rect = c.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  c.width = Math.max(200, Math.round((rect.width || 440) * dpr));
  c.height = Math.round(c.width * 0.7);
  c.style.height = (c.height / dpr) + "px";
  drawMap();
}

function mpp() {
  return MAP_SPAN_M / els.mapCanvas.width;
}

function formatHeading(deg) {
  return deg.toFixed(0) + "\u00b0";
}

function worldToScreen(x, y, cx, cy, w, h) {
  const s = mpp();
  return [w / 2 + (x - cx) / s, h / 2 - (y - cy) / s];
}

function screenToWorld(px, py, cx, cy, w, h) {
  const s = mpp();
  return [cx + (px - w / 2) * s, cy - (py - h / 2) * s];
}

function updateMapState(s) {
  mapState.latest = s;
  const p = [s.position_x || 0, s.position_y || 0];
  const last = mapState.trail[mapState.trail.length - 1];
  if (!last || Math.hypot(p[0] - last[0], p[1] - last[1]) > 0.15) {
    mapState.trail.push(p);
    if (mapState.trail.length > 600) mapState.trail.shift();
  }
  if (els.mapHint) {
    const subs = s.goal_subscribers;
    els.mapHint.textContent = subs > 0
      ? "Click the map to send a YOPO goal \u2022 YOPO listening"
      : "Click the map to send a YOPO goal \u2022 YOPO not detected";
  }
  drawMap();
}

function drawMap() {
  const c = els.mapCanvas;
  if (!c || !c.getContext) return;
  const ctx = c.getContext("2d");
  const w = c.width, h = c.height;
  const dpr = window.devicePixelRatio || 1;
  const cx = mapState.latest.position_x || 0;
  const cy = mapState.latest.position_y || 0;

  ctx.fillStyle = "#0d1326";
  ctx.fillRect(0, 0, w, h);

  // World bounds of the current view.
  const [wxL, wyB] = screenToWorld(0, h, cx, cy, w, h);
  const [wxR, wyT] = screenToWorld(w, 0, cx, cy, w, h);

  // Grid.
  ctx.strokeStyle = "#1e2a4a";
  ctx.lineWidth = Math.max(1, dpr);
  for (let gx = Math.ceil(wxL / MAP_STEP_M) * MAP_STEP_M; gx <= wxR; gx += MAP_STEP_M) {
    const [sx] = worldToScreen(gx, 0, cx, cy, w, h);
    ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(sx, h); ctx.stroke();
  }
  for (let gy = Math.ceil(wyB / MAP_STEP_M) * MAP_STEP_M; gy <= wyT; gy += MAP_STEP_M) {
    const [, sy] = worldToScreen(0, gy, cx, cy, w, h);
    ctx.beginPath(); ctx.moveTo(0, sy); ctx.lineTo(w, sy); ctx.stroke();
  }

  // Origin axes.
  const [ox, oy] = worldToScreen(0, 0, cx, cy, w, h);
  ctx.strokeStyle = "#2f4270";
  ctx.beginPath(); ctx.moveTo(ox, 0); ctx.lineTo(ox, h); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(0, oy); ctx.lineTo(w, oy); ctx.stroke();

  // Trail.
  if (mapState.trail.length > 1) {
    ctx.strokeStyle = "#3a6ea5";
    ctx.lineWidth = 2 * dpr;
    ctx.beginPath();
    mapState.trail.forEach((p, i) => {
      const [px, py] = worldToScreen(p[0], p[1], cx, cy, w, h);
      if (i) ctx.lineTo(px, py); else ctx.moveTo(px, py);
    });
    ctx.stroke();
  }

  // Goal marker.
  if (mapState.goal) {
    const [gx, gy] = worldToScreen(mapState.goal[0], mapState.goal[1], cx, cy, w, h);
    ctx.strokeStyle = "#e7c14a";
    ctx.lineWidth = 2 * dpr;
    ctx.beginPath(); ctx.arc(gx, gy, 7 * dpr, 0, Math.PI * 2); ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(gx - 11 * dpr, gy); ctx.lineTo(gx + 11 * dpr, gy);
    ctx.moveTo(gx, gy - 11 * dpr); ctx.lineTo(gx, gy + 11 * dpr);
    ctx.stroke();
  }

  // Drone at the view centre with a heading arrow.
  const dgx = w / 2, dgy = h / 2;
  const yaw = (mapState.latest.yaw_deg || 0) * Math.PI / 180;
  const hx = Math.cos(yaw), hy = -Math.sin(yaw);
  ctx.fillStyle = "#44cc44";
  ctx.beginPath(); ctx.arc(dgx, dgy, 4 * dpr, 0, Math.PI * 2); ctx.fill();
  ctx.strokeStyle = "#44cc44";
  ctx.lineWidth = 3 * dpr;
  ctx.beginPath();
  ctx.moveTo(dgx, dgy);
  ctx.lineTo(dgx + hx * 18 * dpr, dgy + hy * 18 * dpr);
  ctx.stroke();

  // Scale bar (10 m).
  const barPx = 10 / mpp();
  ctx.strokeStyle = "#8892b0";
  ctx.lineWidth = 2 * dpr;
  ctx.beginPath();
  ctx.moveTo(10 * dpr, h - 12 * dpr);
  ctx.lineTo(10 * dpr + barPx, h - 12 * dpr);
  ctx.moveTo(10 * dpr, h - 16 * dpr); ctx.lineTo(10 * dpr, h - 8 * dpr);
  ctx.moveTo(10 * dpr + barPx, h - 16 * dpr); ctx.lineTo(10 * dpr + barPx, h - 8 * dpr);
  ctx.stroke();
  ctx.fillStyle = "#8892b0";
  ctx.font = (11 * dpr) + "px monospace";
  ctx.fillText("10 m", 10 * dpr, h - 18 * dpr);
}

function onMapClick(evt) {
  const c = els.mapCanvas;
  const rect = c.getBoundingClientRect();
  const dpr = c.width / rect.width;
  const px = (evt.clientX - rect.left) * dpr;
  const py = (evt.clientY - rect.top) * dpr;
  const cx = mapState.latest.position_x || 0;
  const cy = mapState.latest.position_y || 0;
  const [wx, wy] = screenToWorld(px, py, cx, cy, c.width, c.height);
  sendGoal(wx, wy);
}

function sendGoal(x, y) {
  mapState.goal = [x, y];
  drawMap();
  els.goalText.textContent = "goal: " + x.toFixed(1) + ", " + y.toFixed(1);
  fetch("/api/goal", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ x: x, y: y, z: 2.0 }),
  })
    .then((r) => r.json())
    .then((d) => {
      if (!d.success) {
        els.goalText.textContent = "goal failed";
      } else if ((d.subscribers || 0) <= 0) {
        els.goalText.textContent += " (YOPO not listening)";
      }
    })
    .catch(() => { els.goalText.textContent = "goal request failed"; });
}
