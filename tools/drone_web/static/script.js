/** Drone Web Control Panel — frontend logic.
 *
 * Responsibilities:
 * - SSE stream for real-time flight state
 * - press-and-hold direction buttons with touch support
 * - one-click takeoff / land buttons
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
    dirButtons: document.querySelectorAll(".dir-btn"),
  };

  initSSE();
  initDirectionButtons();
  initActionButtons();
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
  updateReadiness(s);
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
        if (!data.success) alert("Takeoff failed: " + data.message);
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
