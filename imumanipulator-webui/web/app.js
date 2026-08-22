/* IMUManipulator Web UI — frontend logic. */

"use strict";

// ---------------------------------------------------------------------------
//  Charts
// ---------------------------------------------------------------------------

const AXIS_SERIES = [
  { id: "x", label: "X", color: "#4fc3f7" },
  { id: "y", label: "Y", color: "#ffb74d" },
  { id: "z", label: "Z", color: "#aed581" },
];
const FUSION_SERIES = [
  { id: "A", label: "Fusion A", color: "#82b1ff" },
  { id: "B", label: "Fusion B", color: "#ff8a80" },
];

// Charts
const RAW_GYRO_SERIES = [
  { id: "x", label: "X", color: "#4fc3f7" },
  { id: "y", label: "Y", color: "#ffb74d" },
  { id: "z", label: "Z", color: "#aed581" },
];

const charts = {
  accel: new TSChart(document.getElementById("chart-accel"),
    { series: AXIS_SERIES, windowS: 15, fullWindow: true, yLabel: "°/s²", title: "" }),
  vel: new TSChart(document.getElementById("chart-vel"),
    { series: AXIS_SERIES, windowS: 15, fullWindow: true, yLabel: "°/s" }),
  disp: new TSChart(document.getElementById("chart-disp"),
    { series: AXIS_SERIES, windowS: 15, fullWindow: true, yLabel: "°" }),
  roll: new TSChart(document.getElementById("chart-roll"),
    { series: FUSION_SERIES, windowS: 15, yLabel: "°" }),
  pitch: new TSChart(document.getElementById("chart-pitch"),
    { series: FUSION_SERIES, windowS: 15, yLabel: "°" }),
  yaw: new TSChart(document.getElementById("chart-yaw"),
    { series: FUSION_SERIES, windowS: 15, yLabel: "°" }),
  rawAccel: new TSChart(document.getElementById("chart-raw-accel"),
    { series: AXIS_SERIES, windowS: 15, yLabel: "g", yMin: -20, yMax: 20 }),
  rawGyro: new TSChart(document.getElementById("chart-raw-gyro"),
    { series: RAW_GYRO_SERIES, windowS: 15, yLabel: "dps", yMin: -2000, yMax: 2000 }),
};

const imuT0 = { base: null };

function imuRelT(t_ms) {
  if (imuT0.base === null || t_ms < imuT0.base - 5000) imuT0.base = t_ms;
  return (t_ms - imuT0.base) / 1000;
}

// ---------------------------------------------------------------------------
//  REST helpers
// ---------------------------------------------------------------------------

async function api(method, url, body) {
  const opts = { method, headers: {} };
  if (body !== undefined) {
    opts.headers["Content-Type"] = "application/json";
    opts.body = JSON.stringify(body);
  }
  const resp = await fetch(url, opts);
  const data = await resp.json().catch(() => ({}));
  if (!resp.ok) throw new Error(data.detail || `${method} ${url} → ${resp.status}`);
  return data;
}

function toast(msg, isError) {
  let el = document.getElementById("toast");
  if (!el) {
    el = document.createElement("div");
    el.id = "toast";
    document.body.appendChild(el);
  }
  el.textContent = msg;
  el.className = isError ? "show error" : "show";
  clearTimeout(el._t);
  el._t = setTimeout(() => el.classList.remove("show", "error"), 5000);
}

const $ = (id) => document.getElementById(id);

// ---------------------------------------------------------------------------
//  State
// ---------------------------------------------------------------------------

let lastState = null;

function applyState(st) {
  lastState = st;
  const chip = (id, text, cls) => {
    const el = $(id);
    el.textContent = text;
    el.className = "chip " + (cls || "");
  };

  // Sync the keep-motors checkbox from server config (unless the user is mid-change).
  const keep = $("chk-keep-motors");
  if (st.config && keep && !keep.dataset.busy) {
    keep.checked = st.config.disable_on_complete === false;
  }

  if (st.serial.connected) chip("chip-serial", `Serial: ${st.serial.port}`, "ok");
  else if (st.serial.discovering) chip("chip-serial", "Serial: discovering…", "busy");
  else chip("chip-serial", "Serial: disconnected", "off");

  if (st.imu.connected) {
    const m = st.imu.mode && st.imu.mode !== "unknown" ? ` (${st.imu.mode})` : "";
    const r = st.imu.recording ? " · REC" : "";
    chip("imu", `IMU: ${st.imu.host}:${st.imu.port}${m}${r}`, "ok");
  } else {
    chip("imu", "IMU: disconnected", "off");
  }

  chip("chip-state", `State: ${st.app_state}`, st.app_state === "ERROR" ? "err" : "");
  if (st.job.error) chip("chip-state", `State: ERROR — ${st.job.error}`, "err");

  // Zero status
  $("zero-status").textContent = st.zeroed ? "✓ device zeroed — ready" : "";

  // Mode dropdown + gauges
  if (st.imu.connected && st.imu.mode && st.imu.mode !== "unknown") {
    $("sel-imu-mode").value = st.imu.mode;
  }
  $("g-mode").textContent = st.imu.mode ?? "—";
  $("g-rec").textContent = st.imu.recording ? "●" : "—";
  if (st.imu.recording) $("g-rec").style.color = "#ff5252";
  else $("g-rec").style.color = "";

  // Show IMU-raw charts only in single mode.
  const single = st.imu.mode === "single";
  $("raw-accel-panel").hidden = !single;
  $("raw-gyro-panel").hidden = !single;

  // Job progress
  const j = st.job;
  if (j.loaded) {
    $("job-bar").style.width = Math.round(j.progress * 100) + "%";
    $("job-progress-text").textContent =
      `${j.done_count}/${j.segments_total} moves · est ${j.estimated_duration_s ?? "?"} s`;
  } else {
    $("job-bar").style.width = "0%";
    $("job-progress-text").textContent = "";
  }
}

function updateDiagGauges(d) {
  if (typeof d.bat_mv === "number") {
    $("g-bat").textContent = (d.bat_mv / 1000).toFixed(2) + " V";
  }
  if (typeof d.ina_v_mv === "number" && d.ina_v_mv > 0) {
    $("g-ina-v").textContent = (d.ina_v_mv / 1000).toFixed(2) + " V";
  }
  if (typeof d.ina_i_ua === "number") {
    $("g-ina-i").textContent = (d.ina_i_ua / 1000).toFixed(1) + " mA";
  }
  if (typeof d.ina_p_mw === "number") {
    $("g-ina-p").textContent = d.ina_p_mw.toFixed(1) + " mW";
  }
  if (typeof d.ping_ms === "number") {
    $("g-ping").textContent = d.ping_ms + " ms";
  }
}

// ---------------------------------------------------------------------------
//  WebSocket
// ---------------------------------------------------------------------------

let ws = null;

function wsConnect() {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  ws = new WebSocket(`${proto}//${location.host}/ws`);
  ws.onmessage = (e) => {
    const msg = JSON.parse(e.data);
    switch (msg.type) {
      case "state": applyState(msg.payload); break;
      case "log": appendLog(msg.payload); break;
      case "telem": {
        const p = msg.payload;
        charts.disp.append(p.t, p.pos);
        charts.vel.append(p.t, p.vel);
        charts.accel.append(p.t, p.acc);
        break;
      }
      case "imu": {
        const p = msg.payload;
        const t = imuRelT(p.t_ms);
        if (p.eulerA) {
          charts.roll.append(t, [p.eulerA[0], p.eulerB ? p.eulerB[0] : null]);
          charts.pitch.append(t, [p.eulerA[1], p.eulerB ? p.eulerB[1] : null]);
          charts.yaw.append(t, [p.eulerA[2], p.eulerB ? p.eulerB[2] : null]);
        }
        if (p.diag) { updateDiagGauges(p.diag); }
        break;
      }
      case "imu_raw": {
        const p = msg.payload;
        // Downsample to chart cadence (~50 Hz source, chart is 15 s window).
        const t = imuRelT(p.t_us / 1000);
        charts.rawAccel.append(t, p.a);
        charts.rawGyro.append(t, p.g);
        break;
      }
    }
  };
  ws.onclose = () => setTimeout(wsConnect, 1500);
  ws.onerror = () => ws.close();
}

// ---------------------------------------------------------------------------
//  Log view
// ---------------------------------------------------------------------------

const LOG_COLORS = {
  cmd: "cmd", error: "error", banner: "banner", estop: "error",
  group_done: "ok", final_positions: "ok", motor_zeroed: "ok",
  motor_enabled: "ok", group_start: "info", exec: "dim", start: "dim",
  done: "dim", imu: "imu",
};

function appendLog(p) {
  const log = $("log");
  const div = document.createElement("div");
  div.className = "log-line " + (LOG_COLORS[p.type] || "");
  const ts = typeof p.device_ts_ms === "number"
    ? fmtDeviceTs(p.device_ts_ms) : (p.ts || "");
  div.textContent = `${ts}  ${p.raw}`;
  log.appendChild(div);
  while (log.childElementCount > 2000) log.removeChild(log.firstChild);
  if ($("chk-autoscroll").checked) log.scrollTop = log.scrollHeight;
}

function fmtDeviceTs(ms) {
  const s = Math.floor(ms / 1000), m = Math.floor(s / 60), h = Math.floor(m / 60);
  const pad = (n, w) => String(n).padStart(w, "0");
  return `[${pad(h % 100, 2)}:${pad(m % 60, 2)}:${pad(s % 60, 2)}.${pad(ms % 1000, 3)}]`;
}

// ---------------------------------------------------------------------------
//  Connection panel
// ---------------------------------------------------------------------------

async function refreshPorts() {
  const data = await api("GET", "/api/ports");
  const sel = $("sel-port");
  sel.innerHTML = "";
  for (const p of data.ports) {
    const opt = document.createElement("option");
    opt.value = p.device;
    opt.textContent = `${p.device} — ${p.description}`;
    sel.appendChild(opt);
  }
  if (!data.ports.length) {
    const opt = document.createElement("option");
    opt.value = "";
    opt.textContent = "(no serial ports found)";
    sel.appendChild(opt);
  }
}

// ---------------------------------------------------------------------------
//  Generator panel
// ---------------------------------------------------------------------------

async function generate() {
  const req = {
    max_speed_dps: parseFloat($("gen-speed").value),
    max_accel_dpss: parseFloat($("gen-accel").value),
    max_disp_deg: parseFloat($("gen-disp").value),
    duration_s: parseFloat($("gen-dur").value),
    seg_rate_hz: parseFloat($("gen-segrate").value),
    seed: parseInt($("gen-seed").value, 10),
  };
  try {
    const resp = await api("POST", "/api/generate", req);
    const s = resp.summary;
    $("gen-result").textContent =
      `${resp.name} — ${s.segments} arc segments, est ${s.estimated_duration_s} s, ` +
      `X±${s.per_axis_max_deg[0]}° Y±${s.per_axis_max_deg[1]}° Z±${s.per_axis_max_deg[2]}°`;
    toast(`Generated ${resp.name}`);
    // Auto-load the freshly generated job.
    await loadJob(resp.name);
    showPreview(resp.sim.profile);
  } catch (e) {
    toast(e.message, true);
  }
}

function showPreview(profile) {
  if (!profile || !profile.t || !profile.t.length) return;
  charts.disp.setStatic({ t: profile.t, series: profile.pos });
  charts.vel.setStatic({ t: profile.t, series: profile.vel });
  charts.accel.clear();
}

// ---------------------------------------------------------------------------
//  Job panel
// ---------------------------------------------------------------------------

async function refreshJobs() {
  const data = await api("GET", "/api/jobs");
  const ul = $("job-list");
  ul.innerHTML = "";
  for (const j of data.jobs) {
    const li = document.createElement("li");
    li.textContent = `${j.name} (${(j.size / 1024).toFixed(1)} kB)`;
    li.addEventListener("click", () => loadJob(j.name).catch(e => toast(e.message, true)));
    ul.appendChild(li);
  }
}

async function loadJob(name) {
  const resp = await api("POST", "/api/job/load", { name });
  $("job-summary").textContent =
    `Loaded ${name}: ${resp.summary.move_segments} moves, ` +
    `est ${resp.summary.estimated_duration_s} s, ` +
    `X ${resp.summary.per_axis_min_deg[0]}…${resp.summary.per_axis_max_deg[0]}° · ` +
    `Y ${resp.summary.per_axis_min_deg[1]}…${resp.summary.per_axis_max_deg[1]}° · ` +
    `Z ${resp.summary.per_axis_min_deg[2]}…${resp.summary.per_axis_max_deg[2]}°`;
  showPreview(resp.summary.profile);
  toast(`Loaded ${name}`);
  refreshJobs().catch(() => {});
}

function setupDropZone() {
  const drop = $("drop");
  drop.addEventListener("dragover", e => { e.preventDefault(); drop.classList.add("over"); });
  drop.addEventListener("dragleave", () => drop.classList.remove("over"));
  drop.addEventListener("drop", async e => {
    e.preventDefault();
    drop.classList.remove("over");
    const file = e.dataTransfer.files[0];
    if (!file) return;
    try {
      const content = await file.text();
      const resp = await api("POST", "/api/job/upload", { name: file.name, content });
      $("job-summary").textContent = `Loaded ${file.name}`;
      showPreview(resp.summary.profile);
      toast(`Uploaded ${file.name}`);
      refreshJobs().catch(() => {});
    } catch (err) {
      toast(err.message, true);
    }
  });
  $("file-input").addEventListener("change", async e => {
    const file = e.target.files[0];
    if (!file) return;
    try {
      const content = await file.text();
      const resp = await api("POST", "/api/job/upload", { name: file.name, content });
      $("job-summary").textContent = `Loaded ${file.name}`;
      showPreview(resp.summary.profile);
      toast(`Uploaded ${file.name}`);
      refreshJobs().catch(() => {});
    } catch (err) {
      toast(err.message, true);
    }
    e.target.value = "";
  });
}

// ---------------------------------------------------------------------------
//  Wiring
// ---------------------------------------------------------------------------

function init() {
  wsConnect();

  $("btn-refresh-ports").addEventListener("click", () => refreshPorts().catch(e => toast(e.message, true)));
  $("btn-discover").addEventListener("click", async () => {
    try {
      const resp = await api("POST", "/api/serial/discover");
      toast(`Found device: ${resp.port}`);
      $("sel-port").value = resp.port;
      refreshPorts().catch(() => {});
    } catch (e) { toast(e.message, true); }
  });
  $("btn-serial-connect").addEventListener("click", async () => {
    const port = $("sel-port").value;
    if (!port) return toast("Select a port first", true);
    try { await api("POST", "/api/serial/connect", { port }); toast(`Connected: ${port}`); }
    catch (e) { toast(e.message, true); }
  });
  $("btn-serial-disconnect").addEventListener("click", () =>
    api("POST", "/api/serial/disconnect").catch(e => toast(e.message, true)));

  $("btn-imu-connect").addEventListener("click", async () => {
    const host = $("inp-imu-host").value.trim();
    const port = parseInt($("inp-imu-port").value, 10) || 8888;
    if (!host) return toast("Enter IMU host", true);
    try { await api("POST", "/api/imu/connect", { host, port }); toast("IMU connected"); }
    catch (e) { toast(e.message, true); }
  });
  $("btn-imu-auto").addEventListener("click", async () => {
    try { await api("POST", "/api/imu/connect", { auto: true }); toast("IMU connected"); }
    catch (e) { toast(e.message, true); }
  });
  $("btn-imu-disconnect").addEventListener("click", () =>
    api("POST", "/api/imu/disconnect").catch(e => toast(e.message, true)));

  $("btn-generate").addEventListener("click", () => generate().catch(e => toast(e.message, true)));
  $("btn-zero").addEventListener("click", async () => {
    $("zero-status").textContent = "enabling + zeroing…";
    try {
      await api("POST", "/api/zero");
      toast("Zeroed — home position set");
      $("zero-status").textContent = "✓ device zeroed — ready";
    } catch (e) {
      $("zero-status").textContent = "";
      toast(e.message, true);
    }
  });
  $("btn-start").addEventListener("click", async () => {
    try {
      charts.disp.clear(); charts.vel.clear(); charts.accel.clear();
      await api("POST", "/api/job/start");
      toast("Job started");
    } catch (e) { toast(e.message, true); }
  });
  $("btn-stop").addEventListener("click", () =>
    api("POST", "/api/job/stop").catch(e => toast(e.message, true)));
  $("btn-status").addEventListener("click", async () => {
    try {
      const d = await api("GET", "/api/status");
      const p = d.positions;
      $("status-result").textContent =
        `M0 ${p[0].deg ?? "?"}° · M1 ${p[1].deg ?? "?"}° · M2 ${p[2].deg ?? "?"}° ` +
        `(steps: ${p[0].steps ?? "?"}/${p[1].steps ?? "?"}/${p[2].steps ?? "?"})`;
      toast("Status queried");
    } catch (e) { toast(e.message, true); }
  });
  $("chk-keep-motors").addEventListener("change", async (e) => {
    const keep = $("chk-keep-motors");
    keep.dataset.busy = "1";
    try {
      await api("POST", "/api/config", { disable_on_complete: !e.target.checked });
      toast(keep.checked ? "Motors will stay on after job" : "Motors will disable after job");
    } catch (err) {
      toast(err.message, true);
    } finally {
      delete keep.dataset.busy;
    }
  });
  $("btn-log-clear").addEventListener("click", () => { $("log").innerHTML = ""; });

  // IMU mode + recording
  $("btn-imu-mode-apply").addEventListener("click", async () => {
    const mode = $("sel-imu-mode").value;
    const action = mode === "dual" ? "mode_dual" : "mode_single";
    try {
      await api("POST", "/api/imu/control", { action });
      toast(`Mode → ${mode}`);
    } catch (e) { toast(e.message, true); }
  });
  $("btn-rec-start").addEventListener("click", async () => {
    const marker = makeMarker();
    try {
      await api("POST", "/api/imu/control", { action: "rec_start", marker });
      $("imu-mode-status").textContent = `recording (marker=${marker})`;
      toast(`Recording started: ${marker}`);
    } catch (e) { toast(e.message, true); }
  });
  $("btn-rec-stop").addEventListener("click", async () => {
    try {
      await api("POST", "/api/imu/control", { action: "rec_stop" });
      $("imu-mode-status").textContent = "recording stopped";
      toast("Recording stopped");
    } catch (e) { toast(e.message, true); }
  });

  refreshPorts().catch(() => {});
  refreshJobs().catch(() => {});
}

/* RFC-4122 v4 UUID (browser crypto API). */
function makeMarker() {
  if (window.crypto && crypto.getRandomValues) {
    return ([1e7]+-1e3+-4e3+-8e3+-1e11).replace(/[018]/g, c =>
      (c ^ (crypto.getRandomValues(new Uint8Array(1))[0] & 15 >> c/4)).toString(16));
  }
  return "m-" + Math.random().toString(16).slice(2) + Date.now().toString(16);
}

document.addEventListener("DOMContentLoaded", init);
