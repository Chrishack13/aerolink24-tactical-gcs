/* ============================================================================
 * AeroLink-24 Tactical Fixed-Wing Ground Control Station Frontend
 * - Real-time WebSocket link to ESP32-S3 GCS (COM12)
 * - Military Canvas Primary Flight Display (Artificial Horizon + Tapes)
 * - Three.js Custom 3D Fixed-Wing UAV Attitude & Control Surface Twin
 * - Leaflet Tactical Moving Map with Waypoints & Flight Trail
 * - Interactive Virtual Dual-Axis Joystick + Throttle + Keyboard Flight Controls
 * - Real-time RF Throughput, LQI, RTT & 2.4 GHz Spectrum Visualizer
 * ============================================================================ */

(() => {
  const $ = (id) => document.getElementById(id);

  // ==========================================================================
  // Application State
  // ==========================================================================
  const state = {
    ws: null,
    serialConnected: false,
    port: "COM12",
    linked: false,
    armed: false,
    failsafe: false,
    mode: "DISARMED",
    pa: "LOW",
    ch: 76,

    // Telemetry from STM32 over RF
    fc: {
      roll: 0, pitch: 0, yaw: 0,
      ias: 0, alt: 0, vario: 0,
      vbat: 0, cur: 0, temp: 0,
      lat: 37.98381, lon: 23.727539, gs: 0,
      sats: 0, fix: 0, gps_source: "DR_SIM",
      loop_hz: 0, uptime: 0, sim: 1,
      rx_ok: 0, rx_err: 0, fs_cnt: 0,
      app_r: 0, app_p: 0, app_y: 0, app_t: 0, app_f: 0,
      ping_echo: 0,
    },
    lqi: 0,
    fc_lqi: 0,
    rtt_us: 0,
    tx: 0,
    ack: 0,
    crc_err: 0,
    throughput: { tx_hz: 0, ack_hz: 0, up_bps: 0, down_bps: 0, total_bps: 0 },

    // Commanded controls (sent to ESP32-S3 -> RF -> STM32)
    cmd: { r: 0, p: 0, y: 0, t: 0, f: 0 },
    dirtyControls: false,

    // History for live throughput/LQI chart
    history: {
      upBps: new Array(90).fill(0),
      downBps: new Array(90).fill(0),
      lqi: new Array(90).fill(0),
      fcLqi: new Array(90).fill(0),
    },
    scanHits: {},

    // Map
    followDrone: true,
    satMode: false,
    waypoints: [],
  };

  // ==========================================================================
  // Logging Helper
  // ==========================================================================
  function appendLog(ts, level, msg) {
    const box = $("logBox");
    const div = document.createElement("div");
    div.className = `log-line ${level || "info"}`;
    div.textContent = `[${ts}] ${msg}`;
    box.appendChild(div);
    while (box.children.length > 90) box.removeChild(box.firstChild);
    box.scrollTop = box.scrollHeight;
  }

  // ==========================================================================
  // WebSocket Connection to Python Serial Bridge
  // ==========================================================================
  function sendWs(obj) {
    if (state.ws && state.ws.readyState === WebSocket.OPEN) {
      state.ws.send(JSON.stringify(obj));
    }
  }

  function connectWs() {
    const proto = location.protocol === "https:" ? "wss" : "ws";
    const ws = new WebSocket(`${proto}://${location.host}/ws`);
    state.ws = ws;

    ws.onopen = () => {
      appendLog(utcStr(), "ok", "Connected to local GCS telemetry server");
    };

    ws.onmessage = (ev) => {
      const msg = JSON.parse(ev.data);
      if (msg.type === "init") {
        populatePorts(msg.data.ports, msg.data.port);
        updateSerialUi(msg.data.serial_connected);
        (msg.data.logs || []).forEach((l) => appendLog(l.ts, l.level, l.msg));
        if (msg.data.home) updateHomeMarker(msg.data.home.lat, msg.data.home.lon);
        if (msg.data.telem && msg.data.telem.role) applyTelemetry(msg.data.telem);
      } else if (msg.type === "telemetry") {
        applyTelemetry(msg.data);
      } else if (msg.type === "status") {
        if (msg.data.ports) populatePorts(msg.data.ports, msg.data.port);
        updateSerialUi(msg.data.serial_connected);
      } else if (msg.type === "ports") {
        populatePorts(msg.data, state.port);
      } else if (msg.type === "log") {
        appendLog(msg.data.ts, msg.data.level, msg.data.msg);
      } else if (msg.type === "scan") {
        state.scanHits = msg.data || {};
        drawSpectrumScan();
      }
    };

    ws.onclose = () => {
      updateSerialUi(false);
      setTimeout(connectWs, 1200);
    };
  }

  function populatePorts(ports, selected) {
    const sel = $("portSelect");
    const prev = selected || sel.value || state.port;
    sel.innerHTML = "";
    (ports || []).forEach((p) => {
      const opt = document.createElement("option");
      opt.value = p.device;
      opt.textContent = `${p.device} (${p.description.slice(0, 22)})`;
      if (p.device === prev) opt.selected = true;
      sel.appendChild(opt);
    });
    if (!sel.value && prev) {
      const opt = document.createElement("option");
      opt.value = prev;
      opt.textContent = prev;
      opt.selected = true;
      sel.appendChild(opt);
    }
    state.port = sel.value || prev;
  }

  function updateSerialUi(connected) {
    state.serialConnected = !!connected;
    const btn = $("btnConnect");
    if (connected) {
      btn.textContent = "DISCONNECT";
      btn.className = "btn btn-sm btn-danger";
    } else {
      btn.textContent = "CONNECT";
      btn.className = "btn btn-sm btn-emerald";
    }
  }

  // ==========================================================================
  // Telemetry Ingestion
  // ==========================================================================
  function applyTelemetry(d) {
    state.serialConnected = !!d.serial_connected;
    state.linked = d.linked === 1;
    state.lqi = d.lqi || 0;
    state.fc_lqi = d.fc_lqi || 0;
    state.rtt_us = d.rtt_us || 0;
    state.tx = d.tx || 0;
    state.ack = d.ack || 0;
    state.crc_err = d.crc_err || 0;
    state.ch = d.ch || 76;
    state.pa = d.pa || "LOW";
    if (d.throughput) state.throughput = d.throughput;

    const fc = d.fc || {};
    Object.assign(state.fc, fc);
    state.armed = fc.armed === 1;
    state.failsafe = fc.fs === 1 || !state.linked;
    state.mode = fc.mode || "NONE";

    // Push rolling history
    state.history.upBps.push(state.throughput.up_bps || 0);
    state.history.upBps.shift();
    state.history.downBps.push(state.throughput.down_bps || 0);
    state.history.downBps.shift();
    state.history.lqi.push(state.lqi);
    state.history.lqi.shift();
    state.history.fcLqi.push(state.fc_lqi);
    state.history.fcLqi.shift();

    updateDomTelemetry();
    updateMapTelemetry();
  }

  function updateDomTelemetry() {
    const fc = state.fc;

    // Top RF link badge
    const badge = $("rfLinkBadge");
    badge.className = `rf-badge ${state.linked ? "online" : "offline"}`;
    $("rfLinkText").textContent = state.linked ? "RF LINK ACTIVE" : "NO RF LINK";
    const bars = $("eqBars").children;
    const level = Math.round((state.lqi / 100) * bars.length);
    for (let i = 0; i < bars.length; i++) {
      bars[i].style.height = `${4 + i * 2}px`;
      bars[i].style.opacity = i < level ? "1" : "0.2";
    }

    // Flight mode badge
    const mb = $("flightModeBadge");
    mb.textContent = state.mode;
    mb.className = "mode-badge " + (
      state.mode === "FAILSAFE" || !state.linked ? "failsafe" :
      state.armed ? "armed" : "disarmed"
    );

    // Top metrics
    $("topThroughput").textContent = `${state.throughput.total_bps} B/s`;
    $("topRtt").textContent = state.rtt_us ? `${(state.rtt_us / 1000).toFixed(1)} ms` : "-- ms";
    $("topLqi").textContent = `${state.lqi}% / ${state.fc_lqi}%`;

    // Sensor source chip
    const sc = $("sensorSourceChip");
    if (fc.sim === 1) {
      sc.textContent = "SIM SENSORS";
      sc.className = "chip chip-amber";
    } else {
      sc.textContent = "LIVE SENSORS";
      sc.className = "chip chip-emerald";
    }

    // PFD numeric strip
    $("valRoll").textContent = `${fc.roll >= 0 ? "+" : ""}${fc.roll.toFixed(1)}°`;
    $("valPitch").textContent = `${fc.pitch >= 0 ? "+" : ""}${fc.pitch.toFixed(1)}°`;
    $("valYaw").textContent = `${String(Math.round((fc.yaw % 360 + 360) % 360)).padStart(3, "0")}°`;
    $("valIas").textContent = `${fc.ias.toFixed(1)} m/s`;
    $("valAlt").textContent = `${fc.alt.toFixed(1)} m`;
    $("valVario").textContent = `${fc.vario >= 0 ? "+" : ""}${fc.vario.toFixed(1)} m/s`;

    // 3D HUD overlays
    $("hud3dAngles").textContent =
      `R: ${fc.roll >= 0 ? "+" : ""}${fc.roll.toFixed(1)}° | P: ${fc.pitch >= 0 ? "+" : ""}${fc.pitch.toFixed(1)}° | Y: ${fc.yaw.toFixed(1)}°`;
    $("hudLoopHz").textContent = `${fc.loop_hz} Hz`;
    const af = $("hudAirframe");
    af.textContent = state.failsafe ? "FAILSAFE" : (state.armed ? "ARMED" : "NOMINAL");
    af.className = state.failsafe ? "accent-crimson" : (state.armed ? "accent-amber" : "accent-emerald");

    // Arm button & mode buttons sync
    const armBtn = $("btnArm");
    armBtn.textContent = state.armed ? "DISARM AIRCRAFT" : "ARM AIRCRAFT";
    armBtn.classList.toggle("armed", state.armed);

    // Closed-loop STM32 applied echo
    $("echoR").textContent = fc.app_r;
    $("echoP").textContent = fc.app_p;
    $("echoY").textContent = fc.app_y;
    $("echoT").textContent = fc.app_t;
    $("echoF").textContent = fc.app_f;

    // Echo dot on joystick pad
    const echoDot = $("joyEchoDot");
    const ex = 50 + (fc.app_r / 1000) * 42;
    const ey = 50 - (fc.app_p / 1000) * 42;
    echoDot.style.left = `${ex}%`;
    echoDot.style.top = `${ey}%`;

    // Throughput & RF stats
    $("bwSummary").textContent = `${state.throughput.tx_hz.toFixed(0)} / ${state.throughput.ack_hz.toFixed(0)} Hz`;
    $("upBps").textContent = `${state.throughput.up_bps} B/s`;
    $("upHz").textContent = `${state.throughput.tx_hz.toFixed(1)} pkt/s`;
    $("downBps").textContent = `${state.throughput.down_bps} B/s`;
    $("downHz").textContent = `${state.throughput.ack_hz.toFixed(1)} pkt/s`;
    $("rttMs").textContent = `${(state.rtt_us / 1000).toFixed(2)} ms`;
    $("crcErrLbl").textContent = `CRC ERR: ${state.crc_err}`;
    $("rfChInfo").textContent = `CH ${state.ch} · ${2400 + state.ch} MHz`;
    $("cntTx").textContent = state.tx;
    $("cntAck").textContent = state.ack;
    $("cntFcRx").textContent = fc.rx_ok;
    $("cntFs").textContent = fc.fs_cnt;
    $("pingResult").textContent = `PING: ${fc.ping_echo || "--"}`;

    // PA level active highlight
    const paMap = { MIN: "0", LOW: "1", HIGH: "2", MAX: "3" };
    document.querySelectorAll(".pa-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.pa === paMap[state.pa]);
    });

    // Power & Health
    $("pwrVbat").textContent = `${fc.vbat.toFixed(2)} V`;
    $("pwrCur").textContent = `${fc.cur.toFixed(2)} A`;
    $("pwrWatts").textContent = `${(fc.vbat * fc.cur).toFixed(1)} W`;
    $("pwrTemp").textContent = `${fc.temp.toFixed(1)} °C`;
    $("pwrLoop").textContent = `${(fc.loop_hz / 1000).toFixed(1)} kHz`;
    $("uptimeVal").textContent = `UP ${fc.uptime}s`;
    const pct = Math.max(0, Math.min(100, ((fc.vbat - 9.9) / (12.6 - 9.9)) * 100));
    $("pwrBarFill").style.width = `${pct.toFixed(0)}%`;
  }

  // ==========================================================================
  // 1. PRIMARY FLIGHT DISPLAY (ARTIFICIAL HORIZON + TAPES)
  // ==========================================================================
  const pfdCanvas = $("pfdCanvas");
  const pfdCtx = pfdCanvas.getContext("2d");

  function drawPFD() {
    const dpr = window.devicePixelRatio || 1;
    const rect = pfdCanvas.getBoundingClientRect();
    const W = Math.max(100, Math.floor(rect.width));
    const H = Math.max(100, Math.floor(rect.height));
    if (pfdCanvas.width !== W * dpr || pfdCanvas.height !== H * dpr) {
      pfdCanvas.width = W * dpr;
      pfdCanvas.height = H * dpr;
    }
    const ctx = pfdCtx;
    ctx.save();
    ctx.scale(dpr, dpr);

    const cx = W / 2;
    const cy = H / 2 + 8;
    const rollRad = -(state.fc.roll * Math.PI) / 180;
    const pitchPxPerDeg = 3.2;
    const pitchOff = state.fc.pitch * pitchPxPerDeg;

    // Sky & Ground (rotated by roll, shifted by pitch)
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(rollRad);

    const big = Math.max(W, H) * 2;
    const skyGrad = ctx.createLinearGradient(0, -140 + pitchOff, 0, pitchOff);
    skyGrad.addColorStop(0, "#0b3b66");
    skyGrad.addColorStop(1, "#1e6fa8");
    ctx.fillStyle = skyGrad;
    ctx.fillRect(-big, -big + pitchOff, big * 2, big);

    const gndGrad = ctx.createLinearGradient(0, pitchOff, 0, 140 + pitchOff);
    gndGrad.addColorStop(0, "#5c3b1e");
    gndGrad.addColorStop(1, "#26170b");
    ctx.fillStyle = gndGrad;
    ctx.fillRect(-big, pitchOff, big * 2, big);

    // Horizon line
    ctx.strokeStyle = "#e2f5ff";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-big, pitchOff);
    ctx.lineTo(big, pitchOff);
    ctx.stroke();

    // Pitch ladder
    ctx.strokeStyle = "rgba(226, 245, 255, 0.85)";
    ctx.fillStyle = "rgba(226, 245, 255, 0.9)";
    ctx.font = "10px 'JetBrains Mono', monospace";
    ctx.textAlign = "center";
    ctx.lineWidth = 1.2;
    for (let deg = -40; deg <= 40; deg += 5) {
      if (deg === 0) continue;
      const y = pitchOff - deg * pitchPxPerDeg;
      if (y < -H * 0.45 || y > H * 0.45) continue;
      const major = deg % 10 === 0;
      const hw = major ? 34 : 16;
      ctx.beginPath();
      if (deg < 0) ctx.setLineDash([4, 3]);
      else ctx.setLineDash([]);
      ctx.moveTo(-hw, y);
      ctx.lineTo(-8, y);
      ctx.moveTo(8, y);
      ctx.lineTo(hw, y);
      ctx.stroke();
      ctx.setLineDash([]);
      if (major) {
        ctx.fillText(Math.abs(deg).toString(), -hw - 12, y + 3);
        ctx.fillText(Math.abs(deg).toString(), hw + 12, y + 3);
      }
    }
    ctx.restore();

    // Bank angle arc
    const arcR = Math.min(W, H) * 0.37;
    ctx.save();
    ctx.translate(cx, cy);
    ctx.strokeStyle = "rgba(226, 245, 255, 0.65)";
    ctx.lineWidth = 1.3;
    ctx.beginPath();
    ctx.arc(0, 0, arcR, (-150 * Math.PI) / 180, (-30 * Math.PI) / 180);
    ctx.stroke();
    [-60, -45, -30, -15, 0, 15, 30, 45, 60].forEach((a) => {
      const r = ((a - 90) * Math.PI) / 180;
      const len = a % 30 === 0 ? 7 : 4;
      ctx.beginPath();
      ctx.moveTo(Math.cos(r) * arcR, Math.sin(r) * arcR);
      ctx.lineTo(Math.cos(r) * (arcR + len), Math.sin(r) * (arcR + len));
      ctx.stroke();
    });
    // Bank pointer triangle
    ctx.rotate(rollRad);
    ctx.fillStyle = "#10f5a0";
    ctx.beginPath();
    ctx.moveTo(0, -arcR + 1);
    ctx.lineTo(-5, -arcR + 9);
    ctx.lineTo(5, -arcR + 9);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    // Fixed Aircraft Center Bore-Sight Reticle
    ctx.strokeStyle = "#f59e0b";
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    ctx.moveTo(cx - 38, cy);
    ctx.lineTo(cx - 12, cy);
    ctx.lineTo(cx - 12, cy + 7);
    ctx.moveTo(cx + 38, cy);
    ctx.lineTo(cx + 12, cy);
    ctx.lineTo(cx + 12, cy + 7);
    ctx.stroke();
    ctx.fillStyle = "#f59e0b";
    ctx.fillRect(cx - 2.5, cy - 2.5, 5, 5);

    // Top Compass Heading Tape
    const compH = 24;
    ctx.fillStyle = "rgba(6, 10, 15, 0.8)";
    ctx.fillRect(48, 0, W - 96, compH);
    ctx.strokeStyle = "rgba(56, 189, 248, 0.35)";
    ctx.strokeRect(48, 0, W - 96, compH);

    const hdg = ((state.fc.yaw % 360) + 360) % 360;
    const pxPerDeg = 2.4;
    ctx.save();
    ctx.beginPath();
    ctx.rect(50, 0, W - 100, compH);
    ctx.clip();
    ctx.fillStyle = "#cbd5e1";
    ctx.strokeStyle = "rgba(203, 213, 225, 0.55)";
    ctx.font = "9px 'JetBrains Mono', monospace";
    ctx.textAlign = "center";
    const startDeg = Math.floor(hdg / 5) * 5 - 45;
    for (let d = startDeg; d <= startDeg + 95; d += 5) {
      const x = cx + (d - hdg) * pxPerDeg;
      const norm = ((d % 360) + 360) % 360;
      const major = norm % 15 === 0;
      ctx.beginPath();
      ctx.moveTo(x, compH);
      ctx.lineTo(x, compH - (major ? 7 : 4));
      ctx.stroke();
      if (major) {
        const lbl = norm === 0 ? "N" : norm === 90 ? "E" : norm === 180 ? "S" : norm === 270 ? "W" : String(norm).padStart(3, "0");
        ctx.fillStyle = (norm % 90 === 0) ? "#10f5a0" : "#cbd5e1";
        ctx.fillText(lbl, x, 13);
      }
    }
    ctx.restore();
    // Center heading box
    ctx.fillStyle = "#060a0f";
    ctx.fillRect(cx - 20, 2, 40, 16);
    ctx.strokeStyle = "#10f5a0";
    ctx.strokeRect(cx - 20, 2, 40, 16);
    ctx.fillStyle = "#10f5a0";
    ctx.font = "bold 10px 'JetBrains Mono', monospace";
    ctx.textAlign = "center";
    ctx.fillText(String(Math.round(hdg)).padStart(3, "0") + "°", cx, 14);

    // Left Airspeed Tape
    drawTape(ctx, 0, 26, 48, H - 30, state.fc.ias, 5, 4.5, "IAS", "#38bdf8", "left");
    // Right Altitude Tape
    drawTape(ctx, W - 48, 26, 48, H - 30, state.fc.alt, 10, 2.2, "ALT", "#10f5a0", "right");

    // Status Banner
    if (state.failsafe || !state.linked) {
      ctx.fillStyle = "rgba(239, 68, 68, 0.85)";
      ctx.fillRect(cx - 56, H - 24, 112, 18);
      ctx.fillStyle = "#ffffff";
      ctx.font = "bold 11px 'JetBrains Mono', monospace";
      ctx.textAlign = "center";
      ctx.fillText(state.linked ? "FAILSAFE" : "NO RF LINK", cx, H - 11);
    } else if (state.armed) {
      ctx.fillStyle = "rgba(245, 158, 11, 0.88)";
      ctx.fillRect(cx - 42, H - 24, 84, 18);
      ctx.fillStyle = "#080d12";
      ctx.font = "bold 11px 'JetBrains Mono', monospace";
      ctx.textAlign = "center";
      ctx.fillText("ARMED", cx, H - 11);
    }

    ctx.restore();
  }

  function drawTape(ctx, x, y, w, h, value, step, pxPerUnit, label, color, side) {
    ctx.save();
    ctx.fillStyle = "rgba(6, 10, 15, 0.72)";
    ctx.fillRect(x, y, w, h);
    ctx.strokeStyle = "rgba(56, 189, 248, 0.28)";
    ctx.strokeRect(x, y, w, h);

    ctx.beginPath();
    ctx.rect(x, y, w, h);
    ctx.clip();

    const midY = y + h / 2;
    const minVal = Math.floor((value - h / (2 * pxPerUnit)) / step) * step;
    const maxVal = value + h / (2 * pxPerUnit) + step;
    ctx.strokeStyle = "rgba(203, 213, 225, 0.5)";
    ctx.fillStyle = "#94a3b8";
    ctx.font = "9px 'JetBrains Mono', monospace";
    ctx.textAlign = side === "left" ? "right" : "left";

    for (let v = minVal; v <= maxVal; v += step) {
      const ty = midY - (v - value) * pxPerUnit;
      ctx.beginPath();
      if (side === "left") {
        ctx.moveTo(x + w, ty);
        ctx.lineTo(x + w - 6, ty);
        ctx.stroke();
        ctx.fillText(String(v), x + w - 9, ty + 3);
      } else {
        ctx.moveTo(x, ty);
        ctx.lineTo(x + 6, ty);
        ctx.stroke();
        ctx.fillText(String(v), x + 9, ty + 3);
      }
    }

    // Readout box
    ctx.fillStyle = "#05090e";
    ctx.fillRect(x + 2, midY - 10, w - 4, 20);
    ctx.strokeStyle = color;
    ctx.strokeRect(x + 2, midY - 10, w - 4, 20);
    ctx.fillStyle = color;
    ctx.font = "bold 10px 'JetBrains Mono', monospace";
    ctx.textAlign = "center";
    ctx.fillText(value.toFixed(1), x + w / 2, midY + 4);

    // Label
    ctx.fillStyle = "rgba(6, 10, 15, 0.9)";
    ctx.fillRect(x + 1, y + 1, w - 2, 13);
    ctx.fillStyle = color;
    ctx.font = "bold 9px 'JetBrains Mono', monospace";
    ctx.fillText(label, x + w / 2, y + 10);
    ctx.restore();
  }

  // ==========================================================================
  // 2. THREE.JS 3D FIXED-WING UAV DIGITAL TWIN
  // ==========================================================================
  let scene, camera, renderer, uavRoot, propGroup, coreMesh;
  let leftAileronPivot, rightAileronPivot, leftFlapPivot, rightFlapPivot, leftTailPivot, rightTailPivot;
  let bodyMat, wingMat, wireMats = [];
  let camTheta = 0.65, camPhi = 0.48, camDist = 6.2;
  let isOrbiting = false, lastMouseX = 0, lastMouseY = 0;

  function init3D() {
    const container = $("viewport3d");
    scene = new THREE.Scene();

    camera = new THREE.PerspectiveCamera(42, container.clientWidth / container.clientHeight, 0.1, 100);
    updateCameraPos();

    renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(container.clientWidth, container.clientHeight);
    container.appendChild(renderer.domElement);

    // Lighting
    scene.add(new THREE.AmbientLight(0x88b4d8, 0.85));
    const key = new THREE.DirectionalLight(0xe0f2fe, 1.35);
    key.position.set(5, 8, 6);
    scene.add(key);
    const rim = new THREE.DirectionalLight(0x10f5a0, 0.75);
    rim.position.set(-6, -3, -5);
    scene.add(rim);

    // Tactical World Reference Grid + Azimuth Ring
    const grid = new THREE.GridHelper(12, 16, 0x1e3a52, 0x0f2030);
    grid.position.y = -1.75;
    scene.add(grid);

    const ringGeo = new THREE.RingGeometry(2.65, 2.7, 72);
    const ringMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, side: THREE.DoubleSide, transparent: true, opacity: 0.35 });
    const ring = new THREE.Mesh(ringGeo, ringMat);
    ring.rotation.x = Math.PI / 2;
    ring.position.y = -1.74;
    scene.add(ring);

    // Build Custom Fixed-Wing Tactical UAV (MQ-9 / Fixed-Wing Platform)
    uavRoot = new THREE.Group();
    scene.add(uavRoot);

    bodyMat = new THREE.MeshStandardMaterial({
      color: 0x1b2735,
      metalness: 0.6,
      roughness: 0.35,
      transparent: true,
      opacity: 0.9,
    });
    wingMat = new THREE.MeshStandardMaterial({
      color: 0x223244,
      metalness: 0.55,
      roughness: 0.4,
      transparent: true,
      opacity: 0.92,
    });
    const surfMat = new THREE.MeshStandardMaterial({
      color: 0x0ea5e9,
      emissive: 0x0369a1,
      emissiveIntensity: 0.45,
      metalness: 0.4,
      roughness: 0.3,
    });
    const flapMat = new THREE.MeshStandardMaterial({
      color: 0xf59e0b,
      emissive: 0x92400e,
      emissiveIntensity: 0.4,
      metalness: 0.4,
      roughness: 0.3,
    });

    function addWireframe(mesh, color = 0x38bdf8, opacity = 0.25) {
      const wf = new THREE.LineSegments(
        new THREE.EdgesGeometry(mesh.geometry, 18),
        new THREE.LineBasicMaterial({ color, transparent: true, opacity })
      );
      mesh.add(wf);
      wireMats.push(wf.material);
    }

    // Fuselage (oriented along -Z = Nose Forward, +Z = Tail Aft, +X = Right Wing, +Y = Up)
    const fuseGeo = new THREE.CylinderGeometry(0.14, 0.22, 2.6, 16);
    fuseGeo.rotateX(Math.PI / 2);
    const fuse = new THREE.Mesh(fuseGeo, bodyMat);
    fuse.position.z = 0.05;
    addWireframe(fuse);
    uavRoot.add(fuse);

    // Aerodynamic Nose Cone
    const noseGeo = new THREE.ConeGeometry(0.14, 0.72, 16);
    noseGeo.rotateX(-Math.PI / 2);
    const nose = new THREE.Mesh(noseGeo, bodyMat);
    nose.position.z = -1.61;
    addWireframe(nose);
    uavRoot.add(nose);

    // Nose Dorsal Avionics Bulb
    const domeGeo = new THREE.SphereGeometry(0.21, 16, 12);
    domeGeo.scale(0.85, 0.75, 2.1);
    const dome = new THREE.Mesh(domeGeo, bodyMat);
    dome.position.set(0, 0.12, -0.95);
    addWireframe(dome);
    uavRoot.add(dome);

    // Chin EO/IR Optical Sensor Turret
    const turret = new THREE.Mesh(
      new THREE.SphereGeometry(0.13, 14, 12),
      new THREE.MeshStandardMaterial({ color: 0x0b121a, metalness: 0.9, roughness: 0.15 })
    );
    turret.position.set(0, -0.2, -1.05);
    uavRoot.add(turret);

    // Glowing Internal Flight Controller / Avionics Core (Image 2 X-Ray Vibe!)
    coreMesh = new THREE.Mesh(
      new THREE.BoxGeometry(0.24, 0.16, 0.62),
      new THREE.MeshBasicMaterial({ color: 0x10f5a0, transparent: true, opacity: 0.72 })
    );
    coreMesh.position.set(0, 0.04, -0.1);
    uavRoot.add(coreMesh);

    // High-Aspect Fixed Wings (Left & Right)
    const wingGeo = new THREE.BoxGeometry(2.55, 0.055, 0.42);
    const leftWing = new THREE.Mesh(wingGeo, wingMat);
    leftWing.position.set(-1.32, 0.02, -0.05);
    leftWing.rotation.y = 0.08;
    addWireframe(leftWing);
    uavRoot.add(leftWing);

    const rightWing = new THREE.Mesh(wingGeo, wingMat);
    rightWing.position.set(1.32, 0.02, -0.05);
    rightWing.rotation.y = -0.08;
    addWireframe(rightWing);
    uavRoot.add(rightWing);

    // Animated Left & Right Ailerons (outer trailing edge)
    leftAileronPivot = new THREE.Group();
    leftAileronPivot.position.set(-1.85, 0.02, 0.22);
    const lAil = new THREE.Mesh(new THREE.BoxGeometry(0.95, 0.035, 0.14), surfMat);
    lAil.position.z = 0.07;
    leftAileronPivot.add(lAil);
    uavRoot.add(leftAileronPivot);

    rightAileronPivot = new THREE.Group();
    rightAileronPivot.position.set(1.85, 0.02, 0.22);
    const rAil = new THREE.Mesh(new THREE.BoxGeometry(0.95, 0.035, 0.14), surfMat);
    rAil.position.z = 0.07;
    rightAileronPivot.add(rAil);
    uavRoot.add(rightAileronPivot);

    // Animated Left & Right Flaps (inner trailing edge)
    leftFlapPivot = new THREE.Group();
    leftFlapPivot.position.set(-0.78, 0.01, 0.17);
    const lFlap = new THREE.Mesh(new THREE.BoxGeometry(0.88, 0.035, 0.15), flapMat);
    lFlap.position.z = 0.075;
    leftFlapPivot.add(lFlap);
    uavRoot.add(leftFlapPivot);

    rightFlapPivot = new THREE.Group();
    rightFlapPivot.position.set(0.78, 0.01, 0.17);
    const rFlap = new THREE.Mesh(new THREE.BoxGeometry(0.88, 0.035, 0.15), flapMat);
    rFlap.position.z = 0.075;
    rightFlapPivot.add(rFlap);
    uavRoot.add(rightFlapPivot);

    // V-Tail Stabilizers + Animated Ruddervators
    const vTailGeo = new THREE.BoxGeometry(0.95, 0.045, 0.28);
    const leftTailBase = new THREE.Group();
    leftTailBase.position.set(-0.08, 0.1, 1.12);
    leftTailBase.rotation.z = -0.62;
    const ltMesh = new THREE.Mesh(vTailGeo, wingMat);
    ltMesh.position.x = -0.45;
    addWireframe(ltMesh);
    leftTailBase.add(ltMesh);
    leftTailPivot = new THREE.Group();
    leftTailPivot.position.set(-0.45, 0, 0.14);
    const ltSurf = new THREE.Mesh(new THREE.BoxGeometry(0.82, 0.03, 0.12), surfMat);
    ltSurf.position.z = 0.06;
    leftTailPivot.add(ltSurf);
    leftTailBase.add(leftTailPivot);
    uavRoot.add(leftTailBase);

    const rightTailBase = new THREE.Group();
    rightTailBase.position.set(0.08, 0.1, 1.12);
    rightTailBase.rotation.z = 0.62;
    const rtMesh = new THREE.Mesh(vTailGeo, wingMat);
    rtMesh.position.x = 0.45;
    addWireframe(rtMesh);
    rightTailBase.add(rtMesh);
    rightTailPivot = new THREE.Group();
    rightTailPivot.position.set(0.45, 0, 0.14);
    const rtSurf = new THREE.Mesh(new THREE.BoxGeometry(0.82, 0.03, 0.12), surfMat);
    rtSurf.position.z = 0.06;
    rightTailPivot.add(rtSurf);
    rightTailBase.add(rightTailPivot);
    uavRoot.add(rightTailBase);

    // Rear 3-Blade Pusher Propeller
    propGroup = new THREE.Group();
    propGroup.position.set(0, 0.04, 1.42);
    const hub = new THREE.Mesh(
      new THREE.ConeGeometry(0.08, 0.22, 12),
      new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.8, roughness: 0.2 })
    );
    hub.rotation.x = Math.PI / 2;
    propGroup.add(hub);
    const bladeMat = new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x0c4a6e, emissiveIntensity: 0.4 });
    for (let i = 0; i < 3; i++) {
      const b = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.48, 0.015), bladeMat);
      const holder = new THREE.Group();
      holder.rotation.z = (i * 2 * Math.PI) / 3;
      b.position.y = 0.24;
      holder.add(b);
      propGroup.add(holder);
    }
    uavRoot.add(propGroup);

    // Orbit mouse controls
    const dom = renderer.domElement;
    dom.addEventListener("pointerdown", (e) => {
      isOrbiting = true;
      lastMouseX = e.clientX;
      lastMouseY = e.clientY;
    });
    window.addEventListener("pointermove", (e) => {
      if (!isOrbiting) return;
      camTheta -= (e.clientX - lastMouseX) * 0.008;
      camPhi = Math.max(0.12, Math.min(1.45, camPhi + (e.clientY - lastMouseY) * 0.008));
      lastMouseX = e.clientX;
      lastMouseY = e.clientY;
      updateCameraPos();
    });
    window.addEventListener("pointerup", () => { isOrbiting = false; });
    dom.addEventListener("wheel", (e) => {
      e.preventDefault();
      camDist = Math.max(3.2, Math.min(12.0, camDist + e.deltaY * 0.004));
      updateCameraPos();
    }, { passive: false });

    // Resize observer
    new ResizeObserver(() => {
      const w = container.clientWidth;
      const h = container.clientHeight;
      if (w > 0 && h > 0) {
        camera.aspect = w / h;
        camera.updateProjectionMatrix();
        renderer.setSize(w, h);
      }
    }).observe(container);
  }

  function updateCameraPos() {
    if (!camera) return;
    camera.position.set(
      camDist * Math.sin(camTheta) * Math.cos(camPhi),
      camDist * Math.sin(camPhi),
      camDist * Math.cos(camTheta) * Math.cos(camPhi)
    );
    camera.lookAt(0, 0, 0);
  }

  function setXrayMode(enabled) {
    bodyMat.opacity = enabled ? 0.24 : 0.9;
    wingMat.opacity = enabled ? 0.22 : 0.92;
    wireMats.forEach((m) => {
      m.opacity = enabled ? 0.85 : 0.25;
      m.color.setHex(enabled ? 0x10f5a0 : 0x38bdf8);
    });
  }

  let smoothRoll = 0, smoothPitch = 0, smoothYaw = 0;

  function render3D() {
    if (!uavRoot || !renderer) return;
    // Smooth interpolation for silky 60fps display
    smoothRoll += (state.fc.roll - smoothRoll) * 0.18;
    smoothPitch += (state.fc.pitch - smoothPitch) * 0.18;
    // Shortest angular delta for yaw
    let dy = ((state.fc.yaw - smoothYaw + 540) % 360) - 180;
    smoothYaw = (smoothYaw + dy * 0.18 + 360) % 360;

    // Aerospace YXZ Euler: Yaw around Y, Pitch around X, Roll around -Z
    uavRoot.rotation.order = "YXZ";
    uavRoot.rotation.y = -(smoothYaw * Math.PI) / 180;
    uavRoot.rotation.x = (smoothPitch * Math.PI) / 180;
    uavRoot.rotation.z = -(smoothRoll * Math.PI) / 180;

    // Live animated control surfaces from STM32 applied echo!
    const ailRad = (state.fc.app_r / 1000) * 0.55;
    leftAileronPivot.rotation.x = ailRad;
    rightAileronPivot.rotation.x = -ailRad;

    const flapRad = -(state.fc.app_f / 1000) * 0.72;
    leftFlapPivot.rotation.x = flapRad;
    rightFlapPivot.rotation.x = flapRad;

    const pitRad = (state.fc.app_p / 1000) * 0.5;
    const yawRad = (state.fc.app_y / 1000) * 0.45;
    leftTailPivot.rotation.x = pitRad + yawRad;
    rightTailPivot.rotation.x = pitRad - yawRad;

    // Spin rear pusher propeller proportional to applied throttle
    const propSpeed = state.armed ? (0.14 + (state.fc.app_t / 1000) * 0.85) : 0.015;
    propGroup.rotation.z += propSpeed;

    // Avionics core health glow
    coreMesh.material.color.setHex(
      state.failsafe ? 0xef4444 : (state.armed ? 0xf59e0b : 0x10f5a0)
    );

    renderer.render(scene, camera);
  }

  // ==========================================================================
  // 3. TACTICAL MOVING MAP (LEAFLET)
  // ==========================================================================
  let map, darkTiles, satTiles, droneMarker, homeMarker, trailLine;
  const trailCoords = [];
  const wptMarkers = [];

  function makeAircraftIcon(deg) {
    return L.divIcon({
      className: "uav-map-icon",
      iconSize: [34, 34],
      iconAnchor: [17, 17],
      html: `<div style="transform:rotate(${deg}deg);width:34px;height:34px;display:grid;place-items:center;filter:drop-shadow(0 0 6px #10f5a0);">
        <svg viewBox="0 0 36 36" width="32" height="32">
          <path d="M18 3 L21 14 L34 19 L34 22 L21 20 L20 29 L25 32 L25 34 L18 32 L11 34 L11 32 L16 29 L15 20 L2 22 L2 19 L15 14 Z"
                fill="#10f5a0" stroke="#06121a" stroke-width="1.4"/>
        </svg>
      </div>`,
    });
  }

  function initMap() {
    map = L.map("tacticalMap", {
      center: [state.fc.lat, state.fc.lon],
      zoom: 15,
      zoomControl: false,
    });

    darkTiles = L.tileLayer("https://{s}.basemaps.cartocdn.com/dark_all/{z}/{x}/{y}{r}.png", {
      maxZoom: 19,
      attribution: "&copy; CARTO &copy; OSM",
    }).addTo(map);

    satTiles = L.tileLayer("https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}", {
      maxZoom: 19,
      attribution: "&copy; Esri Imagery",
    });

    trailLine = L.polyline([], {
      color: "#38bdf8",
      weight: 2.5,
      opacity: 0.85,
    }).addTo(map);

    homeMarker = L.marker([state.fc.lat, state.fc.lon], {
      icon: L.divIcon({
        className: "home-icon",
        iconSize: [22, 22],
        iconAnchor: [11, 11],
        html: `<div style="width:22px;height:22px;border-radius:50%;background:rgba(245,158,11,0.22);border:2px solid #f59e0b;color:#f59e0b;font:700 11px 'JetBrains Mono',monospace;display:grid;place-items:center;">H</div>`,
      }),
    }).addTo(map);

    droneMarker = L.marker([state.fc.lat, state.fc.lon], {
      icon: makeAircraftIcon(0),
      zIndexOffset: 1000,
    }).addTo(map);

    // Click to drop tactical waypoint
    map.on("click", (e) => {
      const idx = state.waypoints.length + 1;
      const { lat, lng } = e.latlng;
      state.waypoints.push({ idx, lat, lon: lng });
      const dist = Math.round(map.distance([state.fc.lat, state.fc.lon], [lat, lng]));
      const m = L.marker([lat, lng], {
        icon: L.divIcon({
          className: "wpt-icon",
          iconSize: [22, 22],
          iconAnchor: [11, 11],
          html: `<div style="width:22px;height:22px;border-radius:3px;background:rgba(56,189,248,0.25);border:1.5px solid #38bdf8;color:#e0f2fe;font:700 10px 'JetBrains Mono',monospace;display:grid;place-items:center;">${idx}</div>`,
        }),
      })
        .bindTooltip(`WP${idx}: ${dist}m`, { direction: "top" })
        .addTo(map);
      wptMarkers.push(m);
      $("mapWptCount").textContent = String(state.waypoints.length);
      appendLog(utcStr(), "info", `Dropped Waypoint WP${idx} at ${lat.toFixed(5)}, ${lng.toFixed(5)} (${dist}m from UAV)`);
    });
  }

  function updateHomeMarker(lat, lon) {
    if (homeMarker) homeMarker.setLatLng([lat, lon]);
  }

  let lastMapTrackTs = 0;
  function updateMapTelemetry() {
    if (!map || !droneMarker) return;
    const { lat, lon, yaw, gs, sats, gps_source } = state.fc;
    $("mapLat").textContent = lat.toFixed(5);
    $("mapLon").textContent = lon.toFixed(5);
    $("mapGs").textContent = `${gs.toFixed(1)} m/s`;
    $("mapSats").textContent = String(sats);
    const chip = $("gpsSourceChip");
    chip.textContent = gps_source === "LIVE_GPS" ? "LIVE GPS" : "DR SIM";
    chip.className = `chip mono ${gps_source === "LIVE_GPS" ? "chip-emerald" : "chip-cyan"}`;

    droneMarker.setLatLng([lat, lon]);
    droneMarker.setIcon(makeAircraftIcon(yaw));

    const now = performance.now();
    if (now - lastMapTrackTs > 350) {
      lastMapTrackTs = now;
      const last = trailCoords[trailCoords.length - 1];
      if (!last || Math.abs(last[0] - lat) > 1e-6 || Math.abs(last[1] - lon) > 1e-6) {
        trailCoords.push([lat, lon]);
        if (trailCoords.length > 500) trailCoords.shift();
        trailLine.setLatLngs(trailCoords);
      }
      if (state.followDrone) {
        map.panTo([lat, lon], { animate: false });
      }
    }
  }

  // ==========================================================================
  // 4. BANDWIDTH & LQI LIVE GRAPH + 2.4 GHz SPECTRUM BAR CHART
  // ==========================================================================
  const bwCanvas = $("bwChart");
  const bwCtx = bwCanvas.getContext("2d");

  function drawBwChart() {
    const dpr = window.devicePixelRatio || 1;
    const rect = bwCanvas.getBoundingClientRect();
    const W = Math.max(100, Math.floor(rect.width));
    const H = Math.max(60, Math.floor(rect.height));
    if (bwCanvas.width !== W * dpr || bwCanvas.height !== H * dpr) {
      bwCanvas.width = W * dpr;
      bwCanvas.height = H * dpr;
    }
    const ctx = bwCtx;
    ctx.save();
    ctx.scale(dpr, dpr);
    ctx.fillStyle = "#070b10";
    ctx.fillRect(0, 0, W, H);

    // Subtle grid lines
    ctx.strokeStyle = "rgba(30, 48, 68, 0.65)";
    ctx.lineWidth = 1;
    for (let i = 1; i <= 3; i++) {
      const y = (H / 4) * i;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(W, y);
      ctx.stroke();
    }

    const drawSeries = (arr, maxV, color, fill) => {
      ctx.beginPath();
      for (let i = 0; i < arr.length; i++) {
        const x = (i / (arr.length - 1)) * W;
        const y = H - Math.min(1, arr[i] / maxV) * (H - 8) - 4;
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.6;
      ctx.stroke();
      if (fill) {
        ctx.lineTo(W, H);
        ctx.lineTo(0, H);
        ctx.closePath();
        ctx.fillStyle = fill;
        ctx.fill();
      }
    };

    drawSeries(state.history.upBps, 2000, "#10f5a0", "rgba(16, 245, 160, 0.1)");
    drawSeries(state.history.downBps, 2000, "#38bdf8", "rgba(56, 189, 248, 0.1)");
    drawSeries(state.history.lqi, 100, "#f59e0b", null);

    // Legend
    ctx.font = "9px 'JetBrains Mono', monospace";
    ctx.fillStyle = "#10f5a0"; ctx.fillText("UP B/s", 6, 11);
    ctx.fillStyle = "#38bdf8"; ctx.fillText("DN B/s", 52, 11);
    ctx.fillStyle = "#f59e0b"; ctx.fillText("LQI %", 98, 11);
    ctx.restore();
  }

  function drawSpectrumScan() {
    const c = $("scanCanvas");
    const dpr = window.devicePixelRatio || 1;
    const rect = c.getBoundingClientRect();
    const W = Math.max(100, Math.floor(rect.width));
    const H = Math.max(30, Math.floor(rect.height));
    c.width = W * dpr;
    c.height = H * dpr;
    const ctx = c.getContext("2d");
    ctx.scale(dpr, dpr);
    ctx.fillStyle = "#070b10";
    ctx.fillRect(0, 0, W, H);

    const bw = W / 84;
    for (let ch = 0; ch <= 83; ch++) {
      const hits = state.scanHits[ch] || 0;
      const bh = (hits / 40) * (H - 8);
      ctx.fillStyle = ch === state.ch ? "#10f5a0" : (hits > 15 ? "#ef4444" : (hits > 5 ? "#f59e0b" : "#38bdf8"));
      ctx.fillRect(ch * bw, H - bh - 2, Math.max(1, bw - 0.5), Math.max(2, bh));
    }
  }

  // ==========================================================================
  // 5. VIRTUAL JOYSTICK, THROTTLE, RUDDER, FLAPS & KEYBOARD CONTROLS
  // ==========================================================================
  function updateControlReadouts() {
    $("cmdRollLbl").textContent = state.cmd.r;
    $("cmdPitchLbl").textContent = state.cmd.p;
    $("cmdYawLbl").textContent = state.cmd.y;
    $("cmdThrLbl").textContent = `${Math.round(state.cmd.t / 10)}%`;
    $("cmdFlapLbl").textContent = `${Math.round(state.cmd.f / 10)}%`;

    const knob = $("joystickKnob");
    knob.style.left = `${50 + (state.cmd.r / 1000) * 42}%`;
    knob.style.top = `${50 - (state.cmd.p / 1000) * 42}%`;
  }

  function pushControlsNow() {
    updateControlReadouts();
    sendWs({
      action: "set_controls",
      r: state.cmd.r,
      p: state.cmd.p,
      y: state.cmd.y,
      t: state.cmd.t,
      f: state.cmd.f,
    });
  }

  function initControls() {
    const pad = $("joystickPad");
    let dragging = false;

    const handleStick = (e) => {
      const rect = pad.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const cy = rect.top + rect.height / 2;
      const maxR = rect.width * 0.42;
      let dx = e.clientX - cx;
      let dy = e.clientY - cy;
      const dist = Math.hypot(dx, dy);
      if (dist > maxR) {
        dx = (dx / dist) * maxR;
        dy = (dy / dist) * maxR;
      }
      state.cmd.r = Math.round((dx / maxR) * 1000);
      state.cmd.p = Math.round((-dy / maxR) * 1000);
      state.dirtyControls = true;
      updateControlReadouts();
    };

    pad.addEventListener("pointerdown", (e) => {
      dragging = true;
      pad.setPointerCapture(e.pointerId);
      handleStick(e);
    });
    pad.addEventListener("pointermove", (e) => {
      if (dragging) handleStick(e);
    });
    const releaseStick = () => {
      if (!dragging) return;
      dragging = false;
      if ($("chkSpring").checked) {
        state.cmd.r = 0;
        state.cmd.p = 0;
        state.dirtyControls = true;
        updateControlReadouts();
      }
    };
    pad.addEventListener("pointerup", releaseStick);
    pad.addEventListener("pointercancel", releaseStick);

    // Throttle slider
    $("throttleSlider").addEventListener("input", (e) => {
      state.cmd.t = parseInt(e.target.value, 10);
      state.dirtyControls = true;
      updateControlReadouts();
    });

    $("btnThrCut").addEventListener("click", () => {
      state.cmd.t = 0;
      $("throttleSlider").value = "0";
      pushControlsNow();
    });

    // Yaw slider
    $("yawSlider").addEventListener("input", (e) => {
      state.cmd.y = parseInt(e.target.value, 10);
      state.dirtyControls = true;
      updateControlReadouts();
    });

    // Flaps buttons
    document.querySelectorAll(".flap-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        document.querySelectorAll(".flap-btn").forEach((b) => b.classList.remove("active"));
        btn.classList.add("active");
        state.cmd.f = parseInt(btn.dataset.flap, 10);
        pushControlsNow();
      });
    });

    // ARM / DISARM
    $("btnArm").addEventListener("click", () => {
      if (state.armed) {
        state.cmd.t = 0;
        $("throttleSlider").value = "0";
        updateControlReadouts();
        sendWs({ action: "cmd", cmd: "DISARM" });
      } else {
        sendWs({ action: "cmd", cmd: "ARM" });
      }
    });

    // Flight Modes
    document.querySelectorAll(".btn-mode").forEach((btn) => {
      btn.addEventListener("click", () => {
        sendWs({ action: "cmd", cmd: `MODE ${btn.dataset.mode}` });
      });
    });

    // Quick actions
    $("btnCenter").addEventListener("click", () => {
      state.cmd = { r: 0, p: 0, y: 0, t: 0, f: 0 };
      $("throttleSlider").value = "0";
      $("yawSlider").value = "0";
      document.querySelectorAll(".flap-btn").forEach((b) => b.classList.toggle("active", b.dataset.flap === "0"));
      updateControlReadouts();
      sendWs({ action: "cmd", cmd: "CENTER" });
    });

    $("btnSweep").addEventListener("click", () => sendWs({ action: "cmd", cmd: "SWEEP" }));
    $("btnPing").addEventListener("click", () => {
      const tok = Math.floor(1000 + Math.random() * 8999);
      sendWs({ action: "cmd", cmd: `PING ${tok}` });
    });

    // PA power buttons
    document.querySelectorAll(".pa-btn").forEach((btn) => {
      btn.addEventListener("click", () => sendWs({ action: "cmd", cmd: `PA ${btn.dataset.pa}` }));
    });

    $("btnScan").addEventListener("click", () => sendWs({ action: "cmd", cmd: "SCAN" }));
    $("btnResetStats").addEventListener("click", () => sendWs({ action: "cmd", cmd: "RESETSTATS" }));
    $("btnClearLog").addEventListener("click", () => { $("logBox").innerHTML = ""; });

    // Serial buttons
    $("btnRefreshPorts").addEventListener("click", () => sendWs({ action: "refresh_ports" }));
    $("btnConnect").addEventListener("click", () => {
      if (state.serialConnected) {
        sendWs({ action: "disconnect" });
      } else {
        sendWs({ action: "connect", port: $("portSelect").value });
      }
    });

    // 3D view controls
    $("btnViewSolid").addEventListener("click", () => {
      $("btnViewSolid").classList.add("active");
      $("btnViewXray").classList.remove("active");
      setXrayMode(false);
    });
    $("btnViewXray").addEventListener("click", () => {
      $("btnViewXray").classList.add("active");
      $("btnViewSolid").classList.remove("active");
      setXrayMode(true);
    });
    $("btnResetCam").addEventListener("click", () => {
      camTheta = 0.65; camPhi = 0.48; camDist = 6.2;
      updateCameraPos();
    });

    // Map toolbar
    $("btnFollow").addEventListener("click", () => {
      state.followDrone = !state.followDrone;
      $("btnFollow").classList.toggle("active", state.followDrone);
    });
    $("btnMapLayer").addEventListener("click", () => {
      state.satMode = !state.satMode;
      $("btnMapLayer").classList.toggle("active", state.satMode);
      if (state.satMode) { map.removeLayer(darkTiles); satTiles.addTo(map); }
      else { map.removeLayer(satTiles); darkTiles.addTo(map); }
    });
    $("btnResetHome").addEventListener("click", () => {
      sendWs({ action: "reset_home" });
      trailCoords.length = 0;
      trailLine.setLatLngs([]);
    });
    $("btnClearTrail").addEventListener("click", () => {
      trailCoords.length = 0;
      trailLine.setLatLngs([]);
      wptMarkers.forEach((m) => map.removeLayer(m));
      wptMarkers.length = 0;
      state.waypoints = [];
      $("mapWptCount").textContent = "0";
    });

    // Keyboard pilot controls (WASD + QE + ArrowUp/Down)
    const keys = new Set();
    window.addEventListener("keydown", (e) => {
      if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
      keys.add(e.key.toLowerCase());
    });
    window.addEventListener("keyup", (e) => {
      keys.delete(e.key.toLowerCase());
      if ($("chkSpring").checked && ["w", "a", "s", "d", "q", "e"].includes(e.key.toLowerCase())) {
        if (!keys.has("a") && !keys.has("d")) state.cmd.r = 0;
        if (!keys.has("w") && !keys.has("s")) state.cmd.p = 0;
        if (!keys.has("q") && !keys.has("e")) { state.cmd.y = 0; $("yawSlider").value = "0"; }
        state.dirtyControls = true;
        updateControlReadouts();
      }
    });

    // 20 Hz control loop for smooth stick & keyboard transmission
    setInterval(() => {
      let kbChanged = false;
      if (keys.has("d")) { state.cmd.r = Math.min(1000, state.cmd.r + 120); kbChanged = true; }
      if (keys.has("a")) { state.cmd.r = Math.max(-1000, state.cmd.r - 120); kbChanged = true; }
      if (keys.has("w")) { state.cmd.p = Math.min(1000, state.cmd.p + 120); kbChanged = true; }
      if (keys.has("s")) { state.cmd.p = Math.max(-1000, state.cmd.p - 120); kbChanged = true; }
      if (keys.has("e")) { state.cmd.y = Math.min(1000, state.cmd.y + 120); $("yawSlider").value = String(state.cmd.y); kbChanged = true; }
      if (keys.has("q")) { state.cmd.y = Math.max(-1000, state.cmd.y - 120); $("yawSlider").value = String(state.cmd.y); kbChanged = true; }
      if (keys.has("arrowup")) { state.cmd.t = Math.min(1000, state.cmd.t + 35); $("throttleSlider").value = String(state.cmd.t); kbChanged = true; }
      if (keys.has("arrowdown")) { state.cmd.t = Math.max(0, state.cmd.t - 35); $("throttleSlider").value = String(state.cmd.t); kbChanged = true; }

      if (kbChanged || state.dirtyControls) {
        state.dirtyControls = false;
        pushControlsNow();
      }
    }, 50);
  }

  // ==========================================================================
  // Main Render Loop & Clock
  // ==========================================================================
  function utcStr() {
    return new Date().toISOString().substring(11, 19);
  }

  function animate() {
    requestAnimationFrame(animate);
    drawPFD();
    render3D();
    drawBwChart();
  }

  setInterval(() => {
    $("utcClock").textContent = utcStr();
  }, 500);

  // Boot everything
  init3D();
  initMap();
  initControls();
  drawSpectrumScan();
  connectWs();
  animate();
})();
