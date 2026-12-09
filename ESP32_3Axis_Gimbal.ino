#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <math.h>

// ==================== WIFI AP CONFIGURATION ====================
const char* AP_SSID = "Gimbal_Control_AP";
const char* AP_PASS = "12345678";

WebServer server(80);

// ==================== HARDWARE PIN DEFINITIONS ====================
const uint8_t MPU_ADDR  = 0x68;
const int SDA_PIN       = 21;
const int SCL_PIN       = 22;

const int YAW_PIN       = 25;
const int PITCH_PIN     = 26;
const int ROLL_PIN      = 27;

Servo yawServo;
Servo pitchServo;
Servo rollServo;

// ==================== IMU & FILTER VARIABLES ====================
float ax = 0, ay = 0, az = 0;
float gx = 0, gy = 0, gz = 0;
float gxOff = 0, gyOff = 0, gzOff = 0;

float imuRoll = 0.0f;
float imuPitch = 0.0f;
float imuYaw = 0.0f;

// ==================== GIMBAL CONTROL STATE ====================
// Modes: 0 = Manual, 1 = Stabilize (IMU on Base), 2 = Stabilize (IMU on Camera)
int controlMode = 0;

// Target angles (deg, relative to center 0)
float targetYaw = 0.0f, targetPitch = 0.0f, targetRoll = 0.0f;

// Mechanical horn alignment trims (deg)
float trimYaw = 0.0f, trimPitch = 0.0f, trimRoll = 0.0f;

// Axis direction multipliers (+1 or -1)
int dirYaw = 1, dirPitch = 1, dirRoll = 1;

// Closed-loop gain (used when IMU is mounted on the moving camera tray)
float closedLoopKp = 0.25f;

// Mechanical travel limits (deg, 0-180 scale)
float minServoDeg = 20.0f;
float maxServoDeg = 160.0f;

// Current servo output angles (deg) and pulse widths (us)
float outYawDeg = 90.0f, outPitchDeg = 90.0f, outRollDeg = 90.0f;
int outYawUs = 1500, outPitchUs = 1500, outRollUs = 1500;

// Loop timing
unsigned long lastLoopMicros = 0;
float loopHz = 0.0f;

// ==================== EMBEDDED WEB DASHBOARD ====================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ESP32 3-Axis Gimbal Studio</title>
<style>
  :root {
    --bg: #0d1117; --card: #161b22; --border: #30363d;
    --text: #e6edf3; --muted: #8b949e; --accent: #2f81f7;
    --green: #3fb950; --red: #f85149; --amber: #d29922; --purple: #a371f7;
  }
  * { box-sizing: border-box; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, monospace; }
  body { margin: 0; padding: 14px; background: var(--bg); color: var(--text); }
  header {
    display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center;
    gap: 10px; padding: 12px 16px; background: var(--card); border: 1px solid var(--border);
    border-radius: 10px; margin-bottom: 14px;
  }
  .title-group h1 { margin: 0; font-size: 1.15rem; }
  .badge {
    display: inline-block; padding: 3px 8px; border-radius: 12px; font-size: 0.78rem;
    background: #1f2937; border: 1px solid var(--border); color: var(--green);
  }
  .btn-row { display: flex; flex-wrap: wrap; gap: 8px; }
  button {
    background: #21262d; color: var(--text); border: 1px solid var(--border);
    padding: 7px 12px; border-radius: 6px; cursor: pointer; font-size: 0.85rem; font-weight: 600;
  }
  button:hover { border-color: var(--accent); }
  button.primary { background: var(--accent); border-color: var(--accent); color: #fff; }
  button.danger { background: #3d1418; border-color: var(--red); color: #ffa198; }
  button.active-mode { background: var(--green); border-color: var(--green); color: #0d1117; }

  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(310px, 1fr)); gap: 14px; margin-bottom: 14px; }
  .card {
    background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 14px;
  }
  .card h2 { margin: 0 0 12px 0; font-size: 0.95rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.5px; }

  .slider-row { margin-bottom: 11px; }
  .slider-head { display: flex; justify-content: space-between; font-size: 0.85rem; margin-bottom: 4px; }
  input[type="range"] { width: 100%; accent-color: var(--accent); cursor: pointer; }
  input[type="number"] {
    width: 68px; background: var(--bg); color: var(--text); border: 1px solid var(--border);
    border-radius: 5px; padding: 4px 6px;
  }
  .inline-controls { display: flex; flex-wrap: wrap; gap: 12px; align-items: center; font-size: 0.85rem; margin-top: 8px; }
  label.chk { display: flex; align-items: center; gap: 6px; cursor: pointer; }

  .telemetry-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; text-align: center; }
  .metric { background: var(--bg); border: 1px solid var(--border); border-radius: 8px; padding: 8px; }
  .metric .lbl { font-size: 0.72rem; color: var(--muted); }
  .metric .val { font-size: 1.05rem; font-weight: 700; margin-top: 2px; }

  canvas {
    width: 100%; height: 220px; background: #090c10; border: 1px solid var(--border);
    border-radius: 8px; display: block;
  }
  .legend { display: flex; flex-wrap: wrap; gap: 12px; font-size: 0.78rem; margin-top: 8px; }
  .legend span { display: flex; align-items: center; gap: 5px; }
  .dot { width: 10px; height: 10px; border-radius: 50%; display: inline-block; }

  #logBox {
    height: 165px; overflow-y: auto; background: #090c10; border: 1px solid var(--border);
    border-radius: 8px; padding: 8px; font-size: 0.78rem; line-height: 1.45; color: #c9d1d9;
  }
</style>
</head>
<body>

<header>
  <div class="title-group">
    <h1>3-Axis Gimbal Control & Telemetry</h1>
    <div style="margin-top:4px;">
      <span id="connBadge" class="badge">Connecting...</span>
      <span id="hzBadge" class="badge" style="color:var(--accent);">0 Hz</span>
    </div>
  </div>
  <div class="btn-row">
    <button onclick="sendCmd('calibrate')">Calibrate Gyro</button>
    <button onclick="sendCmd('zero_yaw')">Zero Yaw</button>
    <button class="danger" onclick="sendCmd('center')">Center &amp; Lock 90°</button>
  </div>
</header>

<div class="card" style="margin-bottom:14px;">
  <h2>Operating Mode &amp; Safety Bounds</h2>
  <div class="btn-row" style="margin-bottom:12px;">
    <button id="m0" class="active-mode" onclick="setMode(0)">0: Manual Sliders</button>
    <button id="m1" onclick="setMode(1)">1: Stabilize (IMU on Base)</button>
    <button id="m2" onclick="setMode(2)">2: Stabilize (IMU on Camera)</button>
  </div>
  <div class="inline-controls">
    <div>Camera Loop Gain (Kp): <input type="number" id="kpIn" step="0.05" min="0.05" max="1.5" value="0.25" onchange="pushParams()"></div>
    <div>Min Servo Limit (°): <input type="number" id="minIn" min="0" max="85" value="20" onchange="pushParams()"></div>
    <div>Max Servo Limit (°): <input type="number" id="maxIn" min="95" max="180" value="160" onchange="pushParams()"></div>
  </div>
</div>

<div class="card" style="margin-bottom:14px;">
  <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:8px;">
    <h2 style="margin:0;">Real-Time Gyro Inputs vs. Servo Outputs</h2>
    <button id="pauseBtn" onclick="toggleGraph()">Pause Graph</button>
  </div>
  <canvas id="scopeCanvas" width="900" height="220"></canvas>
  <div class="legend">
    <span><i class="dot" style="background:#f85149"></i>IMU Roll (°)</span>
    <span><i class="dot" style="background:#3fb950"></i>IMU Pitch (°)</span>
    <span><i class="dot" style="background:#2f81f7"></i>IMU Yaw (°)</span>
    <span><i class="dot" style="background:#ffa198"></i>Servo Roll Δ (°)</span>
    <span><i class="dot" style="background:#7ee787"></i>Servo Pitch Δ (°)</span>
    <span><i class="dot" style="background:#79c0ff"></i>Servo Yaw Δ (°)</span>
  </div>
</div>

<div class="grid">
  <!-- YAW CARD -->
  <div class="card">
    <h2>Axis 1: Yaw (GPIO 25)</h2>
    <div class="slider-row">
      <div class="slider-head"><span>Target Angle</span><span id="tYawVal">0°</span></div>
      <input type="range" id="tYaw" min="-60" max="60" value="0" oninput="onSlider()">
    </div>
    <div class="slider-row">
      <div class="slider-head"><span>Center Trim Offset</span><span id="trimYawVal">0°</span></div>
      <input type="range" id="trimYaw" min="-25" max="25" step="0.5" value="0" oninput="onSlider()">
    </div>
    <div class="inline-controls">
      <label class="chk"><input type="checkbox" id="invYaw" onchange="pushParams()"> Invert Direction</label>
      <span style="margin-left:auto; color:var(--accent);" id="outYawTxt">90.0° (1500 µs)</span>
    </div>
  </div>

  <!-- PITCH CARD -->
  <div class="card">
    <h2>Axis 2: Pitch (GPIO 26)</h2>
    <div class="slider-row">
      <div class="slider-head"><span>Target Angle</span><span id="tPitchVal">0°</span></div>
      <input type="range" id="tPitch" min="-60" max="60" value="0" oninput="onSlider()">
    </div>
    <div class="slider-row">
      <div class="slider-head"><span>Center Trim Offset</span><span id="trimPitchVal">0°</span></div>
      <input type="range" id="trimPitch" min="-25" max="25" step="0.5" value="0" oninput="onSlider()">
    </div>
    <div class="inline-controls">
      <label class="chk"><input type="checkbox" id="invPitch" onchange="pushParams()"> Invert Direction</label>
      <span style="margin-left:auto; color:var(--green);" id="outPitchTxt">90.0° (1500 µs)</span>
    </div>
  </div>

  <!-- ROLL CARD -->
  <div class="card">
    <h2>Axis 3: Roll (GPIO 27)</h2>
    <div class="slider-row">
      <div class="slider-head"><span>Target Angle</span><span id="tRollVal">0°</span></div>
      <input type="range" id="tRoll" min="-60" max="60" value="0" oninput="onSlider()">
    </div>
    <div class="slider-row">
      <div class="slider-head"><span>Center Trim Offset</span><span id="trimRollVal">0°</span></div>
      <input type="range" id="trimRoll" min="-25" max="25" step="0.5" value="0" oninput="onSlider()">
    </div>
    <div class="inline-controls">
      <label class="chk"><input type="checkbox" id="invRoll" onchange="pushParams()"> Invert Direction</label>
      <span style="margin-left:auto; color:var(--red);" id="outRollTxt">90.0° (1500 µs)</span>
    </div>
  </div>
</div>

<div class="grid">
  <!-- SENSOR TELEMETRY -->
  <div class="card">
    <h2>MPU-6500 Sensor Inputs</h2>
    <div class="telemetry-grid" style="margin-bottom:8px;">
      <div class="metric"><div class="lbl">Fused Roll</div><div class="val" id="vRoll">0.0°</div></div>
      <div class="metric"><div class="lbl">Fused Pitch</div><div class="val" id="vPitch">0.0°</div></div>
      <div class="metric"><div class="lbl">Integrated Yaw</div><div class="val" id="vYaw">0.0°</div></div>
    </div>
    <div class="telemetry-grid" style="margin-bottom:8px;">
      <div class="metric"><div class="lbl">Gyro X (°/s)</div><div class="val" id="vGx">0.0</div></div>
      <div class="metric"><div class="lbl">Gyro Y (°/s)</div><div class="val" id="vGy">0.0</div></div>
      <div class="metric"><div class="lbl">Gyro Z (°/s)</div><div class="val" id="vGz">0.0</div></div>
    </div>
    <div class="telemetry-grid">
      <div class="metric"><div class="lbl">Accel X (g)</div><div class="val" id="vAx">0.00</div></div>
      <div class="metric"><div class="lbl">Accel Y (g)</div><div class="val" id="vAy">0.00</div></div>
      <div class="metric"><div class="lbl">Accel Z (g)</div><div class="val" id="vAz">0.00</div></div>
    </div>
  </div>

  <!-- GIMBAL LOG & CSV EXPORT -->
  <div class="card">
    <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:8px;">
      <h2 style="margin:0;">Gimbal System &amp; Telemetry Log</h2>
      <div class="btn-row">
        <button id="recBtn" onclick="toggleRecord()">Record CSV: OFF</button>
        <button onclick="downloadCSV()">Export CSV</button>
        <button onclick="clearLog()">Clear</button>
      </div>
    </div>
    <div id="logBox"></div>
  </div>
</div>

<script>
let currentMode = 0;
let graphPaused = false;
let recordingCSV = false;
let csvRows = ["time_ms,mode,imu_roll,imu_pitch,imu_yaw,gx,gy,gz,ax,ay,az,srv_roll_deg,srv_pitch_deg,srv_yaw_deg,srv_roll_us,srv_pitch_us,srv_yaw_us"];
const maxPts = 140;
const hist = { r:[], p:[], y:[], sr:[], sp:[], sy:[] };
let pushTimer = null;

function addLog(msg) {
  const box = document.getElementById("logBox");
  const ts = new Date().toLocaleTimeString();
  box.innerHTML += `<div><span style="color:#8b949e">[${ts}]</span> ${msg}</div>`;
  box.scrollTop = box.scrollHeight;
}

function clearLog() {
  document.getElementById("logBox").innerHTML = "";
  csvRows = [csvRows[0]];
  addLog("Log cleared.");
}

function toggleRecord() {
  recordingCSV = !recordingCSV;
  const btn = document.getElementById("recBtn");
  btn.textContent = recordingCSV ? "Record CSV: ON" : "Record CSV: OFF";
  btn.className = recordingCSV ? "active-mode" : "";
  addLog(recordingCSV ? "Started recording telemetry frames to CSV buffer." : `Stopped recording (${csvRows.length - 1} rows saved).`);
}

function downloadCSV() {
  const blob = new Blob([csvRows.join("\n")], { type: "text/csv" });
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = "gimbal_telemetry_log.csv";
  a.click();
  addLog(`Downloaded CSV (${csvRows.length - 1} samples).`);
}

function toggleGraph() {
  graphPaused = !graphPaused;
  document.getElementById("pauseBtn").textContent = graphPaused ? "Resume Graph" : "Pause Graph";
}

function setMode(m) {
  currentMode = m;
  [0,1,2].forEach(i => document.getElementById("m"+i).className = (i === m) ? "active-mode" : "");
  const names = ["Manual Sliders", "Stabilize (IMU on Base)", "Stabilize (IMU on Camera)"];
  addLog("Mode switched to: " + names[m]);
  pushParams();
}

function onSlider() {
  document.getElementById("tYawVal").textContent = document.getElementById("tYaw").value + "°";
  document.getElementById("tPitchVal").textContent = document.getElementById("tPitch").value + "°";
  document.getElementById("tRollVal").textContent = document.getElementById("tRoll").value + "°";
  document.getElementById("trimYawVal").textContent = document.getElementById("trimYaw").value + "°";
  document.getElementById("trimPitchVal").textContent = document.getElementById("trimPitch").value + "°";
  document.getElementById("trimRollVal").textContent = document.getElementById("trimRoll").value + "°";
  clearTimeout(pushTimer);
  pushTimer = setTimeout(pushParams, 40);
}

function pushParams() {
  const q = new URLSearchParams({
    mode: currentMode,
    tYaw: document.getElementById("tYaw").value,
    tPitch: document.getElementById("tPitch").value,
    tRoll: document.getElementById("tRoll").value,
    trimYaw: document.getElementById("trimYaw").value,
    trimPitch: document.getElementById("trimPitch").value,
    trimRoll: document.getElementById("trimRoll").value,
    invYaw: document.getElementById("invYaw").checked ? -1 : 1,
    invPitch: document.getElementById("invPitch").checked ? -1 : 1,
    invRoll: document.getElementById("invRoll").checked ? -1 : 1,
    kp: document.getElementById("kpIn").value,
    minA: document.getElementById("minIn").value,
    maxA: document.getElementById("maxIn").value
  });
  fetch("/api/set?" + q.toString()).catch(() => {});
}

function sendCmd(act) {
  addLog("Command sent: " + act.toUpperCase());
  if (act === "center") {
    ["tYaw","tPitch","tRoll"].forEach(id => document.getElementById(id).value = 0);
    onSlider();
    setMode(0);
  }
  fetch("/api/cmd?action=" + act).then(r => r.text()).then(t => addLog("ESP32: " + t)).catch(() => {});
}

function drawGraph() {
  const c = document.getElementById("scopeCanvas");
  const ctx = c.getContext("2d");
  const w = c.width, h = c.height, mid = h / 2;
  ctx.clearRect(0, 0, w, h);

  // Grid lines (-60, -30, 0, +30, +60 deg)
  ctx.strokeStyle = "#1f242c";
  ctx.lineWidth = 1;
  [-60, -30, 0, 30, 60].forEach(deg => {
    const y = mid - (deg / 70) * (h / 2);
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
    ctx.fillStyle = "#6e7681";
    ctx.fillText(deg + "°", 6, y - 3);
  });

  const series = [
    { data: hist.r,  color: "#f85149", dash: [] },
    { data: hist.p,  color: "#3fb950", dash: [] },
    { data: hist.y,  color: "#2f81f7", dash: [] },
    { data: hist.sr, color: "#ffa198", dash: [5,4] },
    { data: hist.sp, color: "#7ee787", dash: [5,4] },
    { data: hist.sy, color: "#79c0ff", dash: [5,4] }
  ];

  series.forEach(s => {
    if (s.data.length < 2) return;
    ctx.strokeStyle = s.color;
    ctx.lineWidth = 2;
    ctx.setLineDash(s.dash);
    ctx.beginPath();
    s.data.forEach((val, idx) => {
      const x = (idx / (maxPts - 1)) * w;
      const y = mid - (Math.max(-70, Math.min(70, val)) / 70) * (h / 2);
      if (idx === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
  });
  ctx.setLineDash([]);
}

async function pollTelemetry() {
  try {
    const res = await fetch("/api/telemetry");
    const d = await res.json();

    document.getElementById("connBadge").textContent = "Connected (192.168.4.1)";
    document.getElementById("connBadge").style.color = "var(--green)";
    document.getElementById("hzBadge").textContent = d.hz.toFixed(0) + " Hz Loop";

    document.getElementById("vRoll").textContent  = d.roll.toFixed(1) + "°";
    document.getElementById("vPitch").textContent = d.pitch.toFixed(1) + "°";
    document.getElementById("vYaw").textContent   = d.yaw.toFixed(1) + "°";

    document.getElementById("vGx").textContent = d.gx.toFixed(1);
    document.getElementById("vGy").textContent = d.gy.toFixed(1);
    document.getElementById("vGz").textContent = d.gz.toFixed(1);

    document.getElementById("vAx").textContent = d.ax.toFixed(2);
    document.getElementById("vAy").textContent = d.ay.toFixed(2);
    document.getElementById("vAz").textContent = d.az.toFixed(2);

    document.getElementById("outYawTxt").textContent   = `${d.sYaw.toFixed(1)}° (${d.uYaw} µs)`;
    document.getElementById("outPitchTxt").textContent = `${d.sPitch.toFixed(1)}° (${d.uPitch} µs)`;
    document.getElementById("outRollTxt").textContent  = `${d.sRoll.toFixed(1)}° (${d.uRoll} µs)`;

    if (!graphPaused) {
      const pushCap = (arr, v) => { arr.push(v); if (arr.length > maxPts) arr.shift(); };
      pushCap(hist.r, d.roll);
      pushCap(hist.p, d.pitch);
      pushCap(hist.y, d.yaw);
      pushCap(hist.sr, d.sRoll - 90);
      pushCap(hist.sp, d.sPitch - 90);
      pushCap(hist.sy, d.sYaw - 90);
      drawGraph();
    }

    if (recordingCSV) {
      csvRows.push(`${Date.now()},${d.mode},${d.roll.toFixed(2)},${d.pitch.toFixed(2)},${d.yaw.toFixed(2)},${d.gx.toFixed(2)},${d.gy.toFixed(2)},${d.gz.toFixed(2)},${d.ax.toFixed(3)},${d.ay.toFixed(3)},${d.az.toFixed(3)},${d.sRoll.toFixed(2)},${d.sPitch.toFixed(2)},${d.sYaw.toFixed(2)},${d.uRoll},${d.uPitch},${d.uYaw}`);
    }
  } catch (e) {
    document.getElementById("connBadge").textContent = "Disconnected";
    document.getElementById("connBadge").style.color = "var(--red)";
  }
  setTimeout(pollTelemetry, 65);
}

addLog("Dashboard ready. Polling ESP32 telemetry...");
pollTelemetry();
</script>
</body>
</html>
)rawliteral";

// ==================== IMU INITIALIZATION & CALIBRATION ====================
void calibrateGyro() {
  float sumX = 0, sumY = 0, sumZ = 0;
  const int samples = 300;

  for (int i = 0; i < samples; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x43); // Gyro XOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, (uint8_t)6, (uint8_t)true);
    if (Wire.available() == 6) {
      sumX += (int16_t)((Wire.read() << 8) | Wire.read());
      sumY += (int16_t)((Wire.read() << 8) | Wire.read());
      sumZ += (int16_t)((Wire.read() << 8) | Wire.read());
    }
    delay(2);
  }
  gxOff = sumX / samples;
  gyOff = sumY / samples;
  gzOff = sumZ / samples;
  imuYaw = 0.0f;
}

void initIMU() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000); // 400 kHz Fast I2C

  // Wake MPU-6500 / MPU-6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  // Enable ~41 Hz Digital Low-Pass Filter to reject servo vibration
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission();

  delay(150);
  calibrateGyro();
}

void updateIMU(float dt) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true);

  if (Wire.available() == 14) {
    int16_t rawAx = (Wire.read() << 8) | Wire.read();
    int16_t rawAy = (Wire.read() << 8) | Wire.read();
    int16_t rawAz = (Wire.read() << 8) | Wire.read();
    Wire.read(); Wire.read(); // Skip temp bytes
    int16_t rawGx = (Wire.read() << 8) | Wire.read();
    int16_t rawGy = (Wire.read() << 8) | Wire.read();
    int16_t rawGz = (Wire.read() << 8) | Wire.read();

    ax = rawAx / 16384.0f;
    ay = rawAy / 16384.0f;
    az = rawAz / 16384.0f;

    gx = (rawGx - gxOff) / 131.0f;
    gy = (rawGy - gyOff) / 131.0f;
    gz = (rawGz - gzOff) / 131.0f;

    // Accelerometer tilt angles (deg)
    float accelRoll  = atan2f(ay, az) * 57.2957795f;
    float accelPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2957795f;

    // Complementary filter for drift-free Roll & Pitch
    imuRoll  = 0.96f * (imuRoll  + gx * dt) + 0.04f * accelRoll;
    imuPitch = 0.96f * (imuPitch + gy * dt) + 0.04f * accelPitch;

    // Deadband-filtered gyro integration for Yaw
    if (fabsf(gz) > 0.45f) {
      imuYaw += gz * dt;
    }
  }
}

// ==================== SERVO OUTPUT & STABILIZATION ====================
int degToMicroseconds(float deg) {
  float clamped = constrain(deg, minServoDeg, maxServoDeg);
  return (int)(500.0f + (clamped / 180.0f) * 2000.0f);
}

void updateGimbalServos() {
  if (controlMode == 0) {
    // Mode 0: Direct Manual Slider + Center Trim
    outYawDeg   = 90.0f + trimYaw   + (dirYaw   * targetYaw);
    outPitchDeg = 90.0f + trimPitch + (dirPitch * targetPitch);
    outRollDeg  = 90.0f + trimRoll  + (dirRoll  * targetRoll);
  } 
  else if (controlMode == 1) {
    // Mode 1: Feedforward Stabilization (IMU mounted on gimbal handle/base)
    outYawDeg   = 90.0f + trimYaw   + (dirYaw   * (targetYaw   - imuYaw));
    outPitchDeg = 90.0f + trimPitch + (dirPitch * (targetPitch - imuPitch));
    outRollDeg  = 90.0f + trimRoll  + (dirRoll  * (targetRoll  - imuRoll));
  } 
  else if (controlMode == 2) {
    // Mode 2: Closed-Loop Stabilization (IMU mounted on moving camera tray)
    float errYaw   = targetYaw   - imuYaw;
    float errPitch = targetPitch - imuPitch;
    float errRoll  = targetRoll  - imuRoll;

    if (fabsf(errYaw)   > 0.3f) outYawDeg   += dirYaw   * closedLoopKp * errYaw;
    if (fabsf(errPitch) > 0.3f) outPitchDeg += dirPitch * closedLoopKp * errPitch;
    if (fabsf(errRoll)  > 0.3f) outRollDeg  += dirRoll  * closedLoopKp * errRoll;
  }

  outYawDeg   = constrain(outYawDeg,   minServoDeg, maxServoDeg);
  outPitchDeg = constrain(outPitchDeg, minServoDeg, maxServoDeg);
  outRollDeg  = constrain(outRollDeg,  minServoDeg, maxServoDeg);

  outYawUs   = degToMicroseconds(outYawDeg);
  outPitchUs = degToMicroseconds(outPitchDeg);
  outRollUs  = degToMicroseconds(outRollDeg);

  yawServo.writeMicroseconds(outYawUs);
  pitchServo.writeMicroseconds(outPitchUs);
  rollServo.writeMicroseconds(outRollUs);
}

// ==================== WEB SERVER ROUTES ====================
void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleTelemetry() {
  char json[320];
  snprintf(json, sizeof(json),
    "{\"mode\":%d,\"hz\":%.1f,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
    "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
    "\"sYaw\":%.1f,\"sPitch\":%.1f,\"sRoll\":%.1f,\"uYaw\":%d,\"uPitch\":%d,\"uRoll\":%d}",
    controlMode, loopHz, ax, ay, az, gx, gy, gz, imuRoll, imuPitch, imuYaw,
    outYawDeg, outPitchDeg, outRollDeg, outYawUs, outPitchUs, outRollUs
  );
  server.send(200, "application/json", json);
}

void handleSet() {
  if (server.hasArg("mode"))      controlMode  = server.arg("mode").toInt();
  if (server.hasArg("tYaw"))      targetYaw    = server.arg("tYaw").toFloat();
  if (server.hasArg("tPitch"))    targetPitch  = server.arg("tPitch").toFloat();
  if (server.hasArg("tRoll"))     targetRoll   = server.arg("tRoll").toFloat();
  if (server.hasArg("trimYaw"))   trimYaw      = server.arg("trimYaw").toFloat();
  if (server.hasArg("trimPitch")) trimPitch    = server.arg("trimPitch").toFloat();
  if (server.hasArg("trimRoll"))  trimRoll     = server.arg("trimRoll").toFloat();
  if (server.hasArg("invYaw"))    dirYaw       = server.arg("invYaw").toInt();
  if (server.hasArg("invPitch"))  dirPitch     = server.arg("invPitch").toInt();
  if (server.hasArg("invRoll"))   dirRoll      = server.arg("invRoll").toInt();
  if (server.hasArg("kp"))        closedLoopKp = server.arg("kp").toFloat();
  if (server.hasArg("minA"))      minServoDeg  = constrain(server.arg("minA").toFloat(), 0.0f, 85.0f);
  if (server.hasArg("maxA"))      maxServoDeg  = constrain(server.arg("maxA").toFloat(), 95.0f, 180.0f);
  server.send(200, "text/plain", "OK");
}

void handleCmd() {
  String act = server.arg("action");
  if (act == "calibrate") {
    calibrateGyro();
    server.send(200, "text/plain", "Gyro calibrated & yaw zeroed");
  } else if (act == "zero_yaw") {
    imuYaw = 0.0f;
    server.send(200, "text/plain", "Yaw reset to 0.0 deg");
  } else if (act == "center") {
    controlMode = 0;
    targetYaw = targetPitch = targetRoll = 0.0f;
    outYawDeg = 90.0f + trimYaw;
    outPitchDeg = 90.0f + trimPitch;
    outRollDeg = 90.0f + trimRoll;
    server.send(200, "text/plain", "All axes locked at center");
  } else {
    server.send(400, "text/plain", "Unknown command");
  }
}

// ==================== MAIN SETUP & LOOP ====================
void setup() {
  Serial.begin(115200);

  // 1. Attach servos immediately at neutral 1500 us
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);

  yawServo.setPeriodHertz(50);
  pitchServo.setPeriodHertz(50);
  rollServo.setPeriodHertz(50);

  yawServo.attach(YAW_PIN, 500, 2500);
  pitchServo.attach(PITCH_PIN, 500, 2500);
  rollServo.attach(ROLL_PIN, 500, 2500);

  yawServo.writeMicroseconds(1500);
  pitchServo.writeMicroseconds(1500);
  rollServo.writeMicroseconds(1500);

  // 2. Initialize & calibrate MPU-6500
  Serial.println("Calibrating MPU-6500... keep gimbal still.");
  initIMU();

  // 3. Start standalone Wi-Fi Access Point & HTTP Web Server
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("Wi-Fi AP Started: ");
  Serial.println(AP_SSID);
  Serial.print("Open in browser: http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/api/telemetry", handleTelemetry);
  server.on("/api/set", handleSet);
  server.on("/api/cmd", handleCmd);
  server.begin();

  lastLoopMicros = micros();
}

void loop() {
  server.handleClient();

  // Run fixed 100 Hz (10,000 us) IMU + Gimbal control cycle
  unsigned long now = micros();
  if (now - lastLoopMicros >= 10000) {
    float dt = (now - lastLoopMicros) / 1000000.0f;
    lastLoopMicros = now;
    loopHz = 1.0f / dt;

    updateIMU(dt);
    updateGimbalServos();
  }
}
