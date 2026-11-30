#include <WiFi.h>
#include <driver/gpio.h>
#include <esp_http_server.h>
#include <esp_log.h>
#include <esp_rom_gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <soc/uart_periph.h>
#include <string.h>
#include <unistd.h>

// =========================================================================
// WiFi SoftAP Configuration (Cung ten/mat khau voi Project_Motion)
// =========================================================================
static const char *AP_SSID = "XE_CAN_BANG_WIFI";
static const char *AP_PASS = "12345678";

// =========================================================================
// UART & Pin Configuration (ESP32-C6 SuperMini <-> STM32L476RG LPUART1)
//   ESP32 RX (GPIO17) <-> STM32 TX (A4 / PC1)
//   ESP32 TX (GPIO18 va dong bo ra chan in "TX" GPIO16) <-> STM32 RX (D6 / PB10)
//   5V <-> 5V, GND <-> GND
// =========================================================================
static const int RX_PIN = 17;
static const int TX_PIN = 18;
static const int TX0_ALT_PIN = 16;
static const int LED_BUILTIN_C6 = 15;

HardwareSerial stm32Serial(1);
static httpd_handle_t httpServer = nullptr;
static SemaphoreHandle_t stateMutex = nullptr;

// Line ring buffer from STM32 -> WebSocket clients (protected by stateMutex)
static const size_t RX_LINE_CAP = 256;
static const size_t RX_QUEUE_DEPTH = 64;
static const uint32_t WS_FLUSH_INTERVAL_MS = 40;
static char lineQueue[RX_QUEUE_DEPTH][RX_LINE_CAP];
static size_t qHead = 0;
static size_t qTail = 0;
static bool broadcastPending = false;
static uint32_t lastWsFlushMs = 0;
static uint32_t txCmdCount = 0;
static uint32_t rxLineCount = 0;

// UART line assembler (loop task only)
static char uartLineBuf[RX_LINE_CAP];
static size_t uartLineLen = 0;

// =========================================================================
// Embedded Web PID Tuning Panel (Chinh live PID + Tai file log .txt)
// =========================================================================
static const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>WiFi PID Panel · STM32 + ESP32-C6</title>
<style>
  * { box-sizing:border-box; }
  body {
    margin:0; padding:10px; font-family:system-ui,-apple-system,Segoe UI,sans-serif;
    background:#0f172a; color:#f8fafc; display:flex; flex-direction:column; align-items:center;
  }
  .wrap { width:100%; max-width:540px; }
  h2 { margin:2px 0 8px; font-size:17px; color:#38bdf8; text-align:center; }
  .sticky-top {
    position:sticky; top:0; z-index:20; background:#0f172a; padding:6px 0 8px;
    border-bottom:1px solid #1e293b; margin-bottom:8px;
  }
  .btn-stop-big {
    width:100%; padding:13px; border:none; border-radius:10px; background:#dc2626;
    color:#fff; font-size:16px; font-weight:800; letter-spacing:.5px; cursor:pointer;
    margin-bottom:6px; box-shadow:0 2px 10px rgba(220,38,38,.45);
  }
  .btn-stop-big:active { background:#991b1b; transform:scale(.99); }
  .row { display:flex; gap:6px; flex-wrap:wrap; align-items:center; margin-bottom:6px; }
  .badges { display:flex; gap:6px; flex-wrap:wrap; justify-content:center; margin-bottom:6px; }
  .badge {
    font-size:11px; font-weight:700; padding:4px 8px; border-radius:999px;
    background:#1e293b; border:1px solid #334155; color:#cbd5e1;
  }
  .badge.ok { background:#064e3b; border-color:#10b981; color:#a7f3d0; }
  .badge.warn { background:#78350f; border-color:#f59e0b; color:#fde68a; }
  .badge.err { background:#7f1d1d; border-color:#ef4444; color:#fecaca; }
  .card {
    background:#1e293b; border:1px solid #334155; border-radius:11px;
    padding:10px; margin-bottom:10px;
  }
  .card h3 { margin:0 0 8px; font-size:13px; color:#38bdf8; text-transform:uppercase; letter-spacing:.4px; }
  .grid3 { display:grid; grid-template-columns:repeat(3,1fr); gap:6px; }
  .stat { background:#0f172a; border-radius:8px; padding:6px 5px; text-align:center; }
  .stat .k { font-size:10px; color:#94a3b8; }
  .stat .v { font-size:14px; font-weight:700; color:#f1f5f9; margin-top:2px; }
  .btn {
    flex:1; min-width:60px; padding:9px 8px; border:1px solid #334155; border-radius:8px;
    background:#334155; color:#f8fafc; font-weight:700; font-size:12px; cursor:pointer;
  }
  .btn:active { transform:scale(.97); }
  .btn.green { background:#059669; border-color:#10b981; }
  .btn.blue { background:#0284c7; border-color:#38bdf8; }
  .btn.purple { background:#7c3aed; border-color:#a78bfa; }
  .btn.amber { background:#b45309; border-color:#f59e0b; }
  .btn.red { background:#b91c1c; border-color:#ef4444; }
  .btn.sm { flex:0 0 auto; padding:7px 9px; font-size:11px; min-width:44px; }
  .field-row { display:flex; gap:5px; align-items:center; margin-bottom:7px; flex-wrap:wrap; }
  .field-row label { font-size:12px; font-weight:700; color:#cbd5e1; min-width:52px; }
  input[type="text"], input[type="number"] {
    flex:1; min-width:58px; width:64px; padding:7px 6px; border-radius:7px;
    border:1px solid #475569; background:#0f172a; color:#f8fafc; font-size:13px; font-weight:600;
  }
  .hint { font-size:11px; color:#94a3b8; line-height:1.4; margin:4px 0 0; }
  #logBox {
    width:100%; height:220px; background:#020617; color:#cbd5e1;
    border:1px solid #334155; border-radius:8px; padding:6px; resize:vertical;
    font-family:ui-monospace,SFMono-Regular,Consolas,monospace; font-size:11px; line-height:1.35;
  }
</style>
</head>
<body>
<div class="wrap">
  <h2>WiFi PID Panel · STM32 + ESP32-C6</h2>

  <div class="sticky-top">
    <button class="btn-stop-big" onclick="sendStop()">DỪNG KHẨN CẤP (X / ESC)</button>
    <div class="row" style="margin-bottom:4px;">
      <button class="btn green" onclick="sendCmd('ARM')">ARM (Cân bằng)</button>
      <button class="btn amber" onclick="sendCmd('C')">Calib (C)</button>
      <button class="btn purple" onclick="sendCmd('SETZERO')">SetZero</button>
      <button class="btn blue" id="btnLogToggle" onclick="toggleStream()">LOG: 5Hz</button>
    </div>
    <div class="badges">
      <span id="wsBadge" class="badge warn">WS: Đang kết nối...</span>
      <span id="modeBadge" class="badge">MODE: --</span>
      <span id="imuBadge" class="badge">IMU: --</span>
      <span id="reasonBadge" class="badge">REASON: --</span>
    </div>
  </div>

  <div class="card">
    <h3>Thông số trực tiếp (Live Telemetry)</h3>
    <div class="grid3">
      <div class="stat"><div class="k">Góc ANG (°)</div><div class="v" id="sAng">--</div></div>
      <div class="stat"><div class="k">RATE (°/s)</div><div class="v" id="sRate">--</div></div>
      <div class="stat"><div class="k">Yaw GZ (°/s)</div><div class="v" id="sGz">--</div></div>
      <div class="stat"><div class="k">PWM A / B</div><div class="v" id="sPwm">--</div></div>
      <div class="stat"><div class="k">TURN / TREF</div><div class="v" id="sTurn">--</div></div>
      <div class="stat"><div class="k">X (cm) / V</div><div class="v" id="sXV">--</div></div>
      <div class="stat"><div class="k">ENC L / R</div><div class="v" id="sEnc">--</div></div>
      <div class="stat"><div class="k">Mẫu N</div><div class="v" id="sN">--</div></div>
      <div class="stat"><div class="k">IMU AGE (ms)</div><div class="v" id="sAge">--</div></div>
    </div>
  </div>

  <div class="card">
    <h3>Preset nhanh</h3>
    <div class="row">
      <button class="btn green" onclick="applyPpoStd()">1. PPO v3 Chuẩn (Khuyên dùng)</button>
      <button class="btn blue" onclick="applyPpoSoft()">2. PPO v3 Dịu (BOOST 0.85)</button>
      <button class="btn purple" onclick="applyPidLegacy()">3. PID Chuẩn cũ (MODE 0)</button>
    </div>
    <p class="hint">
      • <b>PPO v3 Chuẩn</b>: MODE=3, ENC=1, DEAD=125, RAMP=45, BOOST=1.00, LPF=0.50.<br>
      • <b>PPO v3 Dịu</b>: MODE=3, ENC=1, DEAD=125, RAMP=45, BOOST=0.85, LPF=0.50 (giảm giật nếu xe quá nhạy).<br>
      • <b>PID Chuẩn cũ</b>: MODE=0, ENC=1, DEAD=85, RAMP=90 (chế độ PID dự phòng).
    </p>
  </div>

  <div class="card">
    <h3>Chỉnh Live thông số</h3>

    <div class="field-row">
      <label>ZERO (°)</label>
      <input id="fZero" type="number" step="0.05" value="4.50">
      <button class="btn sm" onclick="nudgeZero(-0.5)">-0.5</button>
      <button class="btn sm" onclick="nudgeZero(-0.1)">-0.1</button>
      <button class="btn sm" onclick="nudgeZero(0.1)">+0.1</button>
      <button class="btn sm" onclick="nudgeZero(0.5)">+0.5</button>
      <button class="btn sm blue" onclick="sendZero()">Gửi</button>
    </div>

    <div class="field-row">
      <label>PID góc</label>
      <input id="fKp" type="number" step="1" value="115" title="Kp">
      <input id="fKi" type="number" step="0.1" value="0" title="Ki">
      <input id="fKd" type="number" step="0.1" value="6.0" title="Kd">
      <button class="btn sm blue" onclick="sendPid()">Gửi PID</button>
    </div>

    <div class="field-row">
      <label>PPID</label>
      <input id="fPKp" type="number" step="0.5" value="14.0" title="Kp_pos">
      <input id="fPKi" type="number" step="0.1" value="0.5" title="Ki_pos">
      <input id="fPKd" type="number" step="0.5" value="30.0" title="Kd_pos">
      <button class="btn sm blue" onclick="sendPPid()">Gửi PPID</button>
    </div>

    <div class="field-row">
      <label>Vị trí</label>
      <button class="btn sm red" onclick="sendCmd('ENC 0')">Tắt ENC 0</button>
      <button class="btn sm green" onclick="sendCmd('ENC 1')">Bật ENC 1</button>
      <label style="min-width:auto;margin-left:6px;">YPID</label>
      <input id="fYKp" type="number" step="0.05" value="0.25" style="max-width:64px;">
      <input id="fYKd" type="number" step="0.05" value="0.70" style="max-width:64px;">
      <button class="btn sm blue" onclick="sendYPid()">Gửi</button>
    </div>

    <div class="field-row">
      <label>DEAD</label>
      <input id="fDead" type="number" step="5" value="125">
      <button class="btn sm blue" onclick="sendCmd('DEAD '+val('fDead'))">Gửi</button>
      <label style="min-width:44px;margin-left:4px;">RAMP</label>
      <input id="fRamp" type="number" step="5" value="45">
      <button class="btn sm blue" onclick="sendCmd('RAMP '+val('fRamp'))">Gửi</button>
    </div>

    <div class="field-row">
      <label>PPO v3</label>
      <label style="min-width:auto;">BOOST</label>
      <input id="fBoost" type="number" step="0.05" value="1.00" title="0.50..1.50">
      <button class="btn sm blue" onclick="sendCmd('BOOST '+val('fBoost'))">Gửi</button>
      <label style="min-width:auto;margin-left:4px;">LPF</label>
      <input id="fLpf" type="number" step="0.05" value="0.50" title="0.10..1.00">
      <button class="btn sm blue" onclick="sendCmd('LPF '+val('fLpf'))">Gửi</button>
    </div>

    <div class="field-row">
      <label>KP2</label>
      <input id="fKp2Thr" type="number" step="0.5" value="2.0" title="Ngưỡng (°), 0=tắt">
      <input id="fKp2Mult" type="number" step="0.2" value="2.0" title="Hệ số nhân (1..4)">
      <button class="btn sm blue" onclick="sendKp2()">Gửi KP2</button>
      <button class="btn sm" onclick="sendCmd('KP2 0')">Tắt</button>
    </div>

    <div class="field-row">
      <label>TLIM (°)</label>
      <input id="fTlim0" type="number" step="0.5" value="5.0" title="Trần đứng yên (0.5..10)">
      <input id="fTlim15" type="number" step="0.5" value="5.0" title="Trần ở 15cm/s (0.5..d0)">
      <button class="btn sm blue" onclick="sendTlim()">Gửi TLIM</button>
    </div>

    <div class="field-row">
      <label>BEMF</label>
      <input id="fBemf" type="number" step="1" value="0" title="Bù Back-EMF 0..30 PWM/(cm/s)">
      <button class="btn sm blue" onclick="sendBemf()">Gửi BEMF</button>
      <button class="btn sm" onclick="sendCmd('BEMF 0')">Tắt</button>
    </div>

    <div class="field-row">
      <label>Test M</label>
      <input id="fMA" type="number" step="10" value="-130" title="Motor A">
      <input id="fMB" type="number" step="10" value="-130" title="Motor B">
      <button class="btn sm amber" onclick="sendCmd('M '+val('fMA')+' '+val('fMB'))">Chạy 2s</button>
      <button class="btn sm" onclick="sendCmd('M 0 0')">Dừng</button>
    </div>

    <div class="field-row" style="margin-bottom:0;">
      <label>Lệnh</label>
      <input id="fRaw" type="text" placeholder="VD: STATUS, DIAG, LIMIT 999">
      <button class="btn sm blue" onclick="sendRaw()">Gửi</button>
      <button class="btn sm" onclick="sendCmd('STATUS')">STATUS</button>
    </div>
  </div>

  <div class="card">
    <div class="row" style="justify-content:space-between;margin-bottom:6px;">
      <h3 style="margin:0;">Log Telemetry (<span id="logCnt">0</span> dòng · hiện 200 cuối)</h3>
      <div style="display:flex;gap:5px;">
        <button class="btn sm" id="btnPause" onclick="togglePause()">Tạm dừng</button>
        <button class="btn sm green" onclick="downloadLog()">Tải .txt</button>
        <button class="btn sm blue" id="btnCopy" onclick="copyLog()">Copy</button>
        <button class="btn sm red" onclick="clearLog()">Xóa</button>
      </div>
    </div>
    <textarea id="logBox" readonly placeholder="Đang chờ dữ liệu từ STM32..."></textarea>
    <p class="hint">Lưu tối đa 6000 dòng trong RAM (60s @ 100Hz; chỉ vẽ 200 dòng cuối để tránh lag). Bấm <b>LOG: 5Hz/50Hz/100Hz</b> để đổi tốc độ, <b>Tải .txt</b> hoặc <b>Copy</b> để xuất log.</p>
  </div>
</div>

<script>
  let ws = null;
  let reconnectTimer = null;
  let logMode = 1; // 0=OFF, 1=5Hz (LOG 1), 2=50Hz (LOG 2), 3=100Hz (LOG 3)
  let logPaused = false;
  let lastFastStatMs = 0;
  const MAX_LOG_LINES = 6000;
  const DISPLAY_LOG_LINES = 200;
  const LOG_RENDER_MS = 250;
  const logLines = [];
  let logDirty = false;
  let logRenderTimer = null;
  let batchBusy = false;

  function pad2(n) { return String(n).padStart(2, "0"); }
  function nowHms() {
    const d = new Date();
    return pad2(d.getHours()) + ":" + pad2(d.getMinutes()) + ":" + pad2(d.getSeconds());
  }
  function val(id) { return (document.getElementById(id).value || "").trim().replace(",", "."); }

  function flushLogRender() {
    logRenderTimer = null;
    if (!logDirty) return;
    logDirty = false;
    document.getElementById("logCnt").innerText = String(logLines.length);
    const box = document.getElementById("logBox");
    const start = Math.max(0, logLines.length - DISPLAY_LOG_LINES);
    box.value = logLines.slice(start).join("\n");
    box.scrollTop = box.scrollHeight;
  }

  function scheduleLogRender() {
    logDirty = true;
    if (!logRenderTimer) {
      logRenderTimer = setTimeout(flushLogRender, LOG_RENDER_MS);
    }
  }

  function appendLog(prefix, text) {
    if (logPaused) return;
    logLines.push(nowHms() + " " + prefix + " " + text);
    if (logLines.length > MAX_LOG_LINES) logLines.shift();
    scheduleLogRender();
  }

  function parseFields(line) {
    const out = {};
    const parts = line.split(/\s+/);
    for (let i = 0; i < parts.length; i++) {
      const idx = parts[i].indexOf("=");
      if (idx > 0) out[parts[i].substring(0, idx)] = parts[i].substring(idx + 1);
    }
    return out;
  }

  const LOG_LABELS = ["LOG: OFF", "LOG: 5Hz", "LOG: 50Hz", "LOG: 100Hz"];
  function updateLogBtn() {
    document.getElementById("btnLogToggle").innerText = LOG_LABELS[logMode] || "LOG: 5Hz";
  }

  function handleLine(line) {
    appendLog("←", line);
    if (line.startsWith("F,")) {
      const now = Date.now();
      if (now - lastFastStatMs < 100) return;
      const p = line.split(",");
      if (p.length >= 9) {
        lastFastStatMs = now;
        document.getElementById("sN").innerText = p[1];
        document.getElementById("sAng").innerText = p[2];
        document.getElementById("sRate").innerText = p[3];
        document.getElementById("sPwm").innerText = p[4] + " / " + p[5];
        document.getElementById("sXV").innerText = p[6] + " / " + p[7];
        document.getElementById("sTurn").innerText = "TREF " + p[8] + "°";
      }
      return;
    }
    if (line === "LOG OFF") { logMode = 0; updateLogBtn(); return; }
    if (line === "LOG ON") { logMode = 1; updateLogBtn(); return; }
    if (line === "LOG FAST 50HZ") { logMode = 2; updateLogBtn(); return; }
    if (line === "LOG FAST 100HZ") { logMode = 3; updateLogBtn(); return; }
    if (line.startsWith("MODE=")) {
      const f = parseFields(line);
      const mode = f.MODE || "--";
      const imu = f.IMU || "--";
      const reason = f.REASON || "--";
      const mb = document.getElementById("modeBadge");
      mb.innerText = "MODE: " + mode;
      mb.className = "badge " + (mode === "BALANCE" ? "ok" : (mode === "FAULT" ? "err" : "warn"));
      const ib = document.getElementById("imuBadge");
      ib.innerText = "IMU: " + imu;
      ib.className = "badge " + (imu === "OK" ? "ok" : "err");
      document.getElementById("reasonBadge").innerText = "REASON: " + reason;

      if (f.ANG !== undefined) document.getElementById("sAng").innerText = f.ANG;
      if (f.RATE !== undefined) document.getElementById("sRate").innerText = f.RATE;
      if (f.GZ !== undefined) document.getElementById("sGz").innerText = f.GZ;
      if (f.A !== undefined && f.B !== undefined) document.getElementById("sPwm").innerText = f.A + " / " + f.B;
      if (f.TURN !== undefined && f.TREF !== undefined) document.getElementById("sTurn").innerText = f.TURN + " / " + f.TREF + "°";
      if (f.X !== undefined && f.V !== undefined) document.getElementById("sXV").innerText = f.X + " / " + f.V;
      if (f.ENC !== undefined) document.getElementById("sEnc").innerText = f.ENC;
      if (f.N !== undefined) document.getElementById("sN").innerText = f.N;
      if (f.AGE !== undefined) document.getElementById("sAge").innerText = f.AGE;
    } else if (line.startsWith("PID=")) {
      const f = parseFields(line);
      if (f.PID) {
        const p = f.PID.split(",");
        if (p.length === 3) {
          document.getElementById("fKp").value = parseFloat(p[0]);
          document.getElementById("fKi").value = parseFloat(p[1]);
          document.getElementById("fKd").value = parseFloat(p[2]);
        }
      }
      if (f.PPID) {
        const p = f.PPID.split(",");
        if (p.length === 3) {
          document.getElementById("fPKp").value = parseFloat(p[0]);
          document.getElementById("fPKi").value = parseFloat(p[1]);
          document.getElementById("fPKd").value = parseFloat(p[2]);
        }
      }
      if (f.YPID) {
        const p = f.YPID.split(",");
        if (p.length === 2) {
          document.getElementById("fYKp").value = parseFloat(p[0]);
          document.getElementById("fYKd").value = parseFloat(p[1]);
        }
      }
      if (f.ZERO !== undefined) document.getElementById("fZero").value = parseFloat(f.ZERO);
      if (f.DEAD !== undefined) document.getElementById("fDead").value = parseInt(f.DEAD, 10);
      if (f.RAMP !== undefined) document.getElementById("fRamp").value = parseInt(f.RAMP, 10);
    } else if (line.startsWith("CTRL ")) {
      const f = parseFields(line);
      if (f.KP2) {
        const p = f.KP2.split(",");
        if (p.length === 2) {
          document.getElementById("fKp2Thr").value = parseFloat(p[0]);
          document.getElementById("fKp2Mult").value = parseFloat(p[1]);
        }
      }
      if (f.TLIM) {
        const p = f.TLIM.split(",");
        if (p.length === 2) {
          document.getElementById("fTlim0").value = parseFloat(p[0]);
          document.getElementById("fTlim15").value = parseFloat(p[1]);
        }
      }
      if (f.BEMF !== undefined) document.getElementById("fBemf").value = parseFloat(f.BEMF);
      if (f.BOOST !== undefined) document.getElementById("fBoost").value = parseFloat(f.BOOST);
      if (f.LPF !== undefined) document.getElementById("fLpf").value = parseFloat(f.LPF);
    }
  }

  function sendCmd(cmd) {
    cmd = (cmd || "").trim();
    if (!cmd) return;
    appendLog("→", cmd);
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(cmd);
    } else {
      fetch("/cmd?c=" + encodeURIComponent(cmd), { cache: "no-store" }).catch(() => {});
    }
  }

  function sendStop() { sendCmd("X"); }
  function sendZero() { sendCmd("ZERO " + val("fZero")); }
  function nudgeZero(delta) {
    let z = parseFloat(val("fZero"));
    if (isNaN(z)) z = 0;
    z = Math.max(-15, Math.min(15, Math.round((z + delta) * 100) / 100));
    document.getElementById("fZero").value = z.toFixed(2);
    sendCmd("ZERO " + z.toFixed(2));
  }
  function sendPid() { sendCmd("PID " + val("fKp") + " " + val("fKi") + " " + val("fKd")); }
  function sendPPid() { sendCmd("PPID " + val("fPKp") + " " + val("fPKi") + " " + val("fPKd")); }
  function sendYPid() { sendCmd("YPID " + val("fYKp") + " " + val("fYKd")); }
  function sendKp2() {
    const thr = parseFloat(val("fKp2Thr"));
    if (thr === 0) sendCmd("KP2 0");
    else sendCmd("KP2 " + val("fKp2Thr") + " " + val("fKp2Mult"));
  }
  function sendTlim() { sendCmd("TLIM " + val("fTlim0") + " " + val("fTlim15")); }
  function sendBemf() { sendCmd("BEMF " + val("fBemf")); }
  function sendRaw() {
    const el = document.getElementById("fRaw");
    const c = el.value.trim();
    if (!c) return;
    sendCmd(c);
    el.value = "";
  }

  function sendBatch(cmds) {
    if (batchBusy) return;
    batchBusy = true;
    cmds.forEach((c, idx) => setTimeout(() => {
      sendCmd(c);
      if (idx === cmds.length - 1) batchBusy = false;
    }, idx * 90));
  }
  function applyPpoStd() {
    sendBatch(["MODE 3", "ENC 1", "DEAD 125", "RAMP 45", "BOOST 1.00", "LPF 0.50"]);
  }
  function applyPpoSoft() {
    sendBatch(["MODE 3", "ENC 1", "DEAD 125", "RAMP 45", "BOOST 0.85", "LPF 0.50"]);
  }
  function applyPidLegacy() {
    sendBatch(["MODE 0", "ENC 1", "DEAD 85", "RAMP 90"]);
  }

  function toggleStream() {
    logMode = (logMode + 1) % 4;
    updateLogBtn();
    sendCmd("LOG " + logMode);
  }
  function togglePause() {
    logPaused = !logPaused;
    document.getElementById("btnPause").innerText = logPaused ? "Tiếp tục" : "Tạm dừng";
  }
  function clearLog() {
    logLines.length = 0;
    logDirty = false;
    if (logRenderTimer) { clearTimeout(logRenderTimer); logRenderTimer = null; }
    document.getElementById("logCnt").innerText = "0";
    document.getElementById("logBox").value = "";
  }
  function fallbackCopy(text) {
    const tmp = document.createElement("textarea");
    tmp.value = text;
    tmp.style.position = "fixed";
    tmp.style.opacity = "0";
    document.body.appendChild(tmp);
    tmp.focus();
    tmp.select();
    try { document.execCommand("copy"); } catch (_) {}
    document.body.removeChild(tmp);
  }
  function copyLog() {
    const fullText = logLines.join("\r\n");
    if (navigator.clipboard && navigator.clipboard.writeText) {
      navigator.clipboard.writeText(fullText).catch(() => fallbackCopy(fullText));
    } else {
      fallbackCopy(fullText);
    }
    const b = document.getElementById("btnCopy");
    b.innerText = "Đã Copy";
    setTimeout(() => { b.innerText = "Copy"; }, 1200);
  }
  function downloadLog() {
    const d = new Date();
    const fname = "PID_log_" + d.getFullYear() + pad2(d.getMonth() + 1) + pad2(d.getDate()) + "_" +
                  pad2(d.getHours()) + pad2(d.getMinutes()) + pad2(d.getSeconds()) + ".txt";
    const blob = new Blob([logLines.join("\r\n") + "\r\n"], { type: "text/plain;charset=utf-8" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = fname;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  function connectWS() {
    if (ws && (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING)) return;
    const proto = (location.protocol === "https:") ? "wss://" : "ws://";
    ws = new WebSocket(proto + location.host + "/ws");
    ws.onopen = () => {
      const b = document.getElementById("wsBadge");
      b.innerText = "WS: ĐÃ KẾT NỐI";
      b.className = "badge ok";
      setTimeout(() => sendCmd("STATUS"), 120);
      setTimeout(() => sendCmd("LOG " + logMode), 260);
    };
    ws.onclose = () => {
      const b = document.getElementById("wsBadge");
      b.innerText = "WS: MẤT KẾT NỐI";
      b.className = "badge err";
      if (!reconnectTimer) {
        reconnectTimer = setTimeout(() => { reconnectTimer = null; connectWS(); }, 900);
      }
    };
    ws.onerror = () => { if (ws) ws.close(); };
    ws.onmessage = (ev) => {
      const lines = (ev.data || "").split("\n");
      for (let i = 0; i < lines.length; i++) {
        const line = lines[i].trim();
        if (line) handleLine(line);
      }
    };
  }

  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape") { e.preventDefault(); sendStop(); }
  });
  document.getElementById("fRaw").addEventListener("keydown", (e) => {
    if (e.key === "Enter") { e.preventDefault(); sendRaw(); }
  });

  connectWS();
</script>
</body>
</html>
)rawliteral";

// =========================================================================
// Helpers
// =========================================================================
static int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

static void urlDecode(const char *src, char *dst, size_t dstCap) {
  size_t out = 0;
  for (size_t i = 0; src[i] != '\0' && out + 1 < dstCap; ++i) {
    if (src[i] == '+') {
      dst[out++] = ' ';
    } else if (src[i] == '%' && src[i + 1] != '\0' && src[i + 2] != '\0') {
      int hi = hexDigit(src[i + 1]);
      int lo = hexDigit(src[i + 2]);
      if (hi >= 0 && lo >= 0) {
        dst[out++] = static_cast<char>((hi << 4) | lo);
        i += 2;
      } else {
        dst[out++] = src[i];
      }
    } else {
      dst[out++] = src[i];
    }
  }
  dst[out] = '\0';
}

static void sendStm32Line(const char *rawCmd) {
  if (!rawCmd) return;
  while (*rawCmd == ' ' || *rawCmd == '\t' || *rawCmd == '\r' || *rawCmd == '\n') rawCmd++;
  size_t len = strnlen(rawCmd, 120);
  while (len > 0 && (rawCmd[len - 1] == ' ' || rawCmd[len - 1] == '\t' ||
                     rawCmd[len - 1] == '\r' || rawCmd[len - 1] == '\n')) {
    len--;
  }
  if (len == 0) return;

  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    if (len == 1 && (rawCmd[0] == 'X' || rawCmd[0] == 'x')) {
      stm32Serial.write('X');
    } else {
      stm32Serial.write(reinterpret_cast<const uint8_t *>(rawCmd), len);
      stm32Serial.write('\r');
      stm32Serial.write('\n');
    }
    txCmdCount++;
    xSemaphoreGive(stateMutex);
  }

  static bool ledToggle = false;
  ledToggle = !ledToggle;
  digitalWrite(LED_BUILTIN_C6, ledToggle ? LOW : HIGH);
}

static void wsBroadcastWork(void *arg) {
  (void)arg;
  static char batch[4096];
  size_t pos = 0;
  bool hasMore = false;

  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
    while (qTail != qHead) {
      const char *s = lineQueue[qTail];
      size_t n = strnlen(s, RX_LINE_CAP - 1);
      if (pos + n + 2 >= sizeof(batch)) break;
      if (pos > 0) batch[pos++] = '\n';
      memcpy(batch + pos, s, n);
      pos += n;
      qTail = (qTail + 1) % RX_QUEUE_DEPTH;
    }
    hasMore = (qTail != qHead);
    broadcastPending = false;
    lastWsFlushMs = millis();
    xSemaphoreGive(stateMutex);
  } else {
    return;
  }

  if (pos > 0 && httpServer != nullptr) {
    batch[pos] = '\0';
    int clientFds[7];
    size_t fds = sizeof(clientFds) / sizeof(clientFds[0]);
    if (httpd_get_client_list(httpServer, &fds, clientFds) == ESP_OK) {
      httpd_ws_frame_t wsPkt;
      memset(&wsPkt, 0, sizeof(wsPkt));
      wsPkt.type = HTTPD_WS_TYPE_TEXT;
      wsPkt.payload = reinterpret_cast<uint8_t *>(batch);
      wsPkt.len = pos;
      wsPkt.final = true;

      for (size_t i = 0; i < fds; ++i) {
        if (httpd_ws_get_fd_info(httpServer, clientFds[i]) == HTTPD_WS_CLIENT_WEBSOCKET) {
          if (httpd_ws_send_frame_async(httpServer, clientFds[i], &wsPkt) != ESP_OK) {
            httpd_sess_trigger_close(httpServer, clientFds[i]);
          }
        }
      }
    }
  }

  if (hasMore && httpServer != nullptr) {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      if (!broadcastPending) {
        broadcastPending = true;
        xSemaphoreGive(stateMutex);
        if (httpd_queue_work(httpServer, wsBroadcastWork, nullptr) != ESP_OK) {
          if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            broadcastPending = false;
            xSemaphoreGive(stateMutex);
          }
        }
      } else {
        xSemaphoreGive(stateMutex);
      }
    }
  }
}

static void scheduleWsBroadcast() {
  if (httpServer == nullptr) return;
  bool needSchedule = false;
  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
    if (qHead != qTail && !broadcastPending) {
      broadcastPending = true;
      needSchedule = true;
    }
    xSemaphoreGive(stateMutex);
  }
  if (needSchedule) {
    if (httpd_queue_work(httpServer, wsBroadcastWork, nullptr) != ESP_OK) {
      if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        broadcastPending = false;
        xSemaphoreGive(stateMutex);
      }
    }
  }
}

static void pushRxLine(const char *line) {
  if (!line || line[0] == '\0') return;
  bool flushNow = (strncmp(line, "F,", 2) != 0);
  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
    size_t next = (qHead + 1) % RX_QUEUE_DEPTH;
    if (next == qTail) {
      qTail = (qTail + 1) % RX_QUEUE_DEPTH; // Drop oldest if browser is slow
    }
    strncpy(lineQueue[qHead], line, RX_LINE_CAP - 1);
    lineQueue[qHead][RX_LINE_CAP - 1] = '\0';
    qHead = next;
    rxLineCount++;

    size_t queued = (qHead >= qTail) ? (qHead - qTail) : (RX_QUEUE_DEPTH - qTail + qHead);
    if (queued >= 8 || (millis() - lastWsFlushMs) >= WS_FLUSH_INTERVAL_MS) {
      flushNow = true;
    }
    xSemaphoreGive(stateMutex);
  }

  if (flushNow) {
    scheduleWsBroadcast();
  }
}

// =========================================================================
// HTTP + WebSocket Handlers
// =========================================================================
static esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, HTML_PAGE, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t cmdHandler(httpd_req_t *req) {
  char query[192];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
    char rawVal[160];
    if (httpd_query_key_value(query, "c", rawVal, sizeof(rawVal)) == ESP_OK) {
      char decoded[160];
      urlDecode(rawVal, decoded, sizeof(decoded));
      sendStm32Line(decoded);
    }
  }
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, "OK", 2);
}

static esp_err_t wsHandler(httpd_req_t *req) {
  if (req->method == HTTP_GET) {
    return ESP_OK;
  }

  httpd_ws_frame_t wsPkt;
  memset(&wsPkt, 0, sizeof(wsPkt));
  wsPkt.type = HTTPD_WS_TYPE_TEXT;

  esp_err_t ret = httpd_ws_recv_frame(req, &wsPkt, 0);
  if (ret != ESP_OK || wsPkt.len == 0) {
    return ret;
  }
  if (wsPkt.len >= 160) {
    return ESP_ERR_INVALID_SIZE;
  }

  uint8_t buf[160];
  wsPkt.payload = buf;
  ret = httpd_ws_recv_frame(req, &wsPkt, wsPkt.len);
  if (ret != ESP_OK) {
    return ret;
  }
  buf[wsPkt.len] = '\0';

  if (wsPkt.type == HTTPD_WS_TYPE_TEXT) {
    sendStm32Line(reinterpret_cast<const char *>(buf));
  }
  return ESP_OK;
}

static void startWebServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.stack_size = 8192;
  config.server_port = 80;
  config.max_open_sockets = 7;
  config.lru_purge_enable = true;
  config.recv_wait_timeout = 2;
  config.send_wait_timeout = 1;

  if (httpd_start(&httpServer, &config) != ESP_OK) {
    return;
  }

  httpd_uri_t rootUri = {};
  rootUri.uri = "/";
  rootUri.method = HTTP_GET;
  rootUri.handler = indexHandler;
  httpd_register_uri_handler(httpServer, &rootUri);

  httpd_uri_t cmdUri = {};
  cmdUri.uri = "/cmd";
  cmdUri.method = HTTP_GET;
  cmdUri.handler = cmdHandler;
  httpd_register_uri_handler(httpServer, &cmdUri);

  httpd_uri_t wsUri = {};
  wsUri.uri = "/ws";
  wsUri.method = HTTP_GET;
  wsUri.handler = wsHandler;
  wsUri.is_websocket = true;
  httpd_register_uri_handler(httpServer, &wsUri);
}

// =========================================================================
// Arduino Entry Points
// =========================================================================
void setup() {
  pinMode(LED_BUILTIN_C6, OUTPUT);
  digitalWrite(LED_BUILTIN_C6, HIGH);

  stateMutex = xSemaphoreCreateMutex();

  // Khoi tao UART1 tren RX=17, TX=18 va dong bo phan cung TX ra ca GPIO16
  esp_log_level_set("*", ESP_LOG_NONE);
  stm32Serial.setRxBufferSize(2048);
  stm32Serial.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);
  lastWsFlushMs = millis();
  esp_rom_gpio_pad_select_gpio(RX_PIN);
  gpio_input_enable(static_cast<gpio_num_t>(RX_PIN));
  gpio_pullup_en(static_cast<gpio_num_t>(RX_PIN));
  esp_rom_gpio_connect_in_signal(RX_PIN, UART_PERIPH_SIGNAL(1, SOC_UART_RX_PIN_IDX), false);

  esp_rom_gpio_pad_select_gpio(TX0_ALT_PIN);
  gpio_set_direction(static_cast<gpio_num_t>(TX0_ALT_PIN), GPIO_MODE_OUTPUT);
  esp_rom_gpio_connect_out_signal(TX0_ALT_PIN, UART_PERIPH_SIGNAL(1, SOC_UART_TX_PIN_IDX), false, false);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  startWebServer();
}

void loop() {
  while (stm32Serial.available() > 0) {
    int ch = stm32Serial.read();
    if (ch < 0 || ch == '\r') continue;
    if (ch == '\n') {
      uartLineBuf[uartLineLen] = '\0';
      if (uartLineLen > 0) {
        pushRxLine(uartLineBuf);
      }
      uartLineLen = 0;
    } else if (uartLineLen < RX_LINE_CAP - 1) {
      uartLineBuf[uartLineLen++] = static_cast<char>(ch);
    } else {
      uartLineLen = 0;
    }
  }
  if ((millis() - lastWsFlushMs) >= WS_FLUSH_INTERVAL_MS) {
    scheduleWsBroadcast();
  }
  delay(2);
}