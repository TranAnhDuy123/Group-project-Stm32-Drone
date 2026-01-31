/* ESP32 WebSocket gateway (Arduino)
   - Receives framed binary packets from STM32 on UART1
   - Parses IMU / RPY / PID packets and broadcasts JSON over WebSocket
   - Accepts simple CSV "SET,kp,ki,kd,roll,pitch,yaw" over WebSocket
     and forwards as framed binary CMD packet to STM32
   - Simple AP mode by default (change WIFI_SSID/WIFI_PASS or set AP_MODE = false)
   
   Dependencies:
    - WebSockets (install "WebSockets" library by Markus Sattler)
*/

#include <WiFi.h>
#include <WebSocketsServer.h>
#include <WebServer.h>
#include "esp_system.h"
// ----------------- CONFIG -----------------
// STA mode: ESP32 joins an existing WiFi (your router/hotspot).
// Set these to your WiFi name + password.
const char* WIFI_SSID = "Xiaomi 13T";
const char* WIFI_PASS = "zaq123mlp";

#define WEBSOCKET_PORT 81
WebSocketsServer webSocket = WebSocketsServer(WEBSOCKET_PORT);

WebServer httpServer(80);

#define UART_BAUD 115200
// ESP32-C3 Super Mini defaults: RX=GPIO20, TX=GPIO21
// (change if your board is wired differently)
#define UART_RX_PIN 20   // ESP32 RX (to STM32 TX)
#define UART_TX_PIN 21   // ESP32 TX (to STM32 RX)
HardwareSerial HWSerial = HardwareSerial(1);

// Packet framing
const uint8_t HDR0 = 0xAA;
const uint8_t HDR1 = 0x55;

// Message IDs
const uint8_t MSG_IMU_RAW = 0x01; // ax,ay,az (mg), gx,gy,gz (0.1 deg/s) -> 6 * int16_t = 12 bytes
const uint8_t MSG_RPY     = 0x02; // roll,pitch,yaw degrees*100 -> 3 * int16_t = 6 bytes
const uint8_t MSG_PID     = 0x03; // kp,ki,kd (sent from STM32, scaled*100) 3*int16_t = 6 bytes
const uint8_t MSG_TARGET_RPY = 0x04; // desired roll,pitch,yaw degrees*100 -> 3 * int16_t = 6 bytes
const uint8_t MSG_THROTTLE = 0x05; // throttle percent*10 -> int16_t = 2 bytes
const uint8_t MSG_CMD     = 0x10; // CMD from server -> to STM32 (kp,ki,kd,roll,pitch,yaw) 6*int16_t = 12 bytes
const uint8_t MSG_PID_SET = 0x11; // axis(1byte) + kp,ki,kd (x000) -> 1 + 3*int16 = 7 bytes
const uint8_t MSG_STEP_TEST = 0x12; // axis(1byte) + amplitude_deg100(int16) + duration_ms(uint16) = 5 bytes

// Axis IDs
#define AXIS_ROLL_OUT   0
#define AXIS_ROLL_IN    1
#define AXIS_PITCH_OUT  2
#define AXIS_PITCH_IN   3
#define AXIS_YAW        4

// ----------------- Globals -----------------
// Minimal parser state
enum ParseState {PS_WAIT_HDR0, PS_WAIT_HDR1, PS_WAIT_ID, PS_WAIT_LEN, PS_WAIT_PAYLOAD, PS_WAIT_CHK};
ParseState pstate = PS_WAIT_HDR0;
uint8_t cur_msg_id = 0;
uint8_t cur_len = 0;
uint8_t payload[128];
uint8_t payload_idx = 0;
uint8_t chk_xor = 0;

// Timers
unsigned long lastTelemetrySent = 0;
const unsigned long TELEMETRY_BROADCAST_MS = 50; // 20 Hz broadcast cap

// Last measured + desired attitude (deg*100)
static int16_t last_roll = 0, last_pitch = 0, last_yaw = 0;
static int16_t last_droll = 0, last_dpitch = 0, last_dyaw = 0;
static int16_t last_throttle = 0; // percent*10

// ----------------- Simple Web UI -----------------
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html>
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>PID Tuning</title>
  <style>
    body { font-family: sans-serif; margin: 12px; }
    .row { display: flex; gap: 12px; flex-wrap: wrap; }
    .card { border: 1px solid #ccc; padding: 10px; border-radius: 8px; }
    canvas { border: 1px solid #ddd; border-radius: 6px; }
    label { display: inline-block; width: 40px; }
    input { width: 90px; }
    button { padding: 6px 10px; }
    .muted { color: #666; font-size: 12px; }
    .mono { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; }
  </style>
</head>
<body>
  <h3>STM32 PID Tuning (WebSocket)</h3>
  <div class="muted">Status: <span id="st">disconnected</span> | WS: <span class="mono" id="wsurl"></span></div>

  <div class="row" style="margin-top:10px;">
    <div class="card">
      <div><b>Current RPY (deg)</b></div>
      <div class="mono">roll: <span id="roll">0</span></div>
      <div class="mono">pitch: <span id="pitch">0</span></div>
      <div class="mono">yaw: <span id="yaw">0</span></div>
      <div class="mono" style="margin-top:6px;">throttle: <span id="throt">0</span> %</div>
      <div class="mono" style="margin-top:6px;">desired roll: <span id="droll">0</span></div>
      <div class="mono">desired pitch: <span id="dpitch">0</span></div>
      <div class="mono">desired yaw: <span id="dyaw">0</span></div>
      <div class="mono" style="margin-top:6px;">error roll: <span id="eroll">0</span></div>
      <div class="mono">error pitch: <span id="epitch">0</span></div>
      <div class="mono">error yaw: <span id="eyaw">0</span></div>
      <div style="margin-top:10px; border-top:1px solid #ddd; padding-top:10px;">
        <button id="logBtn">Start Logging</button>
        <button id="downloadBtn" disabled>Download CSV</button>
        <span id="logCount" class="muted">0 rows</span>
      </div>
      <div style="margin-top:8px;"><canvas id="plot" width="640" height="220"></canvas></div>
      <div class="muted">Plot: measured=solid, desired=dotted</div>
    </div>

    <div class="card">
      <div><b>PID Gains (All Axes)</b></div>
      <table class="mono" style="font-size:11px;border-collapse:collapse;">
        <tr><th></th><th>Kp</th><th>Ki</th><th>Kd</th></tr>
        <tr><td>Roll Out</td><td id="ro_kp">-</td><td id="ro_ki">-</td><td id="ro_kd">-</td></tr>
        <tr><td>Roll In</td><td id="ri_kp">-</td><td id="ri_ki">-</td><td id="ri_kd">-</td></tr>
        <tr><td>Pitch Out</td><td id="po_kp">-</td><td id="po_ki">-</td><td id="po_kd">-</td></tr>
        <tr><td>Pitch In</td><td id="pi_kp">-</td><td id="pi_ki">-</td><td id="pi_kd">-</td></tr>
        <tr><td>Yaw</td><td id="yaw_kp">-</td><td id="yaw_ki">-</td><td id="yaw_kd">-</td></tr>
      </table>
      <hr />
      <div><b>Set Gains (per axis)</b></div>
      <div>
        <select id="axis">
          <option value="0">Roll Outer</option>
          <option value="1" selected>Roll Inner</option>
          <option value="2">Pitch Outer</option>
          <option value="3">Pitch Inner</option>
          <option value="4">Yaw</option>
        </select>
      </div>
      <div><label>kp</label><input id="kp" value="0.600" /></div>
      <div><label>ki</label><input id="ki" value="1.500" /></div>
      <div><label>kd</label><input id="kd" value="0.030" /></div>
      <div style="margin-top:8px;">
        <button id="send">Send PID</button>
      </div>
      <hr />
      <div><b>Step Response Test</b></div>
      <div>
        <select id="stepAxis">
          <option value="0">Roll</option>
          <option value="1">Pitch</option>
          <option value="2">Yaw Rate</option>
        </select>
      </div>
      <div><label>deg</label><input id="stepAmp" value="10" style="width:60px" /></div>
      <div><label>ms</label><input id="stepDur" value="500" style="width:60px" /></div>
      <div style="margin-top:8px;">
        <button id="stepBtn">Start Step</button>
      </div>
    </div>
  </div>

  <script>
    const stEl = document.getElementById('st');
    const wsurlEl = document.getElementById('wsurl');
    const rollEl = document.getElementById('roll');
    const pitchEl = document.getElementById('pitch');
    const yawEl = document.getElementById('yaw');
    const throtEl = document.getElementById('throt');
    const drollEl = document.getElementById('droll');
    const dpitchEl = document.getElementById('dpitch');
    const dyawEl = document.getElementById('dyaw');
    const erollEl = document.getElementById('eroll');
    const epitchEl = document.getElementById('epitch');
    const eyawEl = document.getElementById('eyaw');

    let isLogging = false;
    let logBuffer = [];
    const logBtn = document.getElementById('logBtn');
    const downloadBtn = document.getElementById('downloadBtn');
    const logCountEl = document.getElementById('logCount');

    // Step test tracking (to show/log actual desired with step offset)
    let stepTest = { active: false, axis: 0, amplitude: 0, startTime: 0, duration: 0 };

    // PID gain elements for each axis
    const pidEls = {
      0: {kp: document.getElementById('ro_kp'), ki: document.getElementById('ro_ki'), kd: document.getElementById('ro_kd')},
      1: {kp: document.getElementById('ri_kp'), ki: document.getElementById('ri_ki'), kd: document.getElementById('ri_kd')},
      2: {kp: document.getElementById('po_kp'), ki: document.getElementById('po_ki'), kd: document.getElementById('po_kd')},
      3: {kp: document.getElementById('pi_kp'), ki: document.getElementById('pi_ki'), kd: document.getElementById('pi_kd')},
      4: {kp: document.getElementById('yaw_kp'), ki: document.getElementById('yaw_ki'), kd: document.getElementById('yaw_kd')}
    };

    const kpIn = document.getElementById('kp');
    const kiIn = document.getElementById('ki');
    const kdIn = document.getElementById('kd');

    const canvas = document.getElementById('plot');
    const ctx = canvas.getContext('2d');

    const N = 240;
    const rollBuf = new Array(N).fill(0);
    const pitchBuf = new Array(N).fill(0);
    const yawBuf = new Array(N).fill(0);
    const drollBuf = new Array(N).fill(0);
    const dpitchBuf = new Array(N).fill(0);
    const dyawBuf = new Array(N).fill(0);
    let idx = 0;

    function push(buf, v) { buf[idx] = v; }

    function draw() {
      ctx.clearRect(0,0,canvas.width,canvas.height);
      ctx.fillStyle = '#fff';
      ctx.fillRect(0,0,canvas.width,canvas.height);

      // autoscale to visible range
      let mn = 1e9, mx = -1e9;
      for (let i=0;i<N;i++) {
        mn = Math.min(mn, rollBuf[i], pitchBuf[i], yawBuf[i], drollBuf[i], dpitchBuf[i], dyawBuf[i]);
        mx = Math.max(mx, rollBuf[i], pitchBuf[i], yawBuf[i], drollBuf[i], dpitchBuf[i], dyawBuf[i]);
      }
      if (!isFinite(mn) || !isFinite(mx) || mx-mn < 1e-3) { mn=-10; mx=10; }
      const pad = 0.1*(mx-mn);
      mn -= pad; mx += pad;

      function ymap(v){ return canvas.height - (v - mn) * (canvas.height/(mx-mn)); }
      function xmap(i){ return i * (canvas.width/(N-1)); }

      // midline
      ctx.strokeStyle = '#eee';
      ctx.beginPath();
      ctx.moveTo(0, ymap(0));
      ctx.lineTo(canvas.width, ymap(0));
      ctx.stroke();

      function plot(buf, color){
        ctx.strokeStyle = color;
        ctx.lineWidth = 1.5;
        ctx.setLineDash([]);
        ctx.beginPath();
        for (let i=0;i<N;i++) {
          const j = (idx + i + 1) % N;
          const x = xmap(i);
          const y = ymap(buf[j]);
          if (i===0) ctx.moveTo(x,y); else ctx.lineTo(x,y);
        }
        ctx.stroke();
      }

      function plotDotted(buf, color){
        ctx.strokeStyle = color;
        ctx.lineWidth = 1.2;
        ctx.setLineDash([5,4]);
        ctx.beginPath();
        for (let i=0;i<N;i++) {
          const j = (idx + i + 1) % N;
          const x = xmap(i);
          const y = ymap(buf[j]);
          if (i===0) ctx.moveTo(x,y); else ctx.lineTo(x,y);
        }
        ctx.stroke();
        ctx.setLineDash([]);
      }

      plot(rollBuf, '#d33');
      plot(pitchBuf, '#2a2');
      plot(yawBuf, '#36c');

      plotDotted(drollBuf, '#d33');
      plotDotted(dpitchBuf, '#2a2');
      plotDotted(dyawBuf, '#36c');

      // scale text
      ctx.fillStyle = '#666';
      ctx.font = '12px sans-serif';
      ctx.fillText(`min ${mn.toFixed(1)}  max ${mx.toFixed(1)}`, 8, 16);

      requestAnimationFrame(draw);
    }
    requestAnimationFrame(draw);

    function wsConnect(){
      const url = `ws://${location.hostname}:81/`;
      wsurlEl.textContent = url;
      const ws = new WebSocket(url);
      ws.onopen = () => { stEl.textContent = 'connected'; };
      ws.onclose = () => { stEl.textContent = 'disconnected'; setTimeout(wsConnect, 500); };
      ws.onerror = () => { stEl.textContent = 'error'; };

      ws.onmessage = (e) => {
        let obj;
        try { obj = JSON.parse(e.data); } catch { return; }
        if (typeof obj.roll === 'number') {
          rollEl.textContent = obj.roll.toFixed(2);
          pitchEl.textContent = obj.pitch.toFixed(2);
          yawEl.textContent = obj.yaw.toFixed(2);

          if (typeof obj.throt === 'number') {
            throtEl.textContent = obj.throt.toFixed(1);
          }

          push(rollBuf, obj.roll);
          push(pitchBuf, obj.pitch);
          push(yawBuf, obj.yaw);

          if (typeof obj.droll === 'number') {
            // Check if step test is still active
            let stepActive = stepTest.active && (Date.now() - stepTest.startTime < stepTest.duration);
            if (!stepActive && stepTest.active) {
              stepTest.active = false; // Step test expired
            }

            // Calculate actual desired values (base + step offset if active)
            let actualDroll = obj.droll;
            let actualDpitch = obj.dpitch;
            let actualDyaw = obj.dyaw;
            
            if (stepActive) {
              if (stepTest.axis === 0) actualDroll += stepTest.amplitude;
              else if (stepTest.axis === 1) actualDpitch += stepTest.amplitude;
              // axis 2 is yaw rate, handled differently
            }

            drollEl.textContent = actualDroll.toFixed(2) + (stepActive && stepTest.axis === 0 ? ' [STEP]' : '');
            dpitchEl.textContent = actualDpitch.toFixed(2) + (stepActive && stepTest.axis === 1 ? ' [STEP]' : '');
            dyawEl.textContent = actualDyaw.toFixed(2) + (stepActive && stepTest.axis === 2 ? ' [STEP]' : '');
            erollEl.textContent = obj.eroll.toFixed(2);
            epitchEl.textContent = obj.epitch.toFixed(2);
            eyawEl.textContent = obj.eyaw.toFixed(2);
            push(drollBuf, actualDroll);
            push(dpitchBuf, actualDpitch);
            push(dyawBuf, actualDyaw);
          } else {
            push(drollBuf, 0);
            push(dpitchBuf, 0);
            push(dyawBuf, 0);
          }

          if (isLogging) {
            // Check step status for logging
            let stepActive = stepTest.active && (Date.now() - stepTest.startTime < stepTest.duration);
            let stepInfo = stepActive ? `STEP_AXIS${stepTest.axis}_${stepTest.amplitude.toFixed(1)}deg` : '';
            
            // Calculate actual desired (base + step)
            let actualDroll = (obj.droll||0);
            let actualDpitch = (obj.dpitch||0);
            let actualDyaw = (obj.dyaw||0);
            if (stepActive) {
              if (stepTest.axis === 0) actualDroll += stepTest.amplitude;
              else if (stepTest.axis === 1) actualDpitch += stepTest.amplitude;
            }
            
            logBuffer.push([
              Date.now(),
              obj.roll.toFixed(2), obj.pitch.toFixed(2), obj.yaw.toFixed(2),
              actualDroll.toFixed(2), actualDpitch.toFixed(2), actualDyaw.toFixed(2),
              (obj.throt||0).toFixed(1),
              stepInfo
            ].join(','));
            logCountEl.textContent = (logBuffer.length - 1) + " rows";
          }

          idx = (idx + 1) % N;
        }
        if (typeof obj.axis === 'number' && typeof obj.kp === 'number') {
          // Per-axis PID update
          const ax = obj.axis;
          if (pidEls[ax]) {
            pidEls[ax].kp.textContent = obj.kp.toFixed(3);
            pidEls[ax].ki.textContent = obj.ki.toFixed(3);
            pidEls[ax].kd.textContent = obj.kd.toFixed(3);
          }
        }
      };

      logBtn.onclick = () => {
        isLogging = !isLogging;
        logBtn.textContent = isLogging ? 'Stop Logging' : 'Start Logging';
        if (isLogging) {
          logBuffer = ["timestamp_ms,roll,pitch,yaw,target_roll,target_pitch,target_yaw,throttle,step_test"];
          downloadBtn.disabled = true;
          logCountEl.textContent = "0 rows";
        } else {
          downloadBtn.disabled = logBuffer.length <= 1;
        }
      };

      downloadBtn.onclick = () => {
        const blob = new Blob([logBuffer.join('\n')], { type: 'text/csv' });
        const url = window.URL.createObjectURL(blob);
        const a = document.createElement('a');
        a.href = url;
        a.download = `telemetry_${new Date().toISOString().replace(/[:.]/g, '-')}.csv`;
        a.click();
        window.URL.revokeObjectURL(url);
      };

      document.getElementById('send').onclick = () => {
        const axis = parseInt(document.getElementById('axis').value);
        const kp = parseFloat(kpIn.value||'0');
        const ki = parseFloat(kiIn.value||'0');
        const kd = parseFloat(kdIn.value||'0');
        ws.send(`PID,${axis},${kp.toFixed(3)},${ki.toFixed(3)},${kd.toFixed(3)}`);
      };
      document.getElementById('stepBtn').onclick = () => {
        const axis = parseInt(document.getElementById('stepAxis').value);
        const amp = parseFloat(document.getElementById('stepAmp').value||'0');
        const dur = parseInt(document.getElementById('stepDur').value||'500');
        ws.send(`STEP,${axis},${amp.toFixed(1)},${dur}`);
        
        // Track step test locally for display/logging
        stepTest.active = true;
        stepTest.axis = axis;
        stepTest.amplitude = amp;
        stepTest.duration = dur;
        stepTest.startTime = Date.now();
      };
    }
    wsConnect();
  </script>
</body>
</html>
)rawliteral";

static void handleRoot()
{
  httpServer.send_P(200, "text/html", INDEX_HTML);
}

// ---------- helper functions ----------
uint8_t compute_checksum(uint8_t msg_id, uint8_t len, const uint8_t *pl, uint8_t plen) {
  uint8_t x = 0;
  x ^= msg_id;
  x ^= len;
  for (uint8_t i=0;i<plen;i++) x ^= pl[i];
  return x;
}

// Small, fixed buffer JSON helpers (avoid heap churn on ESP32-C3)
static void broadcastJSON_cstr(const char *j)
{
  webSocket.broadcastTXT(j);
}

static void json_rpy(char *out, size_t outSz, int16_t roll, int16_t pitch, int16_t yaw)
{
  // roll/pitch/yaw are deg*100
  snprintf(out, outSz,
           "{\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f}",
           (float)roll / 100.0f, (float)pitch / 100.0f, (float)yaw / 100.0f);
}

static void json_rpy_with_target(char *out, size_t outSz,
                                 int16_t roll, int16_t pitch, int16_t yaw,
                                 int16_t droll, int16_t dpitch, int16_t dyaw,
                                 int16_t throttle_pct10)
{
  float r = (float)roll / 100.0f;
  float p = (float)pitch / 100.0f;
  float y = (float)yaw / 100.0f;
  float dr = (float)droll / 100.0f;
  float dp = (float)dpitch / 100.0f;
  float dy = (float)dyaw / 100.0f;
  float th = (float)throttle_pct10 / 10.0f;

  float er = dr - r;
  float ep = dp - p;
  float ey = dy - y;
  while (ey > 180.0f) ey -= 360.0f;
  while (ey < -180.0f) ey += 360.0f;

  snprintf(out, outSz,
           "{\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,\"throt\":%.1f,\"droll\":%.2f,\"dpitch\":%.2f,\"dyaw\":%.2f,\"eroll\":%.2f,\"epitch\":%.2f,\"eyaw\":%.2f}",
           r, p, y, th, dr, dp, dy, er, ep, ey);
}

static void json_pid(char *out, size_t outSz, int16_t kp, int16_t ki, int16_t kd)
{
  snprintf(out, outSz,
           "{\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f}",
           (float)kp / 100.0f, (float)ki / 100.0f, (float)kd / 100.0f);
}

static void json_pid_axis(char *out, size_t outSz, uint8_t axis, int16_t kp, int16_t ki, int16_t kd)
{
  snprintf(out, outSz,
           "{\"axis\":%d,\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f}",
           axis, (float)kp / 100.0f, (float)ki / 100.0f, (float)kd / 100.0f);
}

static void json_imu(char *out, size_t outSz, int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz)
{
  // accel: mg -> g, gyro: 0.1 deg/s -> deg/s
  snprintf(out, outSz,
           "{\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"gx\":%.1f,\"gy\":%.1f,\"gz\":%.1f}",
           (float)ax / 100.0f, (float)ay / 100.0f, (float)az / 100.0f,
           (float)gx / 10.0f, (float)gy / 10.0f, (float)gz / 10.0f);
}

void send_packet_to_stm(uint8_t msg_id, const uint8_t *pl, uint8_t plen) {
  uint8_t chk = compute_checksum(msg_id, plen, pl, plen);
  HWSerial.write(HDR0);
  HWSerial.write(HDR1);
  HWSerial.write(msg_id);
  HWSerial.write(plen);
  HWSerial.write(pl, plen);
  HWSerial.write(chk);
}

// (String-based JSON builder removed to reduce heap churn)

// ---------- UART parser (byte-by-byte) ----------
void uart_process_byte(uint8_t b) {
  switch (pstate) {
    case PS_WAIT_HDR0:
      if (b == HDR0) pstate = PS_WAIT_HDR1;
      break;
    case PS_WAIT_HDR1:
      if (b == HDR1) pstate = PS_WAIT_ID;
      else pstate = PS_WAIT_HDR0;
      break;
    case PS_WAIT_ID:
      cur_msg_id = b;
      chk_xor = 0;
      chk_xor ^= cur_msg_id;
      pstate = PS_WAIT_LEN;
      break;
    case PS_WAIT_LEN:
      cur_len = b;
      chk_xor ^= cur_len;
      payload_idx = 0;
      if (cur_len > 0) pstate = PS_WAIT_PAYLOAD;
      else pstate = PS_WAIT_CHK;
      break;
    case PS_WAIT_PAYLOAD:
      if (payload_idx < sizeof(payload)) {
        payload[payload_idx++] = b;
        chk_xor ^= b;
        if (payload_idx >= cur_len) pstate = PS_WAIT_CHK;
      } else {
        // overflow - reset
        pstate = PS_WAIT_HDR0;
      }
      break;
    case PS_WAIT_CHK:
      {
        uint8_t rec_chk = b;
        if (rec_chk == chk_xor) {
          // valid packet - handle it
          // handle by msg id
          if (cur_msg_id == MSG_IMU_RAW && cur_len == 12) {
            int16_t ax = (int16_t)((payload[0]<<8) | payload[1]);
            int16_t ay = (int16_t)((payload[2]<<8) | payload[3]);
            int16_t az = (int16_t)((payload[4]<<8) | payload[5]);
            int16_t gx = (int16_t)((payload[6]<<8) | payload[7]);
            int16_t gy = (int16_t)((payload[8]<<8) | payload[9]);
            int16_t gz = (int16_t)((payload[10]<<8) | payload[11]);
            // Throttle websocket broadcast so UART telemetry can be fast without WiFi lag.
            unsigned long now = millis();
            if (now - lastTelemetrySent >= TELEMETRY_BROADCAST_MS) {
              lastTelemetrySent = now;
              char j[220];
              json_imu(j, sizeof(j), ax, ay, az, gx, gy, gz);
              broadcastJSON_cstr(j);
            }
          } else if (cur_msg_id == MSG_RPY && cur_len == 6) {
            int16_t roll = (int16_t)((payload[0]<<8) | payload[1]);
            int16_t pitch= (int16_t)((payload[2]<<8) | payload[3]);
            int16_t yaw = (int16_t)((payload[4]<<8) | payload[5]);
            last_roll = roll;
            last_pitch = pitch;
            last_yaw = yaw;
            char j[240];
            json_rpy_with_target(j, sizeof(j), last_roll, last_pitch, last_yaw, last_droll, last_dpitch, last_dyaw, last_throttle);
            broadcastJSON_cstr(j);
          } else if (cur_msg_id == MSG_TARGET_RPY && cur_len == 6) {
            last_droll = (int16_t)((payload[0]<<8) | payload[1]);
            last_dpitch= (int16_t)((payload[2]<<8) | payload[3]);
            last_dyaw  = (int16_t)((payload[4]<<8) | payload[5]);
            char j[240];
            json_rpy_with_target(j, sizeof(j), last_roll, last_pitch, last_yaw, last_droll, last_dpitch, last_dyaw, last_throttle);
            broadcastJSON_cstr(j);
          } else if (cur_msg_id == MSG_PID && cur_len == 6) {
            int16_t kp = (int16_t)((payload[0]<<8) | payload[1]);
            int16_t ki = (int16_t)((payload[2]<<8) | payload[3]);
            int16_t kd = (int16_t)((payload[4]<<8) | payload[5]);
            char j[120];
            json_pid(j, sizeof(j), kp, ki, kd);
            broadcastJSON_cstr(j);
          } else if (cur_msg_id == MSG_THROTTLE && cur_len == 2) {
            last_throttle = (int16_t)((payload[0]<<8) | payload[1]);
            // Don't spam a dedicated broadcast; RPY/TARGET packets include throt.
          } else if (cur_msg_id == MSG_PID_SET && cur_len == 7) {
            // Per-axis PID update from STM32
            uint8_t axis = payload[0];
            int16_t kp = (int16_t)((payload[1]<<8) | payload[2]);
            int16_t ki = (int16_t)((payload[3]<<8) | payload[4]);
            int16_t kd = (int16_t)((payload[5]<<8) | payload[6]);
            char j[120];
            json_pid_axis(j, sizeof(j), axis, kp, ki, kd);
            broadcastJSON_cstr(j);
          } else {
            // Unknown packet id - ignore or log
          }
        } else {
          // checksum mismatch - drop
        }
        // reset
        pstate = PS_WAIT_HDR0;
      }
      break;
  }
}

// ---------- WebSocket event ----------
void webSocketEvent(uint8_t num, WStype_t type, uint8_t * payloadWs, size_t length) {
  if (type == WStype_CONNECTED) {
    IPAddress ip = webSocket.remoteIP(num);
    Serial.printf("WS[%u] connected from %d.%d.%d.%d\n", num, ip[0], ip[1], ip[2], ip[3]);
  } else if (type == WStype_DISCONNECTED) {
    Serial.printf("WS[%u] disconnected\n", num);
  } else if (type == WStype_TEXT) {
    // Expect CSV command: SET,kp,ki,kd,roll,pitch,yaw
    String msg = String((char*)payloadWs);
    Serial.print("WS RX: ");
    Serial.println(msg);
    msg.trim();
    if (msg.startsWith("SET,")) {
      // simple parse
      // e.g. SET,1.200,0.020,0.100,0.0,0.0,0.0
      float vals[6] = {0};
      int idx=0;
      int start = 4;
      for (int i=start;i<(int)msg.length() && idx<6;i++) {
        int comma = msg.indexOf(',', i);
        String token;
        if (comma == -1) {
          token = msg.substring(i);
          i = msg.length();
        } else {
          token = msg.substring(i, comma);
          i = comma;
        }
        token.trim();
        if (token.length()>0) {
          vals[idx++] = token.toFloat();
        }
      }
      if (idx >= 3) { // at least kp,ki,kd
        // scale and pack: kp*100 -> int16, angles*100 -> int16
        int16_t kp_i = (int16_t) round(vals[0]*100.0f);
        int16_t ki_i = (int16_t) round(vals[1]*100.0f);
        int16_t kd_i = (int16_t) round(vals[2]*100.0f);
        int16_t r_i = 0, p_i = 0, y_i = 0;
        if (idx >= 4) r_i = (int16_t) round(vals[3]*100.0f);
        if (idx >= 5) p_i = (int16_t) round(vals[4]*100.0f);
        if (idx >= 6) y_i = (int16_t) round(vals[5]*100.0f);
        uint8_t pl[12];
        pl[0] = (kp_i >> 8) & 0xFF;
        pl[1] = (kp_i) & 0xFF;
        pl[2] = (ki_i >> 8) & 0xFF;
        pl[3] = (ki_i) & 0xFF;
        pl[4] = (kd_i >> 8) & 0xFF;
        pl[5] = (kd_i) & 0xFF;
        pl[6] = (r_i >> 8) & 0xFF;
        pl[7] = (r_i) & 0xFF;
        pl[8] = (p_i >> 8) & 0xFF;
        pl[9] = (p_i) & 0xFF;
        pl[10] = (y_i >> 8) & 0xFF;
        pl[11] = (y_i) & 0xFF;
        send_packet_to_stm(MSG_CMD, pl, 12);
        // Optionally send ack to client
        webSocket.sendTXT(num, "ACK");
      } else {
        webSocket.sendTXT(num, "ERR: malformed SET");
      }
    } else if (msg.startsWith("PID,")) {
      // PID,axis,kp,ki,kd  (axis: 0=roll_out, 1=roll_in, 2=pitch_out, 3=pitch_in, 4=yaw)
      float vals[4] = {0};
      int idx=0;
      int start = 4;
      for (int i=start;i<(int)msg.length() && idx<4;i++) {
        int comma = msg.indexOf(',', i);
        String token;
        if (comma == -1) {
          token = msg.substring(i);
          i = msg.length();
        } else {
          token = msg.substring(i, comma);
          i = comma;
        }
        token.trim();
        if (token.length()>0) {
          vals[idx++] = token.toFloat();
        }
      }
      if (idx >= 4) {
        uint8_t axis = (uint8_t)vals[0];
        int16_t kp_i = (int16_t)round(vals[1] * 100.0f);
        int16_t ki_i = (int16_t)round(vals[2] * 100.0f);
        int16_t kd_i = (int16_t)round(vals[3] * 100.0f);
        uint8_t pl[7];
        pl[0] = axis;
        pl[1] = (kp_i >> 8) & 0xFF; pl[2] = kp_i & 0xFF;
        pl[3] = (ki_i >> 8) & 0xFF; pl[4] = ki_i & 0xFF;
        pl[5] = (kd_i >> 8) & 0xFF; pl[6] = kd_i & 0xFF;
        send_packet_to_stm(MSG_PID_SET, pl, 7);
        webSocket.sendTXT(num, "ACK PID");
      } else {
        webSocket.sendTXT(num, "ERR: malformed PID");
      }
    } else if (msg.startsWith("STEP,")) {
      // STEP,axis,amplitude_deg,duration_ms
      float vals[3] = {0};
      int idx=0;
      int start = 5;
      for (int i=start;i<(int)msg.length() && idx<3;i++) {
        int comma = msg.indexOf(',', i);
        String token;
        if (comma == -1) {
          token = msg.substring(i);
          i = msg.length();
        } else {
          token = msg.substring(i, comma);
          i = comma;
        }
        token.trim();
        if (token.length()>0) {
          vals[idx++] = token.toFloat();
        }
      }
      if (idx >= 3) {
        uint8_t axis = (uint8_t)vals[0];
        int16_t amp_deg100 = (int16_t)round(vals[1] * 100.0f);
        uint16_t dur_ms = (uint16_t)vals[2];
        uint8_t pl[5];
        pl[0] = axis;
        pl[1] = (amp_deg100 >> 8) & 0xFF; pl[2] = amp_deg100 & 0xFF;
        pl[3] = (dur_ms >> 8) & 0xFF; pl[4] = dur_ms & 0xFF;
        send_packet_to_stm(MSG_STEP_TEST, pl, 5);
        webSocket.sendTXT(num, "ACK STEP");
      } else {
        webSocket.sendTXT(num, "ERR: malformed STEP");
      }
    } else {
      webSocket.sendTXT(num, "ERR: unsupported command");
    }
  }
}

// ---------- setup ----------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("ESP32 WebSocket UART gateway starting...");

  Serial.printf("Reset reason: %d\n", (int)esp_reset_reason());

  // UART to STM32
  HWSerial.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  delay(50);

// ---------- WiFi debug block (paste in place of your WiFi connect code) ----------
Serial.println("=== WiFi debug: scanning for networks ===");
int n = WiFi.scanNetworks(false, true); // async=false, show_hidden=true
Serial.printf("Found %d networks\n", n);
for (int i = 0; i < n; ++i) {
  String ssid = WiFi.SSID(i);
  int32_t rssi = WiFi.RSSI(i);
  int32_t ch   = WiFi.channel(i);
  uint8_t enc  = WiFi.encryptionType(i);
  const char *encName;
  switch (enc) {
    case WIFI_AUTH_OPEN: encName = "OPEN"; break;
    case WIFI_AUTH_WEP:  encName = "WEP"; break;
    case WIFI_AUTH_WPA_PSK: encName = "WPA_PSK"; break;
    case WIFI_AUTH_WPA2_PSK: encName = "WPA2_PSK"; break;
    case WIFI_AUTH_WPA_WPA2_PSK: encName = "WPA/WPA2_PSK"; break;
    case WIFI_AUTH_WPA2_ENTERPRISE: encName = "WPA2_ENTERPRISE"; break;
    case WIFI_AUTH_WPA3_PSK: encName = "WPA3_PSK"; break;
    default: encName = "OTHER"; break;
  }
  Serial.printf("%2d: '%s'  RSSI=%d dBm  ch=%d  enc=%s\n", i+1, ssid.c_str(), rssi, ch, encName);
}
WiFi.scanDelete();

Serial.println("=== Attempting STA connect ===");
WiFi.disconnect(true); delay(100);
WiFi.mode(WIFI_STA);
WiFi.setAutoReconnect(true);
WiFi.begin(WIFI_SSID, WIFI_PASS);

unsigned long start = millis();
const unsigned long CONNECT_TIMEOUT = 30000; // 30s
int lastStatus = -1;
while (millis() - start < CONNECT_TIMEOUT) {
  int st = WiFi.status();
  if (st != lastStatus) {
    Serial.print("WiFi.status() = ");
    Serial.print(st);
    Serial.print("  (");
    // human readable
    switch (st) {
      case WL_IDLE_STATUS:       Serial.print("WL_IDLE_STATUS"); break;
      case WL_NO_SSID_AVAIL:     Serial.print("WL_NO_SSID_AVAIL"); break;
      case WL_SCAN_COMPLETED:    Serial.print("WL_SCAN_COMPLETED"); break;
      case WL_CONNECTED:         Serial.print("WL_CONNECTED"); break;
      case WL_CONNECT_FAILED:    Serial.print("WL_CONNECT_FAILED"); break;
      case WL_CONNECTION_LOST:   Serial.print("WL_CONNECTION_LOST"); break;
      case WL_DISCONNECTED:      Serial.print("WL_DISCONNECTED"); break;
      default:                   Serial.print("UNKNOWN"); break;
    }
    Serial.println(")");
    lastStatus = st;
  }
  if (st == WL_CONNECTED) break;
  delay(300);
  yield();
}

if (WiFi.status() == WL_CONNECTED) {
  Serial.print("Connected. IP: ");
  Serial.println(WiFi.localIP());
} else {
  Serial.println("WiFi connect FAILED. NOT restarting (inspect above).");
  Serial.println("Try these: check SSID/PASS, try phone hotspot (2.4GHz), check router MAC filter, or run the scan results above.");
}
// -------------------------------------------------------------------------------


  // Websocket server
  webSocket.begin();
  webSocket.onEvent(webSocketEvent);
  Serial.printf("WebSocket server started on port %d\n", WEBSOCKET_PORT);

  // Simple HTTP server (web UI)
  httpServer.on("/", handleRoot);
  httpServer.begin();
  Serial.println("HTTP server started on port 80");
}

// ---------- loop ----------
void loop() {
  // 1) handle websocket
  webSocket.loop();

  // yield to WiFi/RTOS (ESP32-C3 is single-core)
  yield();

  // 1.5) handle HTTP
  httpServer.handleClient();

  yield();

  // 2) read UART and parse packets (cap work per loop to avoid starving WiFi)
  for (int i = 0; i < 256 && HWSerial.available(); i++) {
    uint8_t b = HWSerial.read();
    uart_process_byte(b);
  }

  // optional: periodic telemetry broadcast - not required because packets broadcast on parse
  // small delay
  delay(1);
}
