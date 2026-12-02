/*
  ROVER MASTER - ESP32-CAM (AI-Thinker)
  FINAL MASTER / DASHBOARD / CAMERA CONTROLLER (NO ULTRASONIC SCANNER)

  ESP32-CAM:
    - Wi-Fi access point + web dashboard
    - live camera
    - browser snapshot
    - browser recording through canvas.captureStream()
    - camera PAN/TILT servos
    - I2C gateway to Arduino Nano
    - dashboard receives ONLY real telemetry from Nano

  I2C:
    GPIO14 SDA <-> Nano A4 SDA through bidirectional level shifter
    GPIO15 SCL <-> Nano A5 SCL through bidirectional level shifter
    Common GND

  GPIO12 = camera PAN servo
  GPIO13 = camera TILT servo

  microSD is NOT used in this design.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include "esp_camera.h"

// ---------- AI-THINKER CAMERA ----------
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ---------- PINS ----------
#define PAN_SERVO_PIN     12
#define TILT_SERVO_PIN    13
#define I2C_SDA_PIN       14
#define I2C_SCL_PIN       15
#define NANO_I2C_ADDR     0x12

// ---------- WIFI ----------
// Change these before upload.
const char* AP_SSID = "ROVER_MASTER";
const char* AP_PASS = "12345678";

WebServer server(80);

Servo panServo;
Servo tiltServo;

int panAngle = 90;
int tiltAngle = 90;

String telemetryLine = "";
unsigned long lastNanoData = 0;
unsigned long lastI2CPoll = 0;

// ---------- TELEMETRY ----------
struct Telemetry {
  String T="NA";
  String H="NA";
  String G="NA";
  String AX="NA";
  String AY="NA";
  String AZ="NA";
  String GX="NA";
  String GY="NA";
  String GZ="NA";
  String L="NA";
  String R="NA";
  String PITCH="NA";
  String ROLL="NA";
  bool DHTOK=false;
  bool MPUOK=false;
} data;

// Nano firmware sends an ASCII telemetry line in 28-byte I2C chunks.
// This matches ROVER_MASTER_NANO_FINAL_NO_ULTRASONIC.ino.
const uint8_t NANO_CHUNK_SIZE = 28;
const uint8_t NANO_MAX_CHUNKS = 12;

String fieldValue(const String& line, const String& key) {
  String token = key + "=";
  int p = line.indexOf(token);
  if (p < 0) return "NA";
  p += token.length();
  int e = line.indexOf(',', p);
  if (e < 0) e = line.indexOf('\n', p);
  if (e < 0) e = line.length();
  String value = line.substring(p, e);
  value.trim();
  return value.length() ? value : "NA";
}

void parseNanoTelemetry(const String& line) {
  if (!line.startsWith("DATA")) return;
  data.T = fieldValue(line, "T");
  data.H = fieldValue(line, "H");
  data.G = fieldValue(line, "G");
  data.AX = fieldValue(line, "AX");
  data.AY = fieldValue(line, "AY");
  data.AZ = fieldValue(line, "AZ");
  data.GX = fieldValue(line, "GX");
  data.GY = fieldValue(line, "GY");
  data.GZ = fieldValue(line, "GZ");
  data.PITCH = fieldValue(line, "PITCH");
  data.ROLL = fieldValue(line, "ROLL");
  data.L = fieldValue(line, "L");
  data.R = fieldValue(line, "R");
  data.DHTOK = (data.T != "NA" && data.H != "NA");
  data.MPUOK = (data.PITCH != "NA" && data.ROLL != "NA");
}

bool nanoConnected() {
  return millis() - lastNanoData < 2000;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(50);

  panServo.setPeriodHertz(50);
  tiltServo.setPeriodHertz(50);

  panServo.attach(PAN_SERVO_PIN, 500, 2400);
  tiltServo.attach(TILT_SERVO_PIN, 500, 2400);

  panServo.write(panAngle);
  tiltServo.write(tiltAngle);

  if (!initCamera()) {
    // Keep server alive even if camera fails, so dashboard can report it.
  }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/", HTTP_GET, handleDashboard);
  server.on("/camera", HTTP_GET, handleCamera);
  server.on("/stream", HTTP_GET, handleStream);
  server.on("/data", HTTP_GET, handleData);
  server.on("/motor", HTTP_GET, handleMotor);
  server.on("/cameraControl", HTTP_GET, handleCameraControl);
  server.on("/health", HTTP_GET, handleHealth);

  server.begin();
}

void loop() {
  server.handleClient();
  pollNanoI2C();
}

// ---------- CAMERA ----------
bool initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  config.frame_size = FRAMESIZE_CIF;
  config.jpeg_quality = 16;
  config.fb_count = 1;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.jpeg_buffer_size = 0;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) return false;

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_brightness(s, 0);
    s->set_contrast(s, 0);
    s->set_saturation(s, 0);
  }

  return true;
}

void handleCamera() {
  camera_fb_t *fb = esp_camera_fb_get();

  if (!fb) {
    server.send(503, "text/plain", "CAMERA ERROR");
    return;
  }

  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
  server.setContentLength(fb->len);
  server.send(200, "image/jpeg", "");
  WiFiClient client = server.client();
  client.write(fb->buf, fb->len);
  esp_camera_fb_return(fb);
}

// Non-blocking single-frame endpoint.
void handleStream() {
  handleCamera();
}

// ---------- NANO I2C ----------
bool sendNanoCommand(char cmd) {
  Wire.beginTransmission(NANO_I2C_ADDR);
  Wire.write((uint8_t)0xFF);
  Wire.write((uint8_t)cmd);
  return Wire.endTransmission(true) == 0;
}

void pollNanoI2C() {
  if (millis() - lastI2CPoll < 300) return;
  lastI2CPoll = millis();

  String line;
  line.reserve(280);

  for (uint8_t chunk = 0; chunk < NANO_MAX_CHUNKS; ++chunk) {
    Wire.beginTransmission(NANO_I2C_ADDR);
    Wire.write(chunk); // Nano selects the requested 28-byte telemetry chunk.
    if (Wire.endTransmission(true) != 0) return;

    uint8_t count = Wire.requestFrom((uint8_t)NANO_I2C_ADDR,
                                     (uint8_t)NANO_CHUNK_SIZE, (bool)true);
    if (count == 0) break;

    while (Wire.available()) {
      char c = (char)Wire.read();
      if (c == '\0') continue;
      line += c;
      if (c == '\n') break;
    }
    if (line.indexOf('\n') >= 0) break;
  }

  if (line.startsWith("DATA")) {
    parseNanoTelemetry(line);
    lastNanoData = millis();
  }
}

// ---------- COMMANDS ----------
void handleMotor() {
  String cmd = server.arg("cmd");
  cmd.toUpperCase();

  if (cmd == "F" || cmd == "B" || cmd == "L" || cmd == "R" || cmd == "S") {
    if (sendNanoCommand(cmd[0])) server.send(200, "text/plain", "OK");
    else server.send(503, "text/plain", "NANO I2C NOT ACKNOWLEDGING");
  } else {
    server.send(400, "text/plain", "INVALID MOTOR COMMAND");
  }
}


void handleCameraControl() {
  String cmd = server.arg("cmd");
  cmd.toUpperCase();

  if (cmd == "PANL") panAngle = constrain(panAngle - 10, 0, 180);
  else if (cmd == "PANR") panAngle = constrain(panAngle + 10, 0, 180);
  else if (cmd == "TILTU") tiltAngle = constrain(tiltAngle + 10, 20, 160);
  else if (cmd == "TILTD") tiltAngle = constrain(tiltAngle - 10, 20, 160);
  else if (cmd == "PANC") panAngle = 90;
  else if (cmd == "TILTC") tiltAngle = 90;
  else {
    server.send(400, "text/plain", "INVALID CAMERA COMMAND");
    return;
  }

  panServo.write(panAngle);
  tiltServo.write(tiltAngle);

  server.send(200, "text/plain", "OK");
}

// ---------- JSON ----------
String jsonEscape(const String& s) {
  String out = s;
  out.replace("\\", "\\\\");
  out.replace("\"", "\\\"");
  return out;
}

void handleData() {
  String json = "{";

  json += "\"nano\":" + String(nanoConnected() ? "true" : "false") + ",";
  json += "\"T\":\"" + jsonEscape(data.T) + "\",";
  json += "\"H\":\"" + jsonEscape(data.H) + "\",";
  json += "\"G\":\"" + jsonEscape(data.G) + "\",";
  json += "\"DHTOK\":" + String(data.DHTOK ? "true" : "false") + ",";
  json += "\"MPUOK\":" + String(data.MPUOK ? "true" : "false") + ",";

  json += "\"AX\":\"" + jsonEscape(data.AX) + "\",";
  json += "\"AY\":\"" + jsonEscape(data.AY) + "\",";
  json += "\"AZ\":\"" + jsonEscape(data.AZ) + "\",";
  json += "\"GX\":\"" + jsonEscape(data.GX) + "\",";
  json += "\"GY\":\"" + jsonEscape(data.GY) + "\",";
  json += "\"GZ\":\"" + jsonEscape(data.GZ) + "\",";
  json += "\"PITCH\":\"" + jsonEscape(data.PITCH) + "\",";
  json += "\"ROLL\":\"" + jsonEscape(data.ROLL) + "\",";

  json += "\"L\":\"" + jsonEscape(data.L) + "\",";
  json += "\"R\":\"" + jsonEscape(data.R) + "\",";

  json += "\"pan\":" + String(panAngle) + ",";
  json += "\"tilt\":" + String(tiltAngle);
  json += "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void handleHealth() {
  String msg = "ESP32-CAM: ONLINE\n";
  msg += "Nano I2C: ";
  msg += nanoConnected() ? "CONNECTED\n" : "NO DATA\n";
  msg += "AP IP: " + WiFi.softAPIP().toString() + "\n";
  server.send(200, "text/plain", msg);
}

// ---------- DASHBOARD ----------
const char DASHBOARD_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ROVER MASTER</title>
<style>
:root{
  --bg:#020914; --panel:#061426; --panel2:#081b31;
  --cyan:#00c8ff; --cyan2:#38e8ff; --green:#00e676;
  --yellow:#ffd740; --red:#ff3355; --text:#dff8ff; --muted:#7ea9ba;
}
*{box-sizing:border-box}
body{
  margin:0;background:radial-gradient(circle at 70% 20%,#09234a 0,#020914 42%,#01050c 100%);
  color:var(--text);font-family:Arial,Helvetica,sans-serif;
}
header{
  min-height:82px;display:flex;align-items:center;gap:18px;
  padding:12px 20px;border-bottom:1px solid #0d6e9e;
  background:linear-gradient(90deg,#020914,#061b35,#020914);
  position:sticky;top:0;z-index:10;
}
.logo{font-weight:900;font-size:27px;letter-spacing:2px}
.logo small{display:block;font-size:11px;color:var(--cyan);letter-spacing:1px}
.topcards{display:flex;gap:10px;flex:1;overflow:auto}
.topcard,.panel{
  border:1px solid #0874a8;border-radius:12px;
  background:linear-gradient(145deg,rgba(5,26,48,.95),rgba(3,12,25,.94));
  box-shadow:0 0 16px rgba(0,180,255,.08),inset 0 0 18px rgba(0,150,255,.04);
}
.topcard{padding:10px 14px;min-width:170px;font-size:12px}
.topcard b{display:block;color:white;font-size:13px;margin-bottom:4px}
.dot{display:inline-block;width:8px;height:8px;border-radius:50%;background:var(--green);margin-right:6px}
.bad{color:var(--red)} .ok{color:var(--green)}
.layout{display:grid;grid-template-columns:185px 1fr;min-height:calc(100vh - 82px)}
nav{border-right:1px solid #0a4969;padding:18px 10px;background:#020b17}
nav button{
  width:100%;text-align:left;border:1px solid transparent;background:transparent;
  color:#a9d9ea;padding:13px 12px;border-radius:9px;margin:4px 0;font-size:14px;cursor:pointer
}
nav button:hover,nav button.active{background:#063d68;border-color:#00a9e8;color:white;box-shadow:0 0 14px #006da6}
main{padding:14px;min-width:0}
.grid{display:grid;grid-template-columns:1.25fr 1fr .9fr;gap:10px}
.panel{padding:12px;overflow:hidden}
.title{font-size:14px;font-weight:800;letter-spacing:.8px;color:#fff;margin-bottom:10px}
.title span{color:var(--cyan)}
.camera{grid-column:span 1}
.camwrap{background:#000;border:1px solid #086b99;border-radius:8px;overflow:hidden;position:relative}
#stream{display:block;width:100%;height:360px;object-fit:cover;background:#000}
.cambar{display:flex;gap:7px;flex-wrap:wrap;margin-top:8px}
button.ctrl{
  border:1px solid #078ed1;background:#062544;color:#dffaff;border-radius:8px;
  padding:10px 12px;font-weight:700;cursor:pointer;min-height:44px;
  transition:transform .06s ease,background .06s ease,box-shadow .06s ease;
}
button.ctrl:hover{background:#07538a}
button.ctrl:active,button.ctrl.pressed{
  transform:translateY(2px);background:#0a5e96;
  box-shadow:inset 0 0 14px rgba(0,200,255,.55),0 0 10px rgba(0,200,255,.22);
}
button.hold-btn.pressed{border-color:#38e8ff;color:#ffffff}
button.stop-btn{border-color:#ff3355;background:#3b1019;color:#ffffff}
button.stop-btn:active{background:#7b1627;box-shadow:inset 0 0 14px rgba(255,51,85,.45)}
[data-hold],[data-camhold]{touch-action:none;user-select:none;-webkit-user-select:none}
button.record{border-color:#ff3657;color:#fff;background:#5a1221}
button.stop{border-color:#7b9aaa}
.controls{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.dpad{display:grid;grid-template-columns:repeat(3,1fr);gap:7px;max-width:260px;margin:auto}
.dpad button{height:52px;font-size:18px}
.sensor-list{display:grid;gap:7px}
.sensor{
  display:flex;justify-content:space-between;gap:8px;padding:9px;
  border:1px solid #0b4664;border-radius:7px;background:#041120;font-size:12px
}
.sensor .value{font-weight:800;color:white;text-align:right}
.status{font-size:11px;color:var(--green)}
.status.warn{color:var(--yellow)}
.status.err{color:var(--red)}
.bottom{margin-top:10px;display:grid;grid-template-columns:1fr;gap:10px}

.metric-large{min-height:118px;padding:16px;background:linear-gradient(145deg,#061b2b,#04101c);box-shadow:inset 0 0 18px rgba(0,200,255,.045)}
.metric-large strong{display:block;font-size:30px;line-height:1.2;margin:9px 0 12px;color:#f2fcff;letter-spacing:.2px}
.metric-large strong small{font-size:14px;color:#82a9ba}
.meter{height:8px;background:#09263a;border-radius:99px;overflow:hidden;margin-top:8px}
.meter i{display:block;width:0;height:100%;background:linear-gradient(90deg,#00c8ff,#00e676);border-radius:99px;transition:width .25s ease}
.temp-card{border-color:#5c3c22}.humidity-card{border-color:#14516d}.gas-card{min-height:120px}
.orientation-grid{display:grid;grid-template-columns:1fr 1fr;gap:9px}
.orientation-card{padding:15px 12px;border:1px solid #14516d;border-radius:10px;background:radial-gradient(circle at 80% 0%,rgba(0,200,255,.13),transparent 58%),#041120;min-width:0}
.orient-label{font-size:11px;font-weight:800;letter-spacing:1.2px;color:#00c8ff}
.orientation-card strong{display:block;font-size:30px;margin:10px 0;color:#fff}
.orientation-card strong small{font-size:14px;color:#7ea9ba;margin-left:3px}
.tilt-track{height:8px;background:#0b2a3c;border-radius:99px;overflow:hidden;position:relative}
.tilt-track:after{content:"";position:absolute;left:50%;top:0;bottom:0;width:1px;background:#6e9bad}
.tilt-track i{display:block;height:100%;width:0;background:#00c8ff;transition:width .25s ease}
.axis-note{display:block;color:#7ea9ba;font-size:10px;margin-top:8px}
.imu-status-line{display:flex;align-items:center;gap:8px;margin-top:12px;color:#8db3c4;font-size:11px}
.imu-dot{width:8px;height:8px;border-radius:50%;background:#00e676;box-shadow:0 0 9px #00e676}
.encoder-panel{max-width:none}.encoder-panel .metric-large strong{font-size:27px}

.metricgrid{display:grid;grid-template-columns:1fr 1fr;gap:9px}
.metric{padding:12px;border:1px solid #0b4664;border-radius:8px;background:#041120}
.metric b{display:block;color:var(--cyan);font-size:11px}.metric strong{font-size:18px}
.logs{max-height:260px;overflow:auto;font-size:11px}
.log{padding:7px;border-bottom:1px solid #0b2a3c}
.footer{margin-top:10px;text-align:center;color:#2ce6a0;font-size:11px;letter-spacing:1px}
canvas{display:none}
@media(max-width:1100px){
  .layout{grid-template-columns:1fr}nav{display:flex;overflow:auto;position:sticky;top:82px;z-index:8}nav button{min-width:130px}
  .grid{grid-template-columns:1fr 1fr}.bottom{grid-template-columns:1fr 1fr}
}
@media(max-width:700px){
  header{position:relative}.topcards{display:none}
  .grid,.bottom{grid-template-columns:1fr}
  .metric-large{min-height:100px}.metric-large strong,.orientation-card strong{font-size:26px}
  #stream{height:250px}.layout{min-height:0}main{padding:8px}
}
</style>
</head>
<body>
<header>
  <div class="logo">ROVER MASTER<small>SURVEILLANCE & EXPLORATION ROVER</small></div>
  <div class="topcards">
    <div class="topcard"><b>WiFi</b><span class="dot"></span>ROVER_MASTER AP</div>
    <div class="topcard"><b>ESP32-CAM</b><span class="dot"></span><span id="ip">...</span></div>
    <div class="topcard"><b>ARDUINO NANO</b><span id="nanoTop" class="bad">WAITING</span></div>
    <div class="topcard"><b>MISSION</b><span id="mission">00:00:00</span></div>
  </div>
</header>

<div class="layout">
<nav>
<button class="active">Dashboard</button>
<button>Live Camera</button>
<button>Navigation</button>
<button>Sensors</button>
<button>Map</button>
<button>Logs</button>
<button>Settings</button>
</nav>

<main>
<div class="grid">

<section class="panel camera">
<div class="title"><span>LIVE CAMERA</span> <span style="float:right;color:#00e676">LIVE</span></div>
<div class="camwrap"><img id="stream" src="/camera" alt="Camera"></div>
<div class="cambar">
<button class="ctrl" onclick="snapshot()">Snapshot</button>
<button id="recBtn" class="ctrl record" onclick="startRecording()">Start Recording</button>
<button id="stopBtn" class="ctrl stop" onclick="stopRecording()" disabled>Stop Recording</button>
<span id="recTime" style="padding:10px;color:#ff5570">00:00</span>
</div>
</section>

<section class="panel">
<div class="title"><span>MOTOR CONTROL</span></div>
<div class="dpad">
<div></div><button class="ctrl hold-btn" data-hold="F">FORWARD</button><div></div>
<button class="ctrl hold-btn" data-hold="L">LEFT</button>
<button class="ctrl stop-btn" onclick="motor('S')">STOP</button>
<button class="ctrl hold-btn" data-hold="R">RIGHT</button>
<div></div><button class="ctrl hold-btn" data-hold="B">BACKWARD</button><div></div>
</div>
<div class="title" style="margin-top:18px"><span>CAMERA PAN / TILT</span></div>
<div class="controls">
<button class="ctrl hold-btn" data-camhold="PANL">PAN LEFT</button>
<button class="ctrl hold-btn" data-camhold="PANR">PAN RIGHT</button>
<button class="ctrl hold-btn" data-camhold="TILTU">TILT UP</button>
<button class="ctrl hold-btn" data-camhold="TILTD">TILT DOWN</button>
<button class="ctrl" onclick="cam('PANC')">PAN CENTER</button>
<button class="ctrl" onclick="cam('TILTC')">TILT CENTER</button>
</div>
</section>

<section class="panel">
<div class="title"><span>SENSOR STATUS</span></div>
<div class="sensor-list">
<div class="sensor">DHT11 Temperature / Humidity <span id="dhtStatus" class="status">WAITING</span></div>
<div class="sensor">MQ-6 Gas Sensor <span id="gasStatus" class="status">WAITING</span></div>
<div class="sensor">MPU6050 IMU <span id="mpuStatus" class="status">WAITING</span></div>
<div class="sensor">Wheel Encoders <span id="encStatus" class="status">WAITING</span></div>
<div class="sensor">Arduino Nano Link <span id="i2cStatus" class="status">WAITING</span></div>
</div>
</section>

</div>

<div class="grid" style="margin-top:10px">

<section class="panel">
<div class="title"><span>TEMPERATURE & HUMIDITY</span></div>
<div class="metricgrid">
<div class="metric metric-large temp-card"><b>TEMPERATURE</b><strong><span id="temp">NO DATA</span><small> °C</small></strong><div class="meter"><i id="tempbar"></i></div></div>
<div class="metric metric-large humidity-card"><b>HUMIDITY</b><strong><span id="hum">NO DATA</span><small> %</small></strong><div class="meter"><i id="hbar"></i></div></div>
</div>
</section>

<section class="panel">
<div class="title"><span>GAS LEVEL - MQ-6</span></div>
<div class="metric metric-large gas-card"><b>RAW GAS LEVEL</b><strong id="gas">NO DATA</strong><small>ADC / 0–1023</small>
<div class="meter"><i id="gasbar"></i></div></div>
<small style="color:#7ea9ba">Raw sensor reading. PPM requires calibration.</small>
</section>

<section class="panel">
<div class="title"><span>IMU - MPU6050</span></div>
<div class="orientation-grid">
<div class="orientation-card"><div class="orient-label">PITCH</div><strong><span id="pitch">NO DATA</span><small>°</small></strong><div class="tilt-track"><i id="pitchbar"></i></div><small class="axis-note">Forward / backward tilt</small></div>
<div class="orientation-card"><div class="orient-label">ROLL</div><strong><span id="roll">NO DATA</span><small>°</small></strong><div class="tilt-track"><i id="rollbar"></i></div><small class="axis-note">Left / right tilt</small></div>
</div>
<div class="imu-status-line"><span class="imu-dot"></span><span id="imuSummary">Waiting for MPU6050 data</span></div>
</section>

</div>

<div class="bottom">
<section class="panel encoder-panel">
<div class="title"><span>WHEEL ENCODERS</span></div>
<div class="metricgrid">
<div class="metric metric-large"><b>LEFT WHEEL PULSES</b><strong id="left">NO DATA</strong></div>
<div class="metric metric-large"><b>RIGHT WHEEL PULSES</b><strong id="right">NO DATA</strong></div>
</div>
<div class="title" style="margin-top:12px"><span>SYSTEM LOGS</span></div>
<div id="logs" class="logs"></div>
</section>
</div>

<div class="footer">REAL SENSOR DATA &nbsp; | &nbsp; NO FAKE VALUES &nbsp; | &nbsp; SENSOR-DRIVEN DASHBOARD</div>
</main>
</div>

<canvas id="recordCanvas" width="640" height="480"></canvas>

<script>
let startTime=Date.now();
let recording=false, recorder=null, chunks=[], recStart=0, timer=null;
const camFrame=new Image();
camFrame.crossOrigin="anonymous";
let cameraBusy=false;
function refreshCamera(){
  if(cameraBusy) return;
  cameraBusy=true;
  const next=new Image();
  next.onload=()=>{document.getElementById('stream').src=next.src;cameraBusy=false;};
  next.onerror=()=>{cameraBusy=false;};
  next.src='/camera?x='+Date.now();
}
setInterval(refreshCamera,180);
refreshCamera();

function log(msg, type="ok"){
  const box=document.getElementById('logs');
  const row=document.createElement('div'); row.className='log';
  row.innerHTML=`<span style="color:${type==="err"?"#ff3355":type==="warn"?"#ffd740":"#00e676"}">-</span> ${new Date().toLocaleTimeString()} &nbsp; ${msg}`;
  box.prepend(row);
  while(box.children.length>12) box.lastChild.remove();
}

function setText(id,v){document.getElementById(id).textContent=v;}

function motor(cmd){
 fetch('/motor?cmd='+cmd).catch(()=>log('Motor command failed','err'));
}
function bindHold(el,cmd){
  let active=false;
  let timer=null;
  const send=()=>fetch('/motor?cmd='+cmd).catch(()=>{});
  const stop=()=>{
    if(!active) return;
    active=false;
    if(timer){clearInterval(timer);timer=null;}
    el.classList.remove('pressed');
    fetch('/motor?cmd=S').catch(()=>{});
  };
  el.addEventListener('pointerdown',e=>{
    e.preventDefault();
    if(active) return;
    active=true;
    el.classList.add('pressed');
    try{el.setPointerCapture(e.pointerId);}catch(_){}
    send();
    timer=setInterval(()=>{if(active)send();},180);
  });
  el.addEventListener('pointerup',stop);
  el.addEventListener('pointercancel',stop);
  el.addEventListener('lostpointercapture',stop);
  window.addEventListener('blur',stop);
}

function setupHold(){
  document.querySelectorAll('[data-hold]').forEach(el=>bindHold(el,el.dataset.hold));
  document.querySelectorAll('[data-camhold]').forEach(el=>bindCamHold(el,el.dataset.camhold));
}
function bindCamHold(el,cmd){
  let active=false;
  let timer=null;
  const send=()=>cam(cmd);
  const stop=()=>{
    if(!active) return;
    active=false;
    if(timer){clearInterval(timer);timer=null;}
    el.classList.remove('pressed');
  };
  el.addEventListener('pointerdown',e=>{
    e.preventDefault();
    if(active) return;
    active=true;
    el.classList.add('pressed');
    try{el.setPointerCapture(e.pointerId);}catch(_){}
    send();
    timer=setInterval(()=>{if(active)send();},160);
  });
  el.addEventListener('pointerup',stop);
  el.addEventListener('pointercancel',stop);
  el.addEventListener('lostpointercapture',stop);
  window.addEventListener('blur',stop);
}

function cam(cmd){
 fetch('/cameraControl?cmd='+cmd).catch(()=>log('Camera control failed','err'));
}

function snapshot(){
 fetch('/camera').then(r=>r.blob()).then(blob=>{
   const a=document.createElement('a');
   a.href=URL.createObjectURL(blob);
   a.download='rover_snapshot_'+Date.now()+'.jpg';
   a.click();
   URL.revokeObjectURL(a.href);
   log('Snapshot saved');
 }).catch(()=>log('Snapshot failed','err'));
}

// Browser-side recording.
// ESP32-CAM remains a live camera source; recording is created on the client.
// Output is normally WebM because MediaRecorder codec support varies by browser.
async function startRecording(){
  if(recording) return;

  const canvas=document.getElementById('recordCanvas');
  const ctx=canvas.getContext('2d');

  if(!window.MediaRecorder || !canvas.captureStream){
    alert('This browser does not support browser recording.');
    return;
  }

  chunks=[];
  const stream=canvas.captureStream(15);

  let mime='';
  const candidates=[
    'video/webm;codecs=vp9',
    'video/webm;codecs=vp8',
    'video/webm'
  ];
  for(const c of candidates){
    if(MediaRecorder.isTypeSupported(c)){mime=c;break;}
  }

  try{
    recorder=new MediaRecorder(stream,mime?{mimeType:mime}:{});
  }catch(e){
    alert('Recording could not start in this browser.');
    return;
  }

  recorder.ondataavailable=e=>{if(e.data.size) chunks.push(e.data)};
  recorder.onstop=()=>{
    const blob=new Blob(chunks,{type:recorder.mimeType||'video/webm'});
    const a=document.createElement('a');
    a.href=URL.createObjectURL(blob);
    a.download='rover_recording_'+Date.now()+'.webm';
    a.click();
    setTimeout(()=>URL.revokeObjectURL(a.href),2000);
    log('Recording saved');
  };

  recording=true;
  recStart=Date.now();
  document.getElementById('recBtn').disabled=true;
  document.getElementById('stopBtn').disabled=false;
  document.getElementById('recBtn').textContent=' Recording...';
  timer=setInterval(()=>{
    const s=Math.floor((Date.now()-recStart)/1000);
    setText('recTime',String(Math.floor(s/60)).padStart(2,'0')+':'+String(s%60).padStart(2,'0'));
  },500);

  // Capture fresh JPEG frames from the ESP32-CAM and draw them to the canvas.
  async function frameLoop(){
    while(recording){
      try{
        const res=await fetch('/camera?x='+Date.now(),{cache:'no-store'});
        const blob=await res.blob();
        const bmp=await createImageBitmap(blob);
        ctx.drawImage(bmp,0,0,canvas.width,canvas.height);
        bmp.close();
      }catch(e){}
      await new Promise(r=>setTimeout(r,65));
    }
  }
  frameLoop();

  recorder.start(1000);
  log('Browser recording started');
}

function stopRecording(){
  if(!recording) return;
  recording=false;
  if(timer){clearInterval(timer);timer=null;}
  if(recorder && recorder.state!=='inactive') recorder.stop();
  document.getElementById('recBtn').disabled=false;
  document.getElementById('stopBtn').disabled=true;
  document.getElementById('recBtn').textContent='Start Recording';
  log('Recording stopped');
}

function status(id, ok, badText='OFFLINE'){
  const e=document.getElementById(id);
  e.textContent=ok?'ONLINE':badText;
  e.className='status '+(ok?'':'err');
}

async function update(){
  try{
    const r=await fetch('/data?x='+Date.now(),{cache:'no-store'});
    const d=await r.json();

    setText('ip',location.hostname);

    const nano=!!d.nano;
    setText('nanoTop',nano?'- I2C Connected':'NO DATA');
    document.getElementById('nanoTop').className=nano?'ok':'bad';

    setText('temp',d.DHTOK?d.T:'NO DATA');
    setText('hum',d.DHTOK?d.H:'NO DATA');
    setText('gas',nano&&d.G!=='NA'?d.G:'NO DATA');
        setText('left',nano&&d.L!=='NA'?d.L:'NO DATA');
    setText('right',nano&&d.R!=='NA'?d.R:'NO DATA');

    const pitchNum = d.MPUOK && d.PITCH!=='NA' ? Number(d.PITCH) : NaN;
    const rollNum = d.MPUOK && d.ROLL!=='NA' ? Number(d.ROLL) : NaN;
    setText('pitch',Number.isFinite(pitchNum)?pitchNum.toFixed(1):'NO DATA');
    setText('roll',Number.isFinite(rollNum)?rollNum.toFixed(1):'NO DATA');
    document.getElementById('pitchbar').style.width=Number.isFinite(pitchNum)?Math.min(100,Math.abs(pitchNum)/90*100)+'%':'0%';
    document.getElementById('rollbar').style.width=Number.isFinite(rollNum)?Math.min(100,Math.abs(rollNum)/90*100)+'%':'0%';
    setText('imuSummary',d.MPUOK?'Orientation data live':'MPU6050 unavailable');

    status('dhtStatus',nano&&d.DHTOK);
    status('gasStatus',nano&&d.G!=='NA');
    status('mpuStatus',nano&&d.MPUOK);
    status('encStatus',nano&&d.L!=='NA'&&d.R!=='NA');
    status('uartStatus',nano);

    const g=(!nano||d.G==='NA')?NaN:Number(d.G);
    document.getElementById('gasbar').style.width=Number.isFinite(g)?Math.min(100,Math.max(0,g/1023*100))+'%':'0%';
    const t=d.DHTOK?Number(d.T):NaN;
    const h=d.DHTOK?Number(d.H):NaN;
    document.getElementById('tempbar').style.width=Number.isFinite(t)?Math.min(100,Math.max(0,t/50*100))+'%':'0%';
    document.getElementById('hbar').style.width=Number.isFinite(h)?Math.min(100,Math.max(0,h))+'%':'0%';

  }catch(e){
    ['dhtStatus','gasStatus','mpuStatus','encStatus','uartStatus'].forEach(id=>status(id,false));
  }
}

setInterval(update,700);
update();
setInterval(()=>{
  const s=Math.floor((Date.now()-startTime)/1000);
  setText('mission',String(Math.floor(s/3600)).padStart(2,'0')+':'+String(Math.floor((s%3600)/60)).padStart(2,'0')+':'+String(s%60).padStart(2,'0'));
},1000);

setupHold();
log('Dashboard initialized');
</script>
</body>
</html>
)HTML";

void handleDashboard() {
  server.send_P(200, "text/html", DASHBOARD_HTML);
}
