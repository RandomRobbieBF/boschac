#include <WiFi.h>
#include <WebServer.h>
#include <IRsend.h>
#include <ir_Bosch.h>
#include <DHT.h>
#include <Preferences.h>

// ── WiFi credentials ─────────────────────────────────────────────────────────
// Replace with your network name and password before flashing.
const char* SSID     = "YOUR_WIFI_SSID";
const char* PASSWORD = "YOUR_WIFI_PASSWORD";

#define DHT_PIN   18
#define DHT_TYPE  DHT22
#define TEMP_CHECK_MS 10000UL

WebServer  server(80);
IRsend     irsend(5, false);
DHT        dht(DHT_PIN, DHT_TYPE);
Preferences prefs;

bool  ac_state    = false;
bool  auto_mode   = true;
volatile int ir_pending = 0;

float last_temp   = NAN;
float last_humid  = NAN;
unsigned long last_check = 0;

// Thresholds — loaded from NVS on boot, default 33 / 25
float TEMP_ON_C  = 33.0f;
float TEMP_OFF_C = 25.0f;

String last_command = "unknown";  // "on" / "off" / "unknown" — HA polls this

// ── raw IR buffers from ~/Remote.ir ──────────────────────────────────────────
uint16_t ON_RAW[] = {
  4489,4300,626,1552,624,452,597,1552,599,1550,
  600,476,623,452,597,1552,597,478,595,481,
  593,1558,592,483,592,483,592,1559,591,1559,
  591,483,592,1559,591,483,592,483,592,483,
  592,1559,591,1559,591,1559,591,1559,592,1559,
  591,1559,591,1559,591,1560,590,484,591,484,
  591,485,590,484,591,484,591,485,590,485,
  590,508,567,485,590,508,567,1584,566,508,
  567,508,567,1584,567,1584,566,1583,567,1583,
  567,1583,567,508,567,1584,567,1584,566,5177,
  4427,4360,566,1584,566,508,567,1584,566,1584,
  566,508,567,509,566,1584,566,508,567,509,
  566,1584,566,509,566,509,566,1584,566,1584,
  566,509,566,1584,566,509,566,509,566,509,
  566,1585,566,1584,566,1584,566,1584,566,1585,
  565,1584,566,1585,565,1585,566,509,566,509,
  566,509,566,509,566,509,566,509,566,509,
  566,509,566,509,566,509,566,1585,565,509,
  566,509,566,1585,565,1585,565,1585,565,1585,
  565,1585,565,509,566,1585,565,1585,565,5179,
  4425,4361,565,1585,565,1585,565,510,565,1586,
  565,510,565,1585,565,510,565,1586,564,510,
  565,1586,564,1586,564,510,565,510,565,1586,
  565,510,565,1586,564,511,564,510,565,511,
  564,511,564,511,564,511,564,511,564,511,
  564,511,564,511,564,511,564,1586,564,511,
  564,511,564,511,564,511,564,511,564,511,
  564,511,564,511,564,512,563,511,564,512,
  563,512,563,512,563,1587,564,512,563,512,
  563,1588,562,512,563,1588,562,512,563
};
uint16_t OFF_RAW[] = {
  4460,4327,626,1524,626,449,625,1525,625,1526,
  624,453,621,455,619,1553,596,480,593,481,
  594,1557,593,482,593,483,592,1558,592,1558,
  592,483,592,1558,592,483,592,1558,592,1559,
  592,1558,592,1558,592,483,592,1558,592,1559,
  592,1558,592,483,592,483,592,483,592,483,
  592,1558,592,483,592,483,592,1559,591,1558,
  592,1558,592,483,592,483,592,483,592,483,
  592,483,592,483,592,483,592,483,592,1559,
  592,1559,591,1559,592,1559,591,1559,591,5153,
  4454,4332,592,1559,592,483,592,1559,591,1559,
  591,484,591,483,592,1559,591,483,592,483,
  592,1559,591,484,591,484,591,1559,591,1559,
  591,484,591,1559,591,484,591,1559,592,1559,
  591,1560,590,1559,592,484,591,1560,590,1560,
  590,1559,592,484,591,484,591,484,591,484,
  591,1560,590,484,591,484,591,1559,591,1560,
  590,1560,591,484,591,484,591,484,591,484,
  591,484,591,484,591,484,591,485,590,1560,
  591,1560,590,1560,590,1560,591,1560,590,5153,
  4454,4332,592,1559,592,483,592,1559,591,1559,
  591,484,591,483,592,1559,591,483,592,483,
  592,1559,591,484,591,484,591,1559,591,1559,
  591,484,591,1559,591,484,591,1559,592,1559,
  591,1560,590,1559,592,484,591,1560,590,1560,
  590,1559,592,484,591,484,591,484,591,484,
  591,1560,590,484,591,484,591,1559,591,1560,
  590,1560,591,484,591,484,591,484,591,484,
  591,484,591,484,591,484,591,485,590,1560,
  591,1560,590,1560,590,1560,591,1560,590
};
const uint16_t ON_LEN  = sizeof(ON_RAW)  / sizeof(ON_RAW[0]);
const uint16_t OFF_LEN = sizeof(OFF_RAW) / sizeof(OFF_RAW[0]);

// ── IR send helpers ───────────────────────────────────────────────────────────
void sendNativeOn() {
  static const uint8_t on_state[18] = {
    0xB2,0x4D,0x1F,0xE0,0x04,0xFB,
    0xB2,0x4D,0x1F,0xE0,0x04,0xFB,
    0xD5,0x65,0x00,0x10,0x00,0x4A
  };
  irsend.sendBosch144(on_state, 18, 1);
}
void sendNativeOff() { irsend.sendBosch144(kBosch144Off, sizeof(kBosch144Off), 1); }
void sendRawOn()     { irsend.sendRaw(ON_RAW, ON_LEN, 38); }
void sendRawOff()    { irsend.sendRaw(OFF_RAW, OFF_LEN, 38); }

void sendLibraryOnTemp(uint8_t temp) {
  IRBosch144AC ac(5, false);
  ac.setPower(true); ac.setMode(kBosch144Cool); ac.setTemp(temp); ac.setFan(kBosch144FanAuto);
  irsend.sendBosch144(ac.getRaw(), kBosch144StateLength, 1);
}
void sendAllModes(uint8_t temp) {
  uint8_t modes[] = {kBosch144Cool,kBosch144Heat,kBosch144Auto,kBosch144Fan,kBosch144Dry};
  for (uint8_t m : modes) {
    IRBosch144AC ac(5, false);
    ac.setPower(true); ac.setMode(m); ac.setTemp(temp); ac.setFan(kBosch144FanAuto);
    irsend.sendBosch144(ac.getRaw(), kBosch144StateLength, 1);
    delay(500);
  }
}

// ── UI HTML ──────────────────────────────────────────────────────────────────
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover,maximum-scale=1">
<meta name="description" content="Bosch AC IR controller — temperature, auto thermostat and on/off control">
<meta name="theme-color" content="#0a0a0f">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<meta name="apple-mobile-web-app-title" content="Bosch AC">
<title>Bosch AC</title>
<style>
:root{
  --bg:#0a0a0f;--surf:#13131a;--surf2:#1b1b25;
  --bdr:rgba(255,255,255,.07);--txt:#e8e8f0;--muted:#55556a;
  --grn:#34d399;--grn-d:rgba(52,211,153,.12);
  --red:#f87171;--red-d:rgba(248,113,113,.12);
  --blu:#60a5fa;--blu-d:rgba(96,165,250,.1);
  --r:16px;
}
*{box-sizing:border-box;margin:0;padding:0}
html{-webkit-text-size-adjust:100%}
body{
  font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',system-ui,sans-serif;
  background:var(--bg);color:var(--txt);min-height:100dvh;
  padding:env(safe-area-inset-top,0) env(safe-area-inset-right,0)
          env(safe-area-inset-bottom,0) env(safe-area-inset-left,0);
  overscroll-behavior:none;
}
.wrap{max-width:420px;margin:0 auto;padding:20px 16px 40px}
header{display:flex;align-items:center;justify-content:space-between;margin-bottom:20px}
h1{font-size:1.1em;font-weight:700;letter-spacing:-.02em}
.ip-badge{font-size:.72em;color:var(--muted);background:var(--surf2);padding:3px 10px;border-radius:20px}
main>section+*,main>.btn-row+section{margin-top:12px}
.tc{background:var(--surf);border:1px solid var(--bdr);border-radius:var(--r);padding:28px 20px 22px;text-align:center;position:relative;overflow:hidden}
.tc::before{content:'';position:absolute;inset:0;background:radial-gradient(ellipse 70% 50% at 50% 0%,rgba(96,165,250,.055),transparent);pointer-events:none}
.temp{font-size:5.6em;font-weight:800;line-height:1;letter-spacing:-.04em;color:#fff;font-variant-numeric:tabular-nums}
.temp .unit{font-size:.26em;color:var(--muted);font-weight:500;vertical-align:super;margin-left:3px}
.humid{font-size:.8em;color:var(--muted);margin-top:7px}
.ac-pill{display:inline-flex;align-items:center;gap:7px;margin-top:16px;padding:6px 14px 6px 10px;border-radius:24px;font-size:.85em;font-weight:600;transition:background .3s,color .3s,border-color .3s}
.dot{width:8px;height:8px;border-radius:50%;flex-shrink:0}
.ac-on{background:var(--grn-d);color:var(--grn);border:1px solid rgba(52,211,153,.2)}
.ac-off{background:var(--red-d);color:var(--red);border:1px solid rgba(248,113,113,.15)}
.ac-on .dot{background:var(--grn);box-shadow:0 0 0 3px rgba(52,211,153,.25);animation:gpulse 2s ease-in-out infinite}
.ac-off .dot{background:var(--red)}
@keyframes gpulse{0%,100%{box-shadow:0 0 0 3px rgba(52,211,153,.25)}50%{box-shadow:0 0 0 7px rgba(52,211,153,.07)}}
.btn-row{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:12px}
.btn{display:flex;align-items:center;justify-content:center;gap:8px;min-height:54px;padding:14px;border:none;border-radius:var(--r);font-size:.93em;font-weight:600;cursor:pointer;touch-action:manipulation;user-select:none;-webkit-tap-highlight-color:transparent;transition:transform .1s,opacity .12s}
.btn:active{transform:scale(.95);opacity:.75}
.btn-on{background:var(--grn-d);color:var(--grn);border:1px solid rgba(52,211,153,.2)}
.btn-off{background:var(--red-d);color:var(--red);border:1px solid rgba(248,113,113,.15)}
.btn svg{width:17px;height:17px;flex-shrink:0}
.card{background:var(--surf);border:1px solid var(--bdr);border-radius:var(--r);padding:18px;margin-top:12px}
.card-title{font-size:.72em;text-transform:uppercase;letter-spacing:.08em;color:var(--muted);margin-bottom:14px;font-weight:600}
.row-sb{display:flex;align-items:center;justify-content:space-between;gap:12px}
.row-sb span{font-size:.9em}
.tog-wrap{position:relative;display:inline-block;width:44px;height:26px;flex-shrink:0}
.tog-wrap input{position:absolute;width:1px;height:1px;opacity:0;pointer-events:none}
.tog-track{position:absolute;inset:0;background:var(--surf2);border:1px solid var(--bdr);border-radius:26px;cursor:pointer;touch-action:manipulation;transition:.25s}
.tog-track::after{content:'';position:absolute;width:20px;height:20px;top:2px;left:2px;background:var(--muted);border-radius:50%;transition:.25s}
.tog-wrap input:checked~.tog-track{background:var(--blu-d);border-color:rgba(96,165,250,.3)}
.tog-wrap input:checked~.tog-track::after{transform:translateX(18px);background:var(--blu)}
.thresh-row{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:14px}
.thresh-item label{display:block;font-size:.72em;color:var(--muted);margin-bottom:6px}
.thresh-item input{width:100%;background:var(--surf2);border:1px solid var(--bdr);color:var(--txt);border-radius:10px;padding:10px 12px;font-size:16px;font-weight:600;text-align:center;-webkit-appearance:none;appearance:none;touch-action:manipulation;transition:border-color .2s}
.thresh-item input:focus{outline:2px solid rgba(96,165,250,.4);outline-offset:-1px;border-color:transparent}
.save-btn{display:block;width:100%;margin-top:12px;padding:14px;min-height:48px;background:var(--blu-d);color:var(--blu);border:1px solid rgba(96,165,250,.2);border-radius:10px;font-size:.88em;font-weight:600;cursor:pointer;touch-action:manipulation;user-select:none;-webkit-tap-highlight-color:transparent;transition:transform .1s,opacity .12s}
.save-btn:active{transform:scale(.98);opacity:.8}
.save-msg{font-size:.78em;color:var(--grn);margin-top:8px;min-height:1.1em;text-align:center}
footer{text-align:center;margin-top:12px}
.ts-row{font-size:.7em;color:var(--muted);display:inline-flex;align-items:center;gap:6px}
.live-dot{width:6px;height:6px;border-radius:50%;background:var(--muted);transition:background .3s}
.ts-row.live .live-dot{background:var(--grn);animation:ldot 3s ease-in-out infinite}
@keyframes ldot{0%,100%{opacity:1}50%{opacity:.3}}
</style>
</head>
<body>
<div class="wrap">
  <header>
    <h1>Bosch AC</h1>
    <span class="ip-badge" id="ip" aria-label="Device IP">...</span>
  </header>
  <main>
    <section class="tc" aria-label="Current conditions">
      <div class="temp" id="temp" aria-live="polite">&#8211;<span class="unit" aria-hidden="true">&#176;C</span></div>
      <p class="humid" id="humid">&#8211;% humidity</p>
      <div>
        <div class="ac-pill ac-off" id="ac-pill" role="status" aria-live="polite">
          <span class="dot" aria-hidden="true"></span>
          <span id="ac-label">AC OFF</span>
        </div>
      </div>
    </section>
    <div class="btn-row" role="group" aria-label="Power control">
      <button class="btn btn-on" onclick="cmd('/api/power/on')" aria-label="Turn AC on">
        <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.5" stroke-linecap="round" aria-hidden="true"><path d="M12 2v10"/><path d="M6.3 5.3a9 9 0 1 0 11.4 0"/></svg>Turn ON
      </button>
      <button class="btn btn-off" onclick="cmd('/api/power/off')" aria-label="Turn AC off">
        <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.5" stroke-linecap="round" aria-hidden="true"><path d="M12 2v10"/><path d="M6.3 5.3a9 9 0 1 0 11.4 0"/></svg>Turn OFF
      </button>
    </div>
    <section class="card" aria-labelledby="thresh-heading">
      <h2 class="card-title" id="thresh-heading">Auto Thermostat</h2>
      <div class="row-sb">
        <span id="auto-lbl">Control by temperature</span>
        <label class="tog-wrap" aria-label="Enable auto thermostat">
          <input type="checkbox" id="auto-tog" onchange="setAuto(this.checked)" role="switch" aria-describedby="auto-lbl">
          <div class="tog-track" aria-hidden="true"></div>
        </label>
      </div>
      <div class="thresh-row">
        <div class="thresh-item">
          <label for="on-at">Turn ON above</label>
          <input type="number" id="on-at" inputmode="decimal" step="0.5" min="20" max="45" value="33" autocomplete="off">
        </div>
        <div class="thresh-item">
          <label for="off-at">Turn OFF below</label>
          <input type="number" id="off-at" inputmode="decimal" step="0.5" min="15" max="40" value="25" autocomplete="off">
        </div>
      </div>
      <button class="save-btn" onclick="saveT()">Save Thresholds</button>
      <p class="save-msg" id="save-msg" role="status" aria-live="polite"></p>
    </section>
  </main>
  <footer>
    <div class="ts-row" id="ts-row" role="status">
      <span class="live-dot" aria-hidden="true"></span>
      <span id="ts-text">connecting...</span>
    </div>
  </footer>
</div>
<script>
function cmd(p){fetch(p,{method:'POST'}).then(function(r){return r.json()}).then(poll).catch(function(){})}
function setAuto(v){fetch(v?'/auto/on':'/auto/off').catch(function(){})}
function saveT(){
  var on=document.getElementById('on-at').value;
  var off=document.getElementById('off-at').value;
  fetch('/api/config?on_at='+on+'&off_at='+off)
    .then(function(r){return r.json()})
    .then(function(){
      var m=document.getElementById('save-msg');
      m.textContent='Saved';
      setTimeout(function(){m.textContent=''},2500);
      poll();
    })
    .catch(function(){document.getElementById('save-msg').textContent='Error saving'});
}
function poll(){
  fetch('/api/status')
    .then(function(r){return r.json()})
    .then(function(d){
      var t=parseFloat(d.temp),h=parseFloat(d.humidity);
      document.getElementById('temp').innerHTML=
        (isNaN(t)?'&#8211;':t.toFixed(1))+'<span class="unit" aria-hidden="true">&#176;C</span>';
      document.getElementById('humid').textContent=(isNaN(h)?'&#8211;':Math.round(h))+'% humidity';
      var on=d.ac==='on';
      var pill=document.getElementById('ac-pill');
      pill.className='ac-pill '+(on?'ac-on':'ac-off');
      document.getElementById('ac-label').textContent='AC '+(on?'ON':'OFF');
      document.getElementById('auto-tog').checked=!!d.auto;
      if(d.on_at) document.getElementById('on-at').value=d.on_at;
      if(d.off_at) document.getElementById('off-at').value=d.off_at;
      if(d.ip) document.getElementById('ip').textContent=d.ip;
      document.getElementById('ts-row').className='ts-row live';
      document.getElementById('ts-text').textContent='Updated '+new Date().toLocaleTimeString();
    })
    .catch(function(){
      document.getElementById('ts-row').className='ts-row';
      document.getElementById('ts-text').textContent='Connection error';
    });
}
poll();
setInterval(poll,10000);
</script>
</body>
</html>
)rawliteral";


// ── JSON helpers ──────────────────────────────────────────────────────────────
String statusJson() {
  char buf[256];
  snprintf(buf, sizeof(buf),
    "{\"last_command\":\"%s\",\"ac\":\"%s\",\"auto\":%s"
    ",\"temp\":%.1f,\"humidity\":%.1f,\"on_at\":%.1f,\"off_at\":%.1f"
    ",\"ip\":\"%s\"}",
    last_command.c_str(),
    ac_state ? "on" : "off",
    auto_mode ? "true" : "false",
    isnan(last_temp)  ? 0.0f : last_temp,
    isnan(last_humid) ? 0.0f : last_humid,
    TEMP_ON_C, TEMP_OFF_C,
    WiFi.localIP().toString().c_str());
  return String(buf);
}

// ── setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  dht.begin();
  irsend.begin();

  prefs.begin("bosch_ir", false);
  TEMP_ON_C  = prefs.getFloat("on_at",  33.0f);
  TEMP_OFF_C = prefs.getFloat("off_at", 25.0f);
  prefs.end();

  WiFi.begin(SSID, PASSWORD);
  while (WiFi.status() != WL_CONNECTED) { delay(500); }
  WiFi.setSleep(false);
  Serial.println("IP: " + WiFi.localIP().toString());
  Serial.printf("Thresholds: ON>=%.1f OFF<=%.1f\n", TEMP_ON_C, TEMP_OFF_C);

  // ── UI ──
  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", INDEX_HTML); });

  // ── HA-compatible API paths ──────────────────────────────────────────────
  server.on("/api/status", HTTP_GET, []() {
    // Also take a fresh DHT reading here so HA sees latest values
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t)) last_temp  = t;
    if (!isnan(h)) last_humid = h;
    server.send(200, "application/json", statusJson());
  });

  server.on("/api/power/on", HTTP_POST, []() {
    ac_state = true; ir_pending = 1; last_command = "on";
    server.send(200, "application/json", "{\"ok\":true,\"last_command\":\"on\"}");
  });
  server.on("/api/power/on", HTTP_GET, []() {   // convenience GET for testing
    ac_state = true; ir_pending = 1; last_command = "on";
    server.send(200, "application/json", "{\"ok\":true,\"last_command\":\"on\"}");
  });

  server.on("/api/power/off", HTTP_POST, []() {
    ac_state = false; ir_pending = 2; last_command = "off";
    server.send(200, "application/json", "{\"ok\":true,\"last_command\":\"off\"}");
  });
  server.on("/api/power/off", HTTP_GET, []() {
    ac_state = false; ir_pending = 2; last_command = "off";
    server.send(200, "application/json", "{\"ok\":true,\"last_command\":\"off\"}");
  });

  server.on("/api/config", HTTP_GET, []() {
    bool changed = false;
    if (server.hasArg("on_at")) {
      float v = server.arg("on_at").toFloat();
      if (v > 0 && v < 50) { TEMP_ON_C = v; changed = true; }
    }
    if (server.hasArg("off_at")) {
      float v = server.arg("off_at").toFloat();
      if (v > 0 && v < 50) { TEMP_OFF_C = v; changed = true; }
    }
    if (changed) {
      prefs.begin("bosch_ir", false);
      prefs.putFloat("on_at",  TEMP_ON_C);
      prefs.putFloat("off_at", TEMP_OFF_C);
      prefs.end();
      Serial.printf("[config] on_at=%.1f off_at=%.1f saved\n", TEMP_ON_C, TEMP_OFF_C);
    }
    server.send(200, "application/json", statusJson());
  });

  // ── auto mode ────────────────────────────────────────────────────────────
  server.on("/auto/on",  HTTP_GET, []() { auto_mode=true;  server.send(200,"application/json","{\"auto\":true}");  });
  server.on("/auto/off", HTTP_GET, []() { auto_mode=false; server.send(200,"application/json","{\"auto\":false}"); });

  // ── legacy shortcuts (kept for backwards compat) ─────────────────────────
  server.on("/on",  HTTP_GET,  []() { ac_state=true;  ir_pending=1; last_command="on";  server.send(200,"application/json","{\"ok\":true}"); });
  server.on("/on",  HTTP_POST, []() { ac_state=true;  ir_pending=1; last_command="on";  server.send(200,"application/json","{\"ok\":true}"); });
  server.on("/off", HTTP_GET,  []() { ac_state=false; ir_pending=2; last_command="off"; server.send(200,"application/json","{\"ok\":true}"); });
  server.on("/off", HTTP_POST, []() { ac_state=false; ir_pending=2; last_command="off"; server.send(200,"application/json","{\"ok\":true}"); });

  server.on("/rawon",       HTTP_GET, []() { ac_state=true;  ir_pending=3; last_command="on";  server.send(200,"application/json","{\"ok\":true,\"method\":\"raw\"}"); });
  server.on("/libraryon",   HTTP_GET, []() { ac_state=true;  ir_pending=4; last_command="on";  server.send(200,"application/json","{\"ok\":true,\"method\":\"library\"}"); });
  server.on("/allmodescan", HTTP_GET, []() {
    server.send(200,"application/json","{\"ok\":true}");
    for (uint8_t t=16; t<=30; t++) { sendAllModes(t); delay(200); }
  });
  server.on("/status", HTTP_GET, []() { server.send(200,"application/json",statusJson()); });

  server.onNotFound([]() {
    String uri = server.uri();
    if (uri.startsWith("/blink/")) {
      int pin = uri.substring(7).toInt();
      server.send(200,"application/json","{\"ok\":true,\"pin\":"+String(pin)+"}");
      pinMode(pin,OUTPUT);
      for(int i=0;i<10;i++){digitalWrite(pin,HIGH);delay(500);digitalWrite(pin,LOW);delay(500);}
      pinMode(pin,INPUT);
    } else if (uri.startsWith("/hold/")) {
      int pin = uri.substring(6).toInt();
      server.send(200,"application/json","{\"holding\":true,\"pin\":"+String(pin)+"}");
      pinMode(pin,OUTPUT); digitalWrite(pin,HIGH); delay(5000); digitalWrite(pin,LOW); pinMode(pin,INPUT);
    } else {
      server.send(404,"application/json","{\"error\":\"not found\",\"path\":\""+uri+"\"}");
    }
  });

  server.begin();
  Serial.println("Ready");
}

// ── loop ──────────────────────────────────────────────────────────────────────
void loop() {
  server.handleClient();

  unsigned long now = millis();
  if (last_check == 0 || now - last_check >= TEMP_CHECK_MS) {
    last_check = now;
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t)) last_temp  = t;
    if (!isnan(h)) last_humid = h;
    if (!isnan(t)) {
      Serial.printf("[temp] %.1f C  %.0f%%  ac=%s  auto=%s\n",
                    t, isnan(h)?0.0f:h, ac_state?"on":"off", auto_mode?"on":"off");
      if (auto_mode) {
        if (t >= TEMP_ON_C && !ac_state) {
          ac_state = true; ir_pending = 1; last_command = "on";
          Serial.printf("[auto] ON at %.1fC\n", t);
        } else if (t <= TEMP_OFF_C && ac_state) {
          ac_state = false; ir_pending = 2; last_command = "off";
          Serial.printf("[auto] OFF at %.1fC\n", t);
        }
      }
    } else {
      Serial.println("[temp] DHT read failed");
    }
  }

  if (ir_pending) {
    int cmd = ir_pending; ir_pending = 0;
    if      (cmd == 1) sendNativeOn();
    else if (cmd == 2) sendNativeOff();
    else if (cmd == 3) sendRawOn();
    else if (cmd == 4) { IRBosch144AC ac(5,false); ac.setPower(true); ac.setMode(kBosch144Cool); ac.setTemp(25); ac.setFan(kBosch144FanAuto); irsend.sendBosch144(ac.getRaw(),kBosch144StateLength,1); }
  }
}
