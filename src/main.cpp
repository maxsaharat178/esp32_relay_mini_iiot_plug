/*****************************************************
 * IIoT Plug - ESP32 (ESPAsyncWebServer + LittleFS)
 * - Async Web + LittleFS + Captive Portal AP
 * - Web UI (active tab, fix IP toggle highlight)
 * - MQTT base topic:
 *   • Snapshot (info+status+sensors) -> <base>/<deviceId> (retain)
 *   • Status  -> <base>/<deviceId>/status
 *   • Sensors -> <base>/<deviceId>/sensors
 *   • CMD     <- <base>/<deviceId>/CMD
 * - RN8209C + DHT22 (GPIO19)
 * - Web OTA upload
 *****************************************************/
#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <DNSServer.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <FS.h>
#include <LittleFS.h>
#include <DHT.h>
#include <pgmspace.h>
#include <Update.h>
#include "rn829c_u.h"

/************** Pins **************/
#define RELAY1_PIN 26
#define RELAY2_PIN 27
#define LED_PIN    13
#define DHTTYPE    DHT22
#define DHT_PIN    19
DHT dht(DHT_PIN, DHTTYPE);

// RN8209C on Serial1
#define RN8209C_RX 4
#define RN8209C_TX 32
HardwareSerial& rnSerial = Serial1;
struct rn8209 rnVal;

/************** Globals **************/
AsyncWebServer server(80);
DNSServer dnsServer;
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

bool apMode = false;
unsigned long lastSensors = 0, lastStatus = 0;
int relay1_state = LOW, relay2_state = LOW;

/************** Config **************/
struct WifiConfig {
  String ssid, pass;
  bool   useStatic = false;
  String ip, gateway, subnet, dns;
};
struct MqttConfig {
  String topic;            // base topic
  String server;
  uint16_t port = 1883;
  String user, pass;
};
struct AppConfig { WifiConfig wifi; MqttConfig mqtt; } cfg;

String deviceId;

/************** Sensor cache **************/
struct SensorCache {
  float t=NAN, h=NAN;
  float voltage=NAN, current1=NAN, current2=NAN, power1=NAN, power2=NAN;
  uint32_t ts=0;
} gSens;

/************** Utils **************/
String macToId() {
  uint8_t mac[6]; WiFi.macAddress(mac);
  char buf[13];
  snprintf(buf, sizeof(buf), "%02X%02X%02X%02X%02X%02X",
          mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);
  return String(buf);
}
bool loadConfig() {
  if (!LittleFS.exists("/config.json")) return false;
  File f = LittleFS.open("/config.json", "r");
  if (!f) return false;
  StaticJsonDocument<896> doc;
  if (deserializeJson(doc, f)) { f.close(); return false; }
  f.close();

  cfg.wifi.ssid      = doc["wifi"]["ssid"]      | "";
  cfg.wifi.pass      = doc["wifi"]["pass"]      | "";
  cfg.wifi.useStatic = doc["wifi"]["useStatic"] | false;
  cfg.wifi.ip        = doc["wifi"]["ip"]        | "";
  cfg.wifi.gateway   = doc["wifi"]["gateway"]   | "";
  cfg.wifi.subnet    = doc["wifi"]["subnet"]    | "";
  cfg.wifi.dns       = doc["wifi"]["dns"]       | "";

  cfg.mqtt.topic     = doc["mqtt"]["topic"]     | "";
  cfg.mqtt.server    = doc["mqtt"]["server"]    | "";
  cfg.mqtt.port      = doc["mqtt"]["port"]      | 1883;
  cfg.mqtt.user      = doc["mqtt"]["user"]      | "";
  cfg.mqtt.pass      = doc["mqtt"]["pass"]      | "";
  return true;
}
bool saveConfig() {
  StaticJsonDocument<896> doc;
  // wifi
  doc["wifi"]["ssid"]      = cfg.wifi.ssid;
  doc["wifi"]["pass"]      = cfg.wifi.pass;
  doc["wifi"]["useStatic"] = cfg.wifi.useStatic;
  doc["wifi"]["ip"]        = cfg.wifi.ip;
  doc["wifi"]["gateway"]   = cfg.wifi.gateway;
  doc["wifi"]["subnet"]    = cfg.wifi.subnet;
  doc["wifi"]["dns"]       = cfg.wifi.dns;
  // mqtt
  doc["mqtt"]["topic"]     = cfg.mqtt.topic;
  doc["mqtt"]["server"]    = cfg.mqtt.server;
  doc["mqtt"]["port"]      = cfg.mqtt.port;
  doc["mqtt"]["user"]      = cfg.mqtt.user;
  doc["mqtt"]["pass"]      = cfg.mqtt.pass;

  File f = LittleFS.open("/config.json", "w");
  if (!f) return false;
  serializeJson(doc, f);
  f.close();
  return true;
}
void setRelaysFromState(){ digitalWrite(RELAY1_PIN, relay1_state); digitalWrite(RELAY2_PIN, relay2_state); }

/************** AP **************/
void startAP() {
  apMode = true;
  String ssid = "iiotplug-" + deviceId.substring(6);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid.c_str(), nullptr);
  delay(100);
  dnsServer.start(53, "*", WiFi.softAPIP());
  Serial.printf("[AP] SSID:%s IP:%s\n", ssid.c_str(), WiFi.softAPIP().toString().c_str());
}

/************** WiFi STA **************/
bool startWiFiSTA() {
  WiFi.mode(WIFI_STA);
  if (cfg.wifi.useStatic) {
    IPAddress ip, gw, sn, dns1;
    ip.fromString(cfg.wifi.ip); gw.fromString(cfg.wifi.gateway);
    sn.fromString(cfg.wifi.subnet);
    dns1.fromString(cfg.wifi.dns.length()?cfg.wifi.dns:cfg.wifi.gateway);
    WiFi.config(ip, gw, sn, dns1);
  }
  WiFi.begin(cfg.wifi.ssid.c_str(), cfg.wifi.pass.c_str());
  Serial.printf("[WiFi] Connecting to %s", cfg.wifi.ssid.c_str());
  unsigned long t0 = millis();
  while (WiFi.status()!=WL_CONNECTED && millis()-t0<15000){ delay(300); Serial.print("."); }
  Serial.println();
  if (WiFi.status()==WL_CONNECTED){ Serial.println("[WiFi] Connected"); return true; }
  Serial.println("[WiFi] Failed"); return false;
}

/************** Sensors **************/
void sampleSensors() {
  gSens.t = dht.readTemperature();
  gSens.h = dht.readHumidity();

  gSens.voltage = gSens.current1 = gSens.current2 = gSens.power1 = gSens.power2 = NAN;
  if (rn8209c_read_voltage(&rnSerial, &rnVal.voltage) == 0) {
    uint8_t ret = rn8209c_read_emu_status(&rnSerial);
    if (ret) {
      uint32_t i1=0,i2=0,p1=0,p2=0;
      rn8209c_read_current(&rnSerial, phase_A, &i1);
      rn8209c_read_current(&rnSerial, phase_B, &i2);
      rn8209c_read_power(&rnSerial, phase_A, &p1);
      rn8209c_read_power(&rnSerial, phase_B, &p2);
      int32_t offset = (3100 + 2750) / -2;
      rnVal.current  = (ret==1 ? (int32_t)i1 : (int32_t)i1*-1) + offset;
      rnVal.current2 = (ret==1 ? (int32_t)i2 : (int32_t)i2*-1) + offset;
      rnVal.current  /= 2130; rnVal.current2 /= 2130;
      gSens.voltage  = (float)rnVal.voltage / 10.0f;
      gSens.current1 = (float)rnVal.current / 100.0f;
      gSens.current2 = (float)rnVal.current2 / 100.0f;
      gSens.power1   = p1 / 100.0f;
      gSens.power2   = p2 / 100.0f;
    }
  }
  gSens.ts = millis();
}

/************** MQTT **************/
String topicRoot() {
  if (cfg.mqtt.topic.length())
    return cfg.mqtt.topic + "/" + deviceId;
  return deviceId;
}
void mqttPublishSnapshot() {
  sampleSensors();
  StaticJsonDocument<640> doc;
  // info
  doc["id"]       = deviceId;
  doc["ip"]       = WiFi.localIP().toString();
  doc["ssid"]     = WiFi.SSID();
  doc["MQTTHost"] = cfg.mqtt.server;
  // status
  doc["CH1"] = relay1_state ? 1 : 0;
  doc["CH2"] = relay2_state ? 1 : 0;
  // sensors (ตรงกับ MQTT)
  doc["timestamp"] = (uint32_t)(millis()/1000);
  doc["V"]    = isnan(gSens.voltage)?0:gSens.voltage;
  doc["ICH1"] = isnan(gSens.current1)?0:gSens.current1;
  doc["ICH2"] = isnan(gSens.current2)?0:gSens.current2;
  doc["PCH1"] = isnan(gSens.power1)?0:gSens.power1;
  doc["PCH2"] = isnan(gSens.power2)?0:gSens.power2;
  JsonObject d = doc.createNestedObject("DHT");
  d["temp"]  = isnan(gSens.t)?0:gSens.t;
  d["humid"] = isnan(gSens.h)?0:gSens.h;

  char buf[768];
  serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(topicRoot().c_str(), buf, true); // retain snapshot
}
void mqttPublishStatus() {
  StaticJsonDocument<96> doc;
  doc["CH1"] = relay1_state ? 1 : 0;
  doc["CH2"] = relay2_state ? 1 : 0;
  char buf[128]; serializeJson(doc, buf, sizeof(buf));
  mqtt.publish((topicRoot()+"/status").c_str(), buf, true);
}
void mqttPublishSensors() {
  sampleSensors();
  StaticJsonDocument<448> doc;
  doc["timestamp"] = (uint32_t)(millis()/1000);
  doc["V"]    = isnan(gSens.voltage)?0:gSens.voltage;
  doc["ICH1"] = isnan(gSens.current1)?0:gSens.current1;
  doc["ICH2"] = isnan(gSens.current2)?0:gSens.current2;
  doc["PCH1"] = isnan(gSens.power1)?0:gSens.power1;
  doc["PCH2"] = isnan(gSens.power2)?0:gSens.power2;
  JsonObject d = doc.createNestedObject("DHT");
  d["temp"]  = isnan(gSens.t)?0:gSens.t;
  d["humid"] = isnan(gSens.h)?0:gSens.h;
  char buf[500]; serializeJson(doc, buf, sizeof(buf));
  mqtt.publish((topicRoot()+"/sensors").c_str(), buf, false);
  mqttPublishSnapshot(); // อัปเดต snapshot ที่ base topic
}
void mqttCallback(char* topic, byte* payload, unsigned int len) {
  String t = String(topic);
  if (t != topicRoot()+"/CMD") return;
  StaticJsonDocument<128> doc;
  if (deserializeJson(doc, payload, len)) return;
  bool chg=false;
  if (doc.containsKey("CH1")) { relay1_state = (doc["CH1"] ? HIGH : LOW); digitalWrite(RELAY1_PIN, relay1_state); chg=true; }
  if (doc.containsKey("CH2")) { relay2_state = (doc["CH2"] ? HIGH : LOW); digitalWrite(RELAY2_PIN, relay2_state); chg=true; }
  if (doc.containsKey("restart")) ESP.restart();
  if (chg) { mqttPublishStatus(); mqttPublishSnapshot(); }
}
void mqttEnsureConnected() {
  if (mqtt.connected()) return;
  String willTopic = topicRoot()+"/status";
  StaticJsonDocument<32> will; will["online"]=0;
  char willMsg[64]; serializeJson(will, willMsg, sizeof(willMsg));

  mqtt.setServer(cfg.mqtt.server.c_str(), cfg.mqtt.port);
  mqtt.setCallback(mqttCallback);
  while (!mqtt.connected() && WiFi.status()==WL_CONNECTED && !apMode) {
    String clientId="IIOTPLUG_"+deviceId;
    if (mqtt.connect(clientId.c_str(), cfg.mqtt.user.c_str(), cfg.mqtt.pass.c_str(),
                     willTopic.c_str(), 0, true, willMsg)) {
      StaticJsonDocument<32> online; online["online"]=1;
      char onMsg[64]; serializeJson(online, onMsg, sizeof(onMsg));
      mqtt.publish(willTopic.c_str(), onMsg, true);
      mqtt.subscribe((topicRoot()+"/CMD").c_str());
      mqttPublishStatus();
      mqttPublishSnapshot();
      break;
    } else { delay(1500); }
  }
}

/************** Web UI **************/
const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html><html><head><meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>iiot plug</title>
<style>
  :root { --blue:#2563eb; }
  body{font-family:Arial,Helvetica,sans-serif;background:#fafafa;margin:0}
  .wrap{max-width:1100px;margin:20px auto;padding:10px}
  h1{margin:0 0 10px}
  .grid{display:grid;grid-template-columns:220px 1fr;gap:24px}
  .card{background:#fff;border:1px solid #ddd;border-radius:14px;box-shadow:0 2px 6px rgba(0,0,0,.04);padding:14px}
  .menu button{width:100%;margin:8px 0;padding:10px;border-radius:10px;border:1px solid #ccc;background:#f5f5f5;cursor:pointer}
  .menu .tabbtn.active{background:var(--blue);color:#fff;border-color:var(--blue)}
  label{display:block;font-size:12px;color:#444;margin:8px 0 4px}
  input[type=text],input[type=password],input[type=number],input[type=file]{width:100%;padding:8px;border:1px solid #ccc;border-radius:8px}
  .row{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
  .btn{padding:8px 12px;border:1px solid #888;border-radius:8px;background:#eee;cursor:pointer}
  .btn.primary{background:var(--blue);color:#fff;border-color:var(--blue)}
  .btn.warn{background:#ef4444;color:#fff;border-color:#ef4444}
  .kv{margin:4px 0}
  .small{font-size:12px;color:#666}
  .toggle .btn.active{background:var(--blue);color:#fff;border-color:var(--blue)}
  .cols{display:grid;grid-template-columns:1fr 1fr;gap:16px}
</style>
</head>
<body>
<div class="wrap">
  <h1>iiot plug</h1>
  <div class="grid">
    <div class="card menu">
      <div class="kv"><b>Device Id</b><div id="devId" class="small">-</div></div>
      <button id="m_wifi" class="tabbtn"  onclick="show('wifi')">Configure wifi</button>
      <button id="m_mqtt" class="tabbtn"  onclick="show('mqtt')">Configure mqtt</button>
      <button id="m_ctrl" class="tabbtn"  onclick="show('ctrl')">control&status</button>
      <button id="m_ota"  class="tabbtn"  onclick="show('ota')">OTA update</button>
      <button onclick="fetch('/api/reboot',{method:'POST'})" class="warn btn" style="width:100%;margin-top:8px">Reboot</button>
    </div>

    <!-- ===== Control & Status ===== -->
    <div id="ctrl" class="card">
      <h3>Control</h3>
      <div class="cols">
        <div class="card">
          <div><b>relay 1</b></div>
          <div class="row" style="margin-top:6px">
            <button class="btn" onclick="setRelay(1,1)">on</button>
            <button class="btn" onclick="setRelay(1,0)">off</button>
          </div>
        </div>
        <div class="card">
          <div><b>relay 2</b></div>
          <div class="row" style="margin-top:6px">
            <button class="btn" onclick="setRelay(2,1)">on</button>
            <button class="btn" onclick="setRelay(2,0)">off</button>
          </div>
        </div>
      </div>

      <h3 style="margin-top:16px">Status</h3>
      <div class="card">
        <!-- ใช้ div + pre-line และเรนเดอร์ด้วย textContent -->
        <div id="statusBox" class="small" style="white-space: pre-line;">loading...</div>
      </div>
    </div>

    <!-- ===== WIFI ===== -->
    <div class="card" id="wifi" style="display:none">
      <h3>Configure wifi</h3>
      <label>SSID</label><input id="ssid" type="text"/>
      <label>Password</label><input id="wpass" type="password"/>
      <div><input type="checkbox" id="showpw" onchange="togglePw()"> Show Password</div>
      <h4>fixip</h4>
      <div class="row toggle">
        <button id="fix_on"  class="btn" onclick="setFix(true)">on</button>
        <button id="fix_off" class="btn" onclick="setFix(false)">off</button>
      </div>
      <div class="row">
        <div style="flex:1"><label>IP Address</label><input id="ip" type="text" placeholder="192.168.1.50"/></div>
        <div style="flex:1"><label>Subnet Mask</label><input id="subnet" type="text" placeholder="255.255.255.0"/></div>
      </div>
      <div class="row">
        <div style="flex:1"><label>Gateway</label><input id="gateway" type="text" placeholder="192.168.1.1"/></div>
        <div style="flex:1"><label>DNS</label><input id="dns" type="text" placeholder="8.8.8.8"/></div>
      </div>
      <div class="row" style="margin-top:10px">
        <button class="btn primary" onclick="saveWifi()">Save</button>
        <button class="btn" onclick="loadAll()">Refresh</button>
        <button class="btn" onclick="forceAP()">Start AP</button>
      </div>
    </div>

    <!-- ===== MQTT ===== -->
    <div class="card" id="mqtt" style="display:none">
      <h3>Configure mqtt</h3>
      <label>MQTT Topic (base)</label><input id="mtopic" type="text" placeholder="my/topic (optional)"/>
      <label>MQTT Server</label><input id="mserver" type="text"/>
      <label>MQTT Port</label><input id="mport" type="number" value="1883"/>
      <label>MQTT User</label><input id="muser" type="text"/>
      <label>MQTT Password</label><input id="mpass" type="password"/>
      <div class="row" style="margin-top:10px">
        <button class="btn primary" onclick="saveMqtt()">Save</button>
        <button class="btn" onclick="loadAll()">Refresh</button>
      </div>
    </div>

    <!-- ===== OTA ===== -->
    <div class="card" id="ota" style="display:none">
      <h3>OTA Update</h3>
      <form id="otaForm">
        <label>Firmware (.bin)</label>
        <input type="file" id="fw" name="firmware" accept=".bin" required/>
        <div class="row" style="margin-top:10px">
          <button class="btn primary" type="submit">Upload & Flash</button>
        </div>
      </form>
      <div id="otaMsg" class="small"></div>
    </div>
  </div>
</div>
<script>
let FIX=true;
function setActiveMenu(id){['m_wifi','m_mqtt','m_ctrl','m_ota'].forEach(i=>{const el=document.getElementById(i); if(el){ el.classList.toggle('active', i===id); }})}
function show(id){['wifi','mqtt','ctrl','ota'].forEach(v=>document.getElementById(v).style.display=(v===id)?'block':'none'); setActiveMenu('m_'+id);}
function togglePw(){ document.getElementById('wpass').type = document.getElementById('showpw').checked?'text':'password'; }
function renderFix(){ document.getElementById('fix_on').classList.toggle('active',!!FIX); document.getElementById('fix_off').classList.toggle('active',!FIX); }
function setFix(v){ FIX=v; renderFix(); }
function setIfIdle(id,val){ const el=document.getElementById(id); if(document.activeElement!==el) el.value=val; }

// ✅ เรนเดอร์ข้อความขึ้นบรรทัดใหม่ด้วย textContent (ไม่ต้องแทน <br>)
function renderStatusText(txt){
  document.getElementById('statusBox').textContent = String(txt);
}

// helpers สำหรับฟอร์แมตตัวเลข
function fmt(v, dp){ v = Number(v); if(!isFinite(v)) v = 0; return v.toFixed(dp); }
function fmt0(v){ v = Number(v); if(!isFinite(v)) v = 0; return Math.round(v); }

// แสดงผลสถานะ: sensors แยกบรรทัด (ใช้ '\n' จริง)
function statusText(j){
  const s  = j.status || {};
  const sn = s.sensors || {};
  const d  = (sn.DHT || {});

  const mqttServer = (j.mqtt && j.mqtt.server) || '-';
  const mqttPort   = (j.mqtt && j.mqtt.port)   || '-';

  const header = [
    'Device Id: ' + (j.deviceId || '-'),
    'SSID: ' + (s.ssid || '-'),
    'IP: ' + (s.ip || '-'),
    'MQTTServer: ' + mqttServer,
    'MQTTPort: ' + mqttPort,
    'MQTT Topic (base): ' + (s.mqttPath || '-'),
    'CH1: ' + (s.relay1 ? 'on' : 'off'),
    'CH2: ' + (s.relay2 ? 'on' : 'off')
  ].join('\n');

  const sensorsLines = [
    'sensors =',
    '  V: ' + fmt(sn.V,2) + 'V',
    '  ICH1: ' + fmt(sn.ICH1,3) + 'A',
    '  ICH2: ' + fmt(sn.ICH2,2) + 'A',
    '  PCH1: ' + fmt0(sn.PCH1) + 'W',
    '  PCH2: ' + fmt0(sn.PCH2) + 'W',
    '  temp: ' + fmt(d.temp,1) + '°C',
    '  humid: ' + fmt0(d.humid) + '%'
  ].join('\n');

  return header + '\n' + sensorsLines;
}

async function loadAll(){
  const r = await fetch('/api/get'); const j = await r.json();
  document.getElementById('devId').innerText = j.deviceId;

  // wifi
  setIfIdle('ssid', j.wifi.ssid||''); setIfIdle('wpass', j.wifi.pass||'');
  setIfIdle('ip', j.wifi.ip||''); setIfIdle('subnet', j.wifi.subnet||'');
  setIfIdle('gateway', j.wifi.gateway||''); setIfIdle('dns', j.wifi.dns||'');
  FIX = !!j.wifi.useStatic; renderFix();

  // mqtt
  setIfIdle('mtopic', j.mqtt.topic||''); setIfIdle('mserver', j.mqtt.server||'');
  setIfIdle('mport', j.mqtt.port||1883); setIfIdle('muser', j.mqtt.user||''); setIfIdle('mpass', j.mqtt.pass||'');

  renderStatusText(statusText(j));
}

async function updateStatus(){
  try{
    const r = await fetch('/api/status'); const j = await r.json();
    renderStatusText(statusText(j));
  }catch(e){}
}

async function saveWifi(){
  const body={ssid:ssid.value, pass:wpass.value, useStatic:FIX, ip:ip.value, subnet:subnet.value, gateway:gateway.value, dns:dns.value};
  await fetch('/api/saveWifi',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  alert('Saved WiFi. Reboot to apply or start AP if needed.');
  loadAll();
}
async function saveMqtt(){
  const body={topic:mtopic.value, server:mserver.value, port:parseInt(mport.value||'1883'), user:muser.value, pass:mpass.value};
  await fetch('/api/saveMqtt',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  alert('Saved MQTT.');
  loadAll();
}
async function setRelay(ch,st){ await fetch(`/api/relay?ch=${ch}&state=${st}`); updateStatus(); }
async function forceAP(){ await fetch('/api/forceap'); alert('AP started (if possible). Connect to iiotplug-xxxx'); }
document.getElementById('otaForm').addEventListener('submit', async (e)=>{
  e.preventDefault(); const f=document.getElementById('fw').files[0]; if(!f){alert('Choose .bin file');return;}
  const fd=new FormData(); fd.append('firmware', f, f.name);
  const msg=document.getElementById('otaMsg'); msg.innerText='Uploading...';
  try{ const res=await fetch('/ota',{method:'POST',body:fd}); const txt=await res.text(); msg.innerText=(txt.indexOf('OK')>=0)?'Flashed OK. Rebooting...':'Flash FAIL: '+txt; }catch(err){ msg.innerText='Upload error'; }
});
show('ctrl'); setActiveMenu('m_ctrl');   // เปิดหน้า control&status เป็นค่าเริ่มต้น
loadAll(); setInterval(updateStatus, 3000);
</script>
</body></html>
)HTML";

/************** HTTP Handlers **************/
void setupHTTP() {
  server.onNotFound([](AsyncWebServerRequest *req){
    if (apMode) req->redirect(String("http://")+WiFi.softAPIP().toString()+"/");
    else req->send(404,"text/plain","Not found");
  });
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *req){
    size_t len = strlen_P(INDEX_HTML);
    auto *res = req->beginResponse(200,"text/html",
                                   reinterpret_cast<const uint8_t*>(INDEX_HTML),
                                   len);
    req->send(res);
  });

  // รวม config + status (ครั้งแรก)
  server.on("/api/get", HTTP_GET, [](AsyncWebServerRequest *req){
    StaticJsonDocument<896> doc;
    doc["deviceId"]=deviceId;

    auto w=doc.createNestedObject("wifi");
    w["ssid"]=cfg.wifi.ssid; w["pass"]=cfg.wifi.pass; w["useStatic"]=cfg.wifi.useStatic;
    w["ip"]=cfg.wifi.ip; w["gateway"]=cfg.wifi.gateway; w["subnet"]=cfg.wifi.subnet; w["dns"]=cfg.wifi.dns;

    auto m=doc.createNestedObject("mqtt");
    m["topic"]=cfg.mqtt.topic; m["server"]=cfg.mqtt.server; m["port"]=cfg.mqtt.port; m["user"]=cfg.mqtt.user; m["pass"]=cfg.mqtt.pass;

    auto s=doc.createNestedObject("status");
    s["ssid"]=WiFi.SSID();
    s["ip"]=WiFi.isConnected()?WiFi.localIP().toString():(apMode?WiFi.softAPIP().toString():"");
    s["relay1"]=relay1_state?1:0; s["relay2"]=relay2_state?1:0;
    s["mqttPath"]= (cfg.mqtt.topic.length()? (cfg.mqtt.topic + "/" + deviceId) : deviceId);

    String out; serializeJson(doc,out); req->send(200,"application/json",out);
  });

  // Runtime status (รูปแบบเดียวกับ MQTT + mqttPath)
  server.on("/api/status", HTTP_GET, [](AsyncWebServerRequest *req){
    StaticJsonDocument<640> doc;
    doc["deviceId"]=deviceId;

    auto s=doc.createNestedObject("status");
    s["ssid"]=WiFi.SSID();
    s["ip"]=WiFi.isConnected()?WiFi.localIP().toString():(apMode?WiFi.softAPIP().toString():"");
    s["relay1"]=relay1_state?1:0; s["relay2"]=relay2_state?1:0;
    s["mqttPath"]= (cfg.mqtt.topic.length()? (cfg.mqtt.topic + "/" + deviceId) : deviceId);

    auto m=doc.createNestedObject("mqtt");
    m["server"]=cfg.mqtt.server; m["port"]=cfg.mqtt.port;

    auto sn=s.createNestedObject("sensors");
    sn["timestamp"] = (uint32_t)(millis()/1000);
    sn["V"]    = isnan(gSens.voltage)?0:gSens.voltage;
    sn["ICH1"] = isnan(gSens.current1)?0:gSens.current1;
    sn["ICH2"] = isnan(gSens.current2)?0:gSens.current2;
    sn["PCH1"] = isnan(gSens.power1)?0:gSens.power1;
    sn["PCH2"] = isnan(gSens.power2)?0:gSens.power2;
    auto d = sn.createNestedObject("DHT");
    d["temp"]  = isnan(gSens.t)?0:gSens.t;
    d["humid"] = isnan(gSens.h)?0:gSens.h;

    String out; serializeJson(doc,out); req->send(200,"application/json",out);
  });

  // Save WiFi
  server.on("/api/saveWifi", HTTP_POST, [](AsyncWebServerRequest *req){}, NULL,
    [](AsyncWebServerRequest *req, uint8_t *data, size_t len, size_t, size_t){
      StaticJsonDocument<512> doc; if (deserializeJson(doc,data,len)){ req->send(400,"text/plain","bad json"); return; }
      cfg.wifi.ssid=doc["ssid"]|""; cfg.wifi.pass=doc["pass"]|""; cfg.wifi.useStatic=doc["useStatic"]|false;
      cfg.wifi.ip=doc["ip"]|""; cfg.wifi.gateway=doc["gateway"]|""; cfg.wifi.subnet=doc["subnet"]|""; cfg.wifi.dns=doc["dns"]|"";
      saveConfig(); req->send(200,"text/plain","ok");
    });

  // Save MQTT
  server.on("/api/saveMqtt", HTTP_POST, [](AsyncWebServerRequest *req){}, NULL,
    [](AsyncWebServerRequest *req, uint8_t *data, size_t len, size_t, size_t){
      StaticJsonDocument<512> doc; if (deserializeJson(doc,data,len)){ req->send(400,"text/plain","bad json"); return; }
      cfg.mqtt.topic = doc["topic"] | "";
      cfg.mqtt.server= doc["server"]| "";
      cfg.mqtt.port  = doc["port"]  | 1883;
      cfg.mqtt.user  = doc["user"]  | "";
      cfg.mqtt.pass  = doc["pass"]  | "";
      saveConfig(); req->send(200,"text/plain","ok");
    });

  // Control relay
  server.on("/api/relay", HTTP_GET, [](AsyncWebServerRequest *req){
    if (!req->hasParam("ch") || !req->hasParam("state")) { req->send(400,"text/plain","bad params"); return; }
    int ch=req->getParam("ch")->value().toInt();
    int st=req->getParam("state")->value().toInt()?HIGH:LOW;
    if(ch==1){ relay1_state=st; digitalWrite(RELAY1_PIN,st); }
    else if(ch==2){ relay2_state=st; digitalWrite(RELAY2_PIN,st); }
    mqttPublishStatus(); mqttPublishSnapshot();
    req->send(200,"text/plain","ok");
  });

  // Force AP
  server.on("/api/forceap", HTTP_GET, [](AsyncWebServerRequest *req){ startAP(); req->send(200,"text/plain","ap started"); });

  // Reboot
  server.on("/api/reboot", HTTP_POST, [](AsyncWebServerRequest *req){ req->send(200,"text/plain","rebooting"); delay(300); ESP.restart(); });

  // OTA
  server.on("/ota", HTTP_POST,
    [](AsyncWebServerRequest *req){ bool ok=!Update.hasError(); req->send(200,"text/plain", ok?"OK":"FAIL"); if(ok){ delay(500); ESP.restart(); } },
    [](AsyncWebServerRequest *req, String filename, size_t index, uint8_t *data, size_t len, bool final){
      if(!index){ if(!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial); }
      if(Update.write(data,len)!=len) Update.printError(Serial);
      if(final){ if(!Update.end(true)) Update.printError(Serial); }
    });

  server.begin();
}

/************** Setup & Loop **************/
void setup() {
  pinMode(LED_PIN,OUTPUT); pinMode(RELAY1_PIN,OUTPUT); pinMode(RELAY2_PIN,OUTPUT);
  setRelaysFromState();
  Serial.begin(115200);
  rnSerial.begin(4800, SERIAL_8E1, RN8209C_RX, RN8209C_TX);
  s_rn8209c_pin_restart(&rnSerial);
  LittleFS.begin(true);
  deviceId = macToId();
  dht.begin();

  bool ok=loadConfig();
  if(!ok || cfg.wifi.ssid.isEmpty()) startAP();
  else if(!startWiFiSTA()) startAP();

  setupHTTP();
}
void loop() {
  if(apMode) dnsServer.processNextRequest();
  if(!apMode && WiFi.isConnected() && cfg.mqtt.server.length()){ mqttEnsureConnected(); mqtt.loop(); }
  unsigned long now=millis();
  static unsigned long lastSample=0;
  if(now-lastSample>=3000){ sampleSensors(); lastSample=now; }
  if(!apMode && mqtt.connected() && now-lastSensors>=10000){ mqttPublishSensors(); lastSensors=now; }
  if(!apMode && mqtt.connected() && now-lastStatus>=10000){ mqttPublishStatus(); lastStatus=now; }
}
