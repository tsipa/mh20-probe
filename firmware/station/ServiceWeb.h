#pragma once
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <Preferences.h>
#include <esp_system.h>
#include "ServicePolicy.h"
#include "WifiConfig.h"
#include "ProbeBundleStore.h"

// Service Wi-Fi and web page of the station: status, probe bundle upload and update arming,
// the probe's remote parameters and directives (hooks below), network settings, station
// firmware upload, restart, UART commands.
// When Wi-Fi is on is decided by StationService::Policy (ServicePolicy.h, host-tested):
// from power-up until the probe is first seen, and in service mode (the probe's contact held
// closed for 60 s) until 10 minutes pass without an authenticated web request. Wi-Fi never
// pauses the probe link or the outputs.
//
// Runs in loop() (core 1, priority 1, below the radio task, which preempts it at once);
// the Wi-Fi driver and lwIP tasks run on core 0. Nothing here holds the sketch's link lock
// except through the hooks, which take it only to copy or set a few fields. Flash writes
// (settings, probe bundle, station firmware) stall every task that runs from flash, also
// the radio task: the sketch holds the outputs LOW for those (see station.ino).
namespace ServiceWeb {
struct Hooks {
  String (*statusJson)() = nullptr;                    // body of GET /status
  bool (*serialLine)(const char *line) = nullptr;      // true = handled (probe commands)
  bool (*bundleBegin)() = nullptr;                     // new probe bundle upload
  bool (*bundleWrite)(const uint8_t *data, size_t n) = nullptr;
  bool (*bundleEnd)(bool arm, String &message) = nullptr;  // validate, store, optionally arm
  void (*bundleAbort)() = nullptr;
  bool (*arm)(bool on, String &message) = nullptr;     // arm / cancel the probe update
  // Probe parameter and directive commands (`probe config ...`, `probe reset|awake|sim`): reply text.
  bool (*probeCommand)(const char *line, String &reply) = nullptr;
};
StationService::Policy policy;
WebServer server(80);
Hooks hooks;
bool online = false;  // service network (Wi-Fi + web server) running
bool uploaded = false, started = false, failed = false;  // station firmware upload
BundleUpload bundleUpload;  // /probe-bundle request state (ProbeBundleStore.h, host-tested)
uint32_t rebootAt = 0;
String token, servicePassword, webPassword;
WifiConfig::Config activeConfig, pendingConfig;
WifiConfig::LineReader serialLine;
bool apActive = false, stationReported = false;
uint32_t stationAt = 0;

void (*safeOutputs)() = nullptr;

const char PAGE[] PROGMEM = R"HTML(<!doctype html>
<html lang="en"><head><title>m&amp;h probe station</title>
<style>body{font:17px system-ui;max-width:700px;margin:40px auto;padding:0 20px;background:#18202e;color:#eef2f8}section{background:#253044;padding:22px;border-radius:12px;margin:20px 0}button,input{font:inherit;margin:10px 0}button{padding:10px 18px}pre{white-space:pre-wrap}a{color:#9ed5ff}</style></head><body>
<h1>m&amp;h probe station</h1>
<p>Service Wi-Fi is on after power-up until the probe is first seen, and in service mode: hold the probe contact closed for 60 seconds, until the probe LED blinks fast and the station shows SERVICE. It then stays on until 10 minutes pass without a request from this page. The probe and the machine outputs keep working meanwhile; READY is low from the start of a station firmware upload and after settings are saved or a restart is requested (until the restart), while a probe bundle is written, and during a probe update.</p>
<section><h2>Probe</h2><pre id="status">Loading...</pre></section>
<section><h2>Probe update</h2><p>Select probe_bundle.bin from the probe firmware build. Arming starts the update over the radio at the probe's next reply window while the probe is awake, linked and its contact open (a sleeping probe is woken within a minute). READY is low while the bundle is written and from the first transfer until the probe is back with the result: do not probe meanwhile, and keep the probe contact open.</p>
<form id="bundle"><input id="bundlefile" type="file" accept=".bin" required><br>
<label><input id="arm" type="checkbox" checked> Arm the update after upload</label><br><button>Upload probe bundle</button></form>
<button id="armon">Arm update</button> <button id="armoff">Cancel update</button>
<p id="bundle-result">The stored bundle stays on the station until it is replaced.</p></section>
<section><h2>Probe parameters</h2><p>Settings of the probe's behaviour, kept on the station and sent to the probe over the radio. The probe keeps them in RAM only: a reset, a battery change or every sleep brings back its built-in values, and the station sends them again when it next hears it. READY is low while the probe does not run them (normally a fraction of a second): change parameters while the machine is not probing. Values out of range are refused here and by the probe.</p>
<pre id="pstate">Loading...</pre><table id="ptable"></table>
<button id="pdefaults">All defaults</button> <button id="pretry">Retry</button> <button id="preset">Reset probe</button><br>
<label>Stay awake <input id="awake" type="number" min="1" max="1800" value="600" style="width:6em"> s</label> <button id="pawake">Stay awake</button> <button id="pawakeoff">End</button>
<p id="presult">Stay awake keeps the probe out of sleep and standby (a debugger can connect without the reset line); it ends on its own.</p></section><section><h2>Wi-Fi settings</h2><pre id="network">Loading...</pre>
<form id="wifi"><label>Mode <select id="mode"><option value="ap">Access point</option><option value="sta">Connect to router</option><option value="apsta">Router + access point</option></select></label><br>
<label>Router SSID <input id="ssid" maxlength="32" autocomplete="off"></label><br>
<label>Router password <input id="password" type="password" maxlength="64" autocomplete="new-password"></label><br>
<label><input id="replace" type="checkbox"> Replace saved password (leave blank for an open network)</label><br>
<button>Save settings</button></form><p id="wifi-result">Changes take effect after restart. If the router is unavailable, the service access point starts after 15 seconds.</p></section>
<section><h2>Station firmware update</h2><p>Select the station application .bin from the build folder, not a merged image or bootloader.</p>
<form id="update"><input id="image" type="file" accept=".bin" required><br><button>Upload firmware</button></form>
<p id="result">The station cannot be used for probing during an update.</p></section>
<button id="restart">Restart station</button>
<script>
const token='TOKEN_VALUE';let uploading=false;
function v(x,unit){return x===null||x===undefined?'--':x+unit;}
function wifi(s){return s.wifi==='service'?'service mode, off after '+Math.ceil(s.serviceLeft/60)+' min without a request':s.wifi==='boot'?'on until the probe is first seen':'off';}
function ota(s){return s.ota+(s.ota==='transfer'&&s.otaSize?' '+Math.floor(100*s.otaOffset/s.otaSize)+'%':'')+(s.otaResult?', last result: '+s.otaResult:'');}
function touches(s){const t=s.touches||[];return '<1 ms '+t[0]+', 1-4 ms '+t[1]+', 5-19 ms '+t[2]+', 20-99 ms '+t[3]+', 100 ms+ '+t[4]+(s.shortest===null?'':' (shortest '+(s.shortest?s.shortest+' ms':'<1 ms')+')');}function linkmin(s){const m=s.linkMin,p=s.probeRx;if(!m)return '--';return 'frames '+m.frames+', lost '+m.lost+', bad '+m.bad+', RSSI '+(m.rssi?m.rssi.join('/')+' dBm':'--')+', noise '+(m.noise?m.noise[2]+' dBm':'--')+(m.warn&&m.warn.length?', warn '+m.warn.join(','):'')+(p?'; probe: a valid reply in '+p.min.ok+' of '+p.min.win+' windows, bad '+p.min.bad+', silent '+p.min.silent:'');}
async function refresh(){if(uploading)return;try{const r=await fetch('/status',{cache:'no-store'});const s=await r.json();document.getElementById('status').textContent=`State: ${s.state}${s.lateError?(s.lateLeft?' (late trip: READY again in '+s.lateLeft+' s)':' (late trip: release the probe, READY returns 2 min later)'):''}\nService Wi-Fi: ${wifi(s)}\nProbe: ${s.paired?s.id:'not paired (pairs with the first probe that answers)'}\nFirmware: ${s.fw===null?'unknown until the probe sends HELLO':s.fw}\nBattery: ${s.battery?(s.battery/1000).toFixed(2)+' V':'--'}\nRSSI: station ${v(s.rssi,' dBm')}, probe ${v(s.probeRssi,' dBm')}\nTrigger count: ${s.trig}  Frames: ${s.frames}  Errors: ${s.bad}  Link losses: ${s.losses}\nTouch lengths: ${touches(s)}\nLink last minute: ${linkmin(s)}\nUpdate bundle: ${s.bundle===null?'none':s.bundle}  ${s.armed?'armed':'not armed'}  (${ota(s)})`;try{params(s);}catch(e){}}catch(e){document.getElementById('status').textContent='Disconnected. Service Wi-Fi switches off 10 minutes after the last request from this page; hold the probe contact closed for 60 s to turn it on again.';}}
let prows=[],pbuilt=false;
async function pcmd(line){const result=document.getElementById('presult');try{const r=await fetch('/probe-command',{method:'POST',headers:{'X-Update-Token':token},body:new URLSearchParams({line})});result.textContent=await r.text();}catch(e){result.textContent='Connection lost.';}}
function prange(r){return (r[6]?'0 or ':'')+r[4]+'-'+r[5];}
function params(s){const p=s.params,d=s.directives;if(!p||!d)return;prows=p.rows;document.getElementById('pstate').textContent=`State: ${p.state}${s.setup?' ('+s.setup+', READY low)':''}\nDesired: ${p.desired===null?'defaults':p.desired}  Probe: ${p.probe!==null?p.probe+' '+p.source:p.source==='defaults'?'defaults':'unknown'}  Last revert: ${p.revert===null?'--':p.revert}\nDirectives: reset ${d.reset.state}, stay awake ${d.awake.state}${d.awake.left?' ('+d.awake.left+' s left)':''}, sim ${d.sim.state}`;const t=document.getElementById('ptable');if(!pbuilt){t.innerHTML='<tr><th>Parameter</th><th>Unit</th><th>Desired</th><th>Probe</th><th>Default</th><th>Range</th><th></th></tr>'+p.rows.map((r,i)=>`<tr><td>${r[0]}</td><td>${r[1]}</td><td id="pd${i}"></td><td id="pp${i}"></td><td>${r[3]}</td><td>${prange(r)}</td><td><input id="pv${i}" type="number" min="0" max="65534" style="width:6em"> <button onclick="pset(${i})">Set</button> <button onclick="pdef(${i})">Default</button></td></tr>`).join('');pbuilt=true;}p.rows.forEach((r,i)=>{document.getElementById('pd'+i).textContent=r[2]===null?'default':r[2];document.getElementById('pp'+i).textContent=r[7]===null?'?':r[7];});}
function pset(i){const v=document.getElementById('pv'+i).value;if(v!=='')pcmd('probe config set '+prows[i][0]+' '+v);}
function pdef(i){pcmd('probe config default '+prows[i][0]);}
document.getElementById('pdefaults').onclick=()=>pcmd('probe config default');
document.getElementById('pretry').onclick=()=>pcmd('probe config retry');
document.getElementById('preset').onclick=()=>{if(confirm('Restart the probe? READY drops until it is back.'))pcmd('probe reset');};
document.getElementById('pawake').onclick=()=>pcmd('probe awake '+document.getElementById('awake').value);
document.getElementById('pawakeoff').onclick=()=>pcmd('probe awake off');
setInterval(refresh,1000);refresh();
async function loadWifi(){try{const r=await fetch('/wifi',{cache:'no-store'});if(!r.ok)throw Error('Cannot read Wi-Fi settings');const s=await r.json();document.getElementById('mode').value=s.mode;document.getElementById('ssid').value=s.ssid;document.getElementById('password').placeholder=s.hasPassword?'Saved password (unchanged if left alone)':'No saved password';document.getElementById('network').textContent=`Client: ${s.connected?'connected at '+s.ip:'not connected'}\nAccess point: ${s.ap?'192.168.4.1':'off'}`;}catch(e){document.getElementById('network').textContent=e.message;}}
loadWifi();
document.getElementById('password').oninput=()=>{document.getElementById('replace').checked=true;};
document.getElementById('wifi').onsubmit=async e=>{e.preventDefault();if(uploading)return;const result=document.getElementById('wifi-result');const body=new URLSearchParams({mode:document.getElementById('mode').value,ssid:document.getElementById('ssid').value,password:document.getElementById('password').value,replace:document.getElementById('replace').checked?'1':'0'});try{const r=await fetch('/wifi',{method:'POST',headers:{'X-Update-Token':token},body});result.textContent=await r.text();if(r.ok){document.getElementById('password').value='';document.getElementById('replace').checked=false;loadWifi();}}catch(e){result.textContent='Connection lost. Reconnect to check the saved settings.';}};
document.getElementById('bundle').onsubmit=async e=>{e.preventDefault();if(uploading)return;uploading=true;const result=document.getElementById('bundle-result');result.textContent='Uploading probe bundle.';const data=new FormData();data.append('bundle',document.getElementById('bundlefile').files[0]);try{const r=await fetch('/probe-bundle?arm='+(document.getElementById('arm').checked?'1':'0'),{method:'POST',headers:{'X-Update-Token':token},body:data});result.textContent=await r.text();}catch(e){result.textContent='Connection lost. Reconnect and check the bundle state.';}finally{uploading=false;}};
async function arm(on){const result=document.getElementById('bundle-result');try{const r=await fetch('/probe-update',{method:'POST',headers:{'X-Update-Token':token},body:new URLSearchParams({arm:on?'1':'0'})});result.textContent=await r.text();}catch(e){result.textContent='Connection lost.';}}
document.getElementById('armon').onclick=()=>{if(!uploading)arm(true);};
document.getElementById('armoff').onclick=()=>{if(!uploading)arm(false);};
document.getElementById('update').onsubmit=async e=>{e.preventDefault();if(uploading)return;uploading=true;const result=document.getElementById('result');result.textContent='Uploading. Keep the station powered.';const data=new FormData();data.append('firmware',document.getElementById('image').files[0]);try{const r=await fetch('/update',{method:'POST',headers:{'X-Update-Token':token},body:data});result.textContent=await r.text();}catch(e){result.textContent='Connection lost. Reconnect and check the station before retrying.';}finally{uploading=false;}};
document.getElementById('restart').onclick=async()=>{if(uploading)return;try{await fetch('/restart',{method:'POST',headers:{'X-Update-Token':token}});}catch(e){}};
</script></body></html>)HTML";

// Every authenticated request (page, status poll, upload chunk) restarts the service-mode
// idle timer; unauthenticated ones do not, so a stranger on the network cannot keep it on.
bool authenticated() {
  if (!server.authenticate("admin", webPassword.c_str())) return false;
  policy.request(millis());
  return true;
}
bool requireLogin() {
  if (authenticated()) return true;
  server.requestAuthentication(); return false;
}
bool authorized() { return authenticated() && server.header("X-Update-Token") == token; }
// An upload or a restart is in progress: the policy keeps Wi-Fi on meanwhile.
bool busy() { return started || Update.isRunning() || bundleUpload.started || rebootAt != 0; }
String jsonText(const char *text) {
  String value = "\"";
  while (*text) { if (*text == '"' || *text == '\\') value += '\\'; value += *text++; }
  return value + "\"";
}
void configurationMode() {
  // Settings writes (web or UART, also while Wi-Fi is off): outputs off before the flash
  // access and until the restart that applies them. Wi-Fi is not switched on by this.
  policy.maintenance = true;
  safeOutputs();
}
bool saveConfig(const WifiConfig::Config &config) {
  if (!WifiConfig::valid(config)) return false;
  configurationMode();
  Preferences prefs;
  if (!prefs.begin("probe-service", false)) return false;
  const bool ok = prefs.putBytes("network", &config, sizeof(config)) == sizeof(config);
  prefs.end();
  if (ok) pendingConfig = config;
  return ok;
}
bool resetConfig() {
  return saveConfig(WifiConfig::Config());
}
void startAP() {
  if (apActive) return;
  WiFi.mode(activeConfig.mode == WifiConfig::AP ? WIFI_AP : WIFI_AP_STA);
  apActive = WiFi.softAP("MH-Probe-Service", servicePassword.c_str(), 1, false, 1);
  Serial.println(apActive ? "Service access point: http://192.168.4.1/" : "Service access point failed to start.");
}
// Raises the service network exactly as configured (access point, client or both, saved
// credentials and login). Blocks loop() during the Wi-Fi start; the radio task preempts it.
void startNetwork() {
  apActive = stationReported = false;
  if (activeConfig.mode == WifiConfig::AP) startAP();
  else {
    WiFi.mode(activeConfig.mode == WifiConfig::AP_STA ? WIFI_AP_STA : WIFI_STA);
    WiFi.setAutoReconnect(true);
    if (activeConfig.mode == WifiConfig::AP_STA) startAP();
    WiFi.begin(activeConfig.ssid, activeConfig.password);
    stationAt = millis();
    Serial.printf("Connecting service Wi-Fi to SSID: %s\n", activeConfig.ssid);
  }
  server.begin();  // VERIFY (ESP32 core): WebServer::begin() again after stop()
  online = true;
}
// The policy switches the network off only while nothing is uploading or restarting.
void stopNetwork() {
  online = false;
  if (bundleUpload.started && hooks.bundleAbort) hooks.bundleAbort();
  bundleUpload.clear();
  server.stop(); WiFi.setAutoReconnect(false); WiFi.disconnect(false, false);
  WiFi.softAPdisconnect(false); WiFi.mode(WIFI_OFF); apActive = stationReported = false;
}
void printWifiState() {
  const uint32_t now = millis();
  if (policy.phase == StationService::SERVICE)
    Serial.printf("Service Wi-Fi: service mode, off after %lu s without a web request\n",
                  static_cast<unsigned long>((policy.idleLeftMs(now) + 999) / 1000));
  else if (policy.phase == StationService::BOOT) Serial.println("Service Wi-Fi: on until the probe is first seen");
  else Serial.println("Service Wi-Fi: off. Hold the probe contact closed for 60 s to turn it on.");
  if (policy.maintenance) Serial.println("Maintenance: probing disabled until restart.");
}
void pollNetwork() {
  if (!online || activeConfig.mode == WifiConfig::AP) return;
  if (WiFi.status() == WL_CONNECTED) {
    if (!stationReported) Serial.printf("Service client URL: http://%s/\n", WiFi.localIP().toString().c_str());
    stationReported = true;
    stationAt = millis();
  } else {
    stationReported = false;
    if (policy.recoveryAllowed(apActive, millis(), stationAt)) startAP();
  }
}
void pollSerial() {
  for (unsigned count = 0; count < 32 && Serial.available(); ++count) {
    const int complete = serialLine.feed(char(Serial.read()));
    if (!complete) continue;
    if (complete < 0) { Serial.println("Command rejected: line too long or invalid control character."); continue; }
    if (!serialLine.line[0]) continue;
    if (hooks.serialLine && hooks.serialLine(serialLine.line)) { memset(serialLine.line, 0, sizeof(serialLine.line)); continue; }
    const auto command = WifiConfig::command(pendingConfig, serialLine.line);
    const String newWebPassword = command == WifiConfig::WebPassword ? String(serialLine.line + 18) : String();
    // Clear credentials from the input buffer as soon as parsing is done.
    memset(serialLine.line, 0, sizeof(serialLine.line));
    if ((Update.isRunning() || bundleUpload.started) && (command == WifiConfig::Save || command == WifiConfig::Reset || command == WifiConfig::Reboot || command == WifiConfig::WebPassword)) {
      Serial.println("Upload in progress. Retry after it finishes."); continue;
    }
    switch (command) {
      case WifiConfig::Changed: Serial.println("Wi-Fi setting staged. Use wifi save, then wifi reboot."); break;
      case WifiConfig::Help:
        Serial.println("wifi status | wifi mode ap|sta|apsta | wifi ssid <name> | wifi password <value>");
        Serial.println("wifi web-password <value> (save web login password; restart to apply)");
        Serial.println("wifi password (clear password) | wifi save | wifi reset | wifi access | wifi reboot");
        Serial.println("probe help (probe link commands)"); break;
      case WifiConfig::Status:
        Serial.printf("Staged mode: %s; SSID: %s; router password: %s\n", WifiConfig::modeName(pendingConfig.mode), pendingConfig.ssid, pendingConfig.password[0] ? "set" : "empty");
        printWifiState();
        if (online && WiFi.status() == WL_CONNECTED) Serial.printf("Client URL: http://%s/\n", WiFi.localIP().toString().c_str());
        break;
      case WifiConfig::Access:
        Serial.printf("Service login: admin  password: %s\n", webPassword.c_str());
        Serial.printf("Access point password: %s\n", servicePassword.c_str()); break;
      case WifiConfig::WebPassword: {
        configurationMode();
        Preferences prefs;
        bool ok = prefs.begin("probe-service", false);
        if (ok) { ok = prefs.putString("web-password", newWebPassword) == newWebPassword.length(); prefs.end(); }
        Serial.println(ok ? "Web password saved. Probing is disabled until restart. Use wifi reboot." : "Could not save web password.");
        break;
      }
      case WifiConfig::Save:
        if (!WifiConfig::valid(pendingConfig)) Serial.println("Invalid settings: SSID is required for client mode; password must be empty, 8-63 bytes or a 64-digit hex key.");
        else Serial.println(saveConfig(pendingConfig) ? "Wi-Fi settings saved. Probing is disabled until restart. Use wifi reboot." : "Could not save Wi-Fi settings. Check storage and retry.");
        break;
      case WifiConfig::Reset:
        Serial.println(resetConfig() ? "Access-point defaults saved. Use wifi reboot." : "Could not reset Wi-Fi settings."); break;
      case WifiConfig::Reboot:
        configurationMode(); rebootAt = millis() + 750; Serial.println("Restarting station."); break;
      default: Serial.println("Invalid command. Use wifi help or probe help."); break;
    }
  }
}
void begin(void (*safe)(), const Hooks &h) {
  safeOutputs = safe;
  hooks = h;
  Preferences prefs;
  prefs.begin("probe-service", false);
  String password = prefs.getString("password", "");
  WifiConfig::Config stored;
  if (prefs.getBytesLength("network") == sizeof(stored) &&
      prefs.getBytes("network", &stored, sizeof(stored)) == sizeof(stored) && WifiConfig::valid(stored)) activeConfig = stored;
  pendingConfig = activeConfig;
  if (password.length() < 12) {
    char generated[17];
    snprintf(generated, sizeof(generated), "%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random());
    password = generated;
    prefs.putString("password", password);
  }
  webPassword = prefs.getString("web-password", password);
  if (!webPassword.length()) webPassword = password;
  prefs.end();
  servicePassword = password;
  char secret[17];
  snprintf(secret, sizeof(secret), "%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random());
  token = secret;
  WiFi.persistent(false);
  const char *headers[] = {"X-Update-Token"};
  server.collectHeaders(headers, 1);
  server.on("/", HTTP_GET, []() {
    if (!requireLogin()) return;
    String page = FPSTR(PAGE);
    page.replace("TOKEN_VALUE", token);
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "text/html", page);
  });
  server.on("/status", HTTP_GET, []() {
    if (!requireLogin()) return;
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", hooks.statusJson ? hooks.statusJson() : String("{}"));
  });
  server.on("/wifi", HTTP_GET, []() {
    if (!requireLogin()) return;
    server.sendHeader("Cache-Control", "no-store");
    const String body = String("{\"mode\":\"") + WifiConfig::modeName(pendingConfig.mode) + "\",\"ssid\":" + jsonText(pendingConfig.ssid) +
      ",\"hasPassword\":" + (pendingConfig.password[0] ? "true" : "false") + ",\"connected\":" + (WiFi.status() == WL_CONNECTED ? "true" : "false") +
      ",\"ip\":\"" + WiFi.localIP().toString() + "\",\"ap\":" + (apActive ? "true" : "false") + "}";
    server.send(200, "application/json", body);
  });
  server.on("/wifi", HTTP_POST, []() {
    if (!authorized()) { server.send(403, "text/plain", "Reload the page and retry."); return; }
    if (Update.isRunning() || bundleUpload.started || rebootAt) { server.send(409, "text/plain", "An upload or restart is in progress."); return; }
    WifiConfig::Config next = pendingConfig;
    if (!server.hasArg("mode") || !server.hasArg("ssid") || !server.hasArg("replace") ||
        !WifiConfig::parseMode(server.arg("mode").c_str(), next.mode) ||
        !WifiConfig::text(next.ssid, sizeof(next.ssid), server.arg("ssid").c_str()) ||
        (server.arg("replace") != "0" && server.arg("replace") != "1") ||
        (server.arg("replace") == "1" && (!server.hasArg("password") || !WifiConfig::text(next.password, sizeof(next.password), server.arg("password").c_str()))) ||
        !WifiConfig::valid(next)) {
      server.send(400, "text/plain", "Invalid settings. Client mode needs an SSID (up to 32 bytes). Use an empty password, 8-63 bytes, or a 64-digit hex key."); return;
    }
    if (!saveConfig(next)) { server.send(500, "text/plain", "Could not save settings. Check storage and retry."); return; }
    server.send(200, "text/plain", "Settings saved. Probing is disabled until restart. Use Restart station to apply them.");
  });
  server.on("/restart", HTTP_POST, []() {
    if (!authorized()) { server.send(403, "text/plain", "Reload the page and retry."); return; }
    policy.beginUpdate(); safeOutputs();
    server.send(200, "text/plain", "Restarting station.");
    rebootAt = millis() + 750;
  });
  // Probe bundle: streamed into the bundle partition while the service network runs. The
  // sketch holds the outputs LOW from bundleBegin() until bundleEnd() / bundleAbort() (flash
  // writes stall the radio task). No maintenance latch: arming starts the probe update at
  // the probe's next reply window, without a restart.
  server.on("/probe-bundle", HTTP_POST, []() {
    if (!authorized()) { server.send(403, "text/plain", "Reload the page and retry."); return; }
    String message;
    const bool ok = bundleUpload.complete() && hooks.bundleEnd && hooks.bundleEnd(server.arg("arm") == "1", message);
    if (!ok && bundleUpload.started && hooks.bundleAbort) hooks.bundleAbort();
    if (!ok && !message.length()) message = bundleUpload.failureText();
    bundleUpload.clear();
    server.sendHeader("Connection", "close");
    server.send(ok ? 200 : 400, "text/plain", message);
  }, []() {
    if (!authorized()) return;
    HTTPUpload &upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      const bool allowed = !Update.isRunning() && !rebootAt && !policy.maintenance && online &&
                           upload.filename.endsWith(".bin") && hooks.bundleBegin && hooks.bundleWrite;
      if (bundleUpload.start(allowed)) bundleUpload.begun(hooks.bundleBegin());
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      if (bundleUpload.writing()) bundleUpload.wrote(hooks.bundleWrite(upload.buf, upload.currentSize));
    } else if (upload.status == UPLOAD_FILE_END) {
      bundleUpload.ended(upload.totalSize);
    } else if (upload.status == UPLOAD_FILE_ABORTED) {
      if (bundleUpload.aborted() && hooks.bundleAbort) hooks.bundleAbort();
    }
  });
  server.on("/probe-update", HTTP_POST, []() {
    if (!authorized()) { server.send(403, "text/plain", "Reload the page and retry."); return; }
    String message;
    const bool ok = hooks.arm && server.hasArg("arm") && hooks.arm(server.arg("arm") == "1", message);
    server.send(ok ? 200 : 400, "text/plain", message.length() ? message : String("Request failed."));
  });
  // Probe parameters and directives: the same commands and replies as on the UART. Only these: the
  // page cannot pair, sleep or update the probe through this route.
  server.on("/probe-command", HTTP_POST, []() {
    if (!authorized()) { server.send(403, "text/plain", "Reload the page and retry."); return; }
    const String line = server.arg("line");
    const bool allowed = line.startsWith("probe config") || line.startsWith("probe reset") || line.startsWith("probe awake") ||
                         line.startsWith("probe sim");
    String reply;
    const bool ok = allowed && hooks.probeCommand && hooks.probeCommand(line.c_str(), reply);
    server.send(ok ? 200 : 400, "text/plain", ok ? reply : String("Not a probe parameter command."));
  });
  server.on("/update", HTTP_POST, []() {
    if (!authorized()) { server.send(403, "text/plain", "Reload the page and retry."); return; }
    const bool ok = started && uploaded && !failed && !Update.hasError() && Update.end(true);
    server.sendHeader("Connection", "close");
    server.send(ok ? 200 : 400, "text/plain", ok ? "Update complete. Restarting station." : "Update failed. Probing remains disabled. Retry or restart the station.");
    if (ok) rebootAt = millis() + 750;
    else if (Update.isRunning()) Update.abort();
    started = uploaded = false;
  }, []() {
    if (!authorized()) return;
    HTTPUpload &upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      // Reject multiple files in one request, including a previous failed file.
      if (started) { failed = true; if (Update.isRunning()) Update.abort(); return; }
      started = true; uploaded = false; failed = false;
      if (bundleUpload.started || !policy.beginUpdate()) { failed = true; return; }
      safeOutputs();
      if (!upload.filename.endsWith(".bin") || !Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) failed = true;
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      if (started && !failed && Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
        failed = true; Update.abort();
      }
    } else if (upload.status == UPLOAD_FILE_END) {
      if (started && !failed) {
        uploaded = upload.totalSize > 0;
        failed = !uploaded;
      }
    } else if (upload.status == UPLOAD_FILE_ABORTED) {
      failed = true; uploaded = false; started = false;
      if (Update.isRunning()) Update.abort();
    }
  });
  startNetwork();  // boot window: on until the probe is first seen
  Serial.printf("Service login: admin  password: %s\n", webPassword.c_str());
  Serial.println("UART commands: wifi help | probe help");
  Serial.println("Service mode: hold the probe contact closed for 60 s to turn the service Wi-Fi on.");
}
const char *displayStatus() {
  return WifiConfig::displayStatus(online, apActive, activeConfig.mode != WifiConfig::AP, stationReported);
}
// One loop() pass of the policy with the StationLink counters (snapshot): the boot window
// ends at the first probe frame, a completed service gesture raises service mode, the idle
// timer runs. poll() then starts or stops the network.
void update(uint32_t framesOk, uint32_t serviceHolds) {
  const uint8_t ev = policy.update(framesOk, serviceHolds, millis(), busy());
  if (ev & StationService::EV_SERVICE_ON)
    Serial.println("Service mode: probe contact held closed for 60 s. Service Wi-Fi on until 10 minutes pass "
                   "without a web request; the probe blinks fast. Probing goes on.");
  if (ev & StationService::EV_SERVICE_AGAIN) Serial.println("Service mode: probe held 60 s again, idle timer restarted.");
  if (ev & StationService::EV_BOOT_END)
    Serial.println("Probe seen: service Wi-Fi off. Hold the probe contact closed for 60 s to turn it on.");
  if (ev & StationService::EV_IDLE_OFF)
    Serial.println("Service Wi-Fi off: 10 minutes without a web request. Hold the probe contact closed for 60 s "
                   "to turn it on again.");
}
void poll() {
  pollSerial();
  if (rebootAt && int32_t(millis() - rebootAt) >= 0) ESP.restart();
  if (policy.networkWanted() != online) {
    if (online) stopNetwork(); else startNetwork();
  }
  if (!online) return;
  pollNetwork();
  server.handleClient();
  if (rebootAt && int32_t(millis() - rebootAt) >= 0) ESP.restart();
}
}
