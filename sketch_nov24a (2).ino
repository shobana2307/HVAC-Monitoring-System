#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <math.h>
#include "DHT.h"
#include "Adafruit_SGP30.h"
#include <SensirionI2cScd4x.h>

#ifdef NO_ERROR
#undef NO_ERROR
#endif
#define NO_ERROR 0

// ---------------------------------------------------------
// Dedicated Pinouts (Unique Pins for Every Sensor)
// ---------------------------------------------------------
#define DHT1_PIN 15
#define DHT2_PIN 16
#define DHTTYPE DHT22

// SGP30 #1 (Bus 0 - Pair A)
#define SGP1_SDA 4
#define SGP1_SCL 5

// SGP30 #2 (Bus 1 - Pair A)
#define SGP2_SDA 6
#define SGP2_SCL 7

// SCD40 #1 (Bus 0 - Pair B)
#define SCD1_SDA 8
#define SCD1_SCL 9

// SCD40 #2 (Bus 1 - Pair B)
#define SCD2_SDA 10
#define SCD2_SCL 11

const char* ssid = "ESP32_Dashboard";
const char* password = "password123";   // <-- put your Wi-Fi AP password back here

// ---------------------------------------------------------
// Deviation & Escalation Thresholds
// ---------------------------------------------------------
const float DHT_TEMP_LIMIT  = 2.0f;   // deg C
const float DHT_HUM_LIMIT   = 5.0f;   // %

const float SGP_TVOC_LIMIT  = 50.0f;  // ppb
const float SGP_ECO2_LIMIT  = 100.0f; // ppm

const float SCD_CO2_LIMIT   = 150.0f; // ppm
const float SCD_TEMP_LIMIT  = 2.0f;   // deg C
const float SCD_HUM_LIMIT   = 5.0f;   // %

// Continuous SUSPECT time before escalating to MAINTENANCE REQUIRED
const unsigned long LONG_TERM_THRESHOLD = 30000; // 30 seconds

// ---------------------------------------------------------
// Hardware Objects & Bus Pin State Tracking
// ---------------------------------------------------------
DHT dht1(DHT1_PIN, DHTTYPE);
DHT dht2(DHT2_PIN, DHTTYPE);

TwoWire I2CBus0 = TwoWire(0);
TwoWire I2CBus1 = TwoWire(1);

struct BusPinState {
  int sda = -1;
  int scl = -1;
};
BusPinState bus0State;
BusPinState bus1State;

Adafruit_SGP30 sgp1;
Adafruit_SGP30 sgp2;
bool sgp1Connected = false;
bool sgp2Connected = false;

SensirionI2cScd4x scd1;
SensirionI2cScd4x scd2;
bool scd1Connected = false;
bool scd2Connected = false;

WebServer server(80);

// ---------------------------------------------------------
// Non-Blocking Timers
// ---------------------------------------------------------
unsigned long prevMillisSGP = 0;
unsigned long prevMillisDHT = 0;
unsigned long prevMillisSCD = 0;

const unsigned long intervalSGP = 1000; // 1.0 s for SGP30 IAQ algorithm
const unsigned long intervalDHT = 2500; // 2.5 s for DHT22 stability
const unsigned long intervalSCD = 5500; // 5.5 s for SCD40 5-second cycle

// ---------------------------------------------------------
// Sensor Data & Redundancy State Tracking
// ---------------------------------------------------------
// DHT22
float dhtT1 = NAN, dhtH1 = NAN, dhtT2 = NAN, dhtH2 = NAN;
float finalDhtT = NAN, finalDhtH = NAN;
String dhtStatus = "Booting...";
unsigned long dhtDisagreeStart = 0;
bool dhtDisagreeing = false;

// SGP30
float sgpV1 = NAN, sgpC1 = NAN, sgpV2 = NAN, sgpC2 = NAN;
float finalSgpV = NAN, finalSgpC = NAN;
String sgpStatus = "Booting...";
unsigned long sgpDisagreeStart = 0;
bool sgpDisagreeing = false;

// SCD40
float scdC1 = NAN, scdT1 = NAN, scdH1 = NAN;
float scdC2 = NAN, scdT2 = NAN, scdH2 = NAN;
float finalScdC = NAN, finalScdT = NAN, finalScdH = NAN;
String scdStatus = "Warming Up...";
unsigned long scdDisagreeStart = 0;
bool scdDisagreeing = false;

// ---------------------------------------------------------
// HTML & JS Dashboard (Dark mode - animated widgets)
// ---------------------------------------------------------
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ESP32-S3 Triple-Pair Redundancy Dashboard</title>
<style>
*{box-sizing:border-box}
body{font-family:'Segoe UI',Tahoma,Verdana,sans-serif;margin:0;padding:22px;color:#f5f7fa;
 background:radial-gradient(circle at top,#1c2230 0%,#0b0e14 70%);min-height:100vh}
h2{text-align:center;font-size:1.9em;margin:0 0 22px;color:#fff;letter-spacing:.5px;
 text-shadow:0 0 12px rgba(120,180,255,.55)}
.grid{display:flex;flex-wrap:wrap;gap:22px;justify-content:center}
.card{background:#161b24;border:1px solid #2e3646;border-radius:14px;padding:18px 20px;
 flex:1 1 380px;max-width:440px;box-shadow:0 8px 24px rgba(0,0,0,.5)}
.card h3{text-align:center;margin:0 0 12px;padding-bottom:10px;border-bottom:1px solid #2e3646;
 color:#6cb6ff;font-size:1.12em;text-shadow:0 0 8px rgba(108,182,255,.4)}
.banner{text-align:center;font-weight:800;letter-spacing:1px;padding:10px;border-radius:7px;margin-bottom:16px;border:1px solid}
.st-ok{background:#12351f;color:#4cff8a;border-color:#2ea84f}
.st-warn{background:#3d3110;color:#ffd84d;border-color:#b8902a}
.st-crit{background:#3d1216;color:#ff6b7a;border-color:#c0394a}
.st-init{background:#0f2f3d;color:#5fd8ff;border-color:#2b8fb0}
.body{display:flex;gap:12px}
.left{flex:1.1}.right{flex:1;display:flex;flex-direction:column;align-items:center;gap:8px}
.lbl{font-size:.8em;font-weight:800;color:#d0d7e2;text-transform:uppercase;letter-spacing:.6px;margin-top:8px}
.big{font-size:1.75em;font-weight:800;color:#fff;margin:2px 0 6px}
.u{font-size:.5em;color:#aeb8c8;font-weight:600}
.sens{font-size:.86em;color:#e6ebf2;font-weight:600}
hr{border:0;border-top:1px solid #2e3646;margin:10px 0}
.cap{font-size:.85em;font-weight:700;color:#e6ebf2}
/* Analog thermometer */
.thermo{position:relative;height:150px;width:70px}
.tube{position:absolute;left:18px;top:0;width:16px;height:118px;background:#2a303c;border:2px solid #4a5366;border-radius:10px;overflow:hidden}
.tfill{position:absolute;bottom:0;width:100%;background:linear-gradient(#ff8a8a,#e0303a);transition:height 1s}
.bulb{position:absolute;left:10px;top:110px;width:32px;height:32px;border-radius:50%;background:radial-gradient(circle at 35% 35%,#ff6b6b,#c0141f);box-shadow:0 0 12px #ff3344}
.scale{position:absolute;left:44px;top:-4px;font-size:.62em;color:#c9d1d9;line-height:19.5px;font-weight:700}
.tval{font-weight:800;color:#fff}
/* Humidity bubble */
.hum{position:relative;width:96px;height:96px;border-radius:50%;border:2px solid #3a8fd8;overflow:hidden;
 background:radial-gradient(circle,#10233a,#0a1422);box-shadow:0 0 14px rgba(58,143,216,.45)}
.water{position:absolute;bottom:0;width:100%;background:rgba(40,120,220,.35);transition:height 1s}
.hum .txt,.box .txt{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;font-weight:900;z-index:3;text-align:center}
.hum .txt{color:#bfe3ff;font-size:1.25em;text-shadow:0 0 6px #000}
.bub{position:absolute;bottom:-12px;border-radius:50%;background:radial-gradient(circle at 30% 30%,#9fd4ff,#2a7fd4);opacity:.85;animation:rise linear infinite}
@keyframes rise{to{transform:translateY(-120px);opacity:0}}
/* Boxes */
.box{position:relative;width:128px;height:96px;border-radius:10px;overflow:hidden;border:2px solid #34506a;background:#0e1a24}
.streak{position:absolute;height:2px;border-radius:2px;animation:breeze linear infinite}
@keyframes breeze{from{transform:translateX(-60px)}to{transform:translateX(190px)}}
.tvoc{border-color:#8e4fd0;background:#1b0f2a;box-shadow:0 0 12px rgba(142,79,208,.4)}
.dot{position:absolute;border-radius:50%;animation:float ease-in-out infinite alternate}
@keyframes float{to{transform:translate(8px,-10px)}}
/* SCD40 gas tank */
.gas{border-color:#3b6b4a;background:#0b1410}
.gfill{position:absolute;bottom:0;left:0;width:100%;transition:height 1.2s,background 1s}
.gfill::before{content:"";position:absolute;top:-8px;left:-50%;width:200%;height:16px;border-radius:45%;background:inherit;animation:wave 3s linear infinite}
@keyframes wave{to{transform:translateX(25%)}}
.puff{position:absolute;border-radius:50%;background:rgba(255,255,255,.25);animation:rise linear infinite}
/* Digital thermometer */
.lcd{width:150px;background:#06120a;border:2px solid #2f5f3a;border-radius:10px;padding:8px 10px;box-shadow:inset 0 0 12px #000,0 0 10px rgba(76,255,138,.25)}
.lcd .d{font-family:'Courier New',monospace;font-size:2em;font-weight:900;color:#4cff8a;text-align:right;text-shadow:0 0 8px #4cff8a;letter-spacing:2px}
.lcd .d small{font-size:.45em}
.lbar{height:6px;background:#1b2a1f;border-radius:3px;overflow:hidden;margin-top:4px}
.lbar div{height:100%;background:linear-gradient(90deg,#3fa9ff,#4cff8a,#ffd84d,#ff4d5e);transition:width 1s}
.lcd .t{font-size:.65em;color:#a8f5c0;font-weight:700;display:flex;justify-content:space-between}
</style>
</head>
<body>
<h2>HVAC ALERT SYSTEM</h2>
<div class="grid">

<!-- DHT22 -->
<div class="card">
 <h3>&#127777;&#65039; Climate Conditions &mdash; DHT22</h3>
 <div id="statDHT" class="banner st-init">Booting...</div>
 <div class="body">
  <div class="left">
   <div class="lbl">System Temperature</div><div class="big"><span id="fT">--</span><span class="u"> &deg;C</span></div>
   <div class="lbl">System Humidity</div><div class="big"><span id="fH">--</span><span class="u"> %</span></div>
   <hr>
   <div class="lbl">Sensor 1 (GPIO 15)</div><div class="sens"><span id="t1">--</span>&deg;C &bull; <span id="h1">--</span>%</div>
   <div class="lbl">Sensor 2 (GPIO 16)</div><div class="sens"><span id="t2">--</span>&deg;C &bull; <span id="h2">--</span>%</div>
  </div>
  <div class="right">
   <div class="thermo"><div class="tube"><div class="tfill" id="dTF"></div></div><div class="bulb"></div>
    <div class="scale">50<br>40<br>30<br>20<br>10<br>0</div></div>
   <div class="tval"><span id="dTV">--</span>&deg;C</div>
   <div class="hum" id="dHB"><div class="water" id="dHW"></div><div class="txt" id="dHT">--%</div></div>
   <div class="cap">Humidity</div>
  </div>
 </div>
</div>

<!-- SGP30 -->
<div class="card">
 <h3>&#128302; Air Quality &mdash; SGP30</h3>
 <div id="statSGP" class="banner st-init">Booting...</div>
 <div class="body">
  <div class="left">
   <div class="lbl">System TVOC</div><div class="big"><span id="fV">--</span><span class="u"> ppb</span></div>
   <div class="lbl">System eCO2</div><div class="big"><span id="fC">--</span><span class="u"> ppm</span></div>
   <hr>
   <div class="lbl">Sensor 1 (GPIO 4/5)</div><div class="sens">TVOC: <span id="v1">--</span> ppb &bull; eCO2: <span id="c1">--</span> ppm</div>
   <div class="lbl">Sensor 2 (GPIO 6/7)</div><div class="sens">TVOC: <span id="v2">--</span> ppb &bull; eCO2: <span id="c2">--</span> ppm</div>
  </div>
  <div class="right">
   <div class="box" id="eBox"><div class="txt" id="eTxt" style="color:#4cff8a;font-size:1.2em">--<br>ppm</div></div>
   <div class="cap">eCO2 Air Breeze</div>
   <div class="box tvoc" id="vBox"><div class="txt" id="vTxt" style="color:#e2b8ff;font-size:1.2em">-- ppb</div></div>
   <div class="cap">TVOC Chemical Activity</div>
  </div>
 </div>
</div>

<!-- SCD40 -->
<div class="card">
 <h3>&#129514; True CO2 &amp; Climate &mdash; SCD40</h3>
 <div id="statSCD" class="banner st-init">Warming Up...</div>
 <div class="body">
  <div class="left">
   <div class="lbl">System CO2</div><div class="big"><span id="fScdC">--</span><span class="u"> ppm</span></div>
   <div class="lbl">System Temperature</div><div class="big"><span id="fScdT">--</span><span class="u"> &deg;C</span></div>
   <div class="lbl">System Humidity</div><div class="big"><span id="fScdH">--</span><span class="u"> %</span></div>
   <hr>
   <div class="lbl">Sensor 1 (GPIO 8/9)</div><div class="sens"><span id="sc1">--</span> ppm &bull; <span id="st1">--</span>&deg;C &bull; <span id="sh1">--</span>%</div>
   <div class="lbl">Sensor 2 (GPIO 10/11)</div><div class="sens"><span id="sc2">--</span> ppm &bull; <span id="st2">--</span>&deg;C &bull; <span id="sh2">--</span>%</div>
  </div>
  <div class="right">
   <div class="box gas" id="gBox"><div class="gfill" id="gFill"></div><div class="txt" id="gTxt" style="color:#fff;font-size:1.2em;text-shadow:0 0 6px #000">--<br>ppm</div></div>
   <div class="cap">CO2 Gas Level</div>
   <div class="lcd"><div class="t"><span>TEMP</span><span>DIGITAL</span></div>
    <div class="d"><span id="lcdT">--.-</span><small>&deg;C</small></div>
    <div class="lbar"><div id="lcdB" style="width:0%"></div></div></div>
   <div class="cap">Digital Thermometer</div>
   <div class="hum" id="sHB"><div class="water" id="sHW"></div><div class="txt" id="sHT">--%</div></div>
   <div class="cap">Humidity</div>
  </div>
 </div>
</div>

</div>
<script>
function $(i){return document.getElementById(i);}
function cls(s){if(s==="OK")return"banner st-ok";if(s==="SUSPECT"||s==="DEGRADED")return"banner st-warn";
 if(s==="Booting..."||s==="Warming Up...")return"banner st-init";return"banner st-crit";}
function fmt(v,d,f){return(v===null||v===undefined)?f:Number(v).toFixed(d);}
function ok(v){return v!==null&&v!==undefined;}
function clamp(x,a,b){return Math.max(a,Math.min(b,x));}
function R(a,b){return a+Math.random()*(b-a);}
function fill(box,cls,n,mk){box.querySelectorAll('.'+cls).forEach(e=>e.remove());
 for(let i=0;i<n;i++){let e=document.createElement('div');e.className=cls;mk(e);box.appendChild(e);}}
let last={};
function bubbles(id,h){let k=Math.round(clamp(h,0,100)/8);if(last[id]===k)return;last[id]=k;
 fill($(id),'bub',k,e=>{let s=R(5,14);e.style.cssText=`width:${s}px;height:${s}px;left:${R(8,80)}px;animation-duration:${R(2,5)}s;animation-delay:${R(0,3)}s`;});}
function breeze(c){let k=Math.round(clamp((c-400)/150,2,18));if(last.e===k)return;last.e=k;
 let col=c<1000?'#4cff8a':c<2000?'#ffd84d':'#ff5a6a';$('eTxt').style.color=col;
 fill($('eBox'),'streak',k,e=>{e.style.cssText=`width:${R(20,50)}px;top:${R(5,90)}px;background:${col};opacity:.5;animation-duration:${R(0.8,3)-k*0.04}s;animation-delay:${R(0,2)}s`;});}
function tvoc(v){let k=Math.round(clamp(v/12,2,30));if(last.v===k)return;last.v=k;
 let col=v<220?'#b06cff':v<660?'#ff9a4d':'#ff4d5e';
 fill($('vBox'),'dot',k,e=>{let s=R(4,14);e.style.cssText=`width:${s}px;height:${s}px;left:${R(0,115)}px;top:${R(0,85)}px;background:${col};opacity:${R(.4,.9)};animation-duration:${R(1,3)}s`;});}
function gas(c){let p=clamp((c-400)/(3000-400)*100,4,100);$('gFill').style.height=p+'%';
 let col=c<1000?'rgba(46,200,100,.75)':c<2000?'rgba(230,190,40,.8)':'rgba(230,60,70,.85)';
 $('gFill').style.background=col;$('gBox').style.borderColor=c<1000?'#2ea84f':c<2000?'#b8902a':'#c0394a';
 let k=Math.round(p/10);if(last.g===k)return;last.g=k;
 fill($('gBox'),'puff',k,e=>{let s=R(4,10);e.style.cssText=`width:${s}px;height:${s}px;left:${R(5,115)}px;z-index:2;animation-duration:${R(2,4)}s;animation-delay:${R(0,2)}s`;});}
function upd(){fetch('/data').then(r=>r.json()).then(d=>{
 // DHT22
 ['t1','h1','t2','h2'].forEach(k=>$(k).innerText=fmt(d[k],1,"FAIL"));
 $('fT').innerText=fmt(d.fT,1,"ERR");$('fH').innerText=fmt(d.fH,1,"ERR");
 $('statDHT').innerText=d.dhtStat;$('statDHT').className=cls(d.dhtStat);
 $('dTV').innerText=fmt(d.fT,1,"--");
 if(ok(d.fT))$('dTF').style.height=clamp(d.fT/50*100,0,100)+'%';
 $('dHT').innerText=fmt(d.fH,1,"--")+'%';
 if(ok(d.fH)){$('dHW').style.height=clamp(d.fH,0,100)+'%';bubbles('dHB',d.fH);}
 // SGP30
 ['v1','c1','v2','c2'].forEach(k=>$(k).innerText=fmt(d[k],0,"FAIL"));
 $('fV').innerText=fmt(d.fV,0,"ERR");$('fC').innerText=fmt(d.fC,0,"ERR");
 $('statSGP').innerText=d.sgpStat;$('statSGP').className=cls(d.sgpStat);
 $('eTxt').innerHTML=fmt(d.fC,0,"--")+'<br>ppm';$('vTxt').innerText=fmt(d.fV,0,"--")+' ppb';
 if(ok(d.fC))breeze(d.fC);if(ok(d.fV))tvoc(d.fV);
 // SCD40
 $('sc1').innerText=fmt(d.sc1,0,"FAIL");$('st1').innerText=fmt(d.st1,1,"FAIL");$('sh1').innerText=fmt(d.sh1,1,"FAIL");
 $('sc2').innerText=fmt(d.sc2,0,"FAIL");$('st2').innerText=fmt(d.st2,1,"FAIL");$('sh2').innerText=fmt(d.sh2,1,"FAIL");
 $('fScdC').innerText=fmt(d.fScdC,0,"ERR");$('fScdT').innerText=fmt(d.fScdT,1,"ERR");$('fScdH').innerText=fmt(d.fScdH,1,"ERR");
 $('statSCD').innerText=d.scdStat;$('statSCD').className=cls(d.scdStat);
 $('gTxt').innerHTML=fmt(d.fScdC,0,"--")+'<br>ppm';if(ok(d.fScdC))gas(d.fScdC);
 $('lcdT').innerText=fmt(d.fScdT,1,"--.-");
 if(ok(d.fScdT))$('lcdB').style.width=clamp(d.fScdT/50*100,0,100)+'%';
 $('sHT').innerText=fmt(d.fScdH,1,"--")+'%';
 if(ok(d.fScdH)){$('sHW').style.height=clamp(d.fScdH,0,100)+'%';bubbles('sHB',d.fScdH);}
}).catch(e=>console.log("Fetch error:",e));}
setInterval(upd,1000);window.onload=upd;
</script>
</body>
</html>
)rawliteral";


// ---------------------------------------------------------
// Dynamic I2C Pin Switching & Helpers
// ---------------------------------------------------------
void selectI2CPins(TwoWire &bus, int sda, int scl, BusPinState &state) {
  if (state.sda == sda && state.scl == scl) return;

  if (state.sda != -1) {
    bus.end();
    // Hold idle I2C lines cleanly HIGH when detached
    pinMode(state.sda, INPUT_PULLUP);
    pinMode(state.scl, INPUT_PULLUP);
  }

  bus.begin(sda, scl, 100000);
  bus.setTimeOut(100);
  state.sda = sda;
  state.scl = scl;
  delay(5);
}

String formatJSON(float val, int decimals = 1) {
  if (isnan(val)) return "null";
  return String(val, decimals);
}

bool pingI2C(TwoWire &bus, uint8_t addr) {
  bus.beginTransmission(addr);
  return (bus.endTransmission() == 0);
}

bool initSCD(SensirionI2cScd4x &sensor, TwoWire &bus, int sda, int scl, BusPinState &state) {
  selectI2CPins(bus, sda, scl, state);
  if (!pingI2C(bus, SCD40_I2C_ADDR_62)) return false;

  sensor.begin(bus, SCD40_I2C_ADDR_62);
  delay(30);

  // Stop any running measurement and wait the datasheet-required 500 ms
  sensor.stopPeriodicMeasurement();
  delay(500);

  // Soft-reset settings to default and wait 30 ms
  sensor.reinit();
  delay(30);

  // Verify communication before starting periodic mode
  uint64_t serialNum = 0;
  if (sensor.getSerialNumber(serialNum) != NO_ERROR) return false;
  if (sensor.startPeriodicMeasurement() != NO_ERROR) return false;

  return true;
}

// Reusable 5-state evaluator (OK, SUSPECT, MAINTENANCE REQUIRED, DEGRADED, FAULT)
String evaluatePairState(bool s1Valid, bool s2Valid, bool deviationDetected,
                         bool &disagreeFlag, unsigned long &disagreeStartTime) {
  if (s1Valid && s2Valid) {
    if (deviationDetected) {
      if (!disagreeFlag) {
        disagreeFlag = true;
        disagreeStartTime = millis();
      }
      if (millis() - disagreeStartTime >= LONG_TERM_THRESHOLD) {
        return "MAINTENANCE REQUIRED";
      }
      return "SUSPECT";
    } else {
      disagreeFlag = false;
      return "OK";
    }
  } else if (s1Valid || s2Valid) {
    disagreeFlag = false;
    return "DEGRADED";
  } else {
    disagreeFlag = false;
    return "FAULT";
  }
}

// ---------------------------------------------------------
// Web Server Callbacks
// ---------------------------------------------------------
void handleRoot() {
  server.send(200, "text/html", index_html);
}

void handleData() {
  String json = "{";
  // DHT22
  json += "\"t1\":" + formatJSON(dhtT1, 1) + ",\"h1\":" + formatJSON(dhtH1, 1) + ",";
  json += "\"t2\":" + formatJSON(dhtT2, 1) + ",\"h2\":" + formatJSON(dhtH2, 1) + ",";
  json += "\"fT\":" + formatJSON(finalDhtT, 1) + ",\"fH\":" + formatJSON(finalDhtH, 1) + ",";
  json += "\"dhtStat\":\"" + dhtStatus + "\",";

  // SGP30
  json += "\"v1\":" + formatJSON(sgpV1, 0) + ",\"c1\":" + formatJSON(sgpC1, 0) + ",";
  json += "\"v2\":" + formatJSON(sgpV2, 0) + ",\"c2\":" + formatJSON(sgpC2, 0) + ",";
  json += "\"fV\":" + formatJSON(finalSgpV, 0) + ",\"fC\":" + formatJSON(finalSgpC, 0) + ",";
  json += "\"sgpStat\":\"" + sgpStatus + "\",";

  // SCD40
  json += "\"sc1\":" + formatJSON(scdC1, 0) + ",\"st1\":" + formatJSON(scdT1, 1) + ",\"sh1\":" + formatJSON(scdH1, 1) + ",";
  json += "\"sc2\":" + formatJSON(scdC2, 0) + ",\"st2\":" + formatJSON(scdT2, 1) + ",\"sh2\":" + formatJSON(scdH2, 1) + ",";
  json += "\"fScdC\":" + formatJSON(finalScdC, 0) + ",\"fScdT\":" + formatJSON(finalScdT, 1) + ",\"fScdH\":" + formatJSON(finalScdH, 1) + ",";
  json += "\"scdStat\":\"" + scdStatus + "\"";
  json += "}";

  server.send(200, "application/json", json);
}

// ---------------------------------------------------------
// 1. DHT22 Redundancy Logic
// ---------------------------------------------------------
void updateDHT() {
  dhtT1 = dht1.readTemperature();
  dhtH1 = dht1.readHumidity();
  dhtT2 = dht2.readTemperature();
  dhtH2 = dht2.readHumidity();

  bool s1Valid = !isnan(dhtT1) && !isnan(dhtH1);
  bool s2Valid = !isnan(dhtT2) && !isnan(dhtH2);
  bool deviate = false;

  if (s1Valid && s2Valid) {
    finalDhtT = (dhtT1 + dhtT2) / 2.0f;
    finalDhtH = (dhtH1 + dhtH2) / 2.0f;
    deviate = (fabs(dhtT1 - dhtT2) > DHT_TEMP_LIMIT) || (fabs(dhtH1 - dhtH2) > DHT_HUM_LIMIT);
  } else if (s1Valid) {
    finalDhtT = dhtT1; finalDhtH = dhtH1;
  } else if (s2Valid) {
    finalDhtT = dhtT2; finalDhtH = dhtH2;
  } else {
    finalDhtT = NAN; finalDhtH = NAN;
  }

  dhtStatus = evaluatePairState(s1Valid, s2Valid, deviate, dhtDisagreeing, dhtDisagreeStart);

  Serial.println("\n[DHT22 CLIMATE]");
  Serial.printf("Status : %s\n", dhtStatus.c_str());
  Serial.printf("DHT1 (GPIO 15): %.1f C / %.1f %%  |  DHT2 (GPIO 16): %.1f C / %.1f %%\n", dhtT1, dhtH1, dhtT2, dhtH2);
  Serial.printf("Output : %.1f C / %.1f %%\n", finalDhtT, finalDhtH);
}

// ---------------------------------------------------------
// 2. SGP30 Redundancy Logic (Dedicated Pins + Hot-Replug)
// ---------------------------------------------------------
bool readSingleSGP(Adafruit_SGP30 &sensor, TwoWire &bus, int sda, int scl, BusPinState &state,
                   bool &connected, float &tvocOut, float &eco2Out) {
  selectI2CPins(bus, sda, scl, state);

  if (!connected) {
    if (pingI2C(bus, 0x58) && sensor.begin(&bus)) {
      connected = true;
    } else {
      tvocOut = NAN; eco2Out = NAN;
      return false;
    }
  }

  if (sensor.IAQmeasure()) {
    tvocOut = (float)sensor.TVOC;
    eco2Out = (float)sensor.eCO2;
    return true;
  } else {
    connected = false;
    tvocOut = NAN; eco2Out = NAN;
    return false;
  }
}

void updateSGP() {
  bool s1Valid = readSingleSGP(sgp1, I2CBus0, SGP1_SDA, SGP1_SCL, bus0State, sgp1Connected, sgpV1, sgpC1);
  bool s2Valid = readSingleSGP(sgp2, I2CBus1, SGP2_SDA, SGP2_SCL, bus1State, sgp2Connected, sgpV2, sgpC2);
  bool deviate = false;

  if (s1Valid && s2Valid) {
    finalSgpV = (sgpV1 + sgpV2) / 2.0f;
    finalSgpC = (sgpC1 + sgpC2) / 2.0f;
    deviate = (fabs(sgpV1 - sgpV2) > SGP_TVOC_LIMIT) || (fabs(sgpC1 - sgpC2) > SGP_ECO2_LIMIT);
  } else if (s1Valid) {
    finalSgpV = sgpV1; finalSgpC = sgpC1;
  } else if (s2Valid) {
    finalSgpV = sgpV2; finalSgpC = sgpC2;
  } else {
    finalSgpV = NAN; finalSgpC = NAN;
  }

  sgpStatus = evaluatePairState(s1Valid, s2Valid, deviate, sgpDisagreeing, sgpDisagreeStart);

  Serial.println("\n[SGP30 AIR QUALITY]");
  Serial.printf("Status : %s\n", sgpStatus.c_str());
  Serial.printf("SGP1 (4/5): %.0f ppb / %.0f ppm  |  SGP2 (6/7): %.0f ppb / %.0f ppm\n", sgpV1, sgpC1, sgpV2, sgpC2);
  Serial.printf("Output : %.0f ppb / %.0f ppm\n", finalSgpV, finalSgpC);
}

// ---------------------------------------------------------
// 3. SCD40 Redundancy Logic (Dedicated Pins + Hot-Replug)
// ---------------------------------------------------------
bool readSingleSCD(SensirionI2cScd4x &sensor, TwoWire &bus, int sda, int scl, BusPinState &state,
                   bool &connected, float &co2Out, float &tempOut, float &humOut) {
  selectI2CPins(bus, sda, scl, state);

  if (!connected) {
    if (initSCD(sensor, bus, sda, scl, state)) {
      connected = true;
    }
    co2Out = NAN; tempOut = NAN; humOut = NAN;
    return false; // Wait one 5-second cycle after (re)initialization
  }

  bool dataReady = false;
  if (sensor.getDataReadyStatus(dataReady) != NO_ERROR) {
    connected = false;
    co2Out = NAN; tempOut = NAN; humOut = NAN;
    return false;
  }

  if (!dataReady) {
    return !isnan(co2Out); // Retain last valid reading until next 5s tick
  }

  uint16_t rawCo2 = 0;
  float rawTemp = 0.0f, rawHum = 0.0f;
  if (sensor.readMeasurement(rawCo2, rawTemp, rawHum) != NO_ERROR) {
    connected = false;
    co2Out = NAN; tempOut = NAN; humOut = NAN;
    return false;
  }

  if (rawCo2 == 0) {
    return !isnan(co2Out); // Skip invalid startup sample
  }

  co2Out  = (float)rawCo2;
  tempOut = rawTemp;
  humOut  = rawHum;
  return true;
}

void updateSCD() {
  bool s1Valid = readSingleSCD(scd1, I2CBus0, SCD1_SDA, SCD1_SCL, bus0State, scd1Connected, scdC1, scdT1, scdH1);
  bool s2Valid = readSingleSCD(scd2, I2CBus1, SCD2_SDA, SCD2_SCL, bus1State, scd2Connected, scdC2, scdT2, scdH2);
  bool deviate = false;

  if (s1Valid && s2Valid) {
    finalScdC = (scdC1 + scdC2) / 2.0f;
    finalScdT = (scdT1 + scdT2) / 2.0f;
    finalScdH = (scdH1 + scdH2) / 2.0f;
    deviate = (fabs(scdC1 - scdC2) > SCD_CO2_LIMIT) ||
              (fabs(scdT1 - scdT2) > SCD_TEMP_LIMIT) ||
              (fabs(scdH1 - scdH2) > SCD_HUM_LIMIT);
  } else if (s1Valid) {
    finalScdC = scdC1; finalScdT = scdT1; finalScdH = scdH1;
  } else if (s2Valid) {
    finalScdC = scdC2; finalScdT = scdT2; finalScdH = scdH2;
  } else {
    finalScdC = NAN; finalScdT = NAN; finalScdH = NAN;
  }

  scdStatus = evaluatePairState(s1Valid, s2Valid, deviate, scdDisagreeing, scdDisagreeStart);

  Serial.println("\n[SCD40 CO2 & CLIMATE]");
  Serial.printf("Status : %s\n", scdStatus.c_str());
  Serial.printf("SCD1 (8/9)   : %.0f ppm / %.1f C / %.1f %%\n", scdC1, scdT1, scdH1);
  Serial.printf("SCD2 (10/11) : %.0f ppm / %.1f C / %.1f %%\n", scdC2, scdT2, scdH2);
  Serial.printf("Output       : %.0f ppm / %.1f C / %.1f %%\n", finalScdC, finalScdT, finalScdH);
}

// ---------------------------------------------------------
// Setup & Loop
// ---------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(1000);

  // Set all I2C pins HIGH initially so idle buses stay quiet during boot
  pinMode(SGP1_SDA, INPUT_PULLUP); pinMode(SGP1_SCL, INPUT_PULLUP);
  pinMode(SGP2_SDA, INPUT_PULLUP); pinMode(SGP2_SCL, INPUT_PULLUP);
  pinMode(SCD1_SDA, INPUT_PULLUP); pinMode(SCD1_SCL, INPUT_PULLUP);
  pinMode(SCD2_SDA, INPUT_PULLUP); pinMode(SCD2_SCL, INPUT_PULLUP);

  // 1. Initialize DHT22 pair
  dht1.begin();
  dht2.begin();

  // 2. Initialize SGP30 pair on GPIO 4/5 and GPIO 6/7
  selectI2CPins(I2CBus0, SGP1_SDA, SGP1_SCL, bus0State);
  sgp1Connected = pingI2C(I2CBus0, 0x58) && sgp1.begin(&I2CBus0);

  selectI2CPins(I2CBus1, SGP2_SDA, SGP2_SCL, bus1State);
  sgp2Connected = pingI2C(I2CBus1, 0x58) && sgp2.begin(&I2CBus1);

  Serial.printf("SGP30 #1 (GPIO 4/5)  : %s\n", sgp1Connected ? "FOUND" : "NOT FOUND");
  Serial.printf("SGP30 #2 (GPIO 6/7)  : %s\n", sgp2Connected ? "FOUND" : "NOT FOUND");

  // 3. Initialize SCD40 pair on GPIO 8/9 and GPIO 10/11
  scd1Connected = initSCD(scd1, I2CBus0, SCD1_SDA, SCD1_SCL, bus0State);
  delay(500);
  scd2Connected = initSCD(scd2, I2CBus1, SCD2_SDA, SCD2_SCL, bus1State);

  Serial.printf("SCD40 #1 (GPIO 8/9)  : %s\n", scd1Connected ? "FOUND" : "NOT FOUND");
  Serial.printf("SCD40 #2 (GPIO 10/11): %s\n", scd2Connected ? "FOUND" : "NOT FOUND");

  // 4. Start Wi-Fi Access Point & Web Server
  WiFi.softAP(ssid, password);
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.begin();

  // Start SCD40 timer from now so first read happens after the 5s warmup completes
  prevMillisSCD = millis();

  Serial.print("Dashboard live at http://");
  Serial.println(WiFi.softAPIP());
}

void loop() {
  server.handleClient();
  unsigned long now = millis();

  if (now - prevMillisSGP >= intervalSGP) {
    prevMillisSGP = now;
    updateSGP();
  }

  if (now - prevMillisDHT >= intervalDHT) {
    prevMillisDHT = now;
    updateDHT();
  }

  if (now - prevMillisSCD >= intervalSCD) {
    prevMillisSCD = now;
    updateSCD();
  }
}

