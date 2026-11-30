// IoT ECG monitor: AD8232 + nanoESP32-C6 (Web Page + Serial Plotter)
// Board: ESP32C6 Dev Module, Arduino-ESP32 core 3.x
#include <WiFi.h>
#include <WebServer.h>

const char* AP_SSID = "ECG_Monitor";   // Wi-Fi network created by the ESP32-C6
const char* AP_PASS = "12345678";      // Password (must be at least 8 characters)

// Pins (silkscreen numbers on the nanoESP32-C6)
const int ECG_PIN  = 2;    // AD8232 OUTPUT  (GPIO2 = ADC1_CH2)
const int LO_PLUS  = 20;   // AD8232 LO+
const int LO_MINUS = 21;   // AD8232 LO-

const unsigned long SAMPLE_US = 4000;  // 250 Hz
const int BUF = 500;                   // 2 seconds of data
const float MIN_AMP = 8.0;             // detects both weak (10+) and chest (200+) R-peaks

WebServer server(80);
int16_t buf[BUF];
uint32_t head = 0;
unsigned long lastSample = 0, lastBeat = 0;
int bpm = 0;
int lastRaw = 0;
bool leadOff = false;

// 5-point moving average (50 Hz & 100 Hz mains notch at 250 Hz sampling)
int ma[5] = {0}, maIdx = 0;
long maSum = 0;

// 2nd-order Butterworth High-Pass Filter (fc = 1.2 Hz @ 250 Hz Fs)
const float HP_B0 =  0.97889992f;
const float HP_B1 = -1.95779985f;
const float HP_B2 =  0.97889992f;
const float HP_A1 = -1.95735459f;
const float HP_A2 =  0.95824511f;
float hpX1 = 0, hpX2 = 0, hpY1 = 0, hpY2 = 0;
bool filterInit = false;

// Adaptive beat detector state
float peakEnv = 0, noiseEnv = 0, prevA = 0;
unsigned long rr[4] = {0};
int rrCount = 0, rrIdx = 0;

const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta name=viewport content="width=device-width,initial-scale=1">
<title>IoT ECG Monitor</title></head>
<body style="font-family:sans-serif;background:#111;color:#eee;text-align:center">
<h2>IoT ECG Monitor</h2><h3 id=s>...</h3><p id=d style="color:#888;font-size:14px"></p>
<canvas id=c width=800 height=300 style="background:#000;max-width:100%"></canvas>
<script>
async function t(){try{
 const r=await fetch('/data');const d=await r.json();
 document.getElementById('s').textContent=d.leadoff
   ?'Electrodes not connected'
   :(d.bpm>0?'Heart rate: '+d.bpm+' BPM':'Heart rate: -- (waiting for clear R-peaks)');
 document.getElementById('d').textContent=
   'Signal P-P: '+d.p2p+' counts | Raw ADC: '+d.raw+' (unclipped target ~2048)';
 const v=d.v;let mn=Math.min(...v),mx=Math.max(...v);
 if(mx-mn<24){const m=(mx+mn)/2;mn=m-12;mx=m+12}
 const c=document.getElementById('c'),x=c.getContext('2d');
 x.clearRect(0,0,800,300);x.strokeStyle='#0f0';x.lineWidth=1.5;x.beginPath();
 v.forEach((y,i)=>{const px=i*800/v.length,py=290-(y-mn)*280/(mx-mn);i?x.lineTo(px,py):x.moveTo(px,py)});
 x.stroke();
}catch(e){}
setTimeout(t,300);}
t();
</script></body></html>
)rawliteral";

void handleRoot() { server.send_P(200, "text/html", PAGE); }

void handleData() {
  int16_t mn = 4095, mx = 0;
  String s;
  s.reserve(2850);
  s = "{\"leadoff\":";
  s += leadOff ? "true" : "false";
  s += ",\"bpm\":";
  s += bpm;
  s += ",\"raw\":";
  s += lastRaw;
  s += ",\"v\":[";
  for (int i = 0; i < BUF; i++) {
    int16_t val = buf[(head + i) % BUF];
    if (val < mn) mn = val;
    if (val > mx) mx = val;
    s += val;
    if (i < BUF - 1) s += ",";
  }
  s += "],\"p2p\":";
  s += (mx - mn);
  s += "}";
  server.send(200, "application/json", s);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(LO_PLUS, INPUT);
  pinMode(LO_MINUS, INPUT);

  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_AP);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.begin();
  lastSample = micros();
}

void loop() {
  server.handleClient();

  unsigned long nowUs = micros();
  if (nowUs - lastSample < SAMPLE_US) return;
  if (nowUs - lastSample > 4 * SAMPLE_US) lastSample = nowUs;
  else lastSample += SAMPLE_US;

  leadOff = (digitalRead(LO_PLUS) == HIGH) || (digitalRead(LO_MINUS) == HIGH);
  unsigned long now = millis();

  static uint8_t plotDiv = 0;

  if (leadOff) {
    filterInit = false;
    peakEnv = 0; noiseEnv = 0; prevA = 0;
    lastBeat = 0; rrCount = 0; bpm = 0;
    buf[head] = 2048;
    head = (head + 1) % BUF;
    if (++plotDiv >= 6) {
      plotDiv = 0;
      Serial.println(2048);  // Flat baseline in Serial Plotter when leads are off
    }
    return;
  }

  int raw = analogRead(ECG_PIN);
  lastRaw = raw;

  if (!filterInit) {
    for (int i = 0; i < 5; i++) ma[i] = raw;
    maSum = 5L * raw;
    hpX1 = hpX2 = (float)raw;
    hpY1 = hpY2 = 0.0f;
    filterInit = true;
  }

  // 5-point moving average (50 Hz & 100 Hz notch)
  maSum -= ma[maIdx];
  ma[maIdx] = raw;
  maSum += raw;
  maIdx = (maIdx + 1) % 5;
  float smooth = maSum / 5.0f;

  // 2nd-order Butterworth high-pass filter (removes breathing/motion wander)
  float hp = HP_B0 * smooth + HP_B1 * hpX1 + HP_B2 * hpX2 - HP_A1 * hpY1 - HP_A2 * hpY2;
  hpX2 = hpX1; hpX1 = smooth;
  hpY2 = hpY1; hpY1 = hp;

  int filteredVal = constrain((int)(hp + 2048), 0, 4095);
  buf[head] = filteredVal;
  head = (head + 1) % BUF;

  // Send every 6th sample (~42 Hz) so Arduino's 50-point Serial Plotter shows ~1.2s of ECG
  if (++plotDiv >= 6) {
    plotDiv = 0;
    Serial.println(filteredVal);
  }

  // Adaptive R-peak detection with SNR guard
  float a = fabsf(hp);
  float thr = fmaxf(MIN_AMP, fmaxf(noiseEnv * 3.5f, noiseEnv + 0.50f * (peakEnv - noiseEnv)));

  if (now > 3000 && a > thr && prevA <= thr && (now - lastBeat) > 320) {
    peakEnv = 0.75f * peakEnv + 0.25f * a;
    if (lastBeat != 0) {
      unsigned long iv = now - lastBeat;
      if (iv >= 320 && iv <= 2000) {
        rr[rrIdx] = iv;
        rrIdx = (rrIdx + 1) % 4;
        if (rrCount < 4) rrCount++;
        if (rrCount >= 2) {
          unsigned long sum = 0;
          for (int i = 0; i < rrCount; i++) sum += rr[i];
          bpm = 60000 / (sum / rrCount);
        }
      }
    }
    lastBeat = now;
  } else {
    noiseEnv = 0.98f * noiseEnv + 0.02f * fminf(a, thr);
    peakEnv *= 0.995f;
  }
  prevA = a;

  if (lastBeat != 0 && (now - lastBeat) > 2500) {
    bpm = 0;
    rrCount = 0;
    peakEnv = 0;
  }
}