#include <SPI.h>
#include <WiFi.h>
#include <WebServer.h>

// ---------- Settings ----------
const char* AP_NAME = "Lepton-Thermal";        // Wi-Fi network the ESP32 creates
const char* AP_PASS = "thermal123";            // must be 8+ characters
const unsigned long TEMP_INTERVAL_MS = 2000;   // delay between Serial Monitor readings

const int PIN_SCK  = 6;
const int PIN_MISO = 2;
const int PIN_CS   = 10;
const uint32_t SPI_HZ = 20000000;   // try 10000000 if you see errors

const int PACKET_LEN   = 164;
const int PKTS_PER_SEG = 60;

SPIClass lepSPI(FSPI);
WebServer server(80);

uint8_t  txDummy[PACKET_LEN] = {0};
uint8_t  pkt[PACKET_LEN];
uint16_t segBuf[PKTS_PER_SEG][80];
uint16_t frame[120][160];           // frame being captured
uint16_t latest[120][160];          // last complete frame, served to the browser
bool     haveFrame = false;
unsigned long lastPrint = 0;

// ---------- Web page (runs in your browser) ----------
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<title>Lepton Thermal</title>
<style>
  body { background:#111; color:#eee; font-family:sans-serif; text-align:center; margin:0; padding:16px; }
  canvas { width:800px; max-width:95vw; image-rendering:pixelated; border:1px solid #444; }
  #info { font-size:20px; margin-top:12px; }
</style>
</head>
<body>
<h2>Lepton thermal image</h2>
<canvas id="c" width="160" height="120"></canvas>
<div id="info">waiting for first frame...</div>
<script>
const W = 160, H = 120;
const TEMP_INTERVAL_MS = 2000;   // delay between temperature readings on the page
const FRAME_DELAY_MS   = 300;    // delay between image refreshes

const ctx = document.getElementById("c").getContext("2d");
const img = ctx.createImageData(W, H);
const info = document.getElementById("info");

// Simple "iron" palette: black -> purple -> red -> orange -> yellow -> white
const stops = [[0,0,0],[60,0,110],[190,30,60],[250,120,0],[255,220,40],[255,255,255]];
const lut = [];
for (let i = 0; i < 256; i++) {
  const p = i / 255 * (stops.length - 1);
  const k = Math.min(Math.floor(p), stops.length - 2);
  const f = p - k;
  lut.push(stops[k].map((v, j) => Math.round(v + (stops[k+1][j] - v) * f)));
}

let lastTemp = 0;

async function update() {
  try {
    const r = await fetch("/frame", { cache: "no-store" });
    if (r.ok) {
      const raw = new Uint16Array(await r.arrayBuffer());
      let mn = 65535, mx = 0;
      for (let i = 0; i < raw.length; i++) {
        if (raw[i] < mn) mn = raw[i];
        if (raw[i] > mx) mx = raw[i];
      }
      const span = Math.max(mx - mn, 50);          // at least 0.5 C range
      for (let i = 0; i < raw.length; i++) {
        const c = lut[Math.min(255, Math.round((raw[i] - mn) / span * 255))];
        img.data[i*4] = c[0]; img.data[i*4+1] = c[1]; img.data[i*4+2] = c[2]; img.data[i*4+3] = 255;
      }
      ctx.putImageData(img, 0, 0);

      // crosshair at centre
      ctx.strokeStyle = "white";
      ctx.beginPath();
      ctx.moveTo(W/2 - 4, H/2); ctx.lineTo(W/2 + 4, H/2);
      ctx.moveTo(W/2, H/2 - 4); ctx.lineTo(W/2, H/2 + 4);
      ctx.stroke();

      const now = Date.now();
      if (now - lastTemp >= TEMP_INTERVAL_MS) {
        lastTemp = now;
        const t = v => (v / 100 - 273.15).toFixed(1);
        info.textContent = "min " + t(mn) + "   max " + t(mx) + "   centre " + t(raw[60*W + 80]) + " °C";
      }
    }
  } catch (e) {
    info.textContent = "connection lost, retrying...";
  }
  setTimeout(update, FRAME_DELAY_MS);
}
update();
</script>
</body>
</html>
)rawliteral";

// ---------- Lepton capture ----------
void resync() {
  digitalWrite(PIN_CS, HIGH);
  delay(200);                       // datasheet: CS high, clock idle for > 185 ms
}

void readPacket() {
  digitalWrite(PIN_CS, LOW);
  lepSPI.transferBytes(txDummy, pkt, PACKET_LEN);
  digitalWrite(PIN_CS, HIGH);
}

bool captureFrame() {
  int expected = 0;
  int seg = 0;
  int nextSeg = 1;
  unsigned long t0 = millis();

  while (millis() - t0 < 3000) {
    readPacket();
    if ((pkt[0] & 0x0F) == 0x0F) {          // discard packet
      expected = 0;
      continue;
    }
    int n = pkt[1];
    if (n >= PKTS_PER_SEG) { resync(); expected = 0; nextSeg = 1; continue; }
    if (n != expected) {
      if (n != 0) { resync(); expected = 0; nextSeg = 1; continue; }
      expected = 0;
    }

    for (int i = 0; i < 80; i++)
      segBuf[n][i] = ((uint16_t)pkt[4 + 2 * i] << 8) | pkt[5 + 2 * i];

    if (n == 20) seg = (pkt[0] >> 4) & 0x07;

    if (n == PKTS_PER_SEG - 1) {
      expected = 0;
      if (seg >= 1 && seg <= 4 && (seg == nextSeg || seg == 1)) {
        for (int r = 0; r < PKTS_PER_SEG; r++) {
          int row = (seg - 1) * 30 + r / 2;
          int col = (r % 2) * 80;
          for (int i = 0; i < 80; i++) frame[row][col + i] = segBuf[r][i];
        }
        nextSeg = seg + 1;
        if (nextSeg == 5) return true;
      } else {
        nextSeg = 1;
      }
    } else {
      expected++;
    }
  }
  return false;
}

// ---------- Web handlers ----------
void handleRoot() {
  server.send_P(200, "text/html", PAGE);
}

void handleFrame() {
  if (!haveFrame) {
    server.send(503, "text/plain", "no frame yet");
    return;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "application/octet-stream", (const char*)latest, sizeof(latest));
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  lepSPI.begin(PIN_SCK, PIN_MISO, -1, -1);
  lepSPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE3));

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_NAME, AP_PASS);
  Serial.println();
  Serial.print("Join Wi-Fi '");
  Serial.print(AP_NAME);
  Serial.print("', then open http://");
  Serial.println(WiFi.softAPIP());               // normally 192.168.4.1

  server.on("/", handleRoot);
  server.on("/frame", handleFrame);
  server.begin();

  delay(2000);                              // camera boot and start-up shutter calibration
  resync();
}

void loop() {
  server.handleClient();

  if (!captureFrame()) {
    resync();
    return;
  }
  memcpy(latest, frame, sizeof(frame));
  haveFrame = true;

  if (millis() - lastPrint >= TEMP_INTERVAL_MS) {
    lastPrint = millis();
    uint16_t mn = 0xFFFF, mx = 0;
    for (int r = 0; r < 120; r++)
      for (int c = 0; c < 160; c++) {
        uint16_t v = frame[r][c];
        if (v < mn) mn = v;
        if (v > mx) mx = v;
      }
    Serial.printf("min %.2f C  max %.2f C  centre %.2f C\n",
                  mn / 100.0f - 273.15f, mx / 100.0f - 273.15f,
                  frame[60][80] / 100.0f - 273.15f);
  }
}