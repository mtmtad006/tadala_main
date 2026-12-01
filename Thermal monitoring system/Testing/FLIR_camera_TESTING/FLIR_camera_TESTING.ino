#include <SPI.h>

const int PIN_SCK  = 6;
const int PIN_MISO = 2;
const int PIN_CS   = 10;
const uint32_t SPI_HZ = 20000000;   // datasheet max; try 10000000 if you see errors

const int PACKET_LEN   = 164;       // 4-byte header + 160-byte payload (Raw14)
const int PKTS_PER_SEG = 60;        // 60 packets per segment, 4 segments per frame

SPIClass lepSPI(FSPI);
uint8_t  txDummy[PACKET_LEN] = {0};
uint8_t  pkt[PACKET_LEN];
uint16_t segBuf[PKTS_PER_SEG][80];
uint16_t frame[120][160];           // 38,400 bytes

void resync() {
  digitalWrite(PIN_CS, HIGH);
  delay(200);                       // datasheet: CS high, clock idle for > 185 ms
}

void readPacket() {
  digitalWrite(PIN_CS, LOW);
  lepSPI.transferBytes(txDummy, pkt, PACKET_LEN);
  digitalWrite(PIN_CS, HIGH);
}

// Reads packets until segments 1..4 have arrived in order. Returns true on success.
bool captureFrame() {
  int expected = 0;     // next expected packet number within a segment
  int seg = 0;          // segment number, learned from packet 20
  int nextSeg = 1;      // next segment we want to store
  unsigned long t0 = millis();

  while (millis() - t0 < 3000) {
    readPacket();
    if ((pkt[0] & 0x0F) == 0x0F) {          // discard packet
      expected = 0;
      continue;
    }
    int n = pkt[1];                          // packet number 0-59
    if (n >= PKTS_PER_SEG) { resync(); expected = 0; nextSeg = 1; continue; }
    if (n != expected) {
      if (n != 0) { resync(); expected = 0; nextSeg = 1; continue; }  // out of order
      expected = 0;                          // fresh segment starting
    }

    for (int i = 0; i < 80; i++)
      segBuf[n][i] = ((uint16_t)pkt[4 + 2 * i] << 8) | pkt[5 + 2 * i];

    if (n == 20) seg = (pkt[0] >> 4) & 0x07; // TTT bits hold the segment number

    if (n == PKTS_PER_SEG - 1) {             // end of segment
      expected = 0;
      if (seg >= 1 && seg <= 4 && (seg == nextSeg || seg == 1)) {
        for (int r = 0; r < PKTS_PER_SEG; r++) {
          int row = (seg - 1) * 30 + r / 2;  // each packet is half a video line
          int col = (r % 2) * 80;
          for (int i = 0; i < 80; i++) frame[row][col + i] = segBuf[r][i];
        }
        nextSeg = seg + 1;
        if (nextSeg == 5) return true;       // all four segments stored
      } else {
        nextSeg = 1;                         // invalid segment (0) or out of order
      }
    } else {
      expected++;
    }
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  lepSPI.begin(PIN_SCK, PIN_MISO, -1, -1);   // MOSI and hardware CS unused
  lepSPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE3));
  delay(2000);                               // camera boot, plus start-up shutter calibration
  resync();
  Serial.println("Lepton VoSPI capture started");
}

void loop() {
  if (!captureFrame()) {
    Serial.println("No complete frame, resyncing");
    resync();
    return;
  }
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

                delay(2000);
}