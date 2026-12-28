// e32bridge.ino : the LilyGO TTGO LoRa for Arduino Uno (ATmega328P, SX1278 433 MHz) talking to Ebyte E32 modules
// (E32-TTL-100 / 433T20D) in transparent mode, both ways, over USB serial at 57600 8N1:
//  - bytes written to the USB port go out as E32 packets (up to 58 data bytes each), which any E32 on the
//    same channel, air rate and FEC setting writes out of its serial port;
//  - each E32 packet heard is decoded and its data bytes written to the USB port.
// Half duplex: it listens whenever it isn't sending.
//
// The E32's air format, worked out 11 Dec 2026 (an E32 V4.4 firmware, address 0, transparent):
//   LoRa on 410+channel MHz, CR 4/5, sync word 0x12, explicit header, no LoRa CRC, low data rate optimise ON;
//   air rate 0.3k = SF12/125 kHz, 1.2k = SF11/250 kHz (others not yet measured).
//   Packet: [len (bit 7: run-length (value,count) pairs), h, addr hi, addr lo, data[len] XOR K, check], where
//   K = ((h + 0x99) XOR 0x03) & 0xFF and the check makes the sum of all these bytes 0 mod 256.
//   h is about 0x1A*len - 0x19 (the E32's own varies a little with the data; it only sets K).
//   FEC on: every bit of that sent twice (1 = "10", 0 = "01", MSB first), then 2 more bytes (a CRC not yet
//   worked out, so with FEC on this only receives).
// Commands (a text line starting "#E32 " when nothing is waiting to be sent; not sent on the air): "#E32 STAT",
// "#E32 AIR sf bw ch fec" (bw code 7 = 125 kHz, 8 = 250, 9 = 500; fec 0/1), "#E32 PWR dbm" (2..17). Anything else
// starting '#' is data.
#include <SPI.h>
const uint8_t NSS = 10, RST = 9;
uint8_t SF = 11, BW = 8, CH = 23, FEC = 0, PWR = 14;   // 14 dBm (25 mW): 17 hung the board on long sends (USB supply?)
unsigned long nGood = 0, nBad = 0, nBytes = 0, nSent = 0, nSentBytes = 0, nDropped = 0;
uint8_t rd(uint8_t a) { digitalWrite(NSS, LOW); SPI.transfer(a & 0x7F); uint8_t v = SPI.transfer(0); digitalWrite(NSS, HIGH); return v; }
void wr(uint8_t a, uint8_t v) { digitalWrite(NSS, LOW); SPI.transfer(a | 0x80); SPI.transfer(v); digitalWrite(NSS, HIGH); }
void mode(uint8_t m) { wr(0x01, 0x80 | m); }
void radio() {
  mode(0); delay(5); mode(1);
  uint32_t frf = (uint32_t)((410.0 + CH) * 1e6 / 61.03515625 + 0.5);
  wr(0x06, frf >> 16); wr(0x07, frf >> 8); wr(0x08, frf);
  wr(0x0C, 0x23);
  wr(0x09, 0x80 | (PWR - 2));                // PA_BOOST, PWR dBm
  wr(0x1D, (BW << 4) | (1 << 1));            // CR 4/5, explicit header
  wr(0x1E, (SF << 4) | 0x03);                // no CRC
  wr(0x1F, 0xFF);
  wr(0x26, 0x04 | 0x08);                     // AGC, low data rate optimise on (as the E32)
  wr(0x31, (rd(0x31) & 0xF8) | 0x03); wr(0x37, 0x0A);
  wr(0x39, 0x12);
  wr(0x20, 0); wr(0x21, 8);
  wr(0x0F, 0); wr(0x0E, 0);
  wr(0x12, 0xFF); mode(5);
}
// ---- receiving
uint8_t buf[136], dec[68];
bool man(uint8_t n) {
  for (uint8_t i = 0; i < n / 2; i++) {
    uint16_t w = ((uint16_t)buf[2 * i] << 8) | buf[2 * i + 1]; uint8_t v = 0;
    for (int8_t k = 14; k >= 0; k -= 2) { uint8_t pr = (w >> k) & 3; if (pr == 2) v = (v << 1) | 1; else if (pr == 1) v <<= 1; else return false; }
    dec[i] = v;
  }
  return true;
}
void packet() {
  uint8_t n = rd(0x13), at = rd(0x10);
  if (n > sizeof(buf)) { nBad++; return; }
  wr(0x0D, at); for (uint8_t i = 0; i < n; i++) buf[i] = rd(0x00);
  uint8_t m;
  if (FEC) { if (n < 12 || (n & 1)) { nBad++; return; } m = (n - 2) / 2; if (!man(n - 2)) { nBad++; return; } }
  else { if (n < 6 || n > sizeof(dec)) { nBad++; return; } m = n; memcpy(dec, buf, n); }
  uint8_t L = dec[0] & 0x7F, rle = dec[0] & 0x80;
  if ((uint16_t)L + 5 != m) { nBad++; return; }
  uint8_t s = 0; for (uint8_t i = 0; i < m; i++) s += dec[i];
  if (s) { nBad++; return; }
  uint8_t K = ((dec[1] + 0x99) ^ 0x03) & 0xFF;
  if (rle) {
    for (uint8_t i = 0; i + 1 < L; i += 2) { uint8_t v = dec[4 + i] ^ K, c = dec[5 + i] ^ K; for (uint8_t j = 0; j < c; j++) Serial.write(v); nBytes += c; }
  } else {
    for (uint8_t i = 0; i < L; i++) Serial.write(dec[4 + i] ^ K);
    nBytes += L;
  }
  nGood++;
}
// ---- sending: a ring of bytes from USB, sent 58 at a time (or what there is after a short pause)
const uint16_t QN = 512; uint8_t q[QN]; uint16_t qh = 0, qt = 0;
uint16_t qlen() { return (uint16_t)(qh - qt + QN) % QN; }
bool sending = false; unsigned long lastIn = 0, sentAt = 0, busySince = 0, nStuck = 0, nLost = 0;
uint8_t txb[64], txn = 0, tries = 0; unsigned long txLimit = 3000;
// the packet's air time (ms), for the time a send may take
const uint16_t BWX10[] = {78, 104, 156, 208, 313, 417, 625, 1250, 2500, 5000};
unsigned long airMs(uint8_t n) {
  unsigned long tsx = (10000UL << SF) / BWX10[BW];   // the symbol time in microseconds
  float ts = tsx / 1000.0;
  long k = 8L * n - 4L * SF + 28 + 0 - 0;  // explicit header, no CRC
  long sym = 8 + max(0L, (k + 4L * (SF - 2) - 1) / (4L * (SF - 2))) * 5;
  return (unsigned long)((sym + 12.25) * ts) + 1;
}
void startSend() {
  mode(1); delay(1); wr(0x0E, 0); wr(0x0D, 0);
  for (uint8_t i = 0; i < txn; i++) wr(0x00, txb[i]);
  wr(0x22, txn);
  wr(0x12, 0xFF); mode(3); sending = true; sentAt = millis(); txLimit = 2 * airMs(txn) + 500;
}
void sendPacket() {
  uint8_t L = qlen() > 58 ? 58 : qlen();
  uint8_t h = (uint8_t)(0x1A * L - 0x19), K = ((h + 0x99) ^ 0x03) & 0xFF;
  uint8_t s = L + h;
  txb[0] = L; txb[1] = h; txb[2] = 0; txb[3] = 0;
  for (uint8_t i = 0; i < L; i++) { uint8_t v = q[qt] ^ K; qt = (qt + 1) % QN; s += v; txb[4 + i] = v; }
  txb[4 + L] = (uint8_t)(0 - s); txn = L + 5; tries = 0;
  startSend();
  nSent++; nSentBytes += L;
}
char line[40]; uint8_t ln = 0; bool inLine = false;
void command() {
  if (!strncmp(line, "#E32 STAT", 9)) {
    Serial.print(F("\n#e32bridge rx good ")); Serial.print(nGood); Serial.print(F(" bad ")); Serial.print(nBad); Serial.print(F(" bytes ")); Serial.print(nBytes);
    Serial.print(F(" tx packets ")); Serial.print(nSent); Serial.print(F(" bytes ")); Serial.print(nSentBytes); Serial.print(F(" dropped ")); Serial.print(nDropped); Serial.print(F(" resent ")); Serial.print(nStuck); Serial.print(F(" lost ")); Serial.print(nLost);
    Serial.print(F(" sf ")); Serial.print(SF); Serial.print(F(" bw ")); Serial.print(BW); Serial.print(F(" ch ")); Serial.print(CH); Serial.print(F(" fec ")); Serial.print(FEC);
    Serial.print(F(" pwr ")); Serial.println(PWR);
  } else if (!strncmp(line, "#E32 AIR ", 9)) {
    char *p = line + 9; SF = strtol(p, &p, 0); BW = strtol(p, &p, 0); CH = strtol(p, &p, 0); FEC = strtol(p, &p, 0); radio();
    Serial.println(F("\n#e32bridge air set"));
  } else if (!strncmp(line, "#E32 PWR ", 9)) {
    PWR = constrain(atoi(line + 9), 2, 17); radio(); Serial.println(F("\n#e32bridge power set"));
  }
}
void setup() {
  Serial.begin(57600);
  pinMode(NSS, OUTPUT); digitalWrite(NSS, HIGH);
  pinMode(RST, OUTPUT); digitalWrite(RST, LOW); delay(10); digitalWrite(RST, HIGH); delay(10);
  SPI.begin();
  radio();
}
void loop() {
  // USB in: '#' at the start of a line begins a command (not sent); everything else is queued for the air
  while (Serial.available()) {
    uint8_t c = Serial.read(); lastIn = millis();
    if (inLine) {
      if (c == '\n' || c == '\r') { line[ln] = 0; command(); inLine = false; ln = 0; continue; }
      if (ln < sizeof(line) - 1) line[ln++] = c;
      static const char pre[] = "#E32 ";
      if (ln <= 5 && line[ln - 1] != pre[ln - 1]) {   // not a command: what was held back is data
        for (uint8_t i = 0; i < ln; i++) if (qlen() < QN - 1) { q[qh] = line[i]; qh = (qh + 1) % QN; } else nDropped++;
        inLine = false; ln = 0;
      }
      continue;
    }
    if (c == '#' && qlen() == 0 && !sending) { inLine = true; line[0] = c; ln = 1; continue; }
    if (qlen() < QN - 1) { q[qh] = c; qh = (qh + 1) % QN; } else nDropped++;
  }
  uint8_t f = rd(0x12);
  if (sending) {
    // (TxDone; or a send that never finished: the radio set up again and the packet sent again, twice at most)
    if (f & 0x08) { wr(0x12, 0xFF); sending = false; mode(5); }
    else if (millis() - sentAt > txLimit) { nStuck++; sending = false; radio(); if (++tries <= 2) startSend(); else nLost++; }
    return;
  }
  if (f & 0x40) { wr(0x12, 0xFF); packet(); }
  else if (f) wr(0x12, f & ~0x40);
  // send when 58 bytes wait, or after 20 ms with nothing more coming (as the E32 does after its UART goes quiet)
  // (not while a packet is coming in: sync found or a valid header; for at most 1 s)
  if (qlen() >= 58 || (qlen() > 0 && millis() - lastIn > 20)) {
    if (!(rd(0x18) & 0x0A)) { busySince = 0; sendPacket(); }
    else if (!busySince) busySince = millis();
    else if (millis() - busySince > 1000) { busySince = 0; sendPacket(); }
  }
}
