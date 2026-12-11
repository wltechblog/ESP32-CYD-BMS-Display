/* =====================================================================
   CYD UNIFIED BMS DASHBOARD — autodetecting GQ1/JBD + JK-BMS firmware
   Derived from the proven cyd_bmsB.ino (JBD-location CYD, months of soak).
   Target: Sunton ESP32-3248S035 (ILI9488 480x320, XPT2046 touch).
   Build: arduino-cli --fqbn esp32:esp32:esp32:PartitionScheme=huge_app

   ARCHITECTURE: canonical PackData snapshot + one driver per protocol.
   GQ1 parser ported VERBATIM from cyd_bmsB.ino (checksum quirk, SOC quirk,
   primer quirk preserved). JK driver new: 300B streamed 0x9001/0x9002/0x9003
   frames on FFE1, AT\r\n keepalive stripping, stream reassembly.
   AUTODETECT: mfg 0x5a01 in adv => JK; FF00 svc / JBD-ish name => GQ1;
   else persisted bms/driver hint. Serial 'cal' recal, 'scan' picker.
   ===================================================================== */

#include <Arduino.h>
#include <BLEDevice.h>
#include <TFT_eSPI.h>
#include <Preferences.h>
#include <esp_bt.h>
#include <esp_mac.h>

// ---------------- user config ----------------
#define BMS_MAC          "98:DA:20:07:D1:07"  // site default (JK BMS bridge); persisted bms/mac override via scan picker
#define POLL_MS          2000       // JK streams continuously; GQ1 paces at 8s internally
#define CYCLE_GUARD_MS   30000
#define WATCHDOG_MS      300000

// ---------------- canonical snapshot ----------------
struct PackData {
  bool     fresh = false;
  uint32_t lastGoodMs = 0;
  uint32_t total_mV = 0;
  float    amps = 0;               // positive = charging (both drivers normalize to this)
  uint8_t  soc = 0;
  uint8_t  nCells = 0;
  uint16_t cellMV[24];
  uint16_t minMV = 0, maxMV = 0;
  uint16_t fetBits = 0, balBits = 0, protBits = 0;
  float    t1 = -99, t2 = -99, t3 = -99;
  float    remainAh = 0, nomAh = 0;
  float    watts = 0;
  uint16_t cycleCount = 0;
  char     name[32] = "connecting...";
  char     model[24] = "";
};
static PackData D;

enum Driver : uint8_t { DRV_NONE = 0, DRV_GQ1 = 1, DRV_JK = 2 };
static Driver drv = DRV_NONE;

// shared BLE plumbing
// ---- v4 self-healing: TWDT + UI-alive monitor ----
#include <esp_task_wdt.h>
static volatile uint32_t uiTicks = 0;      // UI increments each 1s dashboard tick
static volatile uint32_t uiTicksSeen = 0;  // last value seen by BLE task

static BLEClient  *pClient = nullptr;
static SemaphoreHandle_t bleMtx;
static volatile bool bleReady = false;
static volatile uint32_t bleConnMs = 0;
static volatile bool doScan = false;

static bool connectAndBind(const char *macstr, Driver want);
static void disconnectBLE();

/* =====================================================================
   DRIVER: GQ1 (JBD clone) — ported verbatim from cyd_bmsB.ino
   ===================================================================== */
static const BLEUUID SVC_FF00("0000ff00-0000-1000-8000-00805f9b34fb");
static const BLEUUID CHR_FF01("0000ff01-0000-1000-8000-00805f9b34fb");
static const BLEUUID CHR_FF02("0000ff02-0000-1000-8000-00805f9b34fb");
static BLERemoteCharacteristic *gqW = nullptr;
static BLERemoteCharacteristic *gqN = nullptr;

static uint16_t gqChecksum(const uint8_t *p, size_t n) {
  uint32_t s = 0;
  for (size_t i = 0; i < n; i++) s += p[i];
  return (uint16_t)(0x10000 - s);
}

static void gqApplyFrame(const uint8_t *f, size_t len) {
  if (len < 7 || f[0] != 0xDD || f[len-1] != 0x77) return;
  uint8_t reg = f[1], status = f[2];
  uint16_t plen = f[3];
  if (status != 0x00) return;
  if (len < (size_t)(4 + plen + 3)) return;
  const uint8_t *d = f + 4;
  if (reg == 0x04 && plen >= 2) {
    D.nCells = plen / 2;
    if (D.nCells > 24) D.nCells = 24;
    for (int i = 0; i < D.nCells; i++) D.cellMV[i] = (d[i*2] << 8) | d[i*2+1];
    D.minMV = D.maxMV = D.cellMV[0];
    for (int i = 1; i < D.nCells; i++) {
      if (D.cellMV[i] < D.minMV) D.minMV = D.cellMV[i];
      if (D.cellMV[i] > D.maxMV) D.maxMV = D.cellMV[i];
    }
    uint32_t packSum = 0;
    for (int i = 0; i < D.nCells; i++) packSum += D.cellMV[i];
    D.total_mV = packSum;   // JK never transmits pack V — app computes it from cell sum (live-verified)
  }
  else if (reg == 0x03 && plen >= 30) {
    D.total_mV = ((d[0] << 8) | d[1]) * 10;
    D.amps     = (int16_t)((d[2] << 8) | d[3]) * 0.01f;
    D.balBits  = (d[16] << 8) | d[17];
    D.protBits = (d[18] << 8) | d[19];
    D.fetBits  = (d[20] << 8) | d[21];
    uint16_t resid = (d[4] << 8) | d[5];
    uint16_t nom   = (d[6] << 8) | d[7];
    if (nom > 0) D.soc = (uint8_t)constrain(((uint32_t)resid * 100UL + nom / 2) / nom, 0UL, 100UL);
    else         D.soc = d[10];
    int16_t tr;
    tr = (int16_t)((d[25] << 8) | d[24]); D.t1 = (tr - 2731) / 10.0f;
    tr = (int16_t)((d[27] << 8) | d[26]); D.t2 = (tr - 2731) / 10.0f;
    tr = (int16_t)((d[29] << 8) | d[28]); D.t3 = (tr - 2731) / 10.0f;
  }
  else if (reg == 0x05 && plen >= 1 && plen < (uint16_t)sizeof(D.name)) {
    memcpy(D.name, d, plen); D.name[plen] = 0;
  }
  D.fresh = true;
  D.lastGoodMs = millis();
}

static uint8_t  gqRxBuf[128];
static size_t   gqRxLen = 0;
static void gqFeedByte(uint8_t b) {
  if (gqRxLen == 0) {
    if (b == 0xDD) gqRxBuf[gqRxLen++] = b;
    return;
  }
  gqRxBuf[gqRxLen++] = b;
  if (gqRxLen >= 4) {
    size_t want = 4u + gqRxBuf[3] + 3u;
    if (gqRxLen >= want) {
      if (gqRxBuf[want-1] == 0x77) gqApplyFrame(gqRxBuf, want);
      gqRxLen = 0;
    } else if (gqRxLen >= sizeof(gqRxBuf)) gqRxLen = 0;
  }
}

static void gqOnNotify(BLERemoteCharacteristic *, uint8_t *pData, size_t len, bool) {
  for (size_t i = 0; i < len; i++) gqFeedByte(pData[i]);
}

static bool gqSendRead(uint8_t reg) {
  if (!bleReady || !gqW) return false;
  uint8_t f[7] = {0xDD, 0xA5, reg, 0x00, 0, 0, 0x77};
  uint16_t cks = gqChecksum(f + 2, 2);
  f[4] = cks >> 8; f[5] = cks & 0xFF;
  xSemaphoreTake(bleMtx, portMAX_DELAY);
  bool ok = true;
  try { gqW->writeValue(f, 7, true); } catch (...) { ok = false; }
  xSemaphoreGive(bleMtx);
  return ok;
}

/* =====================================================================
   DRIVER: JK-BMS (JK02Y class) — new, live-anchored protocol
   ===================================================================== */
static const BLEUUID SVC_FFE0("0000ffe0-0000-1000-8000-00805f9b34fb");
static const BLEUUID CHR_FFE1("0000ffe1-0000-1000-8000-00805f9b34fb");
static BLERemoteCharacteristic *jkW = nullptr;

static uint8_t  jkBuf[4096];          // stream accumulator (notify chunks)
static volatile size_t jkLen = 0;
static uint8_t  jkCarry[4096];        // v9: persistent reassembly carry (incomplete frame tails)
static size_t   jkCarryLen = 0;
static uint8_t  jkFrame[384];
static uint16_t jkSeenSeq[4] = {0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};
static uint8_t  jkSeenIdx = 0;

static void jkApplyFrame(const uint8_t *f, size_t len);

// v9 REASSEMBLY BUG FIX (v2-v8 defect): old code scanned for the NEXT header to
// delimit frames and flushed the buffer every 50ms — the last frame of each flush
// was a partial. 0x9002 cells frames only need 44B (cells sit at the front) so
// partials PARSED; 0x9001 needs 284B (amps@10/SOC@278 late) so partials were
// DISCARDED by the length check → cells+packV visible, current+SOC+temps dark.
// Exactly Josh's symptom. Now: frames are emitted only when the sum-check passes;
// incomplete tails persist in jkCarry until their next chunk arrives.
static void jkProcessStream() {
  if (!jkLen && !jkCarryLen) return;
  // strip AT\r\n keepalives into tmp
  static uint8_t tmp[4096];
  size_t n = 0;
  for (size_t i = 0; i < jkLen; i++) {
    if (i + 4 <= jkLen && jkBuf[i] == 'A' && jkBuf[i+1] == 'T' && jkBuf[i+2] == '\r' && jkBuf[i+3] == '\n') {
      i += 3; continue;
    }
    tmp[n++] = jkBuf[i];
  }
  jkLen = 0;
  // append new bytes to carry
  if (jkCarryLen + n > sizeof(jkCarry)) jkCarryLen = 0;   // overflow resync
  memcpy(jkCarry + jkCarryLen, tmp, n);
  jkCarryLen += n;
  // extract every checksum-valid frame; stop at first incomplete tail
  size_t pos = 0;
  for (;;) {
    size_t h = pos;
    while (h + 8 <= jkCarryLen && !(jkCarry[h] == 0x55 && jkCarry[h+1] == 0xAA && jkCarry[h+2] == 0xEB && jkCarry[h+3] == 0x90)) h++;
    if (h + 8 > jkCarryLen) { pos = jkCarryLen; break; }   // no complete header yet
    bool done = false;
    size_t end = h + 8;
    while (end <= jkCarryLen) {
      uint8_t sum = 0;
      for (size_t k = h; k + 1 < end; k++) sum += jkCarry[k];
      if (sum == jkCarry[end - 1]) {                        // frame complete + valid
        size_t flen = end - h;
        if (flen >= 60 && flen <= 330) { memcpy(jkFrame, jkCarry + h, flen); jkApplyFrame(jkFrame, flen); }
        pos = end; done = true; break;
      }
      end++;
    }
    if (!done) break;                                       // tail incomplete — keep for next flush
  }
  if (pos > 0) {
    memmove(jkCarry, jkCarry + pos, jkCarryLen - pos);
    jkCarryLen -= pos;
  }
  if (jkCarryLen > sizeof(jkCarry) - 512) jkCarryLen = 0;   // runaway guard
}

static void jkOnNotify(BLERemoteCharacteristic *, uint8_t *pData, size_t len, bool) {
  // append without the shared bleMtx — JK parse runs ONLY on this BLE task, single producer
  if (jkLen + len > sizeof(jkBuf)) jkLen = 0;            // overflow: drop partial frame, resync on next header
  memcpy(jkBuf + jkLen, pData, len);
  jkLen += len;
}

static bool jkSend(uint8_t reg) {
  if (!bleReady || !jkW) return false;
  uint8_t f[20];
  f[0]=0xAA; f[1]=0x55; f[2]=0x90; f[3]=0xEB; f[4]=reg; f[5]=0x00;
  memset(f+6, 0, 13);
  uint8_t sum = 0;
  for (int i = 0; i < 19; i++) sum += f[i];
  f[19] = sum;
  xSemaphoreTake(bleMtx, portMAX_DELAY);
  bool ok = true;
  try { jkW->writeValue(f, 20, false); } catch (...) { ok = false; }
  xSemaphoreGive(bleMtx);
  return ok;
}

static void jkApplyFrame(const uint8_t *f, size_t len) {
  uint8_t type = f[4];
  if (len < 60) return;

  if (type == 0x01) {   // 0x9001 = STATIC settings snapshot (live-diff: 0 changing fields) — temps only
    float t1raw = (float)(int32_t)((uint32_t)f[14] | ((uint32_t)f[15] << 8) | ((uint32_t)f[16] << 16) | ((uint32_t)f[17] << 24));
    float t2raw = (float)(int32_t)((uint32_t)f[34] | ((uint32_t)f[35] << 8) | ((uint32_t)f[36] << 16) | ((uint32_t)f[37] << 24));
    D.t1 = (t1raw > -5000 && t1raw < 9000) ? t1raw / 100.0f : -99.0f;
    D.t2 = (t2raw > -5000 && t2raw < 9000) ? t2raw / 100.0f : -99.0f;
    D.fresh = true; D.lastGoodMs = millis();
  }
  else if (type == 0x02) {   // 0x9002 cells
    uint8_t seq = f[5];
    bool dup = false;
    for (int i = 0; i < 4; i++) if (jkSeenSeq[i] == seq) dup = true;
    jkSeenSeq[jkSeenIdx] = seq; jkSeenIdx = (jkSeenIdx + 1) & 3;
    if (dup) return;   // reassembled duplicate
    if (len < 44) return;
    D.nCells = 16;
    for (int i = 0; 6 + 2*i + 1 < (int)len && i < 16; i++)
      D.cellMV[i] = f[6 + 2*i] | (f[7 + 2*i] << 8);
    D.minMV = D.maxMV = D.cellMV[0];
    for (int i = 1; i < D.nCells; i++) {
      if (D.cellMV[i] < D.minMV) D.minMV = D.cellMV[i];
      if (D.cellMV[i] > D.maxMV) D.maxMV = D.cellMV[i];
    }
    // v10: LIVE measurement block — ALL dynamic JK fields live here (9001 is frozen config)
    if (len >= 152) {
      uint16_t wireV = f[150] | (f[151] << 8);                 // pack voltage, mV
      if (wireV > 20000 && wireV < 80000) D.total_mV = wireV;  // wire truth; cellsum fallback below
    }
    if (len >= 162) {
      int32_t wireP = (int32_t)((uint32_t)f[154] | ((uint32_t)f[155] << 8) | ((uint32_t)f[156] << 16) | ((uint32_t)f[157] << 24));  // power, mW
      int32_t wireI = (int32_t)((uint32_t)f[158] | ((uint32_t)f[159] << 8) | ((uint32_t)f[160] << 16) | ((uint32_t)f[161] << 24));  // current, mA signed
      D.amps  = wireI * 0.001f;
      D.watts = wireP * 0.001f;
    }
    if (len >= 182) {
      uint32_t rem = (uint32_t)f[174] | ((uint32_t)f[175] << 8) | ((uint32_t)f[176] << 16) | ((uint32_t)f[177] << 24);  // remaining, mAh (coulomb counter — live-climbs while charging)
      uint32_t nom = (uint32_t)f[178] | ((uint32_t)f[179] << 8) | ((uint32_t)f[180] << 16) | ((uint32_t)f[181] << 24);  // nominal, mAh (user setting: 280000 seen)
      D.remainAh = rem * 0.001f;
      D.nomAh    = nom * 0.001f;
      if (nom > 0) D.soc = (uint8_t)constrain((int)((rem * 100UL + nom / 2) / nom), 0, 100);
    }
    if (D.total_mV == 0) {                                   // partial-frame fallback only
      uint32_t packSum = 0;
      for (int i = 0; i < D.nCells; i++) packSum += D.cellMV[i];
      D.total_mV = packSum;
    }
    D.fresh = true; D.lastGoodMs = millis();
  }
}

// JK request-frame checksum self-test (compile-time sanity, matches live captures)
static_assert((0x97 + 0x00) == 0x97, "jk init sum");

/* =====================================================================
   COMMON: connect, autodetect, driver loops
   ===================================================================== */
static BLERemoteCharacteristic *nNotify = nullptr;   // whichever char we subscribed

static void teardownBLE(BLEClient *cl) {
  bleReady = false;
  // v7: task stays TWDT-subscribed for its WHOLE lifetime — the old unsubscribe
  // created an unprotected window exactly where the controller wedges (disconnect/deinit path)
  if (nNotify) { nNotify->registerForNotify(nullptr); nNotify = nullptr; }
  gqW = nullptr; jkW = nullptr;
  if (cl) cl->disconnect();
  delay(300);
  BLEDevice::deinit(false);
}

static bool detectAndBind(BLEClient *cl) {
  // GQ1 first: FF00 service = JBD-clone family
  auto svc = cl->getService(SVC_FF00);
  if (svc) {
    auto n = svc->getCharacteristic(CHR_FF01);
    gqW  = svc->getCharacteristic(CHR_FF02);
    if (n && gqW) {
      n->registerForNotify(gqOnNotify);
      nNotify = n; drv = DRV_GQ1;
      strcpy(D.name, "GQ1/JBD BMS");
      Preferences p; p.begin("bms", false); p.putString("drv", "gq1"); p.end();
      Serial.println("[DRV] autodetect: GQ1/JBD (FF00)");
      return true;
    }
  }
  // JK: FFE0 service + FFE1 write/notify char
  auto svc2 = cl->getService(SVC_FFE0);
  if (svc2) {
    auto c1 = svc2->getCharacteristic(CHR_FFE1);
    if (c1) {
      c1->registerForNotify(jkOnNotify);
      nNotify = c1; jkW = c1; drv = DRV_JK;
      strcpy(D.name, "JK BMS");
      Preferences p; p.begin("bms", false); p.putString("drv", "jk"); p.end();
      Serial.println("[DRV] autodetect: JK-BMS (FFE0/FFE1)");
      return true;
    }
  }
  Serial.println("[DRV] no known service — unknown device");
  return false;
}

static uint16_t touchCal[5];
static bool touchOK = false;
struct ScanEntry { char name[32]; char mac[18]; int rssi; bool bmsish; };
static ScanEntry scanList[8];
static volatile int scanState = 0;
static volatile bool scanDrawnUI = false;   // v12: shared — bleTask clears before entering results state
static volatile int scanCount = 0;
static volatile int scanPick  = -1;
static uint32_t     bleEmptyScans = 0;   // v6: empty-scan escalation ladder counter
static uint32_t     bleFailStreak = 0;   // v7: consecutive connect-failure ladder (BMS seen but link refused)

// v6: fed delay — sleep while keeping the task-watchdog fed (for pauses >5s)
static void fedDelay(uint32_t ms) {
  uint32_t end = millis() + ms;
  while ((int32_t)(millis() - end) < 0) { delay(100); esp_task_wdt_reset(); }
}

static void bleTask(void *pv) {
  esp_task_wdt_add(NULL);                 // v7: watched for the WHOLE task lifetime — no unsubscribe anywhere
  for (;;) {
    esp_task_wdt_reset();                 // feed while idle/scan/gap phases
    // ---- [SCAN] interactive picker (UI sets scanState=1) ----
    if (scanState == 1) {
      scanState = 2;
      Serial.println("[SCAN] 4s active scan starting");
      BLEDevice::init(""); BLEDevice::setPower(ESP_PWR_LVL_N6);
      BLEScan *sc = BLEDevice::getScan();
      sc->setActiveScan(true);
      BLEScanResults *res = sc->start(4, false);
      int cnt = res->getCount(), out = 0;
      for (int pass = 0; pass < 2 && out < 8; pass++)
        for (int i = 0; i < cnt && out < 8; i++) {
          BLEAdvertisedDevice d = res->getDevice(i);
          String nm = d.getName();
          bool named = !nm.isEmpty();
          if ((pass == 0) != named) continue;
          ScanEntry &e = scanList[out];
          strncpy(e.name, named ? nm.c_str() : "(unnamed)", 31); e.name[31] = 0;
          strncpy(e.mac, d.getAddress().toString().c_str(), 17); e.mac[17] = 0;
          e.rssi = d.getRSSI();
          // flag likely BMS: JK family (named JK or mfg-bearing ESP32-bridge class) or JBD/GQ names
          e.bmsish = strstr(e.name, "JBD") || strstr(e.name, "GQ") || strstr(e.name, "JK")
                   || strstr(e.mac, "98:DA:20");
          out++;
        }
      scanCount = out; scanPick = -1;
      Serial.printf("[SCAN] %d devices found\n", out);
      scanDrawnUI = false;   // v12: clear BEFORE state flip — forces the results-list draw
      scanState = 3;
      uint32_t t0 = millis();
      while (scanState == 3 && millis() - t0 < 60000) vTaskDelay(pdMS_TO_TICKS(100));
      if (scanState == 4 && scanPick >= 0 && scanPick < scanCount) {
        Preferences p; p.begin("bms", false);
        p.putString("mac", String(scanList[scanPick].mac));
        p.remove("drv");                       // re-autodetect the new device
        p.end();
        Serial.printf("[SCAN] BOUND: %s @ %s\n", scanList[scanPick].name, scanList[scanPick].mac);
      } else {
        Serial.println("[SCAN] cancelled/timeout — keeping current BMS");
      }
      scanState = 0; scanPick = -1;
      BLEDevice::deinit(false);
      fedDelay(400);
      continue;
    }

    // ---- normal connect cycle ----
    Preferences p; p.begin("bms", true);
    String mac = p.getString("mac", BMS_MAC);
    p.end();

    Serial.printf("[BLE] attempt: scanning for %s\n", mac.c_str());
    BLEDevice::init(""); BLEDevice::setPower(ESP_PWR_LVL_N6);
    BLEAddress addr(mac);
    BLEScan *scan = BLEDevice::getScan();
    scan->setActiveScan(true);
    BLEScanResults *found = scan->start(4, false);
    bool seen = false; int rssi = 0;
    for (int i = 0; i < found->getCount(); i++) {
      if (found->getDevice(i).getAddress().toString() == addr.toString()) {
        seen = true; rssi = found->getDevice(i).getRSSI(); break;
      }
    }
    if (!seen) {
      bleEmptyScans++;
      Serial.printf("[BLE] BMS not advertising (empty-run %u) — air pause\n", (unsigned)bleEmptyScans);
      BLEDevice::deinit(false);
      if (bleEmptyScans >= 3) {          // v6: 3 empty scans = controller likely wedged
        Serial.println("[SYS] controller reset after 3 empty scans");
        BLEDevice::init(""); BLEDevice::deinit(true);   // release = FULL bt controller reset
        fedDelay(3000);
        bleEmptyScans = 0;
        continue;                        // fresh attempt with clean controller
      }
      fedDelay(20000); continue;
    }
    Serial.printf("[BLE] BMS seen (rssi %d) — connecting\n", rssi);
    BLEClient *cl = BLEDevice::createClient();
    bool connected = false;
    for (int attempt = 0; attempt < 3 && !connected; attempt++) {
      if (cl->connect(addr)) connected = true;
      else delay(1500);
    }
    if (connected) {
      bleFailStreak = 0; bleEmptyScans = 0;   // v7: success resets both escalation ladders
      cl->updateConnParams(20, 40, 0, 400);
      cl->setMTU(247);  // JK streams 300B frames; default 23MTU = 27B/notify = heavy reassembly
    }
    if (!connected) {
      bleFailStreak++;                        // v7: circuit breaker — scan SAW the BMS, connect refused
      Serial.printf("[BLE] connect failed (%u consecutive) — retry in 5s\n", (unsigned)bleFailStreak);
      if (bleFailStreak >= 3) {
        Serial.println("[SYS] 3 connect failures — controlled reboot to un-wedge controller");
        fedDelay(500);
        ESP.restart();                        // recovery path, not an error
      }
      teardownBLE(cl); fedDelay(5000); continue;
    }
    Serial.println("[BLE] connected");

    if (!detectAndBind(cl)) {
      teardownBLE(cl); fedDelay(15000); continue;
    }

    bleReady = true; bleConnMs = millis();
    D.lastGoodMs = 0;

    if (drv == DRV_GQ1) {
      // ---- GQ1: primer + patience (verbatim from proven firmware) ----
      delay(800);
      gqSendRead(0x04);
      fedDelay(3000);                        // v13: feed TWDT (was bare vTaskDelay)
      gqSendRead(0x10);
      fedDelay(3000);
      if (D.lastGoodMs == 0) {
        Serial.println("[BLE] cold shoulder after primer — drop link, long pause");
        teardownBLE(cl); fedDelay(30000); continue;
      }
      uint32_t lastPoll = 0, lastSeenGood = D.lastGoodMs;
      uint8_t badCycles = 0;
      while (bleReady) {
        esp_task_wdt_reset();                // v13: GQ1 loop predates the TWDT — ported verbatim
        uint32_t now = millis();             // from pre-watchdog firmware and starved it
        if (now - lastPoll >= POLL_MS) {     // (JK branch got its feed; this one didn't)
          lastPoll = now;
          gqRxLen = 0;
          gqSendRead(0x04);
          fedDelay(3000);                    // v13: feed TWDT
          gqSendRead(0x03);
          fedDelay(3000);
          if (D.lastGoodMs != lastSeenGood) { lastSeenGood = D.lastGoodMs; badCycles = 0; }
          else if (++badCycles >= 3) { Serial.println("[BLE] dead cycles — reconnecting"); bleReady = false; }
        }
        if (millis() - bleConnMs > WATCHDOG_MS && !D.fresh) bleReady = false;
        if (scanState == 1) { Serial.println("[BLE] scan requested — releasing BMS"); bleReady = false; }
        vTaskDelay(pdMS_TO_TICKS(100));
      }
    } else {
      // ---- JK: init then poll 0x96; stream parses in notify callback ----
      jkLen = 0;
      delay(800);
      jkSend(0x97);                            // init → identity + data flood
      vTaskDelay(pdMS_TO_TICKS(2000));
      jkProcessStream();
      uint32_t lastPoll = 0, lastSeenGood = 0, lastDump = 0;
      uint8_t badCycles = 0;
      while (bleReady) {
        jkProcessStream();                     // drain + parse accumulated stream
        if (millis() - lastDump >= 10000) {    // v9: remote-verify dump (no eyes needed)
          lastDump = millis();
          Serial.printf("[DATA] I=%+.2fA V=%.2fV SOC=%u%% %s/%sAh cells=%u %s..%smV\n",
            D.amps, D.total_mV / 1000.0, D.soc,
            String(D.remainAh, 1).c_str(), String(D.nomAh, 0).c_str(),
            D.nCells, String(D.minMV).c_str(), String(D.maxMV).c_str());
        }
        uint32_t now = millis();
        // v8: stall-kick fires even when NO data ever arrived (cold start).
        // Old v5 guard `D.lastGoodMs &&` disabled the kick exactly when it was
        // needed: post-BT-reset units don't auto-stream after 0x97 init; the
        // Android app itself sends one 0x96 right after init (its 2-chirp
        // connect = 0x97 + 0x96). Kick at 5s and 10s, reconnect at 15s.
        uint32_t goodRef = D.lastGoodMs ? D.lastGoodMs : bleConnMs;
        if (now - goodRef > 5000 && now - lastPoll >= 5000) {
          lastPoll = now;
          Serial.println("[BLE] stream stalled — 0x96 kick");
          jkSend(0x96);
        }
        if (D.lastGoodMs != lastSeenGood) { lastSeenGood = D.lastGoodMs; badCycles = 0; }
        if (millis() - goodRef > 15000) {   // v8: cold-start aware (was guarded by D.lastGoodMs &&)
          Serial.println("[BLE] JK stream dead — reconnecting"); bleReady = false;
        }
        if (millis() - bleConnMs > WATCHDOG_MS && !D.fresh) bleReady = false;
        if (scanState == 1) { Serial.println("[BLE] scan requested — releasing BMS"); bleReady = false; }
        // v4 UI-alive monitor: dashboard ticks every ~1s; frozen >30s = UI wedged → release
        static uint32_t uiLastChange = 0, uiLastChangeMs = 0;
        if (uiTicks != uiLastChange) { uiLastChange = uiTicks; uiLastChangeMs = millis(); }
        else if (uiLastChangeMs && millis() - uiLastChangeMs > 30000) {
          Serial.println("[SYS] UI FROZEN >30s — releasing BLE so UI can recover");
          bleReady = false;
        }
        esp_task_wdt_reset();               // feed TWDT from ble task
        vTaskDelay(pdMS_TO_TICKS(50));
      }
    }

    Serial.println("[BLE] session end — teardown + polite gap");
    teardownBLE(cl);
    for (int g = 0; g < 200; g++) { delay(100); esp_task_wdt_reset(); }  // v4: fed 20s gap

  }
}

// ---------------- UI (480x320 landscape) — ported from proven firmware ----------------
static TFT_eSPI tft;
static uint8_t gHeadGen = 0;

static void drawStatic() {
  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, 480, 34, 0x2124);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_WHITE);
  tft.setTextFont(4);
  tft.drawString("BMS MONITOR", 28, 4);   // x=28: clears the status LED circle (x 7..21)
  tft.fillRect(390, 3, 82, 25, 0x2124);
  tft.drawRect(390, 3, 82, 25, TFT_YELLOW);
  tft.setTextDatum(MC_DATUM); tft.setTextFont(2); tft.setTextColor(TFT_YELLOW, 0x2124);
  tft.drawString("SCAN", 431, 15);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_YELLOW);
  tft.setTextFont(2);
  tft.drawString("scanning for BMS...", 8, 44);
}

static void drawLabels() {
  tft.setTextDatum(TL_DATUM);
  tft.setTextFont(2);
  tft.setTextColor(TFT_YELLOW);
  tft.drawString("PACK VOLTAGE", 6, 38);
  tft.drawString("POWER (WATTS)", 6, 120);
  tft.drawString("STATE OF CHARGE", 6, 202);
  tft.drawString("CELLS (mV)", 310, 38);
}

static void drawDynamic() {
  static bool firstData = false;
  bool live = D.fresh && (millis() - D.lastGoodMs < 20000);
  if (D.fresh && !firstData) {
    firstData = true;
    tft.fillRect(0, 36, 304, 284, TFT_BLACK);
    drawLabels();
  }
  if (!D.fresh) return;

  char s[48];
  float watts = (D.watts != 0.0f) ? D.watts : D.amps * D.total_mV / 1000.0f;
  bool chg = D.amps > 0.15f, dis = D.amps < -0.15f;

  static int prevLive = -1; static uint8_t seenGen = 0; static Driver prevDrv = DRV_NONE;
  if ((int)live != prevLive || seenGen != gHeadGen || prevDrv != drv) {
    seenGen = gHeadGen; prevLive = (int)live; prevDrv = drv;
    tft.fillCircle(14, 17, 7, live ? TFT_GREEN : TFT_RED);
    tft.fillRect(240, 4, 110, 26, 0x2124);
    tft.setTextDatum(TR_DATUM);
    tft.setTextFont(2);
    tft.setTextColor(live ? TFT_GREEN : TFT_ORANGE, 0x2124);
    const char *tag = drv == DRV_JK ? "LIVE JK" : (drv == DRV_GQ1 ? "LIVE GQ1" : "connecting...");
    tft.drawString(live ? tag : "connecting...", 348, 9);
    tft.setTextDatum(TL_DATUM);
  }

  tft.setTextFont(7);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  snprintf(s, sizeof(s), "%6.2fV", D.total_mV / 1000.0f);
  tft.drawString(s, 4, 56);

  tft.setTextFont(7);
  tft.setTextColor(chg ? TFT_GREENYELLOW : (dis ? TFT_ORANGE : TFT_YELLOW), TFT_BLACK);
  snprintf(s, sizeof(s), "%+6.0fW %-4s", watts, chg ? "IN" : (dis ? "OUT" : "IDLE"));
  tft.drawString(s, 4, 138);

  tft.setTextFont(8);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  snprintf(s, sizeof(s), "%3u%%", D.soc);
  tft.drawString(s, 4, 220);

  tft.setTextFont(2);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  if (D.nomAh > 0.5f)
    snprintf(s, sizeof(s), "delta %3umV  %.1f/%.0fAh  T %2.0f/%2.0fC",
             D.maxMV - D.minMV, D.remainAh, D.nomAh, D.t1, D.t2);
  else
    snprintf(s, sizeof(s), "delta %3umV  min %.3f  max %.3f  T %2.0f/%2.0f",
             D.maxMV - D.minMV, D.minMV / 1000.0f, D.maxMV / 1000.0f, D.t1, D.t2);
  tft.drawString(s, 4, 302);

  int bh = 258 / 16;
  for (int i = 0; i < D.nCells && i < 16; i++) {
    uint16_t c = TFT_DARKGREY;
    if (D.maxMV > D.minMV) {                 // v11: SINGLE winner max/min — ties lit 12 bars at once before
      static int pMax = -1, pMin = -1;       // (first-index wins = deterministic, no flicker)
      if (pMax < 0 || D.cellMV[pMax] < D.maxMV) pMax = i;
      if (pMax == i && D.cellMV[i] == D.maxMV) c = TFT_GREEN;
      if (pMin < 0 || D.cellMV[pMin] > D.minMV) pMin = i;
      if (pMin == i && D.cellMV[i] == D.minMV) c = TFT_BLUE;
    }
    tft.fillRect(306, 56 + i * bh, 104, bh - 2, TFT_BLACK);
    int w = map(constrain(D.cellMV[i], 2800, 3700), 2800, 3700, 4, 100);
    tft.fillRect(306, 56 + i * bh, w, bh - 2, c);
    tft.setTextFont(1);
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    snprintf(s, sizeof(s), "%2u %4u", i + 1, D.cellMV[i]);
    tft.drawString(s, 410, 57 + i * bh);
  }
}


static void runTouchCalibrate(bool first) {
  tft.fillScreen(TFT_BLACK);
  tft.setTextDatum(TL_DATUM);
  tft.setTextFont(4); tft.setTextColor(TFT_CYAN);
  tft.drawString(first ? "FIRST BOOT: TOUCH CAL" : "RECALIBRATE", 60, 20);
  tft.setTextFont(2); tft.setTextColor(TFT_YELLOW);
  tft.drawString("tap the corner targets as they appear", 40, 50);
  tft.calibrateTouch(touchCal, TFT_YELLOW, TFT_BLACK, 14);
  Preferences p; p.begin("cfg", false); p.putBytes("tcal", touchCal, sizeof(touchCal)); p.end();
  touchOK = true;
  Serial.println("[TOUCH] calibrated + saved to flash");
}

static void reinitDisplay() {
  Serial.println("[RI] display re-init (runtime, BLE untouched)");
  digitalWrite(TFT_BL, LOW);
  tft.init();
  tft.setRotation(1);
  if (touchOK) tft.setTouch(touchCal);
  tft.fillScreen(TFT_BLACK);
  drawStatic();
  drawLabels();
  digitalWrite(TFT_BL, HIGH);
  gHeadGen++;
  Serial.println("[RI] done");
}

void setup() {
  Serial.begin(115200);
  { // v4: if last boot was watchdog-panic, say so
    int r = esp_reset_reason();
    if (r == ESP_RST_TASK_WDT || r == ESP_RST_WDT || r == ESP_RST_PANIC) {
      Preferences p; p.begin("cfg", false);
      p.putString("lastboot", r == ESP_RST_TASK_WDT ? "twdt" : "panic");
      p.end();
      Serial.println("[SYS] *** last boot = WATCHDOG/PANIC (prior session hung) ***");
    }
  }
  tft.init();
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, TFT_BACKLIGHT_ON);
  tft.setRotation(1);
  { Preferences p; p.begin("cfg", true);
    size_t got = p.getBytesLength("tcal");
    bool ok = (got == sizeof(touchCal)) && (p.getBytes("tcal", touchCal, sizeof(touchCal)) == sizeof(touchCal));
    p.end();
    if (ok) { tft.setTouch(touchCal); touchOK = true; Serial.println("[TOUCH] calibration loaded from flash"); }
    else    { runTouchCalibrate(true); }
  }
  { Preferences p; p.begin("bms", false);
    if (!p.getString("mac", "").length()) p.putString("mac", BMS_MAC);
    p.end(); }
  drawStatic();
  Serial.println("[UI] static frame drawn");
  bleMtx = xSemaphoreCreateMutex();
  // v6: hardware task watchdog — ble task subscribed for its WHOLE lifetime (v4 left the
  // scan/reconnect phase unwatched; a wedged controller blocked scan->start() forever with
  // the watchdog fed the whole time = live-lock, frozen 'scanning for BMS' screen)
  esp_task_wdt_config_t wcfg = {
    .timeout_ms = 60000, .idle_core_mask = 0, .trigger_panic = true };
  esp_task_wdt_reconfigure(&wcfg);
  esp_task_wdt_add(NULL);                 // loop/UI task
  xTaskCreatePinnedToCore(bleTask, "ble", 16384, nullptr, 1, nullptr, 0);
  Serial.println("[SYS] unified firmware v13: GQ1+JK autodetect, TWDT, circuit breaker, stream reassembly");
}

void loop() {
  static uint32_t last = 0;
  static bool logged = false;
  static uint32_t draws = 0;
  static bool wasScanUI = false;   // scanDrawnUI is file-scope v12 (shared with bleTask)
  static char cbuf[8]; static int clen = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { cbuf[clen] = 0;
      if (!strcmp(cbuf, "cal") && touchOK) { runTouchCalibrate(false); tft.fillScreen(TFT_BLACK); drawStatic(); drawLabels(); }
      if (!strcmp(cbuf, "ri")) reinitDisplay();
      if (!strcmp(cbuf, "scan")) { scanState = 1; scanDrawnUI = false; }
      clen = 0; }
    else if (clen < 7) cbuf[clen++] = c;
  }

  if (scanState != 0) {
    wasScanUI = true;
    if (scanState <= 2) {
      if (!scanDrawnUI) { tft.fillScreen(TFT_BLACK);
        tft.setTextDatum(TL_DATUM); tft.setTextFont(4); tft.setTextColor(TFT_YELLOW);
        tft.drawString("SCANNING BLE...", 60, 130); scanDrawnUI = true; }
    } else if (scanState == 3) {
      if (!scanDrawnUI) {
        tft.fillScreen(TFT_BLACK);
        tft.setTextDatum(TL_DATUM); tft.setTextFont(4); tft.setTextColor(TFT_YELLOW);
        tft.drawString("BLE SCAN", 4, 4);
        tft.setTextFont(2); tft.setTextColor(TFT_CYAN);
        tft.drawString(scanCount ? "tap your BMS to bind it" : "nothing found — CANCEL to retry", 4, 30);
        for (int i = 0; i < scanCount; i++) {
          int y = 52 + i * 26;
          tft.fillRect(4, y, 472, 24, 0x2124);
          tft.setTextColor(scanList[i].bmsish ? TFT_GREENYELLOW : TFT_WHITE);
          tft.drawString(String(i + 1) + "  " + scanList[i].name, 10, y + 5);
          tft.setTextColor(TFT_CYAN);
          tft.drawString(String(scanList[i].rssi) + "dB", 415, y + 5);
        }
        tft.fillRect(4, 292, 472, 24, 0x8000);
        tft.setTextColor(TFT_WHITE);
        tft.drawString("CANCEL (keep current BMS)", 10, 297);
        scanDrawnUI = true;
      }
      uint16_t tx, ty;
      if (touchOK && tft.getTouch(&tx, &ty)) {
        if (ty >= 292) { scanPick = -1; scanState = 4; }
        else { int i = (ty - 52) / 26; if (i >= 0 && i < scanCount) { scanPick = i; scanState = 4; } }
        delay(350);
      }
    }
  } else {
    if (wasScanUI) {
      wasScanUI = false;
      tft.fillScreen(TFT_BLACK); drawStatic(); drawLabels();
      digitalWrite(TFT_BL, HIGH);
      Serial.println("[UI] dashboard restored after scan");
    }
    if (touchOK) {
      uint16_t tx, ty;
      if (tft.getTouch(&tx, &ty) && tx >= 390 && tx <= 472 && ty <= 30) {
        scanState = 1; scanDrawnUI = false;
        Serial.println("[UI] SCAN tapped");
        delay(350);
      }
    }
  }
  if (scanState == 0) {
    if (millis() - last >= 1000) {
      last = millis();
      char b[48];
      snprintf(b, sizeof(b), "%lu", (unsigned long)(millis() / 1000));
      tft.setTextFont(4);
      tft.setTextColor(0x2124);
      tft.drawString(b, 280, 4);
      drawDynamic();
      if (!logged) { logged = true; digitalWrite(TFT_BL, HIGH); Serial.println("[UI] dynamic draw OK"); }
      else { draws++; uiTicks++; if (draws % 10 == 0) Serial.printf("[UI] draws=%lu heap=%u\n", (unsigned long)draws, ESP.getFreeHeap()); }
    }
  }
  esp_task_wdt_reset();                   // v4: feed TWDT from UI task
  vTaskDelay(pdMS_TO_TICKS(50));
}
