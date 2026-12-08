// ════════════════════════════════════════════════════════════
//  MAIN TRANSMITTER v2 — ESP32 | ENC28J60 | S7-1200 | 11 displays | ESP-NOW
//
//  NO PLC CHANGES. The PLC exposes ONE 48-register block (regs 0..47)
//  and rotates the 11 machines through it (~2 s each).
//
//  This transmitter:
//    1. polls regs 0..47 every POLL_MS (non-blocking, one TCP connection)
//    2. accepts a sample only when 2 consecutive reads carry the same
//       MachineId + OrderId + EmployeeID (rejects torn reads at switch-over)
//    3. routes it by MachineId → slaves[].plcMachineId (case-insensitive)
//    4. sends every display ITS last-known frame every SEND_PERIOD_MS
//       (unicast, one frame in flight at a time)
//    5. sends valid=0 if a machine was not seen for STALE_MS
//
//  LIMITATION: each machine is refreshed once per PLC rotation
//  (~11 × 2 s ≈ 22 s). Display values can be up to ~22 s old, and the
//  locally integrated energy is a sample-and-hold estimate.
//
//  Frame (unchanged, existing Receiver1.ino works):
//    $D|powerKW|energyKWh|OrderId|MachineId|EmployeeID|WorkStatus|MCStatus|valid
//
//  SPI (ENC28J60): GPIO5=CS  GPIO23=MOSI  GPIO18=SCK  GPIO19=MISO
//  Libraries: EthernetENC, ESP32 Arduino core 3.3+ (IDF 5.x)
// ════════════════════════════════════════════════════════════

#include <SPI.h>
#include <EthernetENC.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_task_wdt.h>
#include <WiFi.h>

#define ONBOARD_LED 2

// ╔══════════════════════════════════════════════════════════╗
// ║  SLAVE TABLE  ◄◄◄  display MAC  ←  PLC MachineId string   ║
// ║  Matching ignores case and extra spaces.                  ║
// ╚══════════════════════════════════════════════════════════╝
struct Slave { const char* name; uint8_t mac[6]; const char* plcMachineId; };

Slave slaves[] = {
  { "Display-1",  { 0xEC, 0xE3, 0x34, 0x1B, 0xF7, 0xDC }, "Machine 1"      },
  { "Display-2",  { 0xD4, 0xE9, 0xF4, 0xB2, 0x1D, 0x0C }, "Machine 2"      },
  { "Display-3",  { 0xEC, 0xE3, 0x34, 0x1A, 0x97, 0xE4 }, "Machine 3"      },
  { "Display-4",  { 0x98, 0xF4, 0xAB, 0x08, 0x54, 0x78 }, "Machine 4"      },
  { "Display-5",  { 0xEC, 0xE3, 0x34, 0x1A, 0xA2, 0x4C }, "Machine 5"      },
  { "Display-6",  { 0xEC, 0xE3, 0x34, 0x1A, 0xA7, 0xA8 }, "Machine 6"      },
  { "Display-7",  { 0xEC, 0xE3, 0x34, 0x1C, 0x44, 0x28 }, "Machine 7"      },
  { "Display-8",  { 0xCC, 0x50, 0xE3, 0x84, 0xC0, 0x70 }, "Machine 8"      },
  { "Display-9",  { 0x44, 0x1D, 0x64, 0xF6, 0x19, 0x88 }, "Machine 9"      },
  { "Display-10", { 0xEC, 0xE3, 0x34, 0x1B, 0xB9, 0x08 }, "Machine 10"     },
  { "Display-11", { 0x30, 0xAE, 0xA4, 0x21, 0x80, 0xC4 }, "Band Saw (ACS)" },  // ◄ confirm
};
const int SLAVE_COUNT = sizeof(slaves) / sizeof(slaves[0]);

// ╔══════════════════════════════════════════════════════════╗
// ║  PLC / NETWORK                                            ║
// ╚══════════════════════════════════════════════════════════╝
byte      ethMAC[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0x01 };
IPAddress myIP  (192, 168, 0, 10);
IPAddress plcIP (192, 168, 0,  8);
IPAddress gw    (192, 168, 0,  1);
IPAddress sn    (255, 255, 255, 0);
const uint16_t PORT = 502;
#define POWER_IS_REAL 1                 // Power (KW): 1 = Real, 0 = DInt

// ── timing ───────────────────────────────────────────────────
#define POLL_MS             250UL       // must be << PLC dwell time (~2 s)
#define RESP_TIMEOUT_MS     300UL       // S7-1200 normally answers in < 20 ms
#define RECONNECT_MIN_MS    1000UL
#define RECONNECT_MAX_MS    16000UL
#define SEND_PERIOD_MS      1000UL      // refresh every display once per second
#define ACK_TIMEOUT_MS      100UL
#define STALE_MS            60000UL     // ≈ 3 PLC rotations → valid=0
#define NO_DATA_RESTART_MS  300000UL    // last resort: 5 min without any sample
#define TWDT_TIMEOUT_MS     30000UL     // hardware task watchdog
#define STATS_EVERY_MS      10000UL
#define PRINT_FRAMES        false       // true = print every ESP-NOW frame

// ── DB layout (one 96-byte element, standard DB) ─────────────
#define OFF_POWER_KW      0
#define OFF_WORK_STATUS   4
#define OFF_MC_STATUS     6
#define OFF_ORDER_ID      10
#define OFF_MACHINE_ID    52
#define OFF_EMPLOYEE_ID   74
#define LEN_ORDER_ID      40
#define LEN_MACHINE_ID    20
#define LEN_EMPLOYEE_ID   20
#define MACHINE_BYTES     96
#define REGS_PER_MACHINE  48

// ── data ─────────────────────────────────────────────────────
struct Sample {
  float   powerKW;
  int16_t workStatus;
  int32_t mcStatus;
  char    orderId   [LEN_ORDER_ID    + 1];
  char    machineId [LEN_MACHINE_ID  + 1];
  char    employeeId[LEN_EMPLOYEE_ID + 1];
};

struct MachineData {
  Sample        s;
  double        energyKWh;        // local sample-and-hold estimate
  bool          everSeen;
  unsigned long lastSeen;
  uint32_t      samples;          // accepted samples since last stats print
};

MachineData machine[SLAVE_COUNT];               // index = slaves[] row
char        slaveKey[SLAVE_COUNT][LEN_MACHINE_ID + 1];

Sample        prevSample;
bool          prevValid    = false;
unsigned long lastGoodData = 0;
uint32_t      plcReplies   = 0;

// ── ESP-NOW callback data (Wi-Fi task → loop) ────────────────
portMUX_TYPE  cbMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t      sentOk[SLAVE_COUNT], sentFail[SLAVE_COUNT];
volatile bool cbDone = true;

void onDataSent(const wifi_tx_info_t* info, esp_now_send_status_t status) {
  if (!info || !info->des_addr) return;
  for (int i = 0; i < SLAVE_COUNT; i++) {
    if (memcmp(info->des_addr, slaves[i].mac, 6) == 0) {
      portENTER_CRITICAL(&cbMux);
      if (status == ESP_NOW_SEND_SUCCESS) sentOk[i]++; else sentFail[i]++;
      portEXIT_CRITICAL(&cbMux);
      break;
    }
  }
  cbDone = true;
}

// ── helpers ──────────────────────────────────────────────────
static bool every(unsigned long& last, unsigned long ms) {
  if (millis() - last < ms) return false;
  last = millis();
  return true;
}

// lowercase, trim, collapse internal whitespace → comparison key
static void normKey(const char* in, char* out, size_t n) {
  size_t o = 0; bool pendingSpace = false;
  for (; *in && o < n - 1; in++) {
    char c = (char)tolower((unsigned char)*in);
    if (c == ' ' || c == '\t') { pendingSpace = (o > 0); continue; }
    if (pendingSpace && o < n - 2) out[o++] = ' ';
    pendingSpace = false;
    out[o++] = c;
  }
  out[o] = '\0';
}

bool isFresh(int i) {
  return machine[i].everSeen && (millis() - machine[i].lastSeen < STALE_MS);
}

void blinkLED(int n, int on, int off) {           // setup only (blocking)
  for (int i = 0; i < n; i++) {
    digitalWrite(ONBOARD_LED, HIGH); delay(on);
    digitalWrite(ONBOARD_LED, LOW);  if (i < n - 1) delay(off);
  }
}

// ═══════════════════════════════════════════════════════════════
//  MODBUS TCP — non-blocking, FC03 regs 0..47
// ═══════════════════════════════════════════════════════════════
#define ENC_CS   5
#define ENC_SCK  18
#define ENC_MISO 19
#define ENC_MOSI 23

EthernetClient client;
uint8_t  txBuf[12];
uint8_t  rxBuf[260];
uint16_t transId = 0;

enum MbState { MB_DISCONNECTED, MB_IDLE, MB_WAITING };
MbState       mbState        = MB_DISCONNECTED;
unsigned long lastConnectTry = 0;
unsigned long reconnectDelay = 0;               // first attempt immediately
unsigned long lastPollAt     = 0;
unsigned long reqAt          = 0;
int           rxIdx = 0, rxNeed = 6;

static inline const uint8_t* dbPtr(int off) { return &rxBuf[9 + off]; }
static inline uint32_t dbU32(int off) {
  const uint8_t* p = dbPtr(off);
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static inline int16_t dbInt(int off) {
  const uint8_t* p = dbPtr(off);
  return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}
static inline float dbReal(int off) {
  uint32_t bits = dbU32(off); float f; memcpy(&f, &bits, 4); return f;
}

// Siemens String[maxLen]: [0]=max, [1]=actual, [2..]=chars
bool dbString(int off, int maxLen, char* out) {
  static unsigned long lastWarn = 0;
  const uint8_t* p = dbPtr(off);
  if (p[0] != maxLen) {
    if (every(lastWarn, 5000))
      Serial.printf("[PLC] String @%d: max-len byte %u, expected %d — DB layout mismatch\n",
                    off, p[0], maxLen);
    return false;
  }
  int n = p[1] > maxLen ? maxLen : p[1];
  for (int i = 0; i < n; i++) {
    char c = (char)p[2 + i];
    out[i] = (c == '|' || c < 0x20 || c > 0x7E) ? '_' : c;
  }
  out[n] = '\0';
  // trim
  char* st = out; while (*st == ' ') st++;
  if (st != out) memmove(out, st, strlen(st) + 1);
  int L = strlen(out); while (L > 0 && out[L-1] == ' ') out[--L] = '\0';
  return true;
}

bool decodeSample(Sample& s) {
  if (!dbString(OFF_ORDER_ID,    LEN_ORDER_ID,    s.orderId))    return false;
  if (!dbString(OFF_MACHINE_ID,  LEN_MACHINE_ID,  s.machineId))  return false;
  if (!dbString(OFF_EMPLOYEE_ID, LEN_EMPLOYEE_ID, s.employeeId)) return false;
#if POWER_IS_REAL
  s.powerKW = dbReal(OFF_POWER_KW);
  if (!isfinite(s.powerKW)) s.powerKW = 0.0f;
#else
  s.powerKW = (float)(int32_t)dbU32(OFF_POWER_KW);
#endif
  s.workStatus = dbInt(OFF_WORK_STATUS);
  s.mcStatus   = (int32_t)dbU32(OFF_MC_STATUS);
  return true;
}

void sendRequest(uint16_t start, uint16_t count) {
  transId++;
  txBuf[0] = transId >> 8;  txBuf[1] = transId & 0xFF;
  txBuf[2] = 0x00;          txBuf[3] = 0x00;
  txBuf[4] = 0x00;          txBuf[5] = 0x06;
  txBuf[6] = 0x01;          txBuf[7] = 0x03;
  txBuf[8] = start >> 8;    txBuf[9] = start & 0xFF;
  txBuf[10] = count >> 8;   txBuf[11] = count & 0xFF;
  client.write(txBuf, 12);
}

void mbDisconnect(const char* why) {
  Serial.printf("[PLC] connection dropped: %s\n", why);
  client.stop();
  mbState   = MB_DISCONNECTED;
  prevValid = false;
}

// ── routing ──────────────────────────────────────────────────
bool sameIdentity(const Sample& a, const Sample& b) {
  return strcmp(a.machineId,  b.machineId)  == 0 &&
         strcmp(a.orderId,    b.orderId)    == 0 &&
         strcmp(a.employeeId, b.employeeId) == 0;
}

void acceptSample(const Sample& s) {
  static char lastUnknown[LEN_MACHINE_ID + 1] = "";
  static int  lastIdx = -1;

  char key[LEN_MACHINE_ID + 1];
  normKey(s.machineId, key, sizeof(key));

  int idx = -1;
  for (int i = 0; i < SLAVE_COUNT; i++)
    if (strcmp(key, slaveKey[i]) == 0) { idx = i; break; }

  if (idx < 0) {
    if (strcmp(lastUnknown, s.machineId) != 0) {
      strcpy(lastUnknown, s.machineId);
      Serial.printf("[ROUTE] MachineId \"%s\" not in slaves[] — ignored\n", s.machineId);
    }
    lastIdx = -1;
    return;
  }
  lastUnknown[0] = '\0';

  if (idx != lastIdx) {                       // log once per rotation step
    lastIdx = idx;
    Serial.printf("[ROUTE] %-16s → %-10s ord=%s emp=%s kW=%.1f WS=%d MS=%ld\n",
                  s.machineId, slaves[idx].name, s.orderId, s.employeeId,
                  s.powerKW, (int)s.workStatus, (long)s.mcStatus);
  }

  MachineData& md = machine[idx];
  md.s        = s;
  md.everSeen = true;
  md.lastSeen = millis();
  md.samples++;
  lastGoodData = millis();
}

void processReply(int len) {
  static unsigned long lastWarn = 0;

  if (((rxBuf[0] << 8) | rxBuf[1]) != transId) { mbDisconnect("TID mismatch"); return; }
  if (rxBuf[7] & 0x80) {                      // exception: reply complete, stream in sync
    if (every(lastWarn, 5000)) Serial.printf("[PLC] Modbus exception %u\n", rxBuf[8]);
    prevValid = false;
    return;
  }
  if (rxBuf[7] != 0x03 || rxBuf[8] != MACHINE_BYTES || len < 9 + MACHINE_BYTES) {
    if (every(lastWarn, 5000))
      Serial.printf("[PLC] Bad reply fc=0x%02X len=%d bc=%u\n", rxBuf[7], len, rxBuf[8]);
    prevValid = false;
    return;
  }
  plcReplies++;

  Sample s;
  if (!decodeSample(s)) { prevValid = false; return; }

  // accept only if 2 consecutive reads agree on identity (no torn read)
  if (prevValid && sameIdentity(s, prevSample)) acceptSample(s);
  prevSample = s;
  prevValid  = true;
}

void serviceModbus() {
  unsigned long now = millis();

  switch (mbState) {
  case MB_DISCONNECTED:
    if (now - lastConnectTry < reconnectDelay) return;
    lastConnectTry = now;
    Serial.printf("[PLC] → %s:%u ... ", plcIP.toString().c_str(), PORT);
    if (client.connect(plcIP, PORT)) {            // blocking inside the library
      Serial.println("OK");
      mbState        = MB_IDLE;
      reconnectDelay = RECONNECT_MIN_MS;
      prevValid      = false;
    } else {
      reconnectDelay = reconnectDelay ? min(reconnectDelay * 2, RECONNECT_MAX_MS)
                                      : RECONNECT_MIN_MS;
      Serial.printf("FAILED (retry in %lu ms)\n", reconnectDelay);
    }
    return;

  case MB_IDLE:
    if (!client.connected()) { mbDisconnect("closed by PLC"); return; }
    if (now - lastPollAt < POLL_MS) return;
    lastPollAt = now;
    while (client.available()) client.read();     // drop stale bytes
    sendRequest(0, REGS_PER_MACHINE);
    rxIdx = 0; rxNeed = 6; reqAt = now;
    mbState = MB_WAITING;
    return;

  case MB_WAITING:
    while (rxIdx < rxNeed) {
      int avail = client.available();
      if (avail <= 0) break;
      int n = client.read(rxBuf + rxIdx, min(avail, rxNeed - rxIdx));
      if (n <= 0) break;
      rxIdx += n;
      if (rxNeed == 6 && rxIdx == 6) {
        int pduLen = (rxBuf[4] << 8) | rxBuf[5];
        if (pduLen < 2 || 6 + pduLen > (int)sizeof(rxBuf)) { mbDisconnect("bad MBAP length"); return; }
        rxNeed = 6 + pduLen;
      }
    }
    if (rxNeed > 6 && rxIdx >= rxNeed) { mbState = MB_IDLE; processReply(rxIdx); return; }
    if (now - reqAt >= RESP_TIMEOUT_MS) { mbDisconnect("response timeout"); return; }
    if (!client.connected() && !client.available()) mbDisconnect("closed while waiting");
    return;
  }
}

// ═══════════════════════════════════════════════════════════════
//  ESP-NOW — each display gets ITS last-known frame, paced by ACK
// ═══════════════════════════════════════════════════════════════
int           sendIdx    = -1;
unsigned long roundStart = 0;
int           inFlight   = -1;
unsigned long inFlightAt = 0;

void sendFrame(int i) {
  const MachineData& md = machine[i];
  char frame[250];
  int len = snprintf(frame, sizeof(frame), "$D|%.1f|%.3f|%s|%s|%s|%d|%ld|%d",
                     md.s.powerKW, md.energyKWh,
                     md.s.orderId, md.s.machineId, md.s.employeeId,
                     (int)md.s.workStatus, (long)md.s.mcStatus,
                     isFresh(i) ? 1 : 0);
  if (len <= 0 || len >= (int)sizeof(frame)) return;

  cbDone = false;
  esp_err_t r = esp_now_send(slaves[i].mac, (const uint8_t*)frame, len);
  if (r == ESP_OK) { inFlight = i; inFlightAt = millis(); }
  else { cbDone = true; Serial.printf("[ESP-NOW] %s queue error: %s\n", slaves[i].name, esp_err_to_name(r)); }
#if PRINT_FRAMES
  Serial.printf("[ESP-NOW] → %-10s %s\n", slaves[i].name, frame);
#endif
}

void serviceEspNow() {
  unsigned long now = millis();

  if (inFlight >= 0) {
    if (!cbDone && now - inFlightAt < ACK_TIMEOUT_MS) return;
    inFlight = -1;
  }
  if (sendIdx < 0) {
    if (now - roundStart < SEND_PERIOD_MS) return;
    roundStart = now;
    sendIdx = 0;
  }
  while (sendIdx < SLAVE_COUNT && !machine[sendIdx].everSeen) sendIdx++;   // nothing to send yet
  if (sendIdx >= SLAVE_COUNT) { sendIdx = -1; return; }

  sendFrame(sendIdx);
  if (++sendIdx >= SLAVE_COUNT) sendIdx = -1;
}

void initESPNOW() {
  WiFi.mode(WIFI_STA);
  delay(100);
  Serial.printf("[ESP-NOW] MAC %s  channel %d\n", WiFi.macAddress().c_str(), WiFi.channel());

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESP-NOW] Init FAILED — restarting");
    Serial.flush(); delay(1000); ESP.restart();
  }
  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peer = {};
  peer.channel = 0;
  peer.encrypt = false;
  for (int i = 0; i < SLAVE_COUNT; i++) {
    memcpy(peer.peer_addr, slaves[i].mac, 6);
    esp_err_t r = esp_now_add_peer(&peer);
    Serial.printf("[ESP-NOW] Peer %-10s ← \"%s\"  %s\n", slaves[i].name,
                  slaves[i].plcMachineId, r == ESP_OK ? "OK" : esp_err_to_name(r));
  }
}

// ═══════════════════════════════════════════════════════════════
//  ENERGY / STATS / LED
// ═══════════════════════════════════════════════════════════════
void integrateEnergy() {
  static unsigned long last = millis();
  unsigned long now = millis(), dt = now - last;
  if (dt < 1000UL) return;
  last = now;
  for (int i = 0; i < SLAVE_COUNT; i++)
    if (isFresh(i) && machine[i].s.powerKW > 0)
      machine[i].energyKWh += (double)machine[i].s.powerKW * dt / 3.6e6;   // kW·ms → kWh
}

void printStats() {
  static unsigned long last = 0;
  if (!every(last, STATS_EVERY_MS)) return;

  uint32_t ok[SLAVE_COUNT], fail[SLAVE_COUNT];
  portENTER_CRITICAL(&cbMux);
  for (int i = 0; i < SLAVE_COUNT; i++) { ok[i] = sentOk[i]; fail[i] = sentFail[i]; sentOk[i] = sentFail[i] = 0; }
  portEXIT_CRITICAL(&cbMux);

  Serial.printf("── Status (%lus) | PLC %s | replies %lu ──\n", STATS_EVERY_MS / 1000,
                mbState == MB_DISCONNECTED ? "DISCONNECTED" : "connected",
                (unsigned long)plcReplies);
  plcReplies = 0;

  for (int i = 0; i < SLAVE_COUNT; i++) {
    MachineData& md = machine[i];
    char age[12];
    if (md.everSeen) snprintf(age, sizeof(age), "%lus", (millis() - md.lastSeen) / 1000);
    else             strcpy(age, "never");
    const char* radio = (ok[i] + fail[i] == 0) ? "-"
                      : (fail[i] == 0)          ? "OK"
                      : (ok[i] == 0)            ? "NO ACK"
                                                : "PARTIAL";
    Serial.printf("  %-10s %-16s age=%-6s smp=%-3lu ok=%-3lu fail=%-3lu %s%s\n",
                  slaves[i].name, slaves[i].plcMachineId, age,
                  (unsigned long)md.samples, (unsigned long)ok[i], (unsigned long)fail[i],
                  radio, (md.everSeen && !isFresh(i)) ? "  STALE" : "");
    md.samples = 0;
  }
}

void serviceLED() {
  static unsigned long t = 0;
  static bool on = false;
  unsigned long now = millis();
  if (!on && now - t >= 3000UL) { digitalWrite(ONBOARD_LED, HIGH); on = true; t = now; }
  else if (on && now - t >= 50UL) { digitalWrite(ONBOARD_LED, LOW); on = false; }
}

// ═══════════════════════════════════════════════════════════════
//  SETUP / LOOP
// ═══════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  memset(machine, 0, sizeof(machine));
  pinMode(ONBOARD_LED, OUTPUT);
  digitalWrite(ONBOARD_LED, LOW);
  blinkLED(3, 100, 100);

  // routing keys + duplicate check
  for (int i = 0; i < SLAVE_COUNT; i++) {
    normKey(slaves[i].plcMachineId, slaveKey[i], sizeof(slaveKey[i]));
    for (int j = 0; j < i; j++)
      if (strcmp(slaveKey[i], slaveKey[j]) == 0)
        Serial.printf("!!! slaves[]: %s and %s both map to \"%s\"\n",
                      slaves[j].name, slaves[i].name, slaves[i].plcMachineId);
  }

  initESPNOW();

  SPI.begin(ENC_SCK, ENC_MISO, ENC_MOSI, ENC_CS);
  SPI.setFrequency(8000000);
  Ethernet.init(ENC_CS);
  Ethernet.begin(ethMAC, myIP, gw, gw, sn);
  delay(2000);
  if (Ethernet.hardwareStatus() == EthernetNoHardware)
    Serial.println("[ETH] ENC28J60 NOT FOUND — check SPI wiring");
  else if (Ethernet.linkStatus() == LinkOFF)
    Serial.println("[ETH] WARNING: no link (cable unplugged?)");

  // hardware task watchdog (IDF 5.x API)
  esp_task_wdt_config_t wdt = { .timeout_ms = TWDT_TIMEOUT_MS, .idle_core_mask = 0, .trigger_panic = true };
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  esp_task_wdt_add(NULL);

  lastGoodData = millis();

  Serial.println("\n=== TRANSMITTER v2 | rotating-slot routing | no PLC change ===");
  Serial.printf("Ethernet : %s → PLC %s:%u, regs 0..%d every %lu ms\n",
                Ethernet.localIP().toString().c_str(), plcIP.toString().c_str(), PORT,
                REGS_PER_MACHINE - 1, POLL_MS);
  Serial.printf("Displays : %d, refresh %lu ms, stale after %lu s\n",
                SLAVE_COUNT, SEND_PERIOD_MS, STALE_MS / 1000);
  Serial.println("==============================================================\n");
}

void loop() {
  esp_task_wdt_reset();
  Ethernet.maintain();

  serviceModbus();
  serviceEspNow();
  integrateEnergy();
  printStats();
  serviceLED();

  if (millis() - lastGoodData >= NO_DATA_RESTART_MS) {
    Serial.println("!!! No PLC data for 5 min — restarting (last resort)");
    Serial.flush(); delay(100);
    ESP.restart();
  }
}