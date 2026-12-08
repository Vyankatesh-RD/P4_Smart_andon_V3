// ════════════════════════════════════════════════════════════
//  RECEIVER 1 — DUAL MODE  (ESP32, Arduino core 3.x)   rev R1-v4
//
//  SWITCH LOW  → RECEIVER MODE  (default)
//    Transmitter → [ESP-NOW] → THIS board → [UART] → Receiver2
//    Receives $D| frames, forwards verbatim to Receiver2.
//
//  SWITCH HIGH → TRANSMITTER MODE
//    S7-1200 PLC → [Modbus TCP] → THIS board → [UART] → Receiver2
//    Reads the PLC directly, builds the SAME $D| frame as the
//    Transmitter, sends to Receiver2.
//
//  CONFIRMED WORKING (transmitter mode):
//    PLC  : 192.168.0.1:502, MB_SERVER passive, LocalPort=502
//    Data : 12 registers at 0x0000, high-word-first DWord ✓
//
//  FRAME (defined by the Transmitter sketch — 8 fields, no CRC):
//    $D|powerKW|energyKWh|OrderId|MachineId|EmployeeID|WorkStatus|MCStatus|valid
//    e.g. $D|11.5|111.100|10000011|Machine 11|Mahesh|2|1|1
//    WorkStatus : 0 = START, 1 = STOP, 2 = IDLE   (see WS_* below)
//    MCStatus   : 0 = Ontime, 1 = Overdue
//    valid      : 1 = data good, 0 = no data
//
//  CHANGES R1-v4 (aligned to the Transmitter sketch):
//    - Protocol.h no longer used. Frame format is the Transmitter's.
//    - Transmitter mode builds that format from the PLC registers.
//    - Receiver mode checks the frame shape (log only) and forwards.
//    - ESP-NOW channel NOT forced (Transmitter doesn't force it either:
//      both stay on the default channel of an unconnected STA).
//    - UART 38400 kept (must equal Receiver2). Spinlock on lastFrame kept.
//
//  MODE SWITCH: GPIO33, internal pull-down
//    Open/LOW  = receiver mode
//    3V3/HIGH  = transmitter mode
//
//  UART2 TX: GPIO17 → Receiver2 PB11 (USART3 RX), COMMON GND required.
//    NOTE: on ESP32-WROVER modules (with PSRAM) GPIO16/17 are used by
//    the PSRAM — move UART_TX_PIN to a free GPIO (e.g. 4 or 25) there.
//  ENC28J60: GPIO5=CS  GPIO23=MOSI  GPIO18=SCK  GPIO19=MISO
//
//  Libraries: EthernetENC (Juraj Andrassy), ESP32 Arduino core 3.x
// ════════════════════════════════════════════════════════════

#include <SPI.h>
#include <EthernetENC.h>
#include <esp_now.h>
#include <WiFi.h>

// ╔══════════════════════════════════════════════════════════╗
// ║  USER CONFIG  ◄◄◄  EDIT THESE                            ║
// ╚══════════════════════════════════════════════════════════╝
#define MACHINE_INDEX      1      // which machine this chain displays
#define ENABLE_TX_WATCHDOG true   // restart if PLC silent for 20s

// ── Frame codes (MUST match Receiver2 and the Transmitter) ───
#define WS_START     0
#define WS_STOP      1
#define WS_IDLE      2
#define MC_ONTIME    0
#define MC_OVERDUE   1
#define FRAME_FIELDS 8            // fields after "$D|"
#define FRAME_MAX    200          // max frame bytes incl. terminator

// ── PLC register meaning (transmitter mode) ◄ CONFIRM vs PLC DB ──
// Register pair 2/3: machine run state. Assumed 1 = RUN, else STOP.
// Register pair 4/5: plan state.        Assumed 1 = Overdue, else Ontime.
// Register pair 0/1: power in WATTS → sent as kW.
#define PLC_RUN_VALUE      1
#define PLC_OVERDUE_VALUE  1

// ── Pins ─────────────────────────────────────────────────────
#define ONBOARD_LED     2
#define MODE_BUTTON_PIN 33
#define UART_BAUD       38400     // ◄ MUST equal UART_BAUD in Receiver2
#define UART_RX_PIN     16
#define UART_TX_PIN     17
#define ENC_CS_PIN      5
#define ENC_SCK_PIN     18
#define ENC_MISO_PIN    19
#define ENC_MOSI_PIN    23

// ── Network (transmitter mode) ────────────────────────────────
byte      ethMAC[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0x02 };
IPAddress myIP  (192, 168, 0, 10);
IPAddress plcIP (192, 168, 0,  1);
IPAddress gw    (192, 168, 0,  1);
IPAddress sn    (255, 255, 255, 0);
const int  PORT    = 502;
const long POLL_MS = 1000;

// ── Modbus sizing (single S7-1200, one machine's DB) ──────────
#define MACHINES         1
#define REGS_PER_MACHINE 12
#define TOTAL_REGISTERS  (MACHINES * REGS_PER_MACHINE)

// ── Machine data ──────────────────────────────────────────────
struct MachineData {
  float   powerW;
  float   energyKWh;
  int32_t runState;     // raw PLC value, see PLC_RUN_VALUE
  int32_t planState;    // raw PLC value, see PLC_OVERDUE_VALUE
  int32_t workOrder;
  int32_t machineNo;
  int32_t employeeID;
  bool    valid;
};
MachineData machine[MACHINES];

// ── Mode state ────────────────────────────────────────────────
enum Mode { MODE_RECEIVER=0, MODE_TRANSMITTER=1 };
Mode currentMode = MODE_RECEIVER;
int  btnStableLevel=LOW, btnLastRead=LOW;
unsigned long btnLastChange=0;
const unsigned long BTN_DEBOUNCE_MS=50;

// ── Receiver state ────────────────────────────────────────────
// Written by the ESP-NOW callback (Wi-Fi task), read by loop():
// every access goes through frameMux so a frame can never be torn.
portMUX_TYPE  frameMux = portMUX_INITIALIZER_UNLOCKED;
char          lastFrame[250];
volatile bool newData=false;
volatile unsigned long lastRxMs=0, frameCount=0;

// ── Transmitter state ─────────────────────────────────────────
EthernetClient client;
byte txBuf[12], rxBuf[512];
bool plcOK=false, ethInitialised=false;
unsigned long lastPoll=0, lastEnergy=0, lastPlcSuccess=0;
#define WDT_TIMEOUT_MS 20000UL

// ═══════════════════════════════════════════════════════════════
//  ESP-NOW receive callback  (runs in the Wi-Fi task, not an ISR)
// ═══════════════════════════════════════════════════════════════
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if(len<=0) return;
  if(len>=(int)sizeof(lastFrame)) len=sizeof(lastFrame)-1;
  portENTER_CRITICAL(&frameMux);
  memcpy(lastFrame,data,len); lastFrame[len]='\0';
  newData=true; lastRxMs=millis(); frameCount++;
  portEXIT_CRITICAL(&frameMux);
}

// ── LED ──────────────────────────────────────────────────────
void blinkLED(int n=1, int on=60, int off=60) {
  for(int i=0;i<n;i++){
    digitalWrite(ONBOARD_LED,HIGH); delay(on);
    digitalWrite(ONBOARD_LED,LOW);  if(i<n-1)delay(off);
  }
}

// ── Watchdog ──────────────────────────────────────────────────
void kickWatchdog() { lastPlcSuccess=millis(); }
void checkWatchdog() {
#if ENABLE_TX_WATCHDOG
  if(millis()-lastPlcSuccess>=WDT_TIMEOUT_MS) {
    Serial.println("!!! WDT — restarting"); ESP.restart();
  }
#endif
}

// ── Frame shape check (log only): "$D|" + exactly 8 printable fields ─
bool frameLooksValid(const char *f) {
  if(strncmp(f,"$D|",3)!=0) return false;
  int bars=0;
  for(const char *p=f+3; *p; p++){
    if(*p=='|') bars++;
    else if(*p<0x20 || *p>0x7E) return false;
  }
  return bars==FRAME_FIELDS-1 && strlen(f)<FRAME_MAX;
}

// ── Ethernet lazy init ────────────────────────────────────────
void ensureEthernet() {
  if(ethInitialised) return;
  Serial.println("[ETH] Init ENC28J60...");
  SPI.begin(ENC_SCK_PIN,ENC_MISO_PIN,ENC_MOSI_PIN,ENC_CS_PIN);
  SPI.setFrequency(8000000);
  Ethernet.init(ENC_CS_PIN);
  Ethernet.begin(ethMAC,myIP,gw,gw,sn);
  delay(2000); ethInitialised=true;
  Serial.printf("[ETH] IP:%s → PLC:%s:%d\n",
    Ethernet.localIP().toString().c_str(),plcIP.toString().c_str(),PORT);
}

// ═══════════════════════════════════════════════════════════════
//  MODBUS  (FC03, start 0x0000, 12 regs)
//  Siemens MB_SERVER: HIGH word of each DWord arrives first.
//  Confirmed correct — raw[0]<<16|raw[1] gives real values.
// ═══════════════════════════════════════════════════════════════
void buildRequest() {
  txBuf[0]=0x00;txBuf[1]=0x01; txBuf[2]=0x00;txBuf[3]=0x00;
  txBuf[4]=0x00;txBuf[5]=0x06; txBuf[6]=0x01; txBuf[7]=0x03;
  txBuf[8]=0x00;txBuf[9]=0x00;
  txBuf[10]=(TOTAL_REGISTERS>>8)&0xFF;
  txBuf[11]= TOTAL_REGISTERS    &0xFF;
}

int getResponse() {
  unsigned long t=millis();
  while(!client.available()&&millis()-t<3000) delay(5);
  if(!client.available()) return 0;
  int idx=0; unsigned long last=millis();
  while(millis()-last<800&&idx<512){
    while(client.available()&&idx<512){rxBuf[idx++]=client.read();last=millis();}
  }
  return idx;
}

bool parseValues(int len) {
  int exp=TOTAL_REGISTERS*2;
  if(len<=8){Serial.println("[PLC] Too short");return false;}
  if(rxBuf[7]!=0x03){Serial.println("[PLC] Bad FC");return false;}
  if(rxBuf[8]!=exp){Serial.printf("[PLC] Bytes %d≠%d\n",rxBuf[8],exp);return false;}

  uint16_t raw[TOTAL_REGISTERS];
  for(int i=0;i<TOTAL_REGISTERS;i++){int o=9+i*2;raw[i]=((uint16_t)rxBuf[o]<<8)|rxBuf[o+1];}

  for(int m=0;m<MACHINES;m++){
    int b=m*REGS_PER_MACHINE;
    machine[m].powerW     = (float)(((int32_t)raw[b+ 0]<<16)|raw[b+ 1]);
    machine[m].runState   =         ((int32_t)raw[b+ 2]<<16)|raw[b+ 3];
    machine[m].planState  =         ((int32_t)raw[b+ 4]<<16)|raw[b+ 5];
    machine[m].workOrder  =         ((int32_t)raw[b+ 6]<<16)|raw[b+ 7];
    machine[m].machineNo  =         ((int32_t)raw[b+ 8]<<16)|raw[b+ 9];
    machine[m].employeeID =         ((int32_t)raw[b+10]<<16)|raw[b+11];
    machine[m].valid      = true;
  }
  return true;
}

void readServer() {
  if(!client.connected()){
    plcOK=false;
    Serial.print("[PLC] Connecting... ");
    if(!client.connect(plcIP,PORT)){Serial.println("FAILED");delay(500);return;}
    Serial.println("OK");
  }
  buildRequest(); client.write(txBuf,12);
  int len=getResponse();
  if(len==0){plcOK=false;Serial.println("[PLC] No response");client.stop();return;}
  plcOK=parseValues(len);
  if(plcOK) kickWatchdog();
}

// ═══════════════════════════════════════════════════════════════
//  BUILD AND EMIT $D| FRAME  (transmitter mode)
//  Same 8-field format as the Transmitter sketch:
//    $D|powerKW|energyKWh|OrderId|MachineId|EmployeeID|WorkStatus|MCStatus|valid
//  MachineId   = "Machine <machineNo register>"
//  EmployeeID  = numeric employee ID register (Receiver2 shows the
//                name from its local table + "ID:n" for numeric IDs)
// ═══════════════════════════════════════════════════════════════
void emitFrame() {
  int mIdx=MACHINE_INDEX-1;
  if(mIdx<0||mIdx>=MACHINES){
    Serial.printf("[TX] Bad MACHINE_INDEX %d\n",MACHINE_INDEX); return;
  }
  MachineData& md=machine[mIdx];
  bool ok = plcOK && md.valid;

  float kw  = md.powerW / 1000.0f;
  float kwh = md.energyKWh;
  if(isnan(kw)  || isinf(kw))  kw  = 0.0f;
  if(isnan(kwh) || isinf(kwh)) kwh = 0.0f;

  int ws = (md.runState  == PLC_RUN_VALUE)     ? WS_START   : WS_STOP;
  int mc = (md.planState == PLC_OVERDUE_VALUE) ? MC_OVERDUE : MC_ONTIME;

  char frame[FRAME_MAX];
  int n = snprintf(frame, sizeof(frame), "$D|%.1f|%.3f|%ld|Machine %ld|%ld|%d|%d|%d",
                   kw, kwh, (long)md.workOrder, (long)md.machineNo,
                   (long)md.employeeID, ws, mc, ok ? 1 : 0);
  if(n<=0 || n>=(int)sizeof(frame)){ Serial.println("[TX] frame build failed"); return; }

  Serial2.print(frame);
  Serial2.print("\r\n");
  Serial.printf("[TX→UART] M%d: %s\n",MACHINE_INDEX,frame);
}

// ═══════════════════════════════════════════════════════════════
//  MODE TRANSITIONS
// ═══════════════════════════════════════════════════════════════
void enterTransmitterMode() {
  Serial.println("\n>>> TRANSMITTER MODE <<<");
  ensureEthernet();
  newData=false; lastPoll=0; lastPlcSuccess=millis();
  blinkLED(2,120,120);
}

void enterReceiverMode() {
  Serial.println("\n>>> RECEIVER MODE <<<");
  if(client.connected()) client.stop();
  plcOK=false; newData=false; lastRxMs=0;
  blinkLED(1,120,0);
}

void updateMode() {
  int raw=digitalRead(MODE_BUTTON_PIN);
  if(raw!=btnLastRead){btnLastRead=raw;btnLastChange=millis();}
  if(millis()-btnLastChange>=BTN_DEBOUNCE_MS && raw!=btnStableLevel){
    btnStableLevel=raw;
    Mode want=(btnStableLevel==HIGH)?MODE_TRANSMITTER:MODE_RECEIVER;
    if(want!=currentMode){
      currentMode=want;
      if(currentMode==MODE_TRANSMITTER) enterTransmitterMode();
      else                              enterReceiverMode();
    }
  }
}

// ═══════════════════════════════════════════════════════════════
//  PER-MODE WORK
// ═══════════════════════════════════════════════════════════════
void runReceiver() {
  // Take a consistent snapshot of the frame under the lock.
  char fwd[sizeof(lastFrame)];
  bool have=false;
  unsigned long count=0, rxMs=0;
  portENTER_CRITICAL(&frameMux);
  if(newData){
    memcpy(fwd,lastFrame,sizeof(fwd));
    newData=false; have=true;
  }
  count=frameCount; rxMs=lastRxMs;
  portEXIT_CRITICAL(&frameMux);

  if(have){
    // Strip any CR/LF the sender may have included in the payload.
    size_t n=strlen(fwd);
    while(n && (fwd[n-1]=='\r'||fwd[n-1]=='\n')) fwd[--n]='\0';

    // Shape check for logging only — forwarded regardless;
    // Receiver2 validates every field and drops bad frames.
    if(!frameLooksValid(fwd))
      Serial.println("[RX] WARNING: frame not in $D| 8-field format — forwarding anyway");

    Serial2.print(fwd);
    Serial2.print("\r\n");
    Serial.printf("[RX→UART #%lu] %s\n",count,fwd);
    blinkLED(1,5,0);
  }
  static unsigned long lw=0;
  if(rxMs!=0&&millis()-rxMs>5000UL&&millis()-lw>5000UL){
    lw=millis(); Serial.println("[RX] No ESP-NOW in 5s");
  }
}

void runTransmitter() {
  ensureEthernet(); Ethernet.maintain();
  unsigned long now=millis();
  checkWatchdog();
  if(now-lastEnergy>=1000UL){
    lastEnergy=now;
    if(plcOK) for(int m=0;m<MACHINES;m++)
      if(machine[m].powerW>0)
        machine[m].energyKWh+=machine[m].powerW/3600000.0f;
  }
  if(now-lastPoll>=(unsigned long)POLL_MS){
    lastPoll=now; readServer(); emitFrame();
  }
}

// ═══════════════════════════════════════════════════════════════
//  SETUP
// ═══════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200); delay(300);
  memset(machine,0,sizeof(machine));
  Serial2.begin(UART_BAUD,SERIAL_8N1,UART_RX_PIN,UART_TX_PIN);
  pinMode(ONBOARD_LED,OUTPUT); digitalWrite(ONBOARD_LED,LOW);
  pinMode(MODE_BUTTON_PIN,INPUT_PULLDOWN);
  blinkLED(2,100,100);

  WiFi.mode(WIFI_STA);
  delay(100);
  if(esp_now_init()!=ESP_OK){
    Serial.println("[ESP-NOW] Init FAILED"); while(true){blinkLED(5,100,100);delay(500);}
  }
  esp_now_register_recv_cb(onDataRecv);

  btnStableLevel=digitalRead(MODE_BUTTON_PIN);
  btnLastRead=btnStableLevel;
  currentMode=(btnStableLevel==HIGH)?MODE_TRANSMITTER:MODE_RECEIVER;

  Serial.println("\n=== RECEIVER 1 — DUAL MODE (R1-v4) ===");
  Serial.printf("MAC  : %s   ◄ must be in the Transmitter's displays[] table\n",WiFi.macAddress().c_str());
  Serial.printf("Mode : %s\n",currentMode==MODE_TRANSMITTER?"TRANSMITTER":"RECEIVER");
  Serial.printf("PLC  : %s:%d  (transmitter mode)\n",plcIP.toString().c_str(),PORT);
  Serial.printf("UART2 TX GPIO%d @ %d baud → Receiver2 PB11\n",UART_TX_PIN,UART_BAUD);
  Serial.println("======================================\n");

  if(currentMode==MODE_TRANSMITTER) enterTransmitterMode();
}

// ═══════════════════════════════════════════════════════════════
//  LOOP
// ═══════════════════════════════════════════════════════════════
void loop() {
  updateMode();
  if(currentMode==MODE_TRANSMITTER) runTransmitter();
  else                              runReceiver();
}
