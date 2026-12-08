// ════════════════════════════════════════════════════════════════
//  RECEIVER 2 — STM32F103C8 (Blue Pill) — 2 x 80x40 HUB75 dashboard
//  Port of the ESP32 "receiver2_final_dashboard" (calibrated band map)
//  STATUS: ENGINEERING PROTOTYPE — not yet run on the panels with this
//          UART revision. Parser verified on host against frames from
//          the Transmitter sketch and Receiver1 R1-v4.
//
//  PANEL_DRIVER 1 : ICND2046AP + ICN2012  (plain shift-register driver)
//  PANEL_DRIVER 2 : ICND1065L  + ICN2012  (S-PWM driver, P4-8040102 V1.1)
//                   -> experimental: same 160x20 1/10 addressing and
//                      band map assumed, NOT verified on that panel.
//
//  Each 80x40 panel is driven exactly like on the ESP32: as a 160x20
//  block, 1/10 scan, A..D address lines, then the calibrated band map
//  folds it back to 80x40. 2 panels chained -> 320x20 total.
//
//  TOOLCHAIN
//    Core   : Roger Clark Arduino_STM32 (libmaple), "Generic STM32F103C
//             series", STM32F103C8, 72 MHz. NOT the official STM32duino.
//    Library: DMD_STM32 by board707 v1.2.18, Adafruit GFX.
//
//  WIRING (v4)  Blue Pill -> HUB75 IN of the BOTTOM panel (first in chain)
//    R1 PA0  G1 PA1  B1 PA2  R2 PA3  G2 PA4  B2 PA5  CLK PA6
//    A PB5 (moved from PB12)  B PB13  C PB14  D PB15
//    E  -> panel E position is GND, nothing connected. PB8 is a dummy
//          output used only by the 1/20 build; leave PB8 unconnected.
//    LAT PB7   OE PB0   GND -> HUB75 GND
//    Library rules met: RGB+CLK all on port A, mux all on port B,
//    OE on PB0 (allowed: PB0/PB1/PA6/PA7).
//    PA15/PB3/PB4 are JTAG pins -> JTAG disabled at boot, SWD kept.
//    setup() checks these port rules and halts with an error if broken.
//
//  UART from Receiver1: ESP32 GPIO17 (TX) -> PB11 (USART3 RX), GND common
//    38400 8N1 (MUST equal UART_BAUD in Receiver1)
//    Frame defined by the Transmitter sketch (8 fields, no CRC):
//    $D|powerKW|energyKWh|OrderId|MachineId|EmployeeID|WorkStatus|MCStatus|valid
//    e.g. $D|11.5|111.100|10000011|Machine 11|Mahesh|2|1|1
//    WorkStatus 0=START 1=STOP 2=IDLE   MCStatus 0=Ontime 1=Overdue
//    EmployeeID may be a name ("Mahesh") or a number ("410" -> local
//    name table + "ID:410").
//  Debug log: PA9 (USART1 TX), 115200
//
//  CHANGES v9 (aligned to the Transmitter sketch):
//    - Protocol.h no longer used; parser reads the Transmitter's format.
//    - No CRC on this format, so every field is checked strictly
//      (numbers must be numbers, codes in range, printable text only).
//    - Power arrives in kW (was parsed as W before -> 1.5 kW showed 0.0).
//    - OrderId / MachineId / EmployeeID kept as text.
//    - Ticker: "<employee>  <MachineId>".
//    - TEST_MODE 0, UART 38400, rxLine 200 bytes (from v8) kept.
// ════════════════════════════════════════════════════════════════

#include <Arduino.h>
#define FW_VERSION "v9"     // shown on boot screen + serial banner
#include <libmaple/iwdg.h>
#include "DMD_RGB.h"
#include "DMD_SPWM_Driver.h"

// ╔══════════════════════════════════════════════════╗
// ║  USER SETTINGS                                   ║
// ╚══════════════════════════════════════════════════╝
#define PANEL_DRIVER       2        // 1 = ICND2046AP, 2 = ICND1065L
#define TEST_MODE          0        // 0 = live UART  ◄ must be 0 to receive data
                                    // 1 = calibration, 2 = dummy data, 3 = single-dot probe,
                                    // 5 = register-profile scan (ICND1065L),
                                    // 6 = row staircase (mapping test)

// Number of panels PHYSICALLY chained. Must match the hardware: the
// ICND1065L shifts data AND chip settings through the whole chain.
#define N_PANELS           1

// ICND1065L register profile (chip settings incl. ghosting/blanking).
//   0   = library default registers
//   N   = saved profile "regtype N" from DMD_STM32/register_test/profiles
//         (must match PANEL_GEOM: 1/10 -> 32,61,93,94,106,107,113,138,149,
//          150,152,159,160,205,207,208,264,379,410 ; 1/20 -> 33,34,380,387)
//   Find the best N with TEST_MODE 5, then set it here.
#define REG_PROFILE        0
#define REG_SCAN_HOLD_MS   8000     // TEST_MODE 5: time per profile

// Panel geometry:
//  10 = 160x20 fold, 1/10 scan, A..D + band map  (panel E pin is GND -> 1/10 expected)
//  20 = 80x40, 1/20 scan, straight mapping       (the setting that once lit this panel)
#define PANEL_GEOM         10

// Orientation (same meaning as the ESP32 version)
#if N_PANELS == 1
#define PANEL_TOP          0        // single panel shows the TOP zone, upright
#define PANEL_BOTTOM       0xFF     // no bottom panel
#define ROTATE_TOP_180     false
#define ROTATE_BOTTOM_180  false
#else
#define PANEL_BOTTOM       0        // chain index of bottom panel
#define PANEL_TOP          1        // chain index of top panel  (swap if panels swapped)
#define ROTATE_TOP_180     false
#define ROTATE_BOTTOM_180  true
#endif
#define FLIP_X             false
#define FLIP_Y             false
// The ESP32 and STM32 libraries may shift columns in opposite order.
// If text is mirrored AND left/right halves are swapped, set true.
#define REVERSE_DMA_X      false

#define BRIGHTNESS         180      // ICND2046AP only (0..255)
#define SPWM_BRIGHT_SHIFT  1        // ICND1065L only: 0 = full, +1 halves
#define DISPLAY_MS         40
#define POWER_WARN_W       8000
#define UART_BAUD          38400    // ◄ MUST equal UART_BAUD in Receiver1
#define UART_LINK_DEAD_MS  3000UL
#define TEST_CYCLE_MS      4000UL
#define WDT_RELOAD         625      // ~4 s

#define DATA_SERIAL        Serial3  // PB11 RX
#define DBG                Serial1  // PA9 TX
#define LED_PIN            PC13

// ╔══════════════════════════════════════════════════╗
// ║  PANEL OBJECT                                    ║
// ╚══════════════════════════════════════════════════╝
#define PANEL_W   80
#define PANEL_H   40
#define BAND      10
#define DMA_W    160
#define DMA_H     20
#define CHAIN      N_PANELS

// 160x20 "plain" panel, 4 mux lines (A..D), 1/10 scan
#define RGB160x20plainS10  4,160,20,10,0
#if PANEL_GEOM == 20
  #define PANEL_TEMPLATE RGB80x40plainS20     // library template: 5 mux (A..E), 1/20
#else
  #define PANEL_TEMPLATE RGB160x20plainS10
#endif

uint8_t mux_list[]       = { PB5, PB13, PB14, PB15, PB8 };    // A B C D (E dummy, unconnected)
// CLK MUST be on the same port as R/G/B (port A here): the library writes
// colour data AND clock edges through the CLK pin's port register.
// CLK on PB7 sent the colour bits to port B (OE, C, D) -> blank panel.
uint8_t custom_rgbpins[] = { PA6, PA0, PA1, PA2, PA3, PA4, PA5 };   // CLK, R1,G1,B1, R2,G2,B2
#define DMD_PIN_nOE   PB0    // OE, must be PB0/PB1/PA6/PA7
#define DMD_PIN_SCLK  PB7    // LAT (any port)

#if PANEL_DRIVER == 1
DMD_RGB<PANEL_TEMPLATE, COLOR_4BITS_Packed>
    dmd(mux_list, DMD_PIN_nOE, DMD_PIN_SCLK, custom_rgbpins, CHAIN, 1, false);
#elif PANEL_DRIVER == 2
// Subclass only to reach the driver's protected add_config_regs(): the
// driver already re-sends its register list to the chip one word per frame,
// so swapping the list applies a saved profile within ~22 frames (~1 s).
template <int... Pars>
class DMD_RGB_ICN1065_Regs : public DMD_RGB_ICN1065<Pars...> {
public:
  using DMD_RGB_ICN1065<Pars...>::DMD_RGB_ICN1065;
  void setRegs(const uint16_t *w, uint8_t n) { this->add_config_regs((uint16_t *)w, n); }
};
DMD_RGB_ICN1065_Regs<PANEL_TEMPLATE, COLOR_4BITS_Packed>
    dmd(mux_list, DMD_PIN_nOE, DMD_PIN_SCLK, custom_rgbpins, CHAIN, 1, false);

// Saved ICND1065L profiles shipped with DMD_STM32 (flash only, ~136 B each)
struct RegProfile { uint16_t id; uint8_t count; uint16_t channel_words[3][22]; };
#define DMD_SPWM_REGISTER_TEST_BUILDING_PROFILE_ARRAY 1
#define DMD_SPWM_REGISTER_TEST_PROFILE_CHIP_ICND1065L 4
#define DMD_SPWM_REGISTER_TEST_PROFILE_CHIP 4
static const RegProfile REG_PROFILES[] = {
#if PANEL_GEOM == 20
#include "register_test/profiles/icnd1065l/icnd1065l_scan_20.h"
#else
#include "register_test/profiles/icnd1065l/icnd1065l_scan_10.h"
#endif
};
static const uint8_t REG_PROFILE_CNT = sizeof(REG_PROFILES) / sizeof(REG_PROFILES[0]);

// Apply profile by regtype id (0 = keep library default). Uses the Red
// word set for all lanes, like the library's own test (channel data 0).
bool applyRegProfileId(uint16_t id) {
  if (id == 0) return true;
  for (uint8_t i = 0; i < REG_PROFILE_CNT; i++)
    if (REG_PROFILES[i].id == id) {
      dmd.setRegs(REG_PROFILES[i].channel_words[0], REG_PROFILES[i].count);
      return true;
    }
  return false;
}
#else
#error "PANEL_DRIVER must be 1 or 2"
#endif

// Calibrated band map (from ESP32 sweeps)
static const uint8_t BAND_COL_HALF[4] = { 1, 0, 1, 0 };
static const uint8_t BAND_ROW_HALF[4] = { 0, 0, 1, 1 };

// ╔══════════════════════════════════════════════════╗
// ║  LAYOUT (inside each 80x40 zone)                 ║
// ╚══════════════════════════════════════════════════╝
#define ROW1_OY    3
#define ROW2_OY   13
#define HDIV_OY   23
#define EMP_OY    30
#define LEFT_X     2
#define SCROLL_PPS       30.0f
#define SCROLL_GAP_PX    24
#define SCROLL_PAUSE_MS  1500UL

#define ZONE_TOP 0
#define ZONE_BOT 1

// Frame codes (MUST match the Transmitter and Receiver1)
#define WS_START      0
#define WS_STOP       1
#define WS_IDLE       2
#define MC_ONTIME     0
#define MC_OVERDUE    1
#define FRAME_FIELDS  8           // fields after "$D|"
#define FRAME_MAX     200         // max frame bytes incl. terminator
#define ORDER_LEN     12          // display limits for the text fields
#define MACHINE_LEN   16
#define EMP_LEN       16

// Clean single-stroke 5x8 font (no 2x2 pixel blocks), cap height 7 rows,
// row 7 = descender for g j p q y , ;   Digits are fixed 5 px wide so
// numbers never jump; letters/punctuation are proportional.
// Each entry: 5 column bytes (bit0 = top row), first used column, width.
struct Glyph { uint8_t col[5]; uint8_t x0; uint8_t w; };
static const Glyph FONT[95] = {
  {{0x00,0x00,0x00,0x00,0x00}, 0, 3}, // ' '
  {{0x00,0x00,0x5F,0x00,0x00}, 1, 3}, // '!'
  {{0x00,0x03,0x00,0x03,0x00}, 1, 3}, // '"'
  {{0x14,0x7F,0x14,0x7F,0x14}, 0, 5}, // '#'
  {{0x24,0x2A,0x7F,0x2A,0x12}, 0, 5}, // '$'
  {{0x23,0x10,0x08,0x04,0x62}, 0, 5}, // '%'
  {{0x36,0x49,0x55,0x22,0x50}, 0, 5}, // '&'
  {{0x00,0x00,0x03,0x00,0x00}, 1, 3}, // 'quote'
  {{0x00,0x1C,0x22,0x41,0x00}, 1, 3}, // '('
  {{0x00,0x41,0x22,0x1C,0x00}, 1, 3}, // ')'
  {{0x14,0x08,0x3E,0x08,0x14}, 0, 5}, // '*'
  {{0x08,0x08,0x3E,0x08,0x08}, 0, 5}, // '+'
  {{0x00,0x80,0x60,0x00,0x00}, 1, 3}, // ','
  {{0x00,0x08,0x08,0x08,0x00}, 1, 3}, // '-'
  {{0x00,0x00,0x40,0x00,0x00}, 1, 3}, // '.'
  {{0x60,0x10,0x08,0x04,0x03}, 0, 5}, // '/'
  {{0x3E,0x51,0x49,0x45,0x3E}, 0, 5}, // '0'
  {{0x00,0x42,0x7F,0x40,0x00}, 0, 5}, // '1'
  {{0x42,0x61,0x51,0x49,0x46}, 0, 5}, // '2'
  {{0x21,0x41,0x45,0x4B,0x31}, 0, 5}, // '3'
  {{0x18,0x14,0x12,0x7F,0x10}, 0, 5}, // '4'
  {{0x27,0x45,0x45,0x45,0x39}, 0, 5}, // '5'
  {{0x3C,0x4A,0x49,0x49,0x30}, 0, 5}, // '6'
  {{0x01,0x71,0x09,0x05,0x03}, 0, 5}, // '7'
  {{0x36,0x49,0x49,0x49,0x36}, 0, 5}, // '8'
  {{0x06,0x49,0x49,0x29,0x1E}, 0, 5}, // '9'
  {{0x00,0x00,0x24,0x00,0x00}, 1, 3}, // ':'
  {{0x00,0x80,0x64,0x00,0x00}, 1, 3}, // ';'
  {{0x08,0x14,0x22,0x41,0x00}, 0, 4}, // '<'
  {{0x14,0x14,0x14,0x14,0x14}, 0, 5}, // '='
  {{0x00,0x41,0x22,0x14,0x08}, 1, 4}, // '>'
  {{0x02,0x01,0x51,0x09,0x06}, 0, 5}, // '?'
  {{0x32,0x49,0x79,0x41,0x3E}, 0, 5}, // '@'
  {{0x7E,0x11,0x11,0x11,0x7E}, 0, 5}, // 'A'
  {{0x7F,0x49,0x49,0x49,0x36}, 0, 5}, // 'B'
  {{0x3E,0x41,0x41,0x41,0x22}, 0, 5}, // 'C'
  {{0x7F,0x41,0x41,0x41,0x3E}, 0, 5}, // 'D'
  {{0x7F,0x49,0x49,0x49,0x41}, 0, 5}, // 'E'
  {{0x7F,0x09,0x09,0x09,0x01}, 0, 5}, // 'F'
  {{0x3E,0x41,0x49,0x49,0x3A}, 0, 5}, // 'G'
  {{0x7F,0x08,0x08,0x08,0x7F}, 0, 5}, // 'H'
  {{0x00,0x41,0x7F,0x41,0x00}, 1, 3}, // 'I'
  {{0x20,0x40,0x41,0x3F,0x01}, 0, 5}, // 'J'
  {{0x7F,0x08,0x14,0x22,0x41}, 0, 5}, // 'K'
  {{0x7F,0x40,0x40,0x40,0x40}, 0, 5}, // 'L'
  {{0x7F,0x02,0x0C,0x02,0x7F}, 0, 5}, // 'M'
  {{0x7F,0x04,0x08,0x10,0x7F}, 0, 5}, // 'N'
  {{0x3E,0x41,0x41,0x41,0x3E}, 0, 5}, // 'O'
  {{0x7F,0x09,0x09,0x09,0x06}, 0, 5}, // 'P'
  {{0x3E,0x41,0x51,0x21,0x5E}, 0, 5}, // 'Q'
  {{0x7F,0x09,0x19,0x29,0x46}, 0, 5}, // 'R'
  {{0x46,0x49,0x49,0x49,0x31}, 0, 5}, // 'S'
  {{0x01,0x01,0x7F,0x01,0x01}, 0, 5}, // 'T'
  {{0x3F,0x40,0x40,0x40,0x3F}, 0, 5}, // 'U'
  {{0x1F,0x20,0x40,0x20,0x1F}, 0, 5}, // 'V'
  {{0x3F,0x40,0x38,0x40,0x3F}, 0, 5}, // 'W'
  {{0x63,0x14,0x08,0x14,0x63}, 0, 5}, // 'X'
  {{0x03,0x04,0x78,0x04,0x03}, 0, 5}, // 'Y'
  {{0x61,0x51,0x49,0x45,0x43}, 0, 5}, // 'Z'
  {{0x00,0x7F,0x41,0x41,0x00}, 1, 3}, // '['
  {{0x03,0x04,0x08,0x10,0x60}, 0, 5}, // 'backslash'
  {{0x00,0x41,0x41,0x7F,0x00}, 1, 3}, // ']'
  {{0x04,0x02,0x01,0x02,0x04}, 0, 5}, // '^'
  {{0x40,0x40,0x40,0x40,0x40}, 0, 5}, // '_'
  {{0x00,0x01,0x02,0x00,0x00}, 1, 3}, // '`'
  {{0x20,0x54,0x54,0x54,0x78}, 0, 5}, // 'a'
  {{0x7F,0x48,0x44,0x44,0x38}, 0, 5}, // 'b'
  {{0x38,0x44,0x44,0x44,0x20}, 0, 5}, // 'c'
  {{0x38,0x44,0x44,0x48,0x7F}, 0, 5}, // 'd'
  {{0x38,0x54,0x54,0x54,0x18}, 0, 5}, // 'e'
  {{0x08,0x7E,0x09,0x01,0x02}, 0, 5}, // 'f'
  {{0x18,0xA4,0xA4,0xA4,0x7C}, 0, 5}, // 'g'
  {{0x7F,0x08,0x04,0x04,0x78}, 0, 5}, // 'h'
  {{0x00,0x44,0x7D,0x40,0x00}, 1, 3}, // 'i'
  {{0x40,0x80,0x84,0x7D,0x00}, 0, 4}, // 'j'
  {{0x7F,0x10,0x28,0x44,0x00}, 0, 4}, // 'k'
  {{0x00,0x41,0x7F,0x40,0x00}, 1, 3}, // 'l'
  {{0x7C,0x04,0x78,0x04,0x78}, 0, 5}, // 'm'
  {{0x7C,0x08,0x04,0x04,0x78}, 0, 5}, // 'n'
  {{0x38,0x44,0x44,0x44,0x38}, 0, 5}, // 'o'
  {{0xFC,0x24,0x24,0x24,0x18}, 0, 5}, // 'p'
  {{0x18,0x24,0x24,0x24,0xFC}, 0, 5}, // 'q'
  {{0x7C,0x08,0x04,0x04,0x08}, 0, 5}, // 'r'
  {{0x48,0x54,0x54,0x54,0x20}, 0, 5}, // 's'
  {{0x04,0x3F,0x44,0x40,0x20}, 0, 5}, // 't'
  {{0x3C,0x40,0x40,0x20,0x7C}, 0, 5}, // 'u'
  {{0x1C,0x20,0x40,0x20,0x1C}, 0, 5}, // 'v'
  {{0x3C,0x40,0x30,0x40,0x3C}, 0, 5}, // 'w'
  {{0x44,0x28,0x10,0x28,0x44}, 0, 5}, // 'x'
  {{0x1C,0xA0,0xA0,0xA0,0x7C}, 0, 5}, // 'y'
  {{0x44,0x64,0x54,0x4C,0x44}, 0, 5}, // 'z'
  {{0x00,0x08,0x36,0x41,0x00}, 1, 3}, // '{'
  {{0x00,0x00,0x7F,0x00,0x00}, 1, 3}, // '|'
  {{0x00,0x41,0x36,0x08,0x00}, 1, 3}, // '}'
  {{0x08,0x04,0x08,0x10,0x08}, 0, 5}, // '~'
};
static inline const Glyph &glyphOf(char ch) {
  if (ch < 0x20 || ch > 0x7E) ch = '?';
  return FONT[ch - 0x20];
}


// ╔══════════════════════════════════════════════════╗
// ║  STATE                                           ║
// ╚══════════════════════════════════════════════════╝
uint16_t C_WHITE, C_AMBER, C_CYAN, C_LINE, C_WARN, C_ERR, C_GREEN, C_ORANGE, C_RED, C_DIM;

int32_t powerW = 0;                   // watts (frame carries kW)
int32_t workStatus = WS_STOP;         // 0 START / 1 STOP / 2 IDLE
int32_t mcStatus   = MC_ONTIME;       // 0 Ontime / 1 Overdue
bool    plcOK = false;
char    energyStr[16]              = "0.000";
char    orderStr[ORDER_LEN + 1]     = "";
char    machineStr[MACHINE_LEN + 1] = "";
char    empStr[EMP_LEN + 1]         = "";

char     rxLine[FRAME_MAX];
uint16_t rxPos = 0;
uint32_t lastGoodFrame = 0, badFrames = 0, goodFrames = 0;
bool     uartLinkOK = false;

struct {
  char     text[64];
  int16_t  textPxWidth, period;
  float    offset;
  uint32_t pauseUntil, lastTick;
  int8_t   cachedValid;
  char     cachedKey[EMP_LEN + MACHINE_LEN + 2];   // emp + '\x01' + machine
} scroll;

bool     staticDirty = true;
uint32_t lastDisplay = 0, lastHeartbeat = 0, lastTestCycle = 0, lastPushUs = 0, frames = 0;
uint8_t  testIdx = 0;

// ════════════════════════════════════════════════════════════════
//  PIXEL PIPELINE: zone (upright 80x40) -> rotation -> band map -> DMD
// ════════════════════════════════════════════════════════════════
static inline void zpx(uint8_t zone, int16_t x, int16_t y, uint16_t c) {
  if (x < 0 || x >= PANEL_W || y < 0 || y >= PANEL_H) return;
  uint8_t panel; bool rot;
  if (zone == ZONE_TOP) { panel = PANEL_TOP;    rot = ROTATE_TOP_180; }
  else                  { panel = PANEL_BOTTOM; rot = ROTATE_BOTTOM_180; }
  if (panel >= CHAIN) return;                 // zone has no physical panel
  if (rot) { x = PANEL_W - 1 - x; y = PANEL_H - 1 - y; }

#if PANEL_GEOM == 20
  // straight 80x40 per panel; chain index selects x offset
  if (FLIP_X) x = PANEL_W - 1 - x;
  if (FLIP_Y) y = PANEL_H - 1 - y;
  dmd.drawPixel(panel * PANEL_W + x, y, c);
  return;
#endif
  uint8_t band = y / BAND, inBand = y % BAND;
  int16_t fx = FLIP_X ? (PANEL_W - 1 - x) : x;
  int16_t fy = FLIP_Y ? (BAND - 1 - inBand) : inBand;
  int16_t dx = BAND_COL_HALF[band] * PANEL_W + fx;        // 0..159 inside panel
  if (REVERSE_DMA_X) dx = DMA_W - 1 - dx;
  dmd.drawPixel(panel * DMA_W + dx, BAND_ROW_HALF[band] * BAND + fy, c);
}

void zFill(uint8_t z, int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) {
  for (int16_t j = 0; j < h; j++) for (int16_t i = 0; i < w; i++) zpx(z, x + i, y + j, c);
}

// Draws one glyph with its left edge at x; returns its width in px.
uint8_t zChar(uint8_t z, int16_t x, int16_t y, char ch, uint16_t c) {
  const Glyph &g = glyphOf(ch);
  for (uint8_t k = 0; k < g.w; k++) {
    uint8_t bits = g.col[g.x0 + k];
    for (int8_t r = 0; r < 8; r++)            // 8 rows incl. descender
      if (bits & (1 << r)) zpx(z, x + k, y + r, c);
  }
  return g.w;
}

// Width in px of a string (1 px gap between glyphs, none after the last)
int16_t textW(const char *s) {
  int16_t w = 0;
  for (; *s; s++) w += glyphOf(*s).w + 1;
  return w ? w - 1 : 0;
}

void zText(uint8_t z, int16_t x, int16_t y, const char *s, uint16_t c) {
  for (; *s && x < PANEL_W; s++) {
    uint8_t w = glyphOf(*s).w;
    if (x + w > 0) zChar(z, x, y, *s, c);
    x += w + 1;
  }
}

void zTextRight(uint8_t z, int16_t y, const char *s, uint16_t c) {
  zText(z, PANEL_W - 1 - textW(s), y, s, c);   // last pixel at x=78, 1 px margin
}

// ════════════════════════════════════════════════════════════════
//  DATA HELPERS
// ════════════════════════════════════════════════════════════════
// Local name table, used when EmployeeID arrives as a NUMBER ("410").
// A text EmployeeID ("Mahesh") is shown as received.
const char *getEmployeeName(int32_t id) {
  switch (id) {
    case 1:   return "Rahul Sharma";
    case 2:   return "Amit Patel";
    case 3:   return "Priya Singh";
    case 4:   return "Suresh Kumar";
    case 5:   return "Neha Joshi";
    case 101: return "Test User";
    case 410: return "Test User 410";
    default:  return "Unknown";
  }
}
const char *getWorkStatusText(int32_t ws) { return ws == WS_START ? "START" : ws == WS_STOP ? "STOP" : ws == WS_IDLE ? "IDLE" : "---"; }
const char *getMcStatusText(int32_t ms)   { return ms == MC_ONTIME ? "Ontime" : ms == MC_OVERDUE ? "Overdue" : "---"; }

// kW with 1 decimal from watts, integer maths (no float printf in newlib-nano)
void getPowerStr(char *b, size_t n, int32_t w) {
  int32_t t = (w >= 0 ? w + 50 : w - 50) / 100;
  const char *sg = t < 0 ? "-" : "";
  if (t < 0) t = -t;
  snprintf(b, n, "%s%ld.%ld", sg, (long)(t / 10), (long)(t % 10));
}

static bool toLong(const char *s, int32_t &out) {
  if (!s || !*s) return false;
  char *e; long v = strtol(s, &e, 10);
  if (e == s || *e != '\0') return false;
  out = (int32_t)v; return true;
}

static bool allDigits(const char *s) {
  if (!*s) return false;
  for (; *s; s++) if (*s < '0' || *s > '9') return false;
  return true;
}

// Strict decimal: [-]digits[.digits]  (what "%.1f" / "%.3f" produce)
static bool isDecimal(const char *s) {
  if (*s == '-') s++;
  if (!(*s >= '0' && *s <= '9')) return false;
  while (*s >= '0' && *s <= '9') s++;
  if (*s == '.') {
    s++;
    if (!(*s >= '0' && *s <= '9')) return false;
    while (*s >= '0' && *s <= '9') s++;
  }
  return *s == '\0';
}

// "11.5" kW -> 11500 W, integer maths, max 999999 kW, 3 decimals used
static bool kwToWatts(const char *s, int32_t &out) {
  if (!isDecimal(s)) return false;
  bool neg = (*s == '-'); if (neg) s++;
  int32_t ip = 0; uint8_t nd = 0;
  while (*s >= '0' && *s <= '9') { if (++nd > 6) return false; ip = ip * 10 + (*s++ - '0'); }
  int32_t frac = 0, scale = 100;
  if (*s == '.') {
    s++;
    while (*s >= '0' && *s <= '9') { frac += (*s++ - '0') * scale; scale /= 10; }
  }
  int32_t w = ip * 1000 + frac;
  out = neg ? -w : w;
  return true;
}

// Copy a text field, truncated to the display limit
static void copyText(char *dst, size_t n, const char *src) {
  strncpy(dst, src, n - 1);
  dst[n - 1] = '\0';
}

// Parse one line in the Transmitter's format:
//   $D|powerKW|energyKWh|OrderId|MachineId|EmployeeID|WorkStatus|MCStatus|valid
// No CRC in this format, so every field is checked before ANY state
// is changed: a damaged line is dropped, never half-applied.
bool parseFrame(char *line) {
  if (strncmp(line, "$D|", 3) != 0) return false;

  // Manual split: keeps empty fields (strtok would merge "||").
  char *f[FRAME_FIELDS]; uint8_t n = 0;
  char *p = line + 3;
  f[n++] = p;
  for (; *p; p++) {
    if (*p == '|') {
      if (n >= FRAME_FIELDS) return false;          // too many fields
      *p = '\0'; f[n++] = p + 1;
    } else if (*p < 0x20 || *p > 0x7E) return false; // non-printable byte = line noise
  }
  if (n != FRAME_FIELDS) return false;

  int32_t pw, ws, mc, ok;
  if (!kwToWatts(f[0], pw))                                     return false;
  if (!isDecimal(f[1]) || strlen(f[1]) >= sizeof(energyStr))   return false;
  if (!f[2][0] || !f[3][0] || !f[4][0])                         return false;
  if (!toLong(f[5], ws) || ws < WS_START  || ws > WS_IDLE)     return false;
  if (!toLong(f[6], mc) || mc < MC_ONTIME || mc > MC_OVERDUE)  return false;
  if (!toLong(f[7], ok) || (ok != 0 && ok != 1))               return false;

  powerW     = pw;
  workStatus = ws;
  mcStatus   = mc;
  plcOK      = (ok == 1);
  copyText(energyStr,  sizeof(energyStr),  f[1]);
  copyText(orderStr,   sizeof(orderStr),   f[2]);
  copyText(machineStr, sizeof(machineStr), f[3]);
  copyText(empStr,     sizeof(empStr),     f[4]);
  return true;
}

void readUART() {
  uint32_t now = millis();
  while (DATA_SERIAL.available()) {
    char c = (char)DATA_SERIAL.read();
    if (c == '\n') {
      rxLine[rxPos] = '\0';
      if (rxPos && rxLine[rxPos - 1] == '\r') rxLine[rxPos - 1] = '\0';
      rxPos = 0;
      if (!rxLine[0]) continue;
      if (parseFrame(rxLine)) { lastGoodFrame = now; goodFrames++; uartLinkOK = true; staticDirty = true; }
      else badFrames++;
    } else if (rxPos < sizeof(rxLine) - 1) {
      rxLine[rxPos++] = c;
    } else { rxPos = 0; badFrames++; }          // over-long line: drop it
  }
  if (uartLinkOK && now - lastGoodFrame > UART_LINK_DEAD_MS) {
    uartLinkOK = false; staticDirty = true;
    DBG.println("[UART] timeout - link dead");
  }
}

void applyTestScenario(uint8_t i) {
  uartLinkOK = true; plcOK = true;
  switch (i) {
    case 0: powerW = 3200;  copyText(orderStr, sizeof(orderStr), "12345678");
            copyText(machineStr, sizeof(machineStr), "Machine 1"); copyText(empStr, sizeof(empStr), "1");
            workStatus = WS_START; mcStatus = MC_ONTIME;  break;
    case 1: powerW = 19500; copyText(orderStr, sizeof(orderStr), "87654321");
            copyText(machineStr, sizeof(machineStr), "Machine 2"); copyText(empStr, sizeof(empStr), "Amit");
            workStatus = WS_IDLE;  mcStatus = MC_ONTIME;  break;
    case 2: powerW = 0;     copyText(orderStr, sizeof(orderStr), "100");
            copyText(machineStr, sizeof(machineStr), "Machine 3"); copyText(empStr, sizeof(empStr), "3");
            workStatus = WS_STOP;  mcStatus = MC_OVERDUE; break;
    default: uartLinkOK = false; plcOK = false; break;
  }
  staticDirty = true;
}

// ════════════════════════════════════════════════════════════════
//  TICKER (smooth scroll with pause, same as ESP32 version)
//  Text: "<employee>  <MachineId>"; a numeric EmployeeID becomes
//  "<name from table>  ID:<n>  <MachineId>".
// ════════════════════════════════════════════════════════════════
void scrollRebuild(bool ok) {
  char key[sizeof(scroll.cachedKey)];
  snprintf(key, sizeof(key), "%s" "\x01" "%s", empStr, machineStr);
  if (scroll.cachedValid == (int8_t)ok && (!ok || strcmp(key, scroll.cachedKey) == 0)) return;
  scroll.cachedValid = ok;
  strcpy(scroll.cachedKey, key);
  if (!ok) {
    snprintf(scroll.text, sizeof(scroll.text), "--- NO DATA ---");
  } else {
    int32_t id;
    if (allDigits(empStr) && toLong(empStr, id))
      snprintf(scroll.text, sizeof(scroll.text), "%s  ID:%s  %s", getEmployeeName(id), empStr, machineStr);
    else
      snprintf(scroll.text, sizeof(scroll.text), "%s  %s", empStr, machineStr);
  }
  scroll.textPxWidth = textW(scroll.text);
  scroll.period      = scroll.textPxWidth + SCROLL_GAP_PX;
  scroll.offset      = 0.0f;
  scroll.lastTick    = millis();
  scroll.pauseUntil  = scroll.lastTick + SCROLL_PAUSE_MS;
}

void scrollTick() {
  uint32_t now = millis(), dt = now - scroll.lastTick;
  scroll.lastTick = now;
  if ((int32_t)(now - scroll.pauseUntil) < 0) return;
  scroll.offset += SCROLL_PPS * (float)dt / 1000.0f;
  if (scroll.offset >= scroll.period) {
    scroll.offset    -= scroll.period;
    scroll.pauseUntil = now + SCROLL_PAUSE_MS;
  }
}

// ════════════════════════════════════════════════════════════════
//  RENDERING
//  No room for a second frame buffer on the F103, so only what
//  changed is redrawn: the top two rows when data changes, the
//  ticker strip every frame.
// ════════════════════════════════════════════════════════════════
void drawStatic(uint8_t z, bool ok) {
  zFill(z, 0, 0, PANEL_W, HDIV_OY + 1, 0);
  for (int16_t x = 0; x < PANEL_W; x++) zpx(z, x, HDIV_OY, C_LINE);
  if (!ok) {
    zText(z, LEFT_X, ROW1_OY, "---", C_ERR);  zTextRight(z, ROW1_OY, "---", C_ERR);
    zText(z, LEFT_X, ROW2_OY, "---", C_ERR);  zTextRight(z, ROW2_OY, "---", C_ERR);
    return;
  }
  char s[16];
  zText(z, LEFT_X, ROW1_OY, orderStr, C_AMBER);           // OrderId as sent
  getPowerStr(s, sizeof(s), powerW);
  zTextRight(z, ROW1_OY, s, powerW > POWER_WARN_W ? C_WARN : C_WHITE);
  zText(z, LEFT_X, ROW2_OY, getWorkStatusText(workStatus),
        workStatus == WS_START ? C_GREEN : workStatus == WS_STOP ? C_RED : C_DIM);
  zTextRight(z, ROW2_OY, getMcStatusText(mcStatus),
             mcStatus == MC_ONTIME ? C_GREEN : mcStatus == MC_OVERDUE ? C_ORANGE : C_DIM);
}

void drawTicker(uint8_t z, bool ok) {
  zFill(z, 0, EMP_OY, PANEL_W, 8, 0);
  uint16_t c = ok ? C_CYAN : C_ERR;
  int16_t base = LEFT_X - (int16_t)scroll.offset;
  for (uint8_t k = 0; k < 2; k++) {
    int16_t cx = base + k * scroll.period;
    if (cx + scroll.textPxWidth < 0 || cx >= PANEL_W) continue;
    zText(z, cx, EMP_OY, scroll.text, c);
  }
}

void pushFrame() {
  uint32_t t0 = micros();
  dmd.swapBuffers(true);      // ICND1065L: uploads to panel SRAM; ICND2046AP: no-op
  lastPushUs = micros() - t0;
  frames++;
}

// Calibration: red frame, green diagonal from top-left, blue square
// top-left, digits + letters, "TOP"/"BOT" label, on each zone upright.
void drawCalibration() {
  dmd.fillScreen(0);
  for (uint8_t z = 0; z < 2; z++) {
    uint16_t R = dmd.Color888(255, 0, 0), G = dmd.Color888(0, 255, 0), B = dmd.Color888(0, 0, 255);
    for (int16_t x = 0; x < PANEL_W; x++) { zpx(z, x, 0, R); zpx(z, x, PANEL_H - 1, R); }
    for (int16_t y = 0; y < PANEL_H; y++) { zpx(z, 0, y, R); zpx(z, PANEL_W - 1, y, R); }
    for (int16_t i = 0; i < PANEL_H; i++) zpx(z, i, i, G);
    zFill(z, 2, 2, 4, 4, B);
    zText(z, 10, 12, "0123456789", C_WHITE);
    zText(z, 2, 22, "ABCDEFGHIJKLM", dmd.Color888(255, 255, 0));
    zTextRight(z, 31, z == ZONE_TOP ? "TOP" : "BOT", C_CYAN);
  }
}

// TEST_MODE 3: one white dot at a time on the TOP zone, 3 s each,
// printed on PA9. Write down where each dot really appears
// (column, row from the panel's top-left, starting at 0).
static const uint8_t PROBES[][2] = {
  {0,0},{1,0},{2,0},{3,0},{4,0},{7,0},{8,0},{15,0},{16,0},{31,0},{32,0},{79,0},
  {0,1},{0,2},{0,4},{0,8},{0,9},{0,10},{0,16},{0,19},{0,20},{0,21},{0,30},{0,39},{79,39}
};
void probeStep() {
  static uint8_t i = 0;
  static uint32_t last = 0;
  if (last && millis() - last < 3000) return;
  last = millis();
  dmd.fillScreen(0);
  zpx(ZONE_TOP, PROBES[i][0], PROBES[i][1], C_WHITE);
  zpx(ZONE_BOT, PROBES[i][0], PROBES[i][1], C_WHITE);
  char m[48];
  snprintf(m, sizeof(m), "[PROBE %u] logical x=%u y=%u", i, PROBES[i][0], PROBES[i][1]);
  DBG.println(m);
  i = (i + 1) % (sizeof(PROBES) / sizeof(PROBES[0]));
}

// TEST_MODE 5: cycle every saved profile. Each zone shows the profile id
// plus shapes that reveal ghosting: round o/0 bottoms, descenders, a lone
// horizontal line and isolated dots.
#if PANEL_DRIVER == 2
void regScanStep() {
  static int8_t idx = -1;
  static uint32_t last = 0;
  if (idx >= 0 && millis() - last < REG_SCAN_HOLD_MS) return;
  last = millis();
  idx = (idx + 1) % REG_PROFILE_CNT;
  dmd.setRegs(REG_PROFILES[idx].channel_words[0], REG_PROFILES[idx].count);
  char id[12];
  snprintf(id, sizeof(id), "REG %u", REG_PROFILES[idx].id);
  dmd.fillScreen(0);
  for (uint8_t z = 0; z < 2; z++) {
    zText(z, 1, 1, id, C_AMBER);
    zTextRight(z, 1, "o0O", C_WHITE);
    zText(z, 1, 11, "Singh 3.2", C_CYAN);
    zTextRight(z, 11, "19.5", C_GREEN);
    for (int16_t x = 0; x < PANEL_W; x++) zpx(z, x, 22, C_WHITE);   // ghost shows at row 23/21
    for (int16_t x = 2; x < PANEL_W; x += 6) zpx(z, x, 26, C_WHITE); // isolated dots
    zText(z, 1, 30, "Overdue 8888", C_ORANGE);
  }
  char m[64];
  snprintf(m, sizeof(m), "[REG] profile %u  (%u of %u)  hold %lus",
           REG_PROFILES[idx].id, idx + 1, REG_PROFILE_CNT, (unsigned long)(REG_SCAN_HOLD_MS / 1000));
  DBG.println(m);
}
#endif

// TEST_MODE 6: row staircase. Logical row y gets ONE pixel at x = 2*y
// (rows 0,5,10,... get 2 pixels as counting ticks). Colour = band:
// rows 0-9 red, 10-19 green, 20-29 blue, 30-39 white.
// Correct mapping = one clean diagonal of 40 single dots, top-left to
// bottom-right, colours in order. Any dot that is doubled, out of line or
// in the wrong colour band shows exactly which rows are mapped wrong.
void drawStaircase() {
  static const uint8_t RGB[4][3] = { {255,0,0}, {0,255,0}, {0,0,255}, {255,255,255} };
  dmd.fillScreen(0);
  for (uint8_t z = 0; z < 2; z++)
    for (int16_t y = 0; y < PANEL_H; y++) {
      const uint8_t *k = RGB[y / 10];
      uint16_t c = dmd.Color888(k[0], k[1], k[2]);
      zpx(z, 2 * y, y, c);
      if (y % 5 == 0) zpx(z, 2 * y + 1, y, c);
    }
}

void showBoot() {
  dmd.fillScreen(0);
  for (uint8_t z = 0; z < 2; z++) {
    zText(z, 1, 2,  "Mach.Monitor",  dmd.Color888(255, 200, 0));
    zText(z, 1, 12, "Para.Learning", dmd.Color888(0, 210, 255));
    zText(z, 1, 28, "Starting...",   dmd.Color888(0, 255, 100));
    zTextRight(z, 28, FW_VERSION,    dmd.Color888(255, 255, 255));
  }
  pushFrame();
  delay(3000);                // long enough to read the version
  dmd.fillScreen(0);
}

// ════════════════════════════════════════════════════════════════
//  SETUP / LOOP
// ════════════════════════════════════════════════════════════════
// Library port rules, checked at boot: CLK + 6 colour pins on one port,
// A..D(E) on one port, OE on a timer pin. Returns false on violation.
bool checkPinRules() {
  bool ok = true;
  for (uint8_t i = 1; i < 7; i++)
    if (portSetRegister(custom_rgbpins[i]) != portSetRegister(custom_rgbpins[0])) {
      DBG.print("PIN ERROR: colour pin index "); DBG.print(i);
      DBG.println(" is not on the same port as CLK"); ok = false;
    }
  for (uint8_t i = 1; i < sizeof(mux_list); i++)
    if (portSetRegister(mux_list[i]) != portSetRegister(mux_list[0])) {
      DBG.print("PIN ERROR: mux pin index "); DBG.print(i);
      DBG.println(" is not on the same port as A"); ok = false;
    }
  if (!(DMD_PIN_nOE == PB0 || DMD_PIN_nOE == PB1 || DMD_PIN_nOE == PA6 || DMD_PIN_nOE == PA7)) {
    DBG.println("PIN ERROR: OE must be PB0, PB1, PA6 or PA7"); ok = false;
  }
  return ok;
}

void setup() {
  afio_cfg_debug_ports(AFIO_DEBUG_SW_ONLY);   // free PB3/PB4/PA15, keep SWD
  DBG.begin(115200);
  DATA_SERIAL.begin(UART_BAUD);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  DBG.print("\n=== RECEIVER2 STM32 FINAL " FW_VERSION "  driver=");
  DBG.print(PANEL_DRIVER == 1 ? "ICND2046AP" : "ICND1065L");
  DBG.print("  TEST_MODE="); DBG.print(TEST_MODE);
  DBG.print("  GEOM=1/"); DBG.print(PANEL_GEOM);
  DBG.print("  N_PANELS="); DBG.print(N_PANELS);
  DBG.print("  UART="); DBG.println(UART_BAUD);
#if TEST_MODE != 0
  DBG.println("NOTE: TEST_MODE != 0 -> UART data is NOT read");
#endif
  if (!checkPinRules()) {                     // fast LED blink = wrong pin assignment
    while (true) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); }
  }

  dmd.init();
#if PANEL_DRIVER == 1
  dmd.setBrightness(BRIGHTNESS);
#else
  dmd.shiftColorBrightnessDown(SPWM_BRIGHT_SHIFT);
#endif
  DBG.println("[ok] dmd.init");
#if PANEL_DRIVER == 2
  if (!applyRegProfileId(REG_PROFILE)) {
    DBG.println("ERROR: REG_PROFILE not in the profile list for this PANEL_GEOM");
    while (true) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); }
  }
  DBG.print("[ok] register profile "); DBG.println((int)REG_PROFILE);
#endif

  C_WHITE  = dmd.Color888(255, 255, 255);
  C_AMBER  = dmd.Color888(255, 180,   0);
  C_CYAN   = dmd.Color888(  0, 220, 255);
  C_LINE   = dmd.Color888( 50,  50,  50);
  C_WARN   = dmd.Color888(255, 140,   0);
  C_ERR    = dmd.Color888(220,  30,  30);
  C_GREEN  = dmd.Color888(  0, 230,  80);
  C_ORANGE = dmd.Color888(255, 140,   0);
  C_RED    = dmd.Color888(220,  30,  30);
  C_DIM    = dmd.Color888(140, 140, 140);

  memset(&scroll, 0, sizeof(scroll));
  scroll.cachedValid = -1;

  showBoot();
#if TEST_MODE == 0
  while (DATA_SERIAL.available()) DATA_SERIAL.read();   // discard bytes received during boot
  rxPos = 0;
#elif TEST_MODE == 1
  drawCalibration();
#elif TEST_MODE == 6
  drawStaircase();
  DBG.println("STAIRCASE: expect one diagonal of 40 single dots, red/green/blue/white bands");
#elif TEST_MODE == 2
  applyTestScenario(0); testIdx = 1; lastTestCycle = millis();
#endif
  DBG.println("[ok] running");
  iwdg_init(IWDG_PRE_256, WDT_RELOAD);
}

void loop() {
  iwdg_feed();
  uint32_t now = millis();

#if TEST_MODE == 0
  readUART();
#elif TEST_MODE == 2
  if (now - lastTestCycle >= TEST_CYCLE_MS) {
    lastTestCycle = now;
    applyTestScenario(testIdx);
    testIdx = (testIdx + 1) % 4;
  }
#endif

  if (now - lastDisplay >= DISPLAY_MS) {
    lastDisplay = now;
#if TEST_MODE == 5 && PANEL_DRIVER == 2
    regScanStep();
#elif TEST_MODE == 3
    probeStep();
#elif TEST_MODE != 1 && TEST_MODE != 6   // 1 and 6 are static test screens
    bool ok = uartLinkOK && plcOK;
    scrollRebuild(ok);
    scrollTick();
    if (staticDirty) { drawStatic(ZONE_TOP, ok); drawStatic(ZONE_BOT, ok); staticDirty = false; }
#if TEST_MODE == 0
    readUART();              // drain the RX ring buffer between draw steps
#endif
    drawTicker(ZONE_TOP, ok);
    drawTicker(ZONE_BOT, ok);
#endif
#if TEST_MODE == 0
    readUART();
#endif
    pushFrame();             // ICND1065L needs continuous re-send
#if TEST_MODE == 0
    readUART();              // drain bytes that arrived during upload
#endif
  }

  if (now - lastHeartbeat >= 2000UL) {
    lastHeartbeat = now;
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    char pw[12], msg[220];
    getPowerStr(pw, sizeof(pw), powerW);
    snprintf(msg, sizeof(msg),
             "[ALIVE] frames=%lu push=%luus link=%d plc=%d P=%skW E=%s WO=%s M=%s EMP=%s WS=%s MC=%s good=%lu bad=%lu",
             (unsigned long)frames, (unsigned long)lastPushUs, uartLinkOK, plcOK, pw, energyStr,
             orderStr, machineStr, empStr,
             getWorkStatusText(workStatus), getMcStatusText(mcStatus),
             (unsigned long)goodFrames, (unsigned long)badFrames);
    DBG.println(msg);
  }
}
