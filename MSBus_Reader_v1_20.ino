/*
  MSBus_Reader_v1_20.ino
  ---------------------------------------------------------------
  Marantec Comfort 270 garage door controller for ESP32 + MAX3485.
  Sits on the opener's RS-485 MS-bus (the RJ12 "MS bus expansion
  module" socket), reads the door state and position, and opens /
  closes / stops the door by standing in for the maveo connect stick.
  Web page (door, details, diagnostics) plus MQTT with Home Assistant
  auto-discovery.

  Needs the "PubSubClient" library by Nick O'Leary (Library Manager).
  Needs ESP32 Arduino core 2.0.5 or newer (uses setRxFIFOFull,
  setRxTimeout and onReceive on HardwareSerial).
  Arduino IDE: keep this file in a folder named MSBus_Reader_v1_20.
  Updates over WiFi: Arduino IDE network port (ArduinoOTA, hostname
  below). There is no firmware-upload web page any more.

  ===============================================================
  WIRING
  ===============================================================
  Parts: ESP32 DevKitC-style board, MAX3485 (3.3 V RS-485 transceiver,
  8-pin DIP), a small buck converter (~24 V in, 5 V out), a 10 k
  resistor, a 100 nF capacitor, and a 6P6C (RJ12) plug for the opener.

  1. The opener's bus socket (RJ12 / 6P6C, labelled "Connection for
     MS bus expansion module", next to the 3/1/2/4/70/71 terminals).
     Its latch is offset to one side, so a standard plug needs filing.
     Pin  Wire colour     Measured (door idle)   Use
      1   brown-white     ~0 V                   not used (no connection)
      2   brown           ~1.84 V                RS-485 A  (data)
      3   green-white     ~1.46 V                RS-485 B  (data)
      4   green           0 V                    ground (same as terminal 70)
      5   orange-white    pulses up to ~18-24 V  power for the module
      6   orange          ~0 V                   not used (no connection)
     The maveo stick uses exactly the same four pins (2, 3, 4, 5); its
     edge-connector fingers 1 and 6 are bare.

  2. Power: bus pin 5 -> buck converter IN+, bus pin 4 -> buck IN-.
     Buck OUT+ (set to 5 V BEFORE connecting the ESP32) -> ESP32 5V0,
     buck OUT- -> ESP32 GND. Pin 5 goes ONLY to the buck converter -
     never to the MAX3485 or an ESP32 pin.

  3. MAX3485 (pin 1 is next to the notch/dot; pins 1-4 run down the
     left side, 5-8 back up the right side):
      pin 1 RO   -> ESP32 GPIO16 (UART2 RX)   received data
      pin 2 /RE  -+
      pin 3 DE   -+-> ESP32 GPIO4             joined; HIGH = transmit,
                  |                           LOW = receive
                  +-- 10 k to GND             keeps it in receive mode
                                              while the ESP32 boots/resets
      pin 4 DI   -> ESP32 GPIO17 (UART2 TX)   transmit data. Idles at
                                              3.3 V; if it reads 0 V the
                                              wire is on the wrong pin and
                                              the opener will ignore every
                                              command
      pin 5 GND  -> ESP32 GND and bus pin 4 (green)
      pin 6 A    -> bus pin 2 (brown)
      pin 7 B    -> bus pin 3 (green-white)
      pin 8 VCC  -> ESP32 3V3, with the 100 nF capacitor from pin 8 to
                    pin 5 right at the chip
     No termination resistor across A/B (the opener's bus doesn't want
     one; remove it if you use a MAX3485 breakout module that has one).
     If A/B are swapped, nothing decodes at all - swap them back.

  4. Unplug the maveo stick while this is connected with module
     emulation on: two modules answering the same poll collide.

  Quick checks with a multimeter (ESP32 running, idle):
     MAX3485 pin 4 to GND = ~3.3 V;  pins 2/3 to GND = 0 V;
     pin 8 to GND = 3.3 V;  buck output = 5 V.

  ===============================================================
  HOW THE OPENER TALKS TO THE EXPANSION MODULE
  ===============================================================
    The opener is the bus master. Every ~16 ms it sends a poll,
    F5 00 00 00 or F5 01 00 00 (the index alternates). The expansion
    module must answer each poll about 1.4 ms after the poll starts,
    with 75 <same index> 80 <d2>:
      d2 = 08  idle ("I'm here, nothing to do")
      d2 = 28  open,   d2 = 48  close  (sent in reply to ~10 polls in a row)
    There is no stop command: sending the direction the door is already
    moving in stops it (like pressing the remote again). The 75 frames
    are REPLIES only - sent unsolicited, the opener ignores them.

  Bus facts (from logic-analyser captures):
    - 115200 baud. The opener's own frames use 2 stop bits; the stick's
      75 replies use 1 stop bit. Either is accepted.
    - 5-byte messages: [type][index][d1][d2][crc]
    - CRC-8, poly 0xC5 reflected (0xA3), init 0x00, no final XOR,
      calculated over the first 4 bytes
    - Message types seen: E3, F5, FD, FE, one about every 4 ms (opener),
      plus 75 (the module's reply to each F5 poll)
    - E3 00 <ss> <ee>: door state. ss high nibble 0 stopped, 1 opening,
      2 closing, 3 reversing; ee 01 closed, 00 part open, other = open.
    - FD 0F: signed 16-bit big-endian position counter (auto-calibrated
      and persisted in Preferences at closed/open end stops)
    - FD 0F is only sent while the door MOVES (first seen when travel
      starts); once stopped it reads 00 00 / is absent. The closed end
      stop reads -1276 every time; the open end stop varies (+15 ... -33).
    - FE 01 (d2): bit 0x04 pulses for ~0.4 s whenever a command (remote /
      button / stop) is received; bit 0x08 is always set. Not the light.
    - Between frames nobody drives the bus (~0 V differential), so the
      MAX3485 picks up the odd junk byte; the decoder resyncs past them.

  Web page (/), four tabs:
    Door         status + Open / Stop / Close (smooth position animation)
    Details      bus stats, position calibration, travel times, stop leads
    Setup        WiFi and MQTT settings (/setup is a standalone copy, used
                 only in setup-AP mode)
    Diagnostics  capture, registers, events, test codes / module emulation

  Home Assistant (MQTT discovery):
    cover "Garage door" (device_class garage): Open / Stop / Close buttons
      and a position slider. Commands: <base>/door/set = OPEN|CLOSE|STOP,
      <base>/door/setpos = 0-100. State <base>/door/cover, position
      <base>/door/position. Needs module emulation on.
    Go to a position: the reader drives the door and sends the stop early
      by a stop lead - one for up, one for down, because the door coasts
      differently each way. Each starts from that direction's travel time
      (distance covered in 0.6 s) and is then learned from how far the
      door actually coasted after every stop. No stop-lead setting needed.
  GPIO4 is held LOW (receive-only) except while a frame is going out: a
  module-emulation reply (when emulation is on) or a raw test frame
  (Diagnostics > Test codes, needs transmit armed for 60 s).

  Version history: see CHANGELOG.md.
  ---------------------------------------------------------------
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <PubSubClient.h>
#include "driver/gpio.h"
#include "esp_timer.h"

#define FW_VERSION   "1.20"

// ---------------- Pins ----------------
static const int PIN_BUS_RX  = 16;   // MAX3485 RO
static const int PIN_BUS_TX  = 17;   // MAX3485 DI
static const int PIN_BUS_DIR = 4;    // MAX3485 /RE + DE, LOW = receive

// ---------------- Bus ----------------
static const uint32_t BUS_BAUD = 115200;
static const uint32_t BUS_TIMEOUT_MS = 5000;
HardwareSerial BusSerial(2);

// ---------------- Types (kept above all functions) ----------------
struct Reg {
  uint8_t  b0, b1, v2, v3;
  uint32_t count;      // times seen
  uint32_t changes;    // times the value changed
  uint32_t lastChange; // millis() of last change
  bool     used;
  // capture-log bookkeeping
  uint8_t  lg2, lg3;   // value last written to the capture log
  uint32_t lastLog;    // millis() of last capture-log write
  uint8_t  winChanges; // consecutive changes without a 2 s quiet gap
  bool     busy;       // changing constantly (counter): log at most 1/s
  bool     pend;       // a change is waiting to be logged
};

struct LogEntry { uint32_t t; char msg[72]; };

// Capture record, 12 bytes. For CK_NOTE, b0/b1 hold the note sequence number.
struct LogRec { uint32_t t; uint8_t kind, b0, b1, o2, o3, n2, n3, note; };
enum { CK_REG = 0, CK_NOTE = 1, CK_SNAP = 2, CK_TX = 3, CK_UNK = 4 };

// Door snapshot for go-to-position (v1.20)
struct GtSnap { uint8_t m; int16_t raw, c, o; bool valid, cal; int end; };

// Consistent copy of the door state for the main thread
struct Snap {
  bool known; uint8_t ss, ee; int16_t raw; int pct; uint8_t e3[5];
  uint32_t frames, lastFrame;
};

// ---------------- Shared-state lock ----------------
SemaphoreHandle_t dataMux = nullptr;
struct Lock {
  Lock()  { if (dataMux) xSemaphoreTakeRecursive(dataMux, portMAX_DELAY); }
  ~Lock() { if (dataMux) xSemaphoreGiveRecursive(dataMux); }
};

// ---------------- Web / WiFi ----------------
WebServer server(80);
Preferences prefs;
String cfgSsid, cfgPass, cfgHost;
bool apMode = false;

// ---------------- MQTT ----------------
WiFiClient netClient;
PubSubClient mqtt(netClient);
String cfgMqttHost, cfgMqttUser, cfgMqttPass;
uint16_t cfgMqttPort = 1883;
String devId, baseTopic, availTopic;
uint32_t mqttLastTry = 0, mqttLastSlow = 0, mqttLastState = 0;
bool mqttFailLogged = false;
String cDoor, cOpen, cMoving, cBus, cRaw, cPos, cIp, cTOpen, cTClose, cCover;
uint32_t mqttSubMs = 0;   // when the command topic was subscribed (retained-message guard)   // last published values

// ---------------- Register store ----------------
static const int MAX_REGS = 64;
Reg regs[MAX_REGS];
bool regFullLogged = false;

// ---------------- Event log ----------------
static const int LOG_SIZE = 40;
LogEntry logBuf[LOG_SIZE];
int logHead = 0, logCount = 0;
uint32_t logSeq = 0, logPubSeq = 0;

// ---------------- Capture log (rolling) ----------------
static const uint32_t CAP_LOG_MAX = 4000;          // records (48 KB, allocated at start-up)
static const uint32_t CAP_BUSY_GAP_MS = 1000;      // limit for constantly-changing registers
static const int NOTE_SLOTS = 64;                    // note texts kept (older ones lose their text)
LogRec *capLog = nullptr;
uint32_t capTotal = 0;      // records written since the last clear; slot = n % CAP_LOG_MAX
bool capRun = false;        // off at every boot; true = recording (Diagnostics > Capture)
uint16_t noteSeq = 0;       // notes added since the last clear
char noteText[NOTE_SLOTS][48];

// ---------------- Stats ----------------
uint32_t framesTotal = 0;
uint32_t bytesDropped = 0;
uint32_t unknownFrames = 0;
bool     unkSeen[256];
uint8_t  unkLogged = 0;
uint32_t lastFrameMs = 0;
uint32_t firstFrameMs = 0;
uint32_t fpsWindowStart = 0, fpsWindowFrames = 0;
float    framesPerSec = 0;

// ---------------- Test transmit ----------------
static const uint32_t TX_ARM_MS  = 60000;   // transmit switches itself off after this long
static const uint32_t TX_IDLE_US = 1500;    // wait for this much bus silence before sending

// Door OPEN/CLOSE burst, decoded from a maveo-app-triggered capture: type 75,
// alternating index 00/01, data1 always 80, data2 carries the command bit on
// top of the idle value (80 08). ~16 ms apart, matching the bus's own cadence
// for this type; 5 pairs matches the ~150 ms the app's own pulse lasted.
static const uint8_t  CMD_DATA2_OPEN   = 0x28;
static const uint8_t  CMD_DATA2_CLOSE  = 0x48;
static const int      CMD_PAIRS        = 5;
static const uint32_t CMD_FRAME_GAP_MS = 16;
volatile uint32_t lastRxUs = 0;             // esp_timer time (low 32 bits) of the last byte read

// ---------------- Module emulation ----------------
// The opener polls F5 <idx> 00 00 every ~16 ms; the module answers with
// 75 <idx> 80 <d2>. The stick's reply starts ~1.4 ms after the poll starts
// (the poll itself takes ~0.48 ms), i.e. ~0.9 ms after the poll ends.
static const uint8_t  EMU_D1          = 0x80;
static const uint8_t  EMU_D2_IDLE     = 0x08;
static const uint32_t EMU_REPLY_US    = 800;   // after we've read the poll's last byte
static const uint32_t EMU_LATE_US     = 2000;  // later than this: skip, could hit the next opener frame
static const int      EMU_CMD_REPLIES = 10;    // stick answered ~10 polls in a row with the command
volatile bool     emuOn = false;               // persisted ("emu")
volatile uint32_t emuAnswered = 0, emuLate = 0, emuYield = 0, emuPolls = 0;
volatile uint32_t emuLastPollMs = 0;
volatile uint32_t emuJunk = 0;                 // noise bytes ignored in the reply slot
uint32_t emuCmdQueuedMs = 0;                   // guarded by emuMux
static const uint32_t EMU_CMD_EXPIRE_MS = 1500; // a queued command not delivered by then is dropped
portMUX_TYPE emuMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t  emuCmd = 0;                           // guarded by emuMux
int      emuCmdLeft = 0;                       // guarded by emuMux
SemaphoreHandle_t txMux = nullptr;             // one transmitter at a time (bus task vs web /tx)
TaskHandle_t busTaskHandle = nullptr;

uint32_t txArmedUntil = 0;                  // millis() deadline, 0 = disarmed
bool     txWasArmed = false;
uint32_t txSent = 0, txLastMs = 0;

// ---------------- Door state & position ----------------
bool    doorKnown = false;
uint8_t doorSS = 0, doorEE = 0;
uint8_t lastE3[5] = {0};

static const int16_t  POS_CLOSED_SEED = -1276;
static const int16_t  POS_OPEN_SEED   = 15;
static const int      CAL_MIN_SPAN    = 300;    // counts between the two end stops
static const uint32_t CAL_DWELL_MS    = 2000;   // rest time before an end stop is learned
int16_t doorPosRaw = 0;
bool    posValid = false;              // a real FD 0F value has been seen since boot
bool    haveClosedPos = false, haveOpenPos = false;
int16_t posClosed = POS_CLOSED_SEED;   // auto-calibrated & saved at closed stop
int16_t posOpen   = POS_OPEN_SEED;     // auto-calibrated & saved at open stop
int     doorPosPct = -1;               // -1 until door state is known
int     endKind = 0;                   // 0 = not at an end stop, 1 = closed stop, 2 = open stop
uint32_t endSince = 0;
bool    endApplied = false;

// ---------------- Travel timers ----------------
// Only a FULL, uninterrupted trip counts: open = leaves the closed stop
// moving up and reaches the open stop without stopping or reversing;
// close = the same from the open stop down to the closed stop.
struct TravelStat { uint32_t n, last, sum, mn, mx; };   // times in ms
TravelStat tOpen  = {0, 0, 0, 0, 0};
TravelStat tClose = {0, 0, 0, 0, 0};
static const uint32_t TRIP_END_GRACE_MS = 1500;   // after stopping, wait this long for the end-stop flag
static const uint32_t TRIP_MIN_MS = 2000, TRIP_MAX_MS = 180000;   // outside this = not a real trip
uint8_t  tripDir = 0;          // 0 none, 1 timing an open, 2 timing a close
uint32_t tripStart = 0;
uint32_t tripStopAt = 0;       // millis() when motion stopped during the trip, 0 = still moving
int      lastStopKind = -1;    // end stop the door was resting at (-1 unknown)
uint8_t  lastMotion = 0xFF;    // motion nibble of the previous E3 frame (0xFF = none yet)
volatile bool travelDirty = false;   // new result to save (done in loop(), not the bus task)

// ---------------- Go to position (v1.20) ----------------
// Drives the door to a percentage (Home Assistant cover slider) and sends
// the stop early by a "stop lead" so the coast lands on the target. One
// lead per direction (the door coasts differently up and down). Each lead
// starts from that direction's travel time (distance covered in
// GT_LEAD_SEED_MS) and is then learned from how far the door actually
// coasted after every stop.
enum { GT_IDLE, GT_STOP_FIRST, GT_START, GT_MOVING, GT_SETTLE };
static const float    GT_LEAD_SEED_MS = 600.0f;  // initial guess: stop takes ~0.6 s of travel
static const float    GT_MIN_MOVE     = 2.0f;    // closer than this (%) = already there
uint8_t  gtState = GT_IDLE;
int      gtTarget = 0;
int8_t   gtDir = 0;               // +1 opening, -1 closing
uint32_t gtT = 0, gtStoppedMs = 0;
float    gtStopAt = 0;            // estimated position when the stop was sent
int16_t  gtLastRaw = 0;
uint32_t gtLastRawMs = 0;
bool     gtHaveRaw = false;
float    leadUp = -1, leadDown = -1;   // learned coast in %, -1 = not learned yet
uint32_t leadNUp = 0, leadNDown = 0;   // stops learned from
bool     leadDirty = false;

// =================================================================
// Helpers
// =================================================================
uint8_t crc8(const uint8_t *d, int n) {
  uint8_t c = 0;
  for (int i = 0; i < n; i++) {
    c ^= d[i];
    for (int b = 0; b < 8; b++) c = (c & 1) ? (c >> 1) ^ 0xA3 : (c >> 1);
  }
  return c;
}

bool knownType(uint8_t t) {
  return t == 0xE3 || t == 0xF5 || t == 0xFD || t == 0xFE;
}

void addLog(const char *fmt, ...) {
  Lock lk;
  LogEntry &e = logBuf[logHead];
  e.t = millis();
  va_list ap; va_start(ap, fmt);
  vsnprintf(e.msg, sizeof(e.msg), fmt, ap);
  va_end(ap);
  logHead = (logHead + 1) % LOG_SIZE;
  if (logCount < LOG_SIZE) logCount++;
  logSeq++;
}

String hex2(uint8_t v) {
  char b[3]; snprintf(b, sizeof(b), "%02X", v); return String(b);
}

String hexRow(const uint8_t *d) {
  String s;
  for (int i = 0; i < 5; i++) { if (i) s += ' '; s += hex2(d[i]); }
  return s;
}

const char *motionText(uint8_t ss) {
  switch (ss >> 4) {
    case 0: return "Stopped";
    case 1: return "Opening";
    case 2: return "Closing";
    case 3: return "Reversing / Fault";
    default: return "Moving (unknown)";
  }
}

String doorTextFor(bool known, uint8_t ss, uint8_t ee) {
  if (!known) return "No data yet";
  uint8_t m = ss >> 4;
  if (m == 1) return "Opening";
  if (m == 2) return "Closing";
  if (m == 3) return "Reversing / Fault";
  if (m != 0) return "Moving (unknown)";
  if (ee == 0x01) return "Closed";
  if (ee == 0x00) return "Partly open";
  return "Open";
}

String doorText() { return doorTextFor(doorKnown, doorSS, doorEE); }

Snap getSnap() {
  Lock lk;
  Snap s;
  s.known = doorKnown; s.ss = doorSS; s.ee = doorEE;
  s.raw = doorPosRaw;  s.pct = doorPosPct;
  memcpy(s.e3, lastE3, 5);
  s.frames = framesTotal; s.lastFrame = lastFrameMs;
  return s;
}

bool busAlive(uint32_t frames, uint32_t lastFrame) {
  return frames && (int32_t)(millis() - lastFrame) < (int32_t)BUS_TIMEOUT_MS;
}

String sanitizeHost(String h) {
  h.trim(); h.toLowerCase();
  String o;
  for (size_t i = 0; i < h.length() && o.length() < 31; i++) {
    char c = h[i];
    if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) o += c;
    else if (c == '-' || c == '_' || c == ' ' || c == '.') {
      if (o.length() && o[o.length() - 1] != '-') o += '-';
    }
  }
  while (o.length() && o[o.length() - 1] == '-') o.remove(o.length() - 1);
  if (o.length() == 0) o = "msbus";
  return o;
}

String htmlEscape(const String &s) {
  String o; o.reserve(s.length() + 8);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') o += "&amp;"; else if (c == '<') o += "&lt;";
    else if (c == '>') o += "&gt;"; else if (c == '"') o += "&quot;";
    else o += c;
  }
  return o;
}

void jsonEsc(String &j, const char *s) {
  for (; *s; s++) {
    char c = *s;
    if (c == '"' || c == '\\') { j += '\\'; j += c; }
    else if ((uint8_t)c < 32) j += ' ';
    else j += c;
  }
}

// =================================================================
// Calibration (all called with the data lock held, or before the bus task starts)
// =================================================================
void saveCalib() {
  Lock lk;
  prefs.begin("msbus", false);
  prefs.putShort("posCl", posClosed);
  prefs.putShort("posOp", posOpen);
  prefs.putBool("calCl", haveClosedPos);
  prefs.putBool("calOp", haveOpenPos);
  prefs.end();
}

void updateDoorPosition() {
  if (!doorKnown) { doorPosPct = -1; return; }
  uint8_t m = doorSS >> 4;
  int kind = 0;                                   // 1 = closed stop, 2 = open stop
  if (m == 0 && doorEE == 0x01) kind = 1;
  else if (m == 0 && doorEE != 0x00) kind = 2;

  uint32_t now = millis();
  if (kind != endKind) { endKind = kind; endSince = now; endApplied = false; }

  // Learn an end stop only after the door has rested there for CAL_DWELL_MS
  if (kind != 0 && posValid && !endApplied && now - endSince >= CAL_DWELL_MS) {
    endApplied = true;
    bool otherKnown = (kind == 1) ? haveOpenPos : haveClosedPos;
    int16_t other   = (kind == 1) ? posOpen : posClosed;
    if (!otherKnown || abs((int)doorPosRaw - (int)other) >= CAL_MIN_SPAN) {
      bool changed;
      if (kind == 1) { changed = (!haveClosedPos || posClosed != doorPosRaw); posClosed = doorPosRaw; haveClosedPos = true; }
      else           { changed = (!haveOpenPos   || posOpen   != doorPosRaw); posOpen   = doorPosRaw; haveOpenPos   = true; }
      if (changed) saveCalib();
    } else {
      addLog("Calibration ignored: %d too close to %d", (int)doorPosRaw, (int)other);
    }
  }

  if (kind == 1) { doorPosPct = 0;   return; }
  if (kind == 2) { doorPosPct = 100; return; }
  if (!posValid) { doorPosPct = -1; return; }      // stopped mid-travel after a reboot: unknown
  if (posOpen != posClosed) {
    long pct = ((long)(doorPosRaw - posClosed) * 100L) / (long)(posOpen - posClosed);
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    doorPosPct = (int)pct;
  }
}

// ---------------- Travel timers ----------------
void travelFinish(uint8_t dir, uint32_t ms) {          // lock held
  const char *what = (dir == 1) ? "open" : "close";
  if (ms < TRIP_MIN_MS || ms > TRIP_MAX_MS) {
    addLog("Full %s timer ignored (%lu ms is not a believable trip)", what, (unsigned long)ms);
    return;
  }
  TravelStat &t = (dir == 1) ? tOpen : tClose;
  t.n++;
  t.last = ms;
  t.sum += ms;
  if (t.n == 1 || ms < t.mn) t.mn = ms;
  if (ms > t.mx) t.mx = ms;
  travelDirty = true;
  addLog("Full %s took %lu.%lu s", what, (unsigned long)(ms / 1000), (unsigned long)((ms % 1000) / 100));
}

void travelAbort(const char *why) {                     // lock held
  addLog("Full %s timer discarded: %s", tripDir == 1 ? "open" : "close", why);
  tripDir = 0;
  tripStopAt = 0;
}

// Called on every E3 frame, after updateDoorPosition() (lock held).
void updateTravelTimer() {
  uint32_t now = millis();
  uint8_t m = doorSS >> 4;                              // 0 stopped, 1 opening, 2 closing, 3 reversing
  if (tripDir == 0) {
    if (lastMotion == 0 && m != 0) {                    // just started moving
      if (m == 1 && lastStopKind == 1)      { tripDir = 1; tripStart = now; tripStopAt = 0; }
      else if (m == 2 && lastStopKind == 2) { tripDir = 2; tripStart = now; tripStopAt = 0; }
    }
  } else {
    uint8_t target = (tripDir == 1) ? 2 : 1;            // open trip ends at the open stop, close at closed
    if (m == tripDir) {
      if (tripStopAt) travelAbort("stopped part-way, then carried on");
    } else if (m == 0) {
      if (!tripStopAt) tripStopAt = now;                // time is taken from when motion stopped
      if (endKind == target) {
        uint8_t d = tripDir;
        tripDir = 0;
        travelFinish(d, tripStopAt - tripStart);
        tripStopAt = 0;
      } else if (now - tripStopAt > TRIP_END_GRACE_MS) {
        travelAbort("stopped before the end stop");
      }
    } else {
      travelAbort("direction changed or reversed");
    }
  }
  if (m == 0) lastStopKind = endKind;
  lastMotion = m;
}

void saveTravel() {                                     // main loop only
  TravelStat o, c;
  { Lock lk; o = tOpen; c = tClose; travelDirty = false; }
  prefs.begin("msbus", false);
  prefs.putBytes("trO", &o, sizeof(o));
  prefs.putBytes("trC", &c, sizeof(c));
  prefs.end();
}

void resetTravel() {                                    // main loop only
  { Lock lk; tOpen = {0, 0, 0, 0, 0}; tClose = {0, 0, 0, 0, 0}; tripDir = 0; tripStopAt = 0; }
  leadUp = leadDown = -1; leadNUp = leadNDown = 0; leadDirty = true;
  saveTravel();
  addLog("Travel timers and stop leads reset");
}

void resetCalibration() {
  Lock lk;
  posClosed = POS_CLOSED_SEED; posOpen = POS_OPEN_SEED;
  haveClosedPos = false; haveOpenPos = false;
  prefs.begin("msbus", false);
  prefs.remove("posCl"); prefs.remove("posOp");
  prefs.remove("calCl"); prefs.remove("calOp");
  prefs.end();
  endKind = 0; endApplied = false; endSince = millis();   // re-learn at the current end stop
  addLog("Calibration reset");
  updateDoorPosition();
}

bool isNoisy(uint8_t b0, uint8_t b1) {
  if (b0 == 0xF5 || b0 == 0xFD) return true;
  if (b0 == 0xFE && b1 == 0x07) return true;
  return false;
}

// =================================================================
// Capture log (all called with the data lock held)
// =================================================================
inline uint32_t capCount() { return capTotal < CAP_LOG_MAX ? capTotal : CAP_LOG_MAX; }

void capPush(uint8_t kind, uint8_t b0, uint8_t b1, uint8_t o2, uint8_t o3, uint8_t n2, uint8_t n3, uint8_t note) {
  if (!capLog || !capRun) return;
  LogRec &r = capLog[capTotal % CAP_LOG_MAX];
  r.t = millis(); r.kind = kind; r.b0 = b0; r.b1 = b1;
  r.o2 = o2; r.o3 = o3; r.n2 = n2; r.n3 = n3; r.note = note;
  capTotal++;
}

void capSnapshotAll() {
  for (int i = 0; i < MAX_REGS; i++)
    if (regs[i].used) capPush(CK_SNAP, regs[i].b0, regs[i].b1, 0, 0, regs[i].v2, regs[i].v3, 0);
}

void capSyncRegs() {
  for (int i = 0; i < MAX_REGS; i++) {
    if (!regs[i].used) continue;
    regs[i].lg2 = regs[i].v2; regs[i].lg3 = regs[i].v3; regs[i].pend = false;
  }
}

bool addNote(String text) {
  text.trim();
  if (text.length() == 0 || !capLog) return false;
  Lock lk;
  if (!capRun) return false;
  uint16_t seq = noteSeq++;
  char *dst = noteText[seq % NOTE_SLOTS];
  strncpy(dst, text.c_str(), sizeof(noteText[0]) - 1);
  dst[sizeof(noteText[0]) - 1] = 0;
  for (char *c = dst; *c; c++) if (*c == '"' || *c == ',' || (uint8_t)*c < 32) *c = ' ';
  capPush(CK_NOTE, seq >> 8, seq & 0xFF, 0, 0, 0, 0, 0);
  capSnapshotAll();
  addLog("Note: %s", dst);
  return true;
}

void clearCapture() {
  Lock lk;
  capTotal = 0; noteSeq = 0;
  memset(noteText, 0, sizeof(noteText));
  capSyncRegs();
  capSnapshotAll();
  addLog("Capture log cleared");
}

void capSetRun(bool run) {
  Lock lk;
  if (run == capRun) return;
  if (run) {
    capRun = true;
    capSyncRegs();
    capSnapshotAll();
    addLog("Capture started");
  } else {
    addLog("Capture stopped");
    capRun = false;
  }
}

// =================================================================
// Frame handling (bus task)
// =================================================================
void handleFrame(const uint8_t *f) {       // call with the data lock held
  uint32_t now = millis();
  if (framesTotal == 0) firstFrameMs = now;
  framesTotal++;
  fpsWindowFrames++;
  lastFrameMs = now;

  Reg *r = nullptr;
  for (int i = 0; i < MAX_REGS; i++) {
    if (regs[i].used && regs[i].b0 == f[0] && regs[i].b1 == f[1]) { r = &regs[i]; break; }
  }
  if (!r) {
    for (int i = 0; i < MAX_REGS; i++) {
      if (!regs[i].used) {
        r = &regs[i];
        r->used = true; r->b0 = f[0]; r->b1 = f[1];
        r->v2 = f[2]; r->v3 = f[3];
        r->count = 0; r->changes = 0; r->lastChange = now;
        r->lg2 = f[2]; r->lg3 = f[3]; r->lastLog = now;
        capPush(CK_REG, f[0], f[1], f[2], f[3], f[2], f[3], 0);
        if (now - firstFrameMs > 2000)
          addLog("New register %02X %02X = %02X %02X", f[0], f[1], f[2], f[3]);
        break;
      }
    }
    if (!r && !regFullLogged) {
      regFullLogged = true;
      addLog("Register table full (%d), new registers are ignored", MAX_REGS);
    }
  }
  if (r) {
    r->count++;
    if (r->v2 != f[2] || r->v3 != f[3]) {
      if (!isNoisy(f[0], f[1]) && f[0] != 0xE3)
        addLog("%02X %02X: %02X %02X -> %02X %02X", f[0], f[1], r->v2, r->v3, f[2], f[3]);
      r->v2 = f[2]; r->v3 = f[3];
      r->changes++;
      if (now - r->lastChange > 2000) r->winChanges = 0;
      r->lastChange = now;
      if (r->winChanges < 255) r->winChanges++;
      r->busy = r->winChanges > 8;
      r->pend = true;
    }
    if (r->pend && (!r->busy || now - r->lastLog >= CAP_BUSY_GAP_MS)) {
      if (r->v2 != r->lg2 || r->v3 != r->lg3)
        capPush(CK_REG, r->b0, r->b1, r->lg2, r->lg3, r->v2, r->v3, 0);
      r->lg2 = r->v2; r->lg3 = r->v3;
      r->lastLog = now;
      r->pend = false;
    }
  }

  if (f[0] == 0xFD && f[1] == 0x0F) {
    int16_t v = (int16_t)(((uint16_t)f[2] << 8) | f[3]);
    bool stopped = doorKnown && (doorSS >> 4) == 0;
    if (!(stopped && v == 0)) {              // 00 00 while stopped is "no reading", not position 0
      doorPosRaw = v;
      posValid = true;
      updateDoorPosition();
    }
  }

  if (f[0] == 0xE3) {
    bool changed = !doorKnown || memcmp(lastE3, f, 5) != 0;
    doorSS = f[2]; doorEE = f[3];
    memcpy(lastE3, f, 5);
    doorKnown = true;
    updateDoorPosition();
    updateTravelTimer();
    if (changed) {
      addLog("Door: %s (E3 %02X %02X %02X %02X)", doorText().c_str(), f[1], f[2], f[3], f[4]);
    }
  }
}

// CRC-valid frame whose type we do not know yet (bus task, lock not held)
void noteUnknown(const uint8_t *f) {
  unknownFrames++;
  {
    // Every occurrence goes to the capture log now, not just a mention the
    // first time a type is seen - a command frame from a second device
    // (maveo stick, remote receiver, etc.) may only appear once or twice
    // and would otherwise never make it into the CSV.
    Lock lk;
    capPush(CK_UNK, f[0], f[1], f[2], f[3], f[4], 0, 0);
  }
  if (unkSeen[f[0]]) return;
  unkSeen[f[0]] = true;
  if (unkLogged < 12) {
    unkLogged++;
    addLog("Unknown type %02X (CRC ok): %02X %02X %02X %02X %02X", f[0], f[0], f[1], f[2], f[3], f[4]);  // addLog takes its own lock
  }
}

// Answer one F5 poll the way the maveo stick does (bus task, no lock held -
// this is timing-critical, so it runs before handleFrame() takes the lock).
// rest/restLen: any bytes that followed the poll in the same read.
//
// The bus is left undriven (~0 V differential) between frames, which is
// inside the MAX3485's undefined input range, so junk bytes show up in the
// reply slot after most polls. Only a 0x75 (the first byte of a real module
// reply, e.g. a maveo stick still plugged in) makes us back off; anything
// else is ignored and counted as noise.
void emuReply(uint8_t idx, const uint8_t *rest, int restLen) {
  if (idx > 1) return;
  emuPolls++;                            // counted even with emulation off: shows whether
  emuLastPollMs = millis();              // the opener is polling at all
  if (!emuOn) return;
  uint32_t tPoll = lastRxUs;
  for (int k = 0; k < restLen; k++) {
    if (rest[k] == 0x75) { emuYield++; return; }
  }
  if (restLen > 0) emuJunk += restLen;

  // Wait for the reply slot; back off only if a real module reply starts.
  for (;;) {
    uint32_t el = (uint32_t)esp_timer_get_time() - tPoll;
    while (BusSerial.available() > 0) {
      int c = BusSerial.read();
      if (c == 0x75) { emuYield++; return; }
      emuJunk++;
    }
    if (el >= EMU_REPLY_US) {
      if (el > EMU_LATE_US) { emuLate++; return; }
      break;
    }
  }

  uint8_t d2 = EMU_D2_IDLE;
  bool isCmd = false, lastCmd = false;
  uint8_t cmdNow = 0;
  portENTER_CRITICAL(&emuMux);
  if (emuCmdLeft > 0) {
    d2 = emuCmd; cmdNow = emuCmd; isCmd = true;
    emuCmdLeft--;
    lastCmd = (emuCmdLeft == 0);
  }
  portEXIT_CRITICAL(&emuMux);

  uint8_t f[5] = { 0x75, idx, EMU_D1, d2, 0 };
  f[4] = crc8(f, 4);

  if (xSemaphoreTake(txMux, 0) != pdTRUE) {     // web /tx is mid-send: don't collide with it
    emuYield++;
    if (isCmd) { portENTER_CRITICAL(&emuMux); emuCmdLeft++; portEXIT_CRITICAL(&emuMux); }
    return;
  }
  digitalWrite(PIN_BUS_DIR, HIGH);
  delayMicroseconds(10);
  BusSerial.write(f, 5);
  BusSerial.flush();
  delayMicroseconds(20);
  digitalWrite(PIN_BUS_DIR, LOW);
  xSemaphoreGive(txMux);
  emuAnswered++;

  // Bookkeeping after the frame is out (not timing-critical any more).
  if (isCmd) {
    txSent++;
    { Lock lk; capPush(CK_TX, f[0], f[1], 0, 0, f[2], f[3], 0); }
    if (lastCmd)
      addLog("Door command delivered: %s (%d poll replies)",
             cmdNow == CMD_DATA2_OPEN ? "open" : (cmdNow == CMD_DATA2_CLOSE ? "close" : "?"),
             EMU_CMD_REPLIES);
  }
}

void onBusRx() {                         // HardwareSerial event task: wake the bus task now
  if (busTaskHandle) xTaskNotifyGive(busTaskHandle);
}

void busTask(void *) {
  uint8_t win[5];
  int n = 0;
  uint8_t chunk[64];
  for (;;) {
    int avail = BusSerial.available();
    if (avail > (int)sizeof(chunk)) avail = sizeof(chunk);
    if (avail > 0) {
      int got = (int)BusSerial.readBytes(chunk, avail);
      if (got > 0) lastRxUs = (uint32_t)esp_timer_get_time();
      for (int i = 0; i < got; i++) {
        win[n++] = chunk[i];
        if (n == 5) {
          bool crcOk = (crc8(win, 4) == win[4]);
          if (crcOk && knownType(win[0])) {
            if (win[0] == 0xF5) emuReply(win[1], chunk + i + 1, got - i - 1);
            { Lock lk; handleFrame(win); }
            n = 0;
          } else {
            if (crcOk) noteUnknown(win);
            memmove(win, win + 1, 4);
            n = 4;
            bytesDropped++;
          }
        }
      }
    }

    uint32_t now = millis();
    if (now - fpsWindowStart >= 1000) {
      Lock lk;
      framesPerSec = fpsWindowFrames * 1000.0f / (now - fpsWindowStart);
      fpsWindowFrames = 0;
      fpsWindowStart = now;
    }
    if (avail <= 0) ulTaskNotifyTake(pdTRUE, 1);   // woken by onBusRx() as soon as a byte arrives
  }
}

// =================================================================
// MQTT + Home Assistant discovery
// =================================================================
const char *mqttStatusText() {
  if (cfgMqttHost.length() == 0) return "Not set up";
  return mqtt.connected() ? "Connected" : "Disconnected";
}

String deviceBlock() {
  return "{\"identifiers\":[\"" + devId + "\"],\"name\":\"Garage door (MS-bus)\","
         "\"manufacturer\":\"Marantec\",\"model\":\"Comfort 270 MS-bus reader\","
         "\"sw_version\":\"" FW_VERSION "\",\"configuration_url\":\"http://"
         + WiFi.localIP().toString() + "\"}";
}

bool discovery(const char *comp, const char *key, const char *name, const String &fields, bool gated) {
  String topic = String("homeassistant/") + comp + "/" + devId + "/" + key + "/config";
  String p;
  p.reserve(950);
  p += "{\"name\":\""; p += name;
  p += "\",\"unique_id\":\""; p += devId; p += "_"; p += key;
  p += "\","; p += fields; p += ",";
  if (gated) {
    p += "\"availability\":[{\"topic\":\""; p += availTopic;
    p += "\"},{\"topic\":\""; p += baseTopic;
    p += "/bus/connected\",\"payload_available\":\"ON\",\"payload_not_available\":\"OFF\"}],"
         "\"availability_mode\":\"all\"";
  } else {
    p += "\"availability_topic\":\""; p += availTopic; p += "\"";
  }
  p += ",\"device\":"; p += deviceBlock(); p += "}";
  return mqtt.publish(topic.c_str(), p.c_str(), true);
}

void publishDiscovery() {
  String b = baseTopic;
  int fails = 0;
  fails += !discovery("cover", "door_cover", "Garage door",
            "\"device_class\":\"garage\",\"command_topic\":\"" + b + "/door/set\","
            "\"payload_open\":\"OPEN\",\"payload_close\":\"CLOSE\",\"payload_stop\":\"STOP\","
            "\"state_topic\":\"" + b + "/door/cover\",\"state_open\":\"open\",\"state_closed\":\"closed\","
            "\"state_opening\":\"opening\",\"state_closing\":\"closing\",\"state_stopped\":\"stopped\","
            "\"position_topic\":\"" + b + "/door/position\",\"position_open\":100,\"position_closed\":0,"
            "\"set_position_topic\":\"" + b + "/door/setpos\"", true);
  fails += !discovery("sensor", "door_state", "Door state",
            "\"state_topic\":\"" + b + "/door/state\",\"icon\":\"mdi:garage\"", true);
  fails += !discovery("sensor", "door_position", "Door position",
            "\"state_topic\":\"" + b + "/door/position\",\"unit_of_measurement\":\"%\","
            "\"state_class\":\"measurement\",\"icon\":\"mdi:garage-variant\"", true);
  fails += !discovery("binary_sensor", "door", "Door",
            "\"state_topic\":\"" + b + "/door/open\",\"device_class\":\"garage_door\"", true);
  fails += !discovery("binary_sensor", "door_moving", "Door moving",
            "\"state_topic\":\"" + b + "/door/moving\",\"device_class\":\"moving\"", true);
  fails += !discovery("sensor", "door_open_time", "Door open time",
            "\"state_topic\":\"" + b + "/door/open_time\",\"device_class\":\"duration\","
            "\"unit_of_measurement\":\"s\",\"state_class\":\"measurement\",\"icon\":\"mdi:timer-arrow-up\"", false);
  fails += !discovery("sensor", "door_close_time", "Door close time",
            "\"state_topic\":\"" + b + "/door/close_time\",\"device_class\":\"duration\","
            "\"unit_of_measurement\":\"s\",\"state_class\":\"measurement\",\"icon\":\"mdi:timer-arrow-down\"", false);
  fails += !discovery("sensor", "door_raw", "Door raw message",
            "\"state_topic\":\"" + b + "/door/raw\",\"entity_category\":\"diagnostic\","
            "\"icon\":\"mdi:code-array\"", true);
  fails += !discovery("binary_sensor", "bus_connected", "Bus connected",
            "\"state_topic\":\"" + b + "/bus/connected\",\"device_class\":\"connectivity\","
            "\"entity_category\":\"diagnostic\"", false);
  fails += !discovery("sensor", "bus_rate", "Bus message rate",
            "\"state_topic\":\"" + b + "/bus/fps\",\"unit_of_measurement\":\"msg/s\","
            "\"state_class\":\"measurement\",\"entity_category\":\"diagnostic\"", false);
  fails += !discovery("sensor", "wifi_signal", "WiFi signal",
            "\"state_topic\":\"" + b + "/wifi/rssi\",\"device_class\":\"signal_strength\","
            "\"unit_of_measurement\":\"dBm\",\"state_class\":\"measurement\","
            "\"entity_category\":\"diagnostic\"", false);
  fails += !discovery("sensor", "ip_address", "IP address",
            "\"state_topic\":\"" + b + "/wifi/ip\",\"entity_category\":\"diagnostic\","
            "\"icon\":\"mdi:ip-network\"", false);
  fails += !discovery("sensor", "last_event", "Last event",
            "\"state_topic\":\"" + b + "/event\",\"entity_category\":\"diagnostic\","
            "\"icon\":\"mdi:text\"", false);
  if (fails) addLog("MQTT discovery: %d publish(es) failed", fails);
}

void pubState(const char *suffix, const String &val, String &cache) {
  if (val == cache) return;
  String t = baseTopic + suffix;
  if (mqtt.publish(t.c_str(), val.c_str(), true)) cache = val;
}

const char *doorAction(const String &cmd, const char *src, int *httpCode);   // defined with the web handlers
const char *doorGoTo(int target, const char *src);

// Home Assistant cover commands arrive on <base>/door/set as OPEN / CLOSE / STOP.
void mqttCallback(char *topic, byte *payload, unsigned int len) {
  String t(topic);
  bool isSet = (t == baseTopic + "/door/set"), isPos = (t == baseTopic + "/door/setpos");
  if (!isSet && !isPos) return;
  if (millis() - mqttSubMs < 2000) {     // a retained command left on the broker: never act on it
    addLog("Ignored a stale door command from MQTT");
    return;
  }
  String cmd;
  for (unsigned int i = 0; i < len && i < 16; i++) cmd += (char)tolower(payload[i]);
  cmd.trim();
  if (isPos) {
    const char *err = doorGoTo(cmd.toInt(), "Home Assistant");
    if (err) addLog("Go to %s%% from Home Assistant refused - %s", cmd.c_str(), err);
    return;
  }
  int code;
  doorAction(cmd, "Home Assistant", &code);
}

void mqttService() {
  if (apMode || cfgMqttHost.length() == 0 || WiFi.status() != WL_CONNECTED) return;
  uint32_t now = millis();

  if (!mqtt.connected()) {
    if (mqttLastTry != 0 && now - mqttLastTry < 10000) return;
    mqttLastTry = now;
    const char *u = cfgMqttUser.length() ? cfgMqttUser.c_str() : nullptr;
    const char *p = cfgMqttUser.length() ? cfgMqttPass.c_str() : nullptr;
    if (mqtt.connect(devId.c_str(), u, p, availTopic.c_str(), 0, true, "offline")) {
      mqtt.publish(availTopic.c_str(), "online", true);
      publishDiscovery();
      cDoor = cOpen = cMoving = cBus = cRaw = cPos = cIp = cTOpen = cTClose = cCover = "\x01";
      mqtt.subscribe((baseTopic + "/door/set").c_str());
      mqtt.subscribe((baseTopic + "/door/setpos").c_str());
      mqttSubMs = millis();
      mqttLastSlow = 0;
      mqttFailLogged = false;
      addLog("MQTT connected to %s", cfgMqttHost.c_str());
    } else if (!mqttFailLogged) {
      mqttFailLogged = true;
      addLog("MQTT connect failed (rc=%d), retrying", mqtt.state());
    }
    return;
  }

  mqtt.loop();

  if (now - mqttLastState >= 250) {
    mqttLastState = now;
    Snap s = getSnap();
    bool busOk = busAlive(s.frames, s.lastFrame);
    pubState("/bus/connected", busOk ? "ON" : "OFF", cBus);
    if (s.known) {
      String st = doorTextFor(s.known, s.ss, s.ee);
      pubState("/door/state", st, cDoor);
      pubState("/door/open", st == "Closed" ? "OFF" : "ON", cOpen);
      pubState("/door/moving", (s.ss >> 4) ? "ON" : "OFF", cMoving);
      pubState("/door/raw", hexRow(s.e3), cRaw);
      uint8_t mo = s.ss >> 4;
      const char *cv = mo == 1 ? "opening" : mo == 2 ? "closing" : mo == 3 ? "opening"
                     : st == "Closed" ? "closed" : st == "Open" ? "open" : "stopped";
      pubState("/door/cover", cv, cCover);
      if (s.pct >= 0) pubState("/door/position", String(s.pct), cPos);
    }
    uint32_t lo, lc;
    { Lock lk; lo = tOpen.n ? tOpen.last : 0; lc = tClose.n ? tClose.last : 0; }
    if (lo) pubState("/door/open_time", String(lo / 1000.0f, 1), cTOpen);
    if (lc) pubState("/door/close_time", String(lc / 1000.0f, 1), cTClose);
  }

  if (mqttLastSlow == 0 || now - mqttLastSlow >= 30000) {
    mqttLastSlow = now;
    float fps;
    { Lock lk; fps = framesPerSec; }
    String t1 = baseTopic + "/bus/fps";
    mqtt.publish(t1.c_str(), String(fps, 0).c_str(), true);
    String t2 = baseTopic + "/wifi/rssi";
    mqtt.publish(t2.c_str(), String(WiFi.RSSI()).c_str(), true);
    pubState("/wifi/ip", WiFi.localIP().toString(), cIp);
  }

  if (logSeq != logPubSeq) {
    char msg[72];
    {
      Lock lk;
      int idx = (logHead - 1 + LOG_SIZE) % LOG_SIZE;
      strlcpy(msg, logBuf[idx].msg, sizeof(msg));
      logPubSeq = logSeq;
    }
    String t = baseTopic + "/event";
    mqtt.publish(t.c_str(), msg, false);
  }
}

// =================================================================
// Web pages
// =================================================================
// =================================================================
// Test transmit (experimental). Only runs when armed from the /test page.
// =================================================================
bool txArmed() { return txArmedUntil != 0 && (int32_t)(txArmedUntil - millis()) > 0; }

void txPoll() {
  if (txWasArmed && !txArmed()) {
    txWasArmed = false;
    txArmedUntil = 0;
    addLog("Transmit disarmed (timeout)");
  }
}

bool parseHexByte(const String &in, uint8_t &out) {
  String t = in; t.trim();
  if (t.length() < 1 || t.length() > 2) return false;
  char *end = nullptr;
  long v = strtol(t.c_str(), &end, 16);
  if (*end != 0 || v < 0 || v > 255) return false;
  out = (uint8_t)v;
  return true;
}

// Sends one 5-byte frame in a quiet gap on the bus. Returns nullptr on success, else a reason.
//
// Used for raw test frames only (door commands go out as poll replies).
// Frames are written back-to-back (1 stop bit between bytes), which is
// what the maveo stick does too.
const char *busSend(const uint8_t *f) {
  uint32_t t0 = millis();
  for (;;) {
    uint32_t idle = (uint32_t)esp_timer_get_time() - lastRxUs;
    if (idle >= TX_IDLE_US && BusSerial.available() == 0) break;
    if (millis() - t0 > 100) return "bus not idle (no quiet gap found)";
    delayMicroseconds(100);
  }
  if (xSemaphoreTake(txMux, pdMS_TO_TICKS(20)) != pdTRUE) return "transmitter busy";
  digitalWrite(PIN_BUS_DIR, HIGH);           // driver on (receiver off)
  delayMicroseconds(20);
  BusSerial.write(f, 5);
  BusSerial.flush();                         // wait until the last bit has left
  delayMicroseconds(60);
  digitalWrite(PIN_BUS_DIR, LOW);            // back to receive-only
  xSemaphoreGive(txMux);
  return nullptr;
}

// A door command is queued into the next EMU_CMD_REPLIES poll replies (75 <idx> 80 28/48),
// which the bus task sends in the reply slot after each F5 poll - exactly
// what the stick does. Needs module emulation on.
const char *sendDoorCommand(uint8_t data2) {
  if (!emuOn) return "module emulation is off - switch it on first";
  uint32_t lp = emuLastPollMs;
  if (lp == 0 || (int32_t)(millis() - lp) > 1000) return "no F5 polls seen from the opener in the last second";
  portENTER_CRITICAL(&emuMux);
  emuCmd = data2;
  emuCmdLeft = EMU_CMD_REPLIES;
  emuCmdQueuedMs = millis();
  portEXIT_CRITICAL(&emuMux);
  return nullptr;
}

// Main loop: drop a command that could not be delivered in time, so it can
// never sit in the queue and fire much later.
void emuService() {
  int left = 0;
  bool expired = false;
  portENTER_CRITICAL(&emuMux);
  if (emuCmdLeft > 0 && millis() - emuCmdQueuedMs > EMU_CMD_EXPIRE_MS) {
    left = emuCmdLeft;
    emuCmdLeft = 0;
    expired = true;
  }
  portEXIT_CRITICAL(&emuMux);
  if (expired)
    addLog("Door command NOT delivered: dropped with %d of %d replies unsent", left, EMU_CMD_REPLIES);
}

void setEmu(bool on) {
  emuOn = on;
  if (!on) { portENTER_CRITICAL(&emuMux); emuCmdLeft = 0; portEXIT_CRITICAL(&emuMux); }
  prefs.begin("msbus", false);
  prefs.putBool("emu", on);
  prefs.end();
  addLog("Module emulation %s", on ? "ON (answering F5 polls like the stick)" : "OFF");
}

const char PAGE_MAIN[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Garage door</title>
<style>
:root{--bg:#eef0f3;--card:#fff;--tx:#1b1f24;--mut:#667080;--bd:#dde1e7;--ac:#0f766e;--ok:#15803d;--warn:#b45309;--bad:#b91c1c;--hl:#fff1bf;
--okbg:#dcf5e3;--warnbg:#fdecc8;--badbg:#fbdcdc;--door:#c4ccd8;--line:#9aa6b6;--hd:#0f2f2c;--hdtx:#f2fbf9}
@media(prefers-color-scheme:dark){:root{--bg:#0e1013;--card:#171a1f;--tx:#e8eaed;--mut:#8d96a5;--bd:#272c34;--ac:#2dd4bf;--ok:#4ade80;--warn:#fbbf24;--bad:#f87171;--hl:#3a3110;
--okbg:#11301c;--warnbg:#3a2f0d;--badbg:#3a1717;--door:#3a4352;--line:#566275;--hd:#0b2523;--hdtx:#e6fffb}}
*{box-sizing:border-box}
body{margin:0;font:15px/1.45 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;background:var(--bg);color:var(--tx)}
header{position:sticky;top:0;z-index:5;background:var(--hd);color:var(--hdtx);box-shadow:0 2px 8px rgba(0,0,0,.18)}
.hb{max-width:820px;margin:0 auto;padding:14px 14px 0;display:flex;align-items:center;gap:10px;flex-wrap:wrap}
header h1{font-size:24px;font-weight:750;letter-spacing:-.01em;margin:0;flex:1 1 180px;display:flex;align-items:center;gap:10px}
header h1 svg{width:28px;height:28px;flex:none}
.hc{display:flex;gap:6px;flex-wrap:wrap}
.chip{display:inline-flex;align-items:center;gap:6px;font-size:12px;padding:3px 10px;border-radius:99px;background:var(--bd);color:var(--mut)}
.chip i{width:7px;height:7px;border-radius:50%;background:currentColor}
.chip.ok{background:var(--okbg);color:var(--ok)}.chip.bad{background:var(--badbg);color:var(--bad)}.chip.warn{background:var(--warnbg);color:var(--warn)}
nav{display:flex;max-width:820px;margin:0 auto;padding:8px 8px 0}
nav button{flex:1;padding:10px 2px 11px;border:0;border-bottom:3px solid transparent;background:none;color:inherit;opacity:.7;font:inherit;font-weight:600;cursor:pointer}
nav button.on{opacity:1;border-bottom-color:var(--ac)}
.sub{display:flex;gap:6px;flex-wrap:wrap;margin:0 0 12px}
.sub button{padding:7px 14px;border:1px solid var(--bd);border-radius:99px;background:var(--card);color:var(--tx);font:inherit;font-size:14px;cursor:pointer}
.sub button.on{background:var(--ac);border-color:var(--ac);color:#fff}
@media(prefers-color-scheme:dark){.sub button.on{color:#04201c}}
button:focus-visible,.btn:focus-visible,input:focus-visible,select:focus-visible{outline:2px solid var(--ac);outline-offset:2px}
main{max-width:820px;margin:0 auto;padding:14px 12px 24px}
section,.ds{display:none}section.on,.ds.on{display:block}
.card{background:var(--card);border:1px solid var(--bd);border-radius:10px;padding:14px 16px;margin-bottom:12px}
.wbox{border-color:var(--warn);background:var(--warnbg)}
h2{font-size:14px;font-weight:600;margin:0 0 10px}
p{margin:0 0 8px}
.k{font-size:12.5px;color:var(--mut)}
.v{font-size:16px;font-variant-numeric:tabular-nums}
.m{font-family:ui-monospace,Menlo,Consolas,monospace}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(125px,1fr));gap:12px}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
.hero{display:flex;gap:22px;align-items:center;flex-wrap:wrap}
.gd{width:190px;max-width:100%;flex:none}
.hi{flex:1 1 200px;min-width:0}
.big{font-size:34px;font-weight:700;line-height:1.1;margin:2px 0 8px;letter-spacing:-.01em}
.bar{height:8px;border-radius:99px;background:var(--bd);overflow:hidden}
.bar>b{display:block;height:100%;width:0;background:var(--ac)}
#capbar{transition:width .4s}
.ctl{display:grid;grid-template-columns:1fr 1fr 1fr;gap:10px}
.ctl button{padding:16px 6px;border-radius:10px;border:1px solid var(--ac);background:var(--ac);color:#fff;font:inherit;font-size:17px;font-weight:650;cursor:pointer}
.ctl button.st{background:var(--card);color:var(--bad);border-color:var(--bad)}
@media(prefers-color-scheme:dark){.ctl button{color:#04201c}.ctl button.st{color:var(--bad)}}
.ctl button:disabled{opacity:.4;cursor:not-allowed}
.btn{display:inline-block;padding:8px 14px;border:1px solid var(--bd);border-radius:8px;background:var(--card);color:var(--tx);font:inherit;font-size:14px;cursor:pointer;text-decoration:none}
.btn.pri{background:var(--ac);border-color:var(--ac);color:#fff}
@media(prefers-color-scheme:dark){.btn.pri{color:#04201c}}
.btn.dng{color:var(--bad)}
.btn:disabled{opacity:.45;cursor:not-allowed}
.chips{display:flex;gap:6px;flex-wrap:wrap;margin:8px 0 10px}
.chips .btn{padding:6px 11px;font-size:13px;border-radius:99px}
input[type=text],select{padding:8px 10px;border:1px solid var(--bd);border-radius:8px;background:var(--bg);color:var(--tx);font:inherit}
.row input[type=text]{flex:1 1 160px}
.f4{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-bottom:6px}
.f4 label{font-size:12.5px;color:var(--mut)}
.f4 input{width:100%;text-align:center;text-transform:uppercase;font-family:ui-monospace,Menlo,Consolas,monospace;font-size:17px}
.bits{display:flex;gap:4px;margin:3px 0 10px}
.bit{flex:1;max-width:38px;height:32px;border:1px solid var(--bd);border-radius:6px;background:var(--bg);color:var(--mut);font:inherit;font-size:12px;cursor:pointer}
.bit.on{background:var(--ac);border-color:var(--ac);color:#fff}
.prev{font-size:18px;padding:10px 12px;border:1px dashed var(--bd);border-radius:8px;margin:6px 0 10px;overflow-x:auto;white-space:nowrap}
.srow{display:flex;gap:8px;align-items:center;justify-content:space-between;flex-wrap:wrap;padding:7px 0;border-top:1px solid var(--bd)}
.srow b{flex:1 1 120px}
table{width:100%;border-collapse:collapse;font-size:13.5px}
td,th{padding:5px 6px;border-bottom:1px solid var(--bd);text-align:left;vertical-align:top}
th{font-weight:600;color:var(--mut)}
tr.hot{background:var(--hl)}
.tw{overflow-x:auto}
label.k{display:flex;gap:6px;align-items:center;margin:0 0 8px}
footer{text-align:center;font-size:12.5px;color:var(--mut);padding:6px}
footer a{color:inherit}
#toast{position:fixed;left:50%;bottom:18px;transform:translate(-50%,20px);background:var(--tx);color:var(--bg);padding:9px 16px;border-radius:8px;font-size:14px;opacity:0;pointer-events:none;transition:opacity .2s,transform .2s;max-width:90vw}
#toast.on{opacity:1;transform:translate(-50%,0)}
.fl{display:block;font-size:13.5px;margin:10px 0 0}
.fl input{display:block;width:100%;margin-top:4px;padding:9px 10px;border:1px solid var(--bd);border-radius:8px;background:var(--bg);color:var(--tx);font:inherit}
@media(prefers-reduced-motion:reduce){#capbar,#toast{transition:none}}
</style></head><body>
<header><div class="hb">
<h1><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M3 21V9l9-6 9 6v12"/><path d="M7 21v-9h10v9"/><path d="M7 15h10M7 18h10"/></svg>Garage door</h1>
<div class="hc"><span class="chip" id="cBus"><i></i><span>-</span></span><span class="chip" id="cMq"><i></i><span>-</span></span><span class="chip" id="cWf"><i></i><span>-</span></span></div>
</div>
<nav id="nav"><button data-p="door" class="on">Door</button><button data-p="det">Details</button><button data-p="setup">Setup</button><button data-p="diag">Diagnostics</button></nav>
</header>
<main>

<section id="p-door" class="on">
<div class="card"><div class="hero">
<svg class="gd" viewBox="0 0 160 110" role="img" aria-label="Door position">
<defs><pattern id="pn" width="132" height="17.2" patternUnits="userSpaceOnUse"><rect width="132" height="17.2" style="fill:var(--door)"/><rect y="16.2" width="132" height="1" style="fill:var(--line)"/></pattern>
<clipPath id="cp"><rect x="14" y="12" width="132" height="86"/></clipPath></defs>
<rect x="8" y="6" width="144" height="98" rx="4" style="fill:var(--bd)"/>
<rect x="14" y="12" width="132" height="86" style="fill:var(--bg)"/>
<g clip-path="url(#cp)"><rect id="dp" x="14" y="12" width="132" height="86" fill="url(#pn)"/></g>
</svg>
<div class="hi"><div class="k">Door</div><div class="big" id="door">&hellip;</div>
<div class="row"><span class="chip" id="motion"><i></i><span>-</span></span><span class="chip" id="endc"><i></i><span>-</span></span></div>
<div class="k" style="margin:12px 0 5px">Position <b id="pos" class="v">-</b></div>
<div class="bar"><b id="pbar"></b></div></div>
</div></div>

<div class="card"><h2>Control</h2>
<div class="ctl"><button id="dOpen">Open</button><button id="dStop" class="st">Stop</button><button id="dClose">Close</button></div>
<p class="k" id="dmsg" style="margin:10px 0 0"></p></div>
</section>

<section id="p-det">
<div class="card"><h2>Bus</h2><div class="grid">
<div><div class="k">Messages per second</div><div class="v" id="fps">-</div></div>
<div><div class="k">Total messages</div><div class="v" id="frames">-</div></div>
<div><div class="k">Resync bytes</div><div class="v" id="drop">-</div></div>
<div><div class="k">Unknown-type frames</div><div class="v" id="unk">-</div></div>
<div><div class="k">Last door message</div><div class="v m" id="raw">-</div></div>
<div><div class="k">Uptime</div><div class="v" id="up">-</div></div>
<div><div class="k">Free memory</div><div class="v" id="heap">-</div></div>
</div></div>

<div class="card"><h2>Position calibration</h2><div class="grid">
<div><div class="k">Closed stop</div><div class="v" id="calc">-</div></div>
<div><div class="k">Open stop</div><div class="v" id="calo">-</div></div>
</div>
<p class="k" style="margin-top:10px">The reader learns each end stop after the door has rested there for 2 seconds. Reset it if the percentage looks wrong; it relearns at the next stop.</p>
<button class="btn" id="bcal">Reset calibration</button></div>

<div class="card"><h2>Travel time</h2>
<p class="k" id="trrun">-</p>
<div class="tw"><table><thead><tr><th></th><th>Last</th><th>Average</th><th>Fastest</th><th>Slowest</th><th>Trips</th></tr></thead>
<tbody><tr><td>Full open</td><td id="toL">-</td><td id="toA">-</td><td id="toMn">-</td><td id="toMx">-</td><td id="toN">0</td></tr>
<tr><td>Full close</td><td id="tcL">-</td><td id="tcA">-</td><td id="tcMn">-</td><td id="tcMx">-</td><td id="tcN">0</td></tr></tbody></table></div>
<p class="k" style="margin-top:10px" id="leads">-</p>
<p class="k">Only full, uninterrupted trips count: from resting at one end stop to resting at the other, with no stop or reversal on the way. Timed from when the door starts moving until it stops. Kept across restarts. Resetting also resets the stop leads.</p>
<button class="btn" id="btr">Reset travel times</button></div>
</section>

<section id="p-setup">
<div class="card"><h2>Connection</h2><p class="k" id="cfgst" style="margin:0">-</p></div>
<form id="cfg" autocomplete="off">
<div class="card"><h2>WiFi</h2>
<label class="fl">Network name (SSID)<input name="ssid" id="c_ssid" required autocapitalize="none"></label>
<label class="fl">Password<input name="pass" type="password" placeholder="Leave blank to keep the current one"></label>
<label class="fl">Hostname<input name="host" id="c_host" autocapitalize="none"></label>
<p class="k" style="margin-top:6px">Reachable as http://<span id="c_hn">-</span>.local (letters, numbers and hyphens only).</p></div>
<div class="card"><h2>MQTT (Home Assistant)</h2>
<label class="fl">Broker IP address<input name="mqhost" id="c_mqhost" placeholder="e.g. 192.168.1.20"></label>
<label class="fl">Port<input name="mqport" id="c_mqport" inputmode="numeric"></label>
<label class="fl">Username (blank = no login)<input name="mquser" id="c_mquser" autocapitalize="none"></label>
<label class="fl">Password<input name="mqpass" type="password" placeholder="Leave blank to keep the current one"></label></div>
<div class="card"><p class="k">Saving restarts the reader. If it can't join the WiFi afterwards, it starts its own "MSBus-Setup" WiFi so you can fix the details.</p>
<div class="row"><button class="btn pri" type="submit">Save and restart</button><span class="k" id="cfgmsg"></span></div></div>
</form>
</section>

<section id="p-diag">
<div class="sub" id="sub"><button data-d="cap" class="on">Capture</button><button data-d="reg">Registers</button><button data-d="ev">Events</button><button data-d="test">Test codes</button></div>

<div class="ds on" id="d-cap">
<div class="card"><h2>Capture log</h2>
<div class="row"><span class="chip" id="cRec"><i></i><span>-</span></span><span class="k" id="capinfo"></span></div>
<div class="bar" style="margin:10px 0"><b id="capbar"></b></div>
<p class="k">Off after every restart. When recording, it overwrites the oldest entries once full. Stop it to freeze what you have, then download.</p>
<div class="row"><button class="btn pri" id="bpause">Start recording</button><a class="btn" href="/log.csv" download>Download CSV</a><button class="btn dng" id="bclr">Clear</button></div></div>
<div class="card"><h2>Add a note</h2>
<p class="k">Tap when you do something to the door. Each note stores a snapshot of every register. Notes are only kept while recording.</p>
<div class="chips" id="quick"></div>
<div class="row"><input type="text" id="nt" maxlength="44" placeholder="Your own note"><button class="btn" id="bnote">Add note</button></div></div>
</div>

<div class="ds" id="d-reg">
<div class="card"><h2>Registers</h2>
<label class="k"><input type="checkbox" id="onlych"> Only show registers that have changed</label>
<div class="tw"><table><thead><tr><th>Register</th><th>Value</th><th>Changes</th><th>Last change</th></tr></thead><tbody id="regs"></tbody></table></div>
<p class="k">Highlighted rows changed in the last 3 seconds.</p></div>
</div>

<div class="ds" id="d-ev">
<div class="card"><h2>Event log</h2><div class="tw"><table><tbody id="log"></tbody></table></div></div>
</div>

<div class="ds" id="d-test">
<div class="card"><h2>Module emulation (stands in for the maveo stick)</h2>
<p class="k">The opener polls its expansion module with F5 00 / F5 01 every ~16 ms and expects a 75 reply about 1.4 ms later. With emulation on, this reader answers every poll the way the stick does, and the Open / Stop / Close buttons work. <b>Unplug the maveo stick first</b> - two devices answering the same poll will collide. Remembered across restarts.</p>
<label class="k"><input type="checkbox" id="nostick"> The maveo stick is unplugged</label>
<div class="row"><button class="btn pri" id="bemuon" disabled>Turn emulation on</button><button class="btn" id="bemuoff">Turn off</button><span class="chip" id="cEmu"><i></i><span>-</span></span></div>
<p class="k m" id="emutxt" style="margin-top:8px">-</p>
<p class="k">Polls: F5 frames seen from the opener. Answered: replies sent. Late: poll noticed too late to answer safely. Yielded: another module's reply started in the slot (if this climbs, the stick is still connected). Noise: stray bytes picked up while the bus is undriven; harmless.</p></div>

<div class="card wbox"><h2>Raw test frames</h2>
<p>Sending raw frames can make the door move or the light switch. Keep the doorway clear and a remote handy.</p>
<p class="k">A frame goes out exactly as typed, with its checksum added. Each one is written to the event log and the capture log (as TX).</p></div>

<div class="card"><h2>1. Arm transmit</h2>
<label class="k"><input type="checkbox" id="clear"> The doorway is clear and I can see the door</label>
<div class="row"><button class="btn pri" id="barm" disabled>Arm for 60 s</button><button class="btn" id="bdis">Disarm</button><span class="k" id="armtxt">Not armed.</span></div></div>

<div class="card"><h2>2. Build and send a frame</h2>
<div class="f4"><div><label for="t">Type</label><input type="text" id="t" maxlength="2" value="FE" autocomplete="off"></div>
<div><label for="i">Index</label><input type="text" id="i" maxlength="2" value="01" autocomplete="off"></div>
<div><label for="a">Data 1</label><input type="text" id="a" maxlength="2" value="00" autocomplete="off"></div>
<div><label for="b">Data 2</label><input type="text" id="b" maxlength="2" value="00" autocomplete="off"></div></div>
<div class="k">Data 1 bits (tap to flip, 7 is the top bit)</div><div class="bits" id="b1"></div>
<div class="k">Data 2 bits</div><div class="bits" id="b2"></div>
<div class="prev m" id="prev"></div>
<div class="row"><select id="regsel" style="flex:1 1 180px"><option value="">Fill from an observed register...</option></select>
<select id="rep"><option value="1">Send once</option><option value="3">3 times</option><option value="5">5 times</option><option value="10">10 times</option></select>
<button class="btn pri" id="bsend" disabled>Send</button></div>
<p class="k" id="res" style="margin-top:8px"></p></div>

<div class="card"><h2>Saved test codes</h2>
<div class="row"><input type="text" id="nm" maxlength="30" placeholder="Name for the frame above"><button class="btn" id="bsave">Save</button></div>
<div id="saved"></div>
<p class="k" style="margin-top:8px">Saved in this browser only.</p></div>
</div>
</section>
</main>
<footer>Firmware <span id="ver"></span></footer>
<div id="toast"></div>
<script>
const $=id=>document.getElementById(id);
const esc=t=>String(t).replace(/[&<>]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]));
const dur=ms=>{let s=Math.floor(ms/1000);if(s<60)return s+' s';let m=Math.floor(s/60);if(m<60)return m+' min '+(s%60)+' s';let h=Math.floor(m/60);if(h<48)return h+' h '+(m%60)+' min';return Math.floor(h/24)+' d';};
const mmss=s=>Math.floor(s/60)+':'+String(s%60).padStart(2,'0');
const sec=ms=>(ms/1000).toFixed(1)+' s';
const hx=v=>v.toString(16).toUpperCase().padStart(2,'0');
const crc=a=>{let c=0;for(const b of a){c^=b;for(let i=0;i<8;i++)c=(c&1)?(c>>1)^0xA3:(c>>1);}return c;};
const chip=(id,cls,txt)=>{const e=$(id);e.className='chip '+cls;e.lastChild.textContent=txt;};
let page='door',dsub='cap',S=null,tm=null,tt=null,dtm=null,cfgLoaded=false;
const toast=t=>{const e=$('toast');e.textContent=t;e.classList.add('on');clearTimeout(tt);tt=setTimeout(()=>e.classList.remove('on'),2400);};
const post=async(u,b)=>{try{return await fetch(u,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b||''});}catch(e){return null;}};
const postJ=async(u,b)=>{const r=await post(u,b);let j={ok:false,msg:'No reply from the reader'};if(r){try{j=await r.json();}catch(e){j={ok:r.ok,msg:r.ok?'ok':'error '+r.status};}}return j;};

// ---- navigation (remembered in the address bar: #door, #det, #diag/test ...) ----
const show=()=>{document.querySelectorAll('#nav button').forEach(b=>b.classList.toggle('on',b.dataset.p===page));
 document.querySelectorAll('section').forEach(s=>s.classList.toggle('on',s.id==='p-'+page));
 document.querySelectorAll('#sub button').forEach(b=>b.classList.toggle('on',b.dataset.d===dsub));
 document.querySelectorAll('.ds').forEach(s=>s.classList.toggle('on',s.id==='d-'+dsub));
 history.replaceState(null,'','#'+page+(page==='diag'?'/'+dsub:''));
 if(page==='setup')loadCfg();
 if(S)render(S);dtick();tick();};
const fromHash=()=>{const h=location.hash.slice(1).split('/');if(['door','det','setup','diag'].includes(h[0]))page=h[0];if(['cap','reg','ev','test'].includes(h[1]))dsub=h[1];};
$('nav').onclick=e=>{const p=e.target.dataset&&e.target.dataset.p;if(p){page=p;show();}};
$('sub').onclick=e=>{const d=e.target.dataset&&e.target.dataset.d;if(d){dsub=d;show();}};

// ---- door control ----
const door=async cmd=>{const j=await postJ('/door','cmd='+cmd);$('dmsg').textContent=j.ok?({open:'Opening',close:'Closing',stop:'Stopping'}[cmd]+' - command sent.'):'Not sent: '+j.msg;dtick();};
$('dOpen').onclick=()=>door('open');$('dClose').onclick=()=>door('close');$('dStop').onclick=()=>door('stop');

// ---- details ----
$('bcal').onclick=async()=>{if(!confirm('Reset the door position calibration?'))return;await post('/calreset');toast('Calibration reset');tick();};
$('btr').onclick=async()=>{if(!confirm('Reset the travel times?'))return;await post('/timereset');toast('Travel times reset');tick();};

// ---- capture / notes ----
const Q=['Pressed remote','Door fully open','Door fully closed','Stopped mid-travel','Light on','Light off','Obstruction hit','Photocell blocked','Photocell cleared'];
$('quick').innerHTML=Q.map(q=>'<button class="btn" data-n="'+esc(q)+'">'+esc(q)+'</button>').join('');
const note=async t=>{const r=await post('/note','t='+encodeURIComponent(t));toast(r&&r.ok?'Note added: '+t:'Not recorded - start recording first');tick();};
$('quick').onclick=e=>{const n=e.target.dataset&&e.target.dataset.n;if(n)note(n);};
$('bnote').onclick=()=>{const i=$('nt');if(i.value.trim()){note(i.value);i.value='';}};
const cap=async a=>{if(a==='clear'&&!confirm('Clear the capture log?'))return;await post('/cap','a='+a);toast(a==='clear'?'Capture log cleared':(a==='pause'?'Recording stopped':'Recording started'));tick();};
$('bpause').onclick=()=>cap(S&&S.cap.run?'pause':'resume');
$('bclr').onclick=()=>cap('clear');
$('onlych').onchange=()=>{if(S)render(S);};

// ---- test codes ----
const rd=id=>{const t=$(id).value.trim();return /^[0-9a-fA-F]{1,2}$/.test(t)?parseInt(t,16):-1;};
const fr=()=>[rd('t'),rd('i'),rd('a'),rd('b')];
const ok4=f=>f.every(x=>x>=0);
const upd=()=>{const armed=!!(S&&S.tx.armed),emu=!!(S&&S.emu&&S.emu.on);
 $('bsend').disabled=!(armed&&ok4(fr()));$('barm').disabled=!$('clear').checked;
 $('bemuon').disabled=emu||!$('nostick').checked;$('bemuoff').disabled=!emu;};
const drawBits=()=>{[['a','b1'],['b','b2']].forEach(p=>{const v=rd(p[0]);$(p[1]).innerHTML=[7,6,5,4,3,2,1,0].map(n=>'<button class="bit'+(v>=0&&((v>>n)&1)?' on':'')+'" data-f="'+p[0]+'" data-n="'+n+'">'+n+'</button>').join('');});};
const prev=()=>{const f=fr();$('prev').textContent=ok4(f)?f.map(hx).join(' ')+'   CRC '+hx(crc(f)):'Enter four hex bytes (00 to FF)';drawBits();upd();};
const doSend=async f=>{
 if(!S||!S.tx.armed){$('res').textContent='Not armed. Arm transmit first.';return;}
 const n=$('rep').value;
 if(!confirm('Send '+f.map(hx).join(' ')+' (x'+n+') on the opener bus now?'))return;
 const j=await postJ('/tx','t='+hx(f[0])+'&i='+hx(f[1])+'&a='+hx(f[2])+'&b='+hx(f[3])+'&n='+n);
 $('res').textContent=j.ok?'Sent '+j.frame+' x'+j.sent:'Not sent: '+j.msg;tick();};
const LS='msbus.tests';
const loadT=()=>{try{return JSON.parse(localStorage.getItem(LS)||'[]');}catch(e){return [];}};
const saveT=a=>{try{localStorage.setItem(LS,JSON.stringify(a));}catch(e){}};
const drawT=()=>{const a=loadT();$('saved').innerHTML=a.map((s,n)=>'<div class="srow"><b>'+esc(s.n)+'</b><span class="m k">'+s.f.map(hx).join(' ')+'</span><span class="row"><button class="btn" data-a="load" data-n="'+n+'">Load</button><button class="btn" data-a="send" data-n="'+n+'">Send</button><button class="btn dng" data-a="del" data-n="'+n+'">Delete</button></span></div>').join('')||'<p class="k" style="margin-top:8px">Nothing saved yet.</p>';};
const fill=f=>{['t','i','a','b'].forEach((id,n)=>{$(id).value=hx(f[n]);});prev();};
['t','i','a','b'].forEach(id=>{$(id).oninput=prev;});
$('d-test').addEventListener('click',e=>{const d=e.target.dataset;if(d&&d.f){let v=rd(d.f);if(v<0)v=0;v^=(1<<(+d.n));$(d.f).value=hx(v);prev();}});
$('clear').onchange=upd;$('nostick').onchange=upd;
$('barm').onclick=async()=>{await post('/txarm','a=1&ok=1');tick();};
$('bdis').onclick=async()=>{await post('/txarm','a=0');tick();};
$('bemuon').onclick=async()=>{await post('/emu','e=1&ok=1');tick();};
$('bemuoff').onclick=async()=>{await post('/emu','e=0');tick();};
$('bsend').onclick=()=>{const f=fr();if(ok4(f))doSend(f);};
$('regsel').onchange=e=>{const k=e.target.value;if(!k||!S)return;const g=S.regs.find(r=>r.k===k);if(g)fill((g.k+' '+g.v).split(' ').map(h=>parseInt(h,16)));e.target.value='';};
$('bsave').onclick=()=>{const f=fr(),n=$('nm').value.trim();if(!ok4(f)||!n)return;const a=loadT();a.push({n:n,f:f});saveT(a);$('nm').value='';drawT();};
$('saved').onclick=e=>{const d=e.target.dataset;if(!d||!d.a)return;const a=loadT(),s=a[+d.n];if(!s)return;
 if(d.a==='load')fill(s.f);else if(d.a==='send'){fill(s.f);doSend(s.f);}else if(d.a==='del'){a.splice(+d.n,1);saveT(a);drawT();}};

// ---- setup ----
const loadCfg=async()=>{if(cfgLoaded)return;try{const c=await (await fetch('/api/config',{cache:'no-store'})).json();
 $('c_ssid').value=c.ssid;$('c_host').value=c.host;$('c_mqhost').value=c.mqhost;$('c_mqport').value=c.mqport;$('c_mquser').value=c.mquser;$('c_hn').textContent=c.host;
 $('cfgst').textContent=c.ap?'Setup mode: the reader is running its own MSBus-Setup WiFi. Enter your home WiFi below.':'Connected to '+c.ssid+', IP '+c.ip+'.';cfgLoaded=true;}catch(e){$('cfgst').textContent='Could not read the current settings.';}};
$('c_host').oninput=e=>{$('c_hn').textContent=e.target.value.toLowerCase().replace(/[^a-z0-9-]/g,'')||'msbus';};
$('cfg').onsubmit=async e=>{e.preventDefault();if(!confirm('Save these settings and restart the reader?'))return;
 const body=new URLSearchParams(new FormData($('cfg'))).toString();const host=$('c_hn').textContent;
 $('cfgmsg').textContent='Saving...';const r=await post('/save',body);
 if(r&&!r.ok){$('cfgmsg').textContent='Not saved: '+(await r.text());return;}
 $('cfgmsg').textContent='Saved - restarting. Reopen http://'+host+'.local in about 20 seconds.';};

// ---- door status + smooth position ----
// The opener only reports position while moving, a few times a second, and
// the page polls every 250 ms. Between readings the door is drawn moving at
// its known speed (from the travel timers, else measured), and each new
// reading gently corrects it - so it glides instead of jumping.
const A={disp:null,base:null,baseT:0,dir:0,speed:100/15000,obs:0,last:null,lastT:0,ft:0,known:true};
const pctOf=d=>{if(d.end===1)return 0;if(d.end===2)return 100;
 if(d.posValid&&d.open!==d.closed){const v=(d.raw-d.closed)*100/(d.open-d.closed);return Math.max(0,Math.min(100,v));}
 return d.pct>=0?d.pct:null;};
const feed=d=>{const t=performance.now(),dir=d.motion==='Opening'?1:d.motion==='Closing'?-1:0;let p=pctOf(d);
 A.known=p!==null;if(p===null)p=d.known&&d.state==='Closed'?0:50;
 if(dir&&dir===A.dir&&A.last!==null&&p!==A.last&&t-A.lastT>120){const o=Math.abs(p-A.last)/(t-A.lastT);A.obs=A.obs?A.obs*0.7+o*0.3:o;}
 const avg=dir>0?d.avgO:dir<0?d.avgC:0;A.speed=avg>0?100/avg:(A.obs||100/15000);
 if(p!==A.last||dir!==A.dir||A.base===null){A.base=p;A.baseT=t;}
 if(dir!==A.dir||p!==A.last){A.last=p;A.lastT=t;}
 A.dir=dir;if(A.disp===null)A.disp=p;};
const drawPos=v=>{$('dp').style.transform='translateY('+(-v*0.86)+'px)';$('dp').style.opacity=A.known?1:.5;
 $('pbar').style.width=(A.known?v:0)+'%';$('pos').textContent=A.known?Math.round(v)+'%':'-';};
const frame=ts=>{if(A.base!==null){let m=A.base+A.dir*A.speed*(performance.now()-A.baseT);m=Math.max(0,Math.min(100,m));
 const dt=A.ft?Math.min(ts-A.ft,100):16;A.ft=ts;A.disp+=(m-A.disp)*Math.min(1,dt/220);drawPos(A.disp);}
 requestAnimationFrame(frame);};
const renderDoor=d=>{const st=d.state,col={'Closed':'--ok','Open':'--warn','Partly open':'--warn','Opening':'--ac','Closing':'--ac','Reversing / Fault':'--bad'}[st]||'--tx';
 $('door').textContent=st;$('door').style.color='var('+col+')';
 chip('motion',d.motion==='Stopped'||d.motion==='-'?'':'warn',d.motion);
 chip('endc',d.end?'ok':'',['Between end stops','At closed stop','At open stop'][d.end]);
 const can=d.emu&&d.bus,mv=d.motion==='Opening'||d.motion==='Closing';
 $('dOpen').disabled=!can;$('dClose').disabled=!can;$('dStop').disabled=!(can&&mv);
 const m=$('dmsg').textContent;
 if(!d.emu)$('dmsg').textContent='Door control is off: turn on module emulation under Diagnostics > Test codes.';
 else if(!d.bus)$('dmsg').textContent='No bus data from the opener.';
 else if(m.startsWith('Door control is off')||m.startsWith('No bus data'))$('dmsg').textContent='';
 feed(d);};
const dtick=async()=>{clearTimeout(dtm);let mv=false;
 try{const d=await (await fetch('/api/door',{cache:'no-store'})).json();renderDoor(d);mv=d.motion==='Opening'||d.motion==='Closing';}catch(e){}
 dtm=setTimeout(dtick,document.hidden?4000:page==='door'?(mv?250:1000):3000);};

// ---- render ----
const render=d=>{
 S=d;
 chip('cBus',d.bus.ok?'ok':'bad',d.bus.ok?'Bus OK':'No bus data');
 const mq=d.mqtt;chip('cMq',mq==='Connected'?'ok':mq==='Disconnected'?'bad':'',mq==='Connected'?'MQTT':mq==='Disconnected'?'MQTT down':'MQTT off');
 chip('cWf',d.rssi?(d.rssi>-70?'ok':'warn'):'warn',d.rssi?d.rssi+' dBm':'Setup mode');
 if(page==='det'){
  $('fps').textContent=d.bus.fps.toFixed(0);$('frames').textContent=d.bus.frames;$('drop').textContent=d.bus.dropped;$('unk').textContent=d.bus.unk;
  $('raw').textContent=d.door.raw||'-';$('up').textContent=dur(d.uptime);$('heap').textContent=Math.round(d.heap/1024)+' KB';
  $('calc').textContent=d.cal.closed+(d.cal.haveC?' (learned)':' (default)');$('calo').textContent=d.cal.open+(d.cal.haveO?' (learned)':' (default)');
  const tv=d.travel;if(tv){[['to',tv.open],['tc',tv.close]].forEach(([k,t])=>{const h=t.n>0;$(k+'L').textContent=h?sec(t.last):'-';$(k+'A').textContent=h?sec(t.avg):'-';$(k+'Mn').textContent=h?sec(t.min):'-';$(k+'Mx').textContent=h?sec(t.max):'-';$(k+'N').textContent=t.n;});
   const ln=n=>n?' (learned from '+n+' stop'+(n>1?'s':'')+')':' (from the travel time, not learned yet)';
   $('leads').textContent='Stop lead for go-to-position: up '+tv.leadUp.toFixed(1)+'%'+ln(tv.leadUpN)+', down '+tv.leadDown.toFixed(1)+'%'+ln(tv.leadDownN)+'.'+(tv.goto>=0?' Moving to '+tv.goto+'% now.':'');
   $('trrun').textContent=tv.run===1?'Timing a full open: '+sec(tv.el):tv.run===2?'Timing a full close: '+sec(tv.el):'Not timing. A timer starts when the door leaves an end stop.';}
 }
 if(page==='diag'){
  if(dsub==='cap'){const c=d.cap;
   chip('cRec',c.run?'ok':'',c.run?'Recording':'Off');
   $('capinfo').textContent=c.ok?(c.n+' of '+c.max+' records, '+(c.n?mmss(c.span)+' covered':'empty')+', '+c.notes+' notes'+(c.wrapped?', overwriting oldest':'')):'Unavailable (low memory)';
   $('capbar').style.width=(c.max?c.n*100/c.max:0)+'%';
   $('bpause').textContent=c.run?'Stop recording':'Start recording';}
  if(dsub==='reg'){let r=d.regs.slice().sort((a,b)=>a.k<b.k?-1:a.k>b.k?1:0);if($('onlych').checked)r=r.filter(g=>g.c>0);
   $('regs').innerHTML=r.map(g=>'<tr class="'+(g.age<3000&&g.c>0?'hot':'')+'"><td class="m">'+g.k+'</td><td class="m">'+g.v+'</td><td>'+g.c+'</td><td>'+(g.c?dur(g.age)+' ago':'-')+'</td></tr>').join('')||'<tr><td colspan="4">No registers yet</td></tr>';}
  if(dsub==='ev')$('log').innerHTML=d.log.map(e=>'<tr><td class="k" style="white-space:nowrap">'+dur(d.uptime-e.t)+' ago</td><td>'+esc(e.m)+'</td></tr>').join('')||'<tr><td>No events yet</td></tr>';
  if(dsub==='test'){const t=d.tx;
   $('armtxt').textContent=t.armed?'Armed. Switches off in '+t.left+' s.':'Not armed.';
   const m=d.emu;if(m){chip('cEmu',m.on?'warn':'',m.on?'Emulation ON':'Emulation off');
    const ago=m.pollAgo>=4294967000?'never':(m.pollAgo<1000?'just now':dur(m.pollAgo)+' ago');
    $('emutxt').textContent='Last F5 poll: '+ago+'   Polls '+m.polls+'   Answered '+m.answered+'   Late '+m.late+'   Yielded '+m.yield+'   Noise '+m.junk+(m.pending?'   Command replies left '+m.pending:'');}
   const keys=d.regs.map(g=>g.k).sort().join();const sel=$('regsel');
   if(sel.dataset.k!==keys){sel.dataset.k=keys;sel.innerHTML='<option value="">Fill from an observed register...</option>'+d.regs.slice().sort((a,b)=>a.k<b.k?-1:1).map(g=>'<option value="'+g.k+'">'+g.k+'</option>').join('');}
   upd();}
 }
 $('ver').textContent=d.ver;
};
const tick=async()=>{clearTimeout(tm);
 try{const r=await fetch('/api/state',{cache:'no-store'});render(await r.json());}
 catch(e){chip('cBus','bad','ESP32 unreachable');}
 tm=setTimeout(tick,document.hidden?4000:page==='door'||page==='setup'?2500:700);};
window.addEventListener('hashchange',()=>{fromHash();show();});
fromHash();show();prev();drawT();requestAnimationFrame(frame);
</script></body></html>)rawliteral";

const char PAGE_SETUP[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>MS-bus setup</title>
<style>
:root{--bg:#eef0f3;--card:#fff;--tx:#1b1f24;--mut:#667080;--bd:#dde1e7;--ac:#0f766e}
@media(prefers-color-scheme:dark){:root{--bg:#0e1013;--card:#171a1f;--tx:#e8eaed;--mut:#8d96a5;--bd:#272c34;--ac:#2dd4bf}}
*{box-sizing:border-box}
body{margin:0;font:15px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif;background:var(--bg);color:var(--tx)}
main{max-width:460px;margin:0 auto;padding:16px 12px}
h1{font-size:20px;margin:6px 0 4px}h2{font-size:14px;margin:0 0 6px}
.card{background:var(--card);border:1px solid var(--bd);border-radius:10px;padding:14px 16px;margin:12px 0}
label{display:block;margin:12px 0 4px;font-size:13.5px}
input{width:100%;padding:9px 10px;border:1px solid var(--bd);border-radius:8px;background:var(--bg);color:var(--tx);font:inherit}
input:focus-visible,button:focus-visible{outline:2px solid var(--ac);outline-offset:2px}
.k{font-size:12.5px;color:var(--mut)}
button{padding:11px 18px;border:0;border-radius:8px;background:var(--ac);color:#fff;font:inherit;font-weight:600;cursor:pointer}
@media(prefers-color-scheme:dark){button{color:#04201c}}
a{color:inherit}
</style></head><body><main>
<h1>Setup</h1><div class="k">%MODE%</div>
<form method="POST" action="/save">
<div class="card"><h2>WiFi</h2>
<label>Network name (SSID)</label><input name="ssid" value="%SSID%" required autocapitalize="none" autocomplete="off">
<label>Password</label><input name="pass" type="password" placeholder="Leave blank to keep the current one">
<label>Hostname</label><input name="host" value="%HOST%" autocapitalize="none" autocomplete="off">
<div class="k" style="margin-top:4px">Reachable as http://%HOST%.local (letters, numbers and hyphens only).</div></div>
<div class="card"><h2>MQTT (Home Assistant)</h2>
<label>Broker IP address</label><input name="mqhost" value="%MQHOST%" placeholder="e.g. 192.168.1.20" autocomplete="off">
<label>Port</label><input name="mqport" value="%MQPORT%" inputmode="numeric">
<label>Username (blank = no login)</label><input name="mquser" value="%MQUSER%" autocapitalize="none" autocomplete="off">
<label>Password</label><input name="mqpass" type="password" placeholder="Leave blank to keep the current one"></div>
<button type="submit">Save and restart</button></form>
<p class="k"><a href="/">Back to the door</a></p>
</main></body></html>)rawliteral";


void handleTxArm() {
  if (server.arg("a") == "1") {
    if (server.arg("ok") != "1") { server.send(400, "text/plain", "confirmation required"); return; }
    txArmedUntil = millis() + TX_ARM_MS;
    if (txArmedUntil == 0) txArmedUntil = 1;
    txWasArmed = true;
    addLog("Transmit ARMED for %d s", (int)(TX_ARM_MS / 1000));
  } else {
    txArmedUntil = 0;
    if (txWasArmed) { txWasArmed = false; addLog("Transmit disarmed"); }
  }
  server.send(200, "text/plain", "ok");
}

void handleTx() {
  server.sendHeader("Cache-Control", "no-store");
  if (!txArmed()) {
    server.send(403, "application/json", "{\"ok\":false,\"sent\":0,\"frame\":\"\",\"msg\":\"Transmit is not armed\"}");
    return;
  }
  uint8_t f[5];
  if (!parseHexByte(server.arg("t"), f[0]) || !parseHexByte(server.arg("i"), f[1]) ||
      !parseHexByte(server.arg("a"), f[2]) || !parseHexByte(server.arg("b"), f[3])) {
    server.send(400, "application/json", "{\"ok\":false,\"sent\":0,\"frame\":\"\",\"msg\":\"Each byte must be 1 or 2 hex digits\"}");
    return;
  }
  int n = server.arg("n").toInt();
  if (n < 1) n = 1;
  if (n > 10) n = 10;
  if (millis() - txLastMs < 400) {
    server.send(429, "application/json", "{\"ok\":false,\"sent\":0,\"frame\":\"\",\"msg\":\"Too fast, wait a moment\"}");
    return;
  }
  f[4] = crc8(f, 4);

  int sent = 0;
  const char *err = nullptr;
  for (int k = 0; k < n; k++) {
    err = busSend(f);
    if (err) break;
    sent++;
    delay(8);
  }
  txLastMs = millis();
  if (sent) {
    txSent += sent;
    { Lock lk; capPush(CK_TX, f[0], f[1], 0, 0, f[2], f[3], 0); }
    addLog("TX %s x%d", hexRow(f).c_str(), sent);
  }
  String j = String("{\"ok\":") + (sent ? "true" : "false") + ",\"sent\":" + sent +
             ",\"frame\":\"" + hexRow(f) + "\",\"msg\":\"" + (err ? err : "ok") + "\"}";
  server.send(sent ? 200 : 503, "application/json", j);
}

// Door commands from the web page and from Home Assistant (MQTT cover).
// No arming needed, but module emulation must be on. The opener has no
// separate stop command: sending the direction it is already moving in
// stops it (same as pressing the remote again).
// Returns nullptr on success, else the reason; *httpCode gets a status.
const char *doorAction(const String &cmd, const char *src, int *httpCode) {
  if (gtState != GT_IDLE) { gtState = GT_IDLE; addLog("Go to position cancelled by %s", cmd.c_str()); }
  uint8_t motion;
  { Lock lk; motion = doorKnown ? (doorSS >> 4) : 0xFF; }
  uint8_t data2;
  *httpCode = 200;
  if (cmd == "open") data2 = CMD_DATA2_OPEN;
  else if (cmd == "close") data2 = CMD_DATA2_CLOSE;
  else if (cmd == "stop") {
    if (motion == 1) data2 = CMD_DATA2_OPEN;
    else if (motion == 2) data2 = CMD_DATA2_CLOSE;
    else { *httpCode = 409; return "the door is not moving"; }
  } else { *httpCode = 400; return "command must be open, close or stop"; }
  if (millis() - txLastMs < 400) { *httpCode = 429; return "too fast, wait a moment"; }
  const char *err = sendDoorCommand(data2);
  txLastMs = millis();
  if (err) *httpCode = 503;
  if (!err) addLog("Door %s (%s)", cmd.c_str(), src);
  else      addLog("Door %s from %s FAILED - %s", cmd.c_str(), src, err);
  return err;
}

void handleDoor() {
  server.sendHeader("Cache-Control", "no-store");
  int code;
  const char *err = doorAction(server.arg("cmd"), "web", &code);
  String j = String("{\"ok\":") + (err ? "false" : "true") + ",\"msg\":\"" + (err ? err : "ok") + "\"}";
  server.send(code, "application/json", j);
}

// ---------------- Go to position ----------------
GtSnap gtSnap() {
  Lock lk;
  GtSnap g;
  g.m = doorKnown ? (doorSS >> 4) : 0xFF;
  g.raw = doorPosRaw; g.c = posClosed; g.o = posOpen;
  g.valid = posValid;
  g.cal = haveClosedPos && haveOpenPos && posOpen != posClosed;
  g.end = endKind;
  return g;
}
float rawToPct(int16_t raw, int16_t c, int16_t o) { return (float)(raw - c) * 100.0f / (float)(o - c); }
float gtCurPct(const GtSnap &g) {
  if (g.end == 1) return 0;
  if (g.end == 2) return 100;
  return constrain(rawToPct(g.raw, g.c, g.o), 0.0f, 100.0f);
}
float gtSpeed(int8_t dir) {                              // %/ms, from the travel timers
  uint32_t avg;
  { Lock lk; avg = dir > 0 ? (tOpen.n ? tOpen.sum / tOpen.n : 0) : (tClose.n ? tClose.sum / tClose.n : 0); }
  return avg ? 100.0f / avg : 100.0f / 15000.0f;
}
float gtLead(int8_t dir) {                               // % to stop early by
  float l = dir > 0 ? leadUp : leadDown;
  return l >= 0 ? l : gtSpeed(dir) * GT_LEAD_SEED_MS;
}
void gtAbort(const char *why) {
  gtState = GT_IDLE;
  addLog("Go to %d%% abandoned: %s", gtTarget, why);
}

// Start a move to target %. Returns nullptr when started (or nothing to do).
const char *doorGoTo(int target, const char *src) {
  target = constrain(target, 0, 100);
  if (!emuOn) return "module emulation is off";
  if (target == 0 || target == 100) {                    // full travel: the end stops do the work
    int code;
    return doorAction(target == 100 ? "open" : "close", src, &code);
  }
  GtSnap g = gtSnap();
  if (!g.cal || !(g.valid || g.end)) return "not calibrated yet: do a full open and close first";
  float cur = gtCurPct(g);
  if (fabsf(target - cur) < GT_MIN_MOVE) return nullptr;
  int8_t dir = target > cur ? 1 : -1;
  int8_t moving = g.m == 1 ? 1 : g.m == 2 ? -1 : 0;
  const char *err = nullptr;
  gtState = GT_IDLE;                                    // (doorAction-style cancel without the log)
  if (moving == dir) {
    gtState = GT_MOVING;                                // already heading there
  } else if (moving != 0) {
    err = sendDoorCommand(moving > 0 ? CMD_DATA2_OPEN : CMD_DATA2_CLOSE);   // stop first
    if (!err) { gtState = GT_STOP_FIRST; gtStoppedMs = 0; }
  } else {
    err = sendDoorCommand(dir > 0 ? CMD_DATA2_OPEN : CMD_DATA2_CLOSE);
    if (!err) gtState = GT_START;
  }
  if (err) return err;
  txLastMs = millis();
  gtTarget = target; gtDir = dir; gtT = millis(); gtHaveRaw = false;
  addLog("Go to %d%% from %d%% (%s), stop lead %.1f%%", target, (int)lroundf(cur), src, gtLead(dir));
  return nullptr;
}

// Main loop: follows the move and sends the early stop.
void gtService() {
  if (gtState == GT_IDLE) return;
  uint32_t now = millis();
  GtSnap g = gtSnap();
  int8_t moving = g.m == 1 ? 1 : g.m == 2 ? -1 : 0;
  switch (gtState) {
    case GT_STOP_FIRST:                                  // was going the wrong way: wait for it to stop
      if (moving == 0) {
        if (!gtStoppedMs) gtStoppedMs = now;
        if (now - gtStoppedMs > 800) {
          if (sendDoorCommand(gtDir > 0 ? CMD_DATA2_OPEN : CMD_DATA2_CLOSE)) { gtAbort("could not send"); return; }
          txLastMs = now; gtState = GT_START; gtT = now;
        }
      } else if (now - gtT > 6000) gtAbort("the door did not stop");
      break;
    case GT_START:
      if (moving == gtDir) { gtState = GT_MOVING; gtT = now; }
      else if (now - gtT > 3000) gtAbort("the door did not start");
      break;
    case GT_MOVING: {
      if (moving != gtDir) { gtState = GT_IDLE; addLog("Go to %d%%: the door stopped on its own (remote or end stop)", gtTarget); return; }
      if (!gtHaveRaw || g.raw != gtLastRaw) { gtLastRaw = g.raw; gtLastRawMs = now; gtHaveRaw = true; }
      uint32_t since = now - gtLastRawMs;
      if (since > 400) since = 400;                      // don't extrapolate far past the last reading
      float pos = rawToPct(gtLastRaw, g.c, g.o) + gtDir * gtSpeed(gtDir) * since;
      float stopAt = gtTarget - gtDir * gtLead(gtDir);
      if ((gtDir > 0 && pos >= stopAt) || (gtDir < 0 && pos <= stopAt)) {
        if (sendDoorCommand(gtDir > 0 ? CMD_DATA2_OPEN : CMD_DATA2_CLOSE)) { gtAbort("could not send the stop"); return; }
        txLastMs = now; gtStopAt = pos; gtState = GT_SETTLE; gtT = now;
      } else if (now - gtT > 120000) gtAbort("took too long");
      break;
    }
    case GT_SETTLE:                                      // stop sent: see where it really ended up
      if (moving == 0 && now - gtT > 300) {
        gtState = GT_IDLE;
        if (g.end) { addLog("Go to %d%%: ran on to the end stop", gtTarget); return; }
        float fin = rawToPct(g.raw, g.c, g.o);
        float coast = (fin - gtStopAt) * gtDir;          // how far it kept going after the stop
        if (coast >= 0 && coast < 20) {
          float &L = gtDir > 0 ? leadUp : leadDown;
          uint32_t &N = gtDir > 0 ? leadNUp : leadNDown;
          L = (L < 0) ? coast : L * 0.6f + coast * 0.4f;
          N++;
          leadDirty = true;
        }
        addLog("Go to %d%%: stopped at %d%% (coasted %.1f%%, %s lead now %.1f%%)", gtTarget, (int)lroundf(fin),
               coast, gtDir > 0 ? "up" : "down", gtLead(gtDir));
      } else if (now - gtT > 6000) gtAbort("the door did not stop");
      break;
  }
}

void saveLeads() {
  leadDirty = false;
  prefs.begin("msbus", false);
  prefs.putFloat("ldU", leadUp);   prefs.putUInt("ldUn", leadNUp);
  prefs.putFloat("ldD", leadDown); prefs.putUInt("ldDn", leadNDown);
  prefs.end();
}

// Small, fast status for the door page's position animation (polled
// every ~250 ms while the door moves).
void handleDoorState() {
  server.sendHeader("Cache-Control", "no-store");
  auto B = [](bool b) { return b ? "true" : "false"; };
  String j; j.reserve(300);
  {
    Lock lk;
    j += "{\"known\":"; j += B(doorKnown);
    j += ",\"state\":\""; j += doorText();
    j += "\",\"motion\":\""; j += doorKnown ? motionText(doorSS) : "-";
    j += "\",\"end\":"; j += endKind;
    j += ",\"pct\":"; j += doorPosPct;
    j += ",\"raw\":"; j += doorPosRaw;
    j += ",\"posValid\":"; j += B(posValid);
    j += ",\"closed\":"; j += posClosed;
    j += ",\"open\":"; j += posOpen;
    j += ",\"avgO\":"; j += (tOpen.n ? tOpen.sum / tOpen.n : (uint32_t)0);
    j += ",\"avgC\":"; j += (tClose.n ? tClose.sum / tClose.n : (uint32_t)0);
    j += ",\"emu\":"; j += B(emuOn);
    j += ",\"bus\":"; j += B(busAlive(framesTotal, lastFrameMs));
    j += "}";
  }
  server.send(200, "application/json", j);
}

// Current settings for the Setup tab (passwords are never sent back).
void handleConfig() {
  server.sendHeader("Cache-Control", "no-store");
  String j = "{\"ssid\":\"";
  jsonEsc(j, cfgSsid.c_str());
  j += "\",\"host\":\""; jsonEsc(j, cfgHost.c_str());
  j += "\",\"mqhost\":\""; jsonEsc(j, cfgMqttHost.c_str());
  j += "\",\"mqport\":"; j += cfgMqttPort;
  j += ",\"mquser\":\""; jsonEsc(j, cfgMqttUser.c_str());
  j += "\",\"ip\":\""; j += WiFi.localIP().toString();
  j += "\",\"ap\":"; j += apMode ? "true" : "false";
  j += "}";
  server.send(200, "application/json", j);
}

// Module emulation on/off (persisted). Switching on needs ok=1: the page
// asks the user to confirm the maveo stick is unplugged first.
void handleEmu() {
  server.sendHeader("Cache-Control", "no-store");
  if (server.arg("e") == "1") {
    if (server.arg("ok") != "1") { server.send(400, "text/plain", "confirmation required"); return; }
    setEmu(true);
  } else {
    setEmu(false);
  }
  server.send(200, "text/plain", "ok");
}

void handleTimeReset() {
  resetTravel();
  server.send(200, "text/plain", "ok");
}

void handleRoot() {
  server.sendHeader("Cache-Control", "no-cache");
  server.send_P(200, "text/html", PAGE_MAIN);
}

void handleState() {
  String j;
  j.reserve(8192);
  {
    Lock lk;
    uint32_t now = millis();
    auto B = [](bool b) { return b ? "true" : "false"; };

    j += "{\"ver\":\"" FW_VERSION "\"";
    j += ",\"uptime\":"; j += now;
    j += ",\"rssi\":"; j += (apMode ? 0 : WiFi.RSSI());
    j += ",\"heap\":"; j += (uint32_t)ESP.getFreeHeap();
    j += ",\"mqtt\":\""; j += mqttStatusText(); j += "\"";

    uint32_t n = capCount();
    uint32_t spanS = 0;
    if (capLog && n) spanS = (now - capLog[(capTotal - n) % CAP_LOG_MAX].t) / 1000;
    j += ",\"cap\":{\"ok\":"; j += B(capLog != nullptr);
    j += ",\"run\":"; j += B(capRun);
    j += ",\"n\":"; j += n;
    j += ",\"max\":"; j += CAP_LOG_MAX;
    j += ",\"notes\":"; j += (uint32_t)noteSeq;
    j += ",\"wrapped\":"; j += B(capTotal > CAP_LOG_MAX);
    j += ",\"span\":"; j += spanS;
    j += "}";

    j += ",\"tx\":{\"armed\":"; j += B(txArmed());
    j += ",\"left\":"; j += (txArmed() ? (uint32_t)((txArmedUntil - now) / 1000) : (uint32_t)0);
    j += ",\"sent\":"; j += txSent;
    j += "}";

    int cmdLeft;
    portENTER_CRITICAL(&emuMux); cmdLeft = emuCmdLeft; portEXIT_CRITICAL(&emuMux);
    j += ",\"emu\":{\"on\":"; j += B(emuOn);
    j += ",\"polls\":"; j += (uint32_t)emuPolls;
    j += ",\"answered\":"; j += (uint32_t)emuAnswered;
    j += ",\"late\":"; j += (uint32_t)emuLate;
    j += ",\"yield\":"; j += (uint32_t)emuYield;
    j += ",\"junk\":"; j += (uint32_t)emuJunk;
    uint32_t lp = emuLastPollMs;
    int32_t ago = (int32_t)(now - lp);
    j += ",\"pollAgo\":"; j += (lp ? (uint32_t)(ago < 0 ? 0 : ago) : (uint32_t)0xFFFFFFFF);
    j += ",\"pending\":"; j += cmdLeft;
    j += "}";

    auto trv = [&](const char *key, const TravelStat &t) {
      j += ",\""; j += key; j += "\":{\"n\":"; j += t.n;
      j += ",\"last\":"; j += t.last;
      j += ",\"avg\":"; j += (t.n ? t.sum / t.n : (uint32_t)0);
      j += ",\"min\":"; j += t.mn;
      j += ",\"max\":"; j += t.mx;
      j += "}";
    };
    j += ",\"travel\":{\"run\":"; j += tripDir;
    j += ",\"el\":"; j += (tripDir ? (uint32_t)(now - tripStart) : (uint32_t)0);
    trv("open", tOpen);
    trv("close", tClose);
    j += ",\"leadUp\":"; j += String(gtLead(1), 1);
    j += ",\"leadUpN\":"; j += leadNUp;
    j += ",\"leadDown\":"; j += String(gtLead(-1), 1);
    j += ",\"leadDownN\":"; j += leadNDown;
    j += ",\"goto\":"; j += (gtState != GT_IDLE ? gtTarget : -1);
    j += "}";

    j += ",\"bus\":{\"ok\":"; j += B(busAlive(framesTotal, lastFrameMs));
    j += ",\"fps\":"; j += String(framesPerSec, 1);
    j += ",\"frames\":"; j += framesTotal;
    j += ",\"dropped\":"; j += bytesDropped;
    j += ",\"unk\":"; j += unknownFrames;
    j += "}";

    j += ",\"door\":{\"known\":"; j += B(doorKnown);
    j += ",\"state\":\""; j += doorText();
    j += "\",\"posPct\":"; j += doorPosPct;
    j += ",\"posRaw\":"; j += doorPosRaw;
    j += ",\"motion\":\""; j += doorKnown ? motionText(doorSS) : "-";
    j += "\",\"end\":"; j += endKind;
    j += ",\"raw\":\"";
    if (doorKnown) j += hexRow(lastE3);
    j += "\"}";

    j += ",\"cal\":{\"closed\":"; j += posClosed;
    j += ",\"open\":"; j += posOpen;
    j += ",\"haveC\":"; j += B(haveClosedPos);
    j += ",\"haveO\":"; j += B(haveOpenPos);
    j += "}";

    j += ",\"regs\":[";
    bool first = true;
    for (int i = 0; i < MAX_REGS; i++) {
      if (!regs[i].used) continue;
      if (!first) j += ',';
      first = false;
      j += "{\"k\":\""; j += hex2(regs[i].b0); j += ' '; j += hex2(regs[i].b1);
      j += "\",\"v\":\""; j += hex2(regs[i].v2); j += ' '; j += hex2(regs[i].v3);
      j += "\",\"c\":"; j += regs[i].changes;
      j += ",\"age\":"; j += (now - regs[i].lastChange);
      j += '}';
    }
    j += "],\"log\":[";
    for (int i = 0; i < logCount; i++) {
      int idx = (logHead - 1 - i + LOG_SIZE) % LOG_SIZE;
      if (i) j += ',';
      j += "{\"t\":"; j += logBuf[idx].t;
      j += ",\"m\":\"";
      jsonEsc(j, logBuf[idx].msg);
      j += "\"}";
    }
    j += "]}";
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

void handleNote() {
  if (addNote(server.arg("t"))) server.send(200, "text/plain", "ok");
  else server.send(409, "text/plain", "capture paused or empty note");
}

void handleCap() {
  String a = server.arg("a");
  if (a == "pause") capSetRun(false);
  else if (a == "resume") capSetRun(true);
  else if (a == "clear") clearCapture();
  else { server.send(400, "text/plain", "unknown action"); return; }
  server.send(200, "text/plain", "ok");
}

void handleCalReset() {
  resetCalibration();
  server.send(200, "text/plain", "ok");
}

void handleLogCsv() {
  if (!capLog) { server.send(503, "text/plain", "Capture log unavailable"); return; }
  server.sendHeader("Content-Disposition", "attachment; filename=msbus_capture.csv");
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  server.sendContent("time_s,kind,reg,old,new,note\n");

  uint32_t cur, end;
  { Lock lk; end = capTotal; cur = capTotal - capCount(); }

  char buf[1100];
  int n = 0;
  LogRec tmp[16];
  while (cur < end) {
    int m = 0;
    {
      Lock lk;
      uint32_t oldest = capTotal - capCount();
      if (cur < oldest) cur = oldest;                 // overwritten while downloading
      while (m < 16 && cur < end) tmp[m++] = capLog[cur++ % CAP_LOG_MAX];
    }
    for (int i = 0; i < m; i++) {
      const LogRec &r = tmp[i];
      unsigned long sec = r.t / 1000, ms = r.t % 1000;
      int w;
      if (r.kind == CK_REG)
        w = snprintf(buf + n, 100, "%lu.%03lu,REG,%02X %02X,%02X %02X,%02X %02X,\n",
                     sec, ms, r.b0, r.b1, r.o2, r.o3, r.n2, r.n3);
      else if (r.kind == CK_SNAP)
        w = snprintf(buf + n, 100, "%lu.%03lu,SNAP,%02X %02X,,%02X %02X,\n",
                     sec, ms, r.b0, r.b1, r.n2, r.n3);
      else if (r.kind == CK_TX)
        w = snprintf(buf + n, 100, "%lu.%03lu,TX,%02X %02X,,%02X %02X,\n",
                     sec, ms, r.b0, r.b1, r.n2, r.n3);
      else if (r.kind == CK_UNK)
        w = snprintf(buf + n, 100, "%lu.%03lu,UNK,%02X %02X,,%02X %02X,CRC=%02X\n",
                     sec, ms, r.b0, r.b1, r.o2, r.o3, r.n2);
      else {
        uint16_t seq = ((uint16_t)r.b0 << 8) | r.b1;
        uint16_t age = (uint16_t)(noteSeq - seq);
        const char *txt = (age >= 1 && age <= NOTE_SLOTS) ? noteText[seq % NOTE_SLOTS] : "(note text overwritten)";
        w = snprintf(buf + n, 100, "%lu.%03lu,NOTE,,,,%s\n", sec, ms, txt);
      }
      if (w > 0) n += (w < 100 ? w : 99);
      if (n > 950) { buf[n] = 0; server.sendContent(buf); n = 0; }
    }
  }
  if (n) { buf[n] = 0; server.sendContent(buf); }
  server.sendContent("");
}

void handleSetup() {
  if (!apMode) { server.sendHeader("Location", "/#setup"); server.send(302); return; }
  String p = FPSTR(PAGE_SETUP);
  String mode = apMode ? String("Setup mode: connect your phone to the MSBus-Setup WiFi, then enter your home WiFi below.")
                       : String("Connected to ") + htmlEscape(cfgSsid) + ", IP " + WiFi.localIP().toString() + ".";
  p.replace("%MODE%", mode);
  p.replace("%SSID%", htmlEscape(cfgSsid));
  p.replace("%HOST%", htmlEscape(cfgHost));
  p.replace("%MQHOST%", htmlEscape(cfgMqttHost));
  p.replace("%MQPORT%", String(cfgMqttPort));
  p.replace("%MQUSER%", htmlEscape(cfgMqttUser));
  server.send(200, "text/html", p);
}

void handleSave() {
  String ssid = server.arg("ssid"); ssid.trim();
  String pass = server.arg("pass");
  String host = sanitizeHost(server.arg("host"));
  if (ssid.length() == 0) { server.send(400, "text/plain", "WiFi name is required"); return; }
  String mqhost = server.arg("mqhost"); mqhost.trim();
  String mqport = server.arg("mqport"); mqport.trim();
  String mquser = server.arg("mquser"); mquser.trim();
  String mqpass = server.arg("mqpass");
  long port = mqport.toInt();
  if (port <= 0 || port > 65535) port = 1883;
  {
    Lock lk;
    prefs.begin("msbus", false);
    prefs.putString("ssid", ssid);
    if (pass.length() > 0) prefs.putString("pass", pass);
    prefs.putString("host", host);
    prefs.putString("mqhost", mqhost);
    prefs.putUInt("mqport", (uint32_t)port);
    prefs.putString("mquser", mquser);
    if (mqpass.length() > 0) prefs.putString("mqpass", mqpass);
    if (mquser.length() == 0) prefs.remove("mqpass");
    prefs.end();
  }
  server.send(200, "text/html",
    String("<meta name=viewport content='width=device-width'><body style='font-family:system-ui;padding:20px'>"
           "<p>Saved. Restarting&hellip;</p><p>Reconnect to your normal WiFi, then open <b>http://") + host +
    ".local</b> or the IP address your router gives it.</p>");
  delay(800);
  ESP.restart();
}


// =================================================================
// WiFi
// =================================================================
void startOTA() {
  ArduinoOTA.setHostname(cfgHost.c_str());
  ArduinoOTA.onStart([]() { addLog("Arduino IDE update started"); });
  ArduinoOTA.onError([](ota_error_t e) { addLog("Arduino IDE update failed (error %u)", (unsigned)e); });
  ArduinoOTA.begin();            // also starts mDNS, so <hostname>.local works
  addLog("ArduinoOTA ready");
}

void startAP() {
  apMode = true;
  WiFi.mode(WIFI_AP);
  WiFi.softAP("MSBus-Setup");
  addLog("Setup access point started (MSBus-Setup)");
}

void loadConfig() {                // runs before the bus task starts
  prefs.begin("msbus", false);
  prefs.remove("otapass");         // v1.7 has no update password
  cfgSsid = prefs.getString("ssid", "");
  cfgPass = prefs.getString("pass", "");
  cfgHost = prefs.getString("host", "msbus");
  cfgMqttHost = prefs.getString("mqhost", "");
  cfgMqttPort = (uint16_t)prefs.getUInt("mqport", 1883);
  cfgMqttUser = prefs.getString("mquser", "");
  cfgMqttPass = prefs.getString("mqpass", "");
  posClosed = prefs.getShort("posCl", POS_CLOSED_SEED);
  posOpen   = prefs.getShort("posOp", POS_OPEN_SEED);
  haveClosedPos = prefs.getBool("calCl", false);
  haveOpenPos   = prefs.getBool("calOp", false);
  emuOn         = prefs.getBool("emu", false);
  if (prefs.getBytesLength("trO") == sizeof(TravelStat)) prefs.getBytes("trO", &tOpen, sizeof(tOpen));
  if (prefs.getBytesLength("trC") == sizeof(TravelStat)) prefs.getBytes("trC", &tClose, sizeof(tClose));
  leadUp    = prefs.getFloat("ldU", -1);  leadNUp   = prefs.getUInt("ldUn", 0);
  leadDown  = prefs.getFloat("ldD", -1);  leadNDown = prefs.getUInt("ldDn", 0);
  prefs.end();
  cfgHost = sanitizeHost(cfgHost);
}

void startWiFi() {
  if (cfgSsid.length() == 0) { startAP(); return; }

  WiFi.persistent(false);
  WiFi.setHostname(cfgHost.c_str());
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(cfgSsid.c_str(), cfgPass.c_str());

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) delay(100);
  if (WiFi.status() != WL_CONNECTED) {
    addLog("WiFi '%s' failed, starting setup AP", cfgSsid.c_str());
    startAP();
    return;
  }
  addLog("WiFi connected, IP %s", WiFi.localIP().toString().c_str());
  startOTA();
  MDNS.addService("http", "tcp", 80);
}

// =================================================================
// Setup / loop
// =================================================================
void setup() {
  pinMode(PIN_BUS_DIR, OUTPUT);
  digitalWrite(PIN_BUS_DIR, LOW);          // receive-only except while a reply / test frame goes out

  dataMux = xSemaphoreCreateRecursiveMutex();
  txMux = xSemaphoreCreateMutex();
  memset(regs, 0, sizeof(regs));
  memset(unkSeen, 0, sizeof(unkSeen));
  memset(noteText, 0, sizeof(noteText));
  capLog = (LogRec *)calloc(CAP_LOG_MAX, sizeof(LogRec));
  loadConfig();

  BusSerial.setRxBufferSize(4096);
  BusSerial.begin(BUS_BAUD, SERIAL_8N2, PIN_BUS_RX, PIN_BUS_TX);   // 2 stop bits like the bus, so sent frames look right
  gpio_pullup_en((gpio_num_t)PIN_BUS_RX);
  // Hand every byte over straight away so an F5 poll is seen within a
  // fraction of a millisecond - the reply window is only ~2 ms wide.
  BusSerial.setRxFIFOFull(1);
  BusSerial.setRxTimeout(1);
  BusSerial.onReceive(onBusRx, false);

  fpsWindowStart = millis();
  addLog("Started, firmware v" FW_VERSION);
  if (emuOn) addLog("Module emulation is ON (remembered setting)");
  // Priority 5 so web/MQTT work (priority 1) can never delay a poll reply.
  xTaskCreatePinnedToCore(busTask, "msbus", 8192, nullptr, 5, &busTaskHandle, tskNO_AFFINITY);

  startWiFi();

  String mac = WiFi.macAddress();
  mac.replace(":", "");
  mac.toLowerCase();
  devId = "msbus_" + mac.substring(6);
  baseTopic = "msbus/" + cfgHost;
  availTopic = baseTopic + "/status";
  if (cfgMqttHost.length()) {
    mqtt.setServer(cfgMqttHost.c_str(), cfgMqttPort);
    mqtt.setCallback(mqttCallback);
    mqtt.setBufferSize(1536);
    mqtt.setKeepAlive(30);
    mqtt.setSocketTimeout(3);
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/state", HTTP_GET, handleState);
  server.on("/log.csv", HTTP_GET, handleLogCsv);
  server.on("/note", HTTP_POST, handleNote);
  server.on("/cap", HTTP_POST, handleCap);
  server.on("/calreset", HTTP_POST, handleCalReset);
  server.on("/setup", HTTP_GET, handleSetup);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/test", HTTP_GET, []() { server.sendHeader("Location", "/#diag/test"); server.send(302); });
  server.on("/tx", HTTP_POST, handleTx);
  server.on("/txarm", HTTP_POST, handleTxArm);
  server.on("/door", HTTP_POST, handleDoor);
  server.on("/api/door", HTTP_GET, handleDoorState);
  server.on("/api/config", HTTP_GET, handleConfig);
  server.on("/emu", HTTP_POST, handleEmu);
  server.on("/timereset", HTTP_POST, handleTimeReset);
  server.onNotFound([]() {
    if (apMode) { server.sendHeader("Location", "/setup"); server.send(302); }
    else server.send(404, "text/plain", "Not found");
  });
  server.begin();
}

void loop() {
  server.handleClient();
  txPoll();
  emuService();
  if (travelDirty) saveTravel();
  gtService();
  if (leadDirty) saveLeads();
  if (!apMode) {
    ArduinoOTA.handle();
    mqttService();
  }

  // In setup-AP mode after a failed WiFi connect, retry every 5 min,
  // but never restart while someone is connected to the setup AP.
  static uint32_t lastRetry = 0;
  if (apMode && cfgSsid.length() && millis() - lastRetry > 300000) {
    lastRetry = millis();
    if (WiFi.softAPgetStationNum() == 0) ESP.restart();
  }
  delay(2);
}
