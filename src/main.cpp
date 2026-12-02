/*
 * ============================================================================
 *   G R I D R U N N E R   //  Wi-Fi coverage surveyor
 *   M5Stack Cardputer-ADV  +  Cap LoRa-1262 (ATGM336H GNSS, UART G15/G13)
 * ============================================================================
 *   Walk the site. Every Wi-Fi scan (~1 s) is stamped with your GNSS position
 *   and binned into a coverage grid for every access point (BSSID) that
 *   broadcasts the target SSID. Views:
 *     1 RADAR   live sweep, strongest node, node matrix
 *     2 MAP     heatmap: best / serving AP / single AP / dead zones /
 *               overlap / sample density, trail, AP location estimates
 *     3 NODES   every BSSID: live/fade/lost/down, sparkline, rename
 *     4 HUNT    Geiger-counter mode to walk to one AP; pin its location
 *     5 SPECTRUM channel occupancy incl. neighbour networks
 *     6 AUDIT   coverage %, area, missing/offline APs
 *     7 CONFIG  target SSID, thresholds, cell size, sound, export
 *   SD card (optional): /survey/sNNN/log.csv (every sample), map.kml,
 *   cells.csv, summary.txt ; baseline AP list /survey/base_<ssid>.txt
 * ============================================================================
 */
#include <M5Cardputer.h>
#include <WiFi.h>
#include <SPI.h>
#include <SD.h>
#include <Preferences.h>
#include <TinyGPSPlus.h>
#include <math.h>
#include <ctype.h>

// ---------------------------------------------------------------- pins ----
#define GPS_RX_PIN 15   // ESP32 RX  <- GNSS TX
#define GPS_TX_PIN 13   // ESP32 TX  -> GNSS RX
#define SD_SCK 40
#define SD_MISO 39
#define SD_MOSI 14
#define SD_CS 12
#define LORA_NSS 5      // shares the SD SPI bus: keep the LoRa radio deselected

// -------------------------------------------------------------- limits ----
#define MAX_AP 24
#define MAX_OTHER 48
#define MAX_SSIDS 32
#define GRID 96          // GRID x GRID cells around the first fix
#define MAX_CELLS 2000   // visited cells kept in RAM
#define HIST 120         // per-AP history samples
#define TRAIL_MAX 900
#define MAX_WP 32

#define SCR_W 240
#define SCR_H 135
#define TOP_H 12
#define BOT_H 10
#define MAP_Y TOP_H
#define MAP_H (SCR_H - TOP_H - BOT_H)

#define NO_SIG (-128)

static constexpr uint16_t C565(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// --------------------------------------------------------------- palette --
static const uint16_t COL_BG     = C565(6, 3, 16);
static const uint16_t COL_MAPBG  = C565(3, 2, 10);
static const uint16_t COL_PANEL  = C565(16, 6, 34);
static const uint16_t COL_GRID   = C565(24, 10, 48);
static const uint16_t COL_GRID2  = C565(45, 20, 85);
static const uint16_t COL_SCAN   = C565(34, 16, 64);
static const uint16_t COL_CYAN   = C565(0, 255, 240);
static const uint16_t COL_MAG    = C565(255, 0, 170);
static const uint16_t COL_YEL    = C565(255, 230, 0);
static const uint16_t COL_GRN    = C565(57, 255, 20);
static const uint16_t COL_RED    = C565(255, 30, 60);
static const uint16_t COL_ORG    = C565(255, 140, 0);
static const uint16_t COL_DIM    = C565(110, 90, 160);
static const uint16_t COL_DIM2   = C565(60, 50, 95);
static const uint16_t COL_WHITE  = C565(255, 255, 255);
static const uint16_t COL_DEAD   = C565(110, 0, 28);
static const uint16_t COL_DEADX  = C565(200, 0, 50);
static const uint16_t COL_NOSIG  = C565(45, 40, 60);
static const uint16_t COL_SELBG  = C565(70, 0, 55);
static const uint16_t COL_TRAIL  = C565(120, 255, 250);

static const uint8_t AP_RGB[16][3] = {
  {255, 0, 170}, {0, 255, 240}, {57, 255, 20}, {255, 230, 0},
  {170, 80, 255}, {255, 120, 0}, {0, 140, 255}, {255, 60, 90},
  {120, 255, 200}, {255, 170, 255}, {200, 255, 0}, {0, 200, 120},
  {255, 200, 120}, {100, 180, 255}, {255, 90, 200}, {180, 180, 255}};

static uint16_t apColor(int i) { const uint8_t* c = AP_RGB[i & 15]; return C565(c[0], c[1], c[2]); }

static uint16_t lerp565(uint16_t a, uint16_t b, float t) {
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  int ar = (a >> 11) & 31, ag = (a >> 5) & 63, ab = a & 31;
  int br = (b >> 11) & 31, bg = (b >> 5) & 63, bb = b & 31;
  int r = ar + (int)((br - ar) * t), g = ag + (int)((bg - ag) * t), bl = ab + (int)((bb - ab) * t);
  return (uint16_t)((r << 11) | (g << 5) | bl);
}

struct RampStop { int8_t r; uint8_t R, G, B; };
static const RampStop RAMP[] = {
  {-95, 70, 0, 40},  {-86, 255, 0, 80},  {-78, 255, 0, 210}, {-71, 140, 60, 255}, {-65, 0, 140, 255},
  {-59, 0, 255, 235}, {-52, 60, 255, 140}, {-44, 200, 255, 60}, {-35, 255, 255, 255}};
static const int RAMP_N = sizeof(RAMP) / sizeof(RAMP[0]);

static void rssiRGB(int r, uint8_t& R, uint8_t& G, uint8_t& B) {
  if (r <= RAMP[0].r) { R = RAMP[0].R; G = RAMP[0].G; B = RAMP[0].B; return; }
  if (r >= RAMP[RAMP_N - 1].r) { R = RAMP[RAMP_N - 1].R; G = RAMP[RAMP_N - 1].G; B = RAMP[RAMP_N - 1].B; return; }
  for (int i = 0; i < RAMP_N - 1; i++) {
    if (r <= RAMP[i + 1].r) {
      float t = (float)(r - RAMP[i].r) / (float)(RAMP[i + 1].r - RAMP[i].r);
      R = (uint8_t)(RAMP[i].R + ((int)RAMP[i + 1].R - (int)RAMP[i].R) * t);
      G = (uint8_t)(RAMP[i].G + ((int)RAMP[i + 1].G - (int)RAMP[i].G) * t);
      B = (uint8_t)(RAMP[i].B + ((int)RAMP[i + 1].B - (int)RAMP[i].B) * t);
      return;
    }
  }
  R = G = B = 255;
}
static uint16_t rssiColor(int r) { uint8_t R, G, B; rssiRGB(r, R, G, B); return C565(R, G, B); }

// -------------------------------------------------------------- settings --
struct Settings {
  char target[33] = {0};
  uint8_t cellM = 3;
  int8_t goodTh = -67;
  int8_t deadTh = -80;
  uint16_t dwell = 80;     // active scan ms per channel
  uint8_t expected = 0;    // expected AP count (0 = unknown)
  bool sound = true;
  bool led = true;
  uint8_t bright = 170;
  bool log = true;
  int8_t rot = -1;         // display rotation, -1 = auto (landscape)
} S;
Preferences prefs;

static void saveSettings() {
  prefs.putString("tgt", S.target);
  prefs.putUChar("cell", S.cellM);
  prefs.putChar("good", S.goodTh);
  prefs.putChar("dead", S.deadTh);
  prefs.putUShort("dwell", S.dwell);
  prefs.putUChar("exp", S.expected);
  prefs.putBool("snd", S.sound);
  prefs.putBool("led", S.led);
  prefs.putUChar("bri", S.bright);
  prefs.putBool("log", S.log);
  prefs.putChar("rot", S.rot);
}
static void loadSettings() {
  prefs.getString("tgt", S.target, sizeof(S.target));
  S.cellM = prefs.getUChar("cell", 3);
  S.goodTh = prefs.getChar("good", -67);
  S.deadTh = prefs.getChar("dead", -80);
  S.dwell = prefs.getUShort("dwell", 80);
  S.expected = prefs.getUChar("exp", 0);
  S.sound = prefs.getBool("snd", true);
  S.led = prefs.getBool("led", true);
  S.bright = prefs.getUChar("bri", 170);
  S.log = prefs.getBool("log", true);
  S.rot = prefs.getChar("rot", -1);
  if (S.rot < -1 || S.rot > 3) S.rot = -1;
  if (S.cellM < 2 || S.cellM > 10) S.cellM = 3;
  if (S.dwell < 40 || S.dwell > 300) S.dwell = 80;
}

// ------------------------------------------------------------------ data --
enum { ST_DOWN = 0, ST_LOST, ST_FADE, ST_LIVE };
static const char* ST_NAME[] = {"DOWN", "LOST", "FADE", "LIVE"};

struct APInfo {
  uint8_t mac[6];
  char name[18];
  bool known;      // in baseline list
  bool seen;       // heard this session
  int8_t rssi;     // last
  int8_t best;
  float ema;
  uint8_t ch;
  uint8_t prevStatus;
  uint32_t lastSeen, firstSeen, hits;
  float bestX, bestY;
  bool bestPos;
  double wSum, wX, wY;   // RSSI-weighted centroid -> location estimate
  bool pinned;
  float pinX, pinY;
  int8_t hist[HIST];
  uint16_t histN;
};
APInfo aps[MAX_AP];
int apCount = 0;

struct OtherNet { char ssid[20]; int8_t rssi; uint8_t ch; };
OtherNet others[MAX_OTHER];
int otherCount = 0;

struct SsidEntry { char ssid[33]; uint8_t count; uint8_t cur; int8_t best; };
SsidEntry ssids[MAX_SSIDS];
int ssidCount = 0;

struct Cell { uint8_t gx, gy, n, dom; int8_t best; int8_t r[MAX_AP]; };
Cell* cells = nullptr;
uint16_t* gridIdx = nullptr;
int cellCount = 0, maxCells = 0;
bool gridOverflow = false;

struct TP { float x, y; };
TP trail[TRAIL_MAX];
int trailN = 0;
float walked = 0;

struct Waypoint { float x, y; };
Waypoint wps[MAX_WP];
int wpCount = 0;

// ------------------------------------------------------------------- gps --
TinyGPSPlus gps;
HardwareSerial GPSSerial(2);  // UART2, as in the known-good Cardputer-Adv-GPS-Info firmware
uint32_t gpsBaud = 115200, gpsBaudSwitchAt = 0, gpsLastOk = 0, gpsLastPassed = 0;
bool haveOrigin = false, meValid = false;
double lat0 = 0, lon0 = 0, cosLat0 = 1;
float meX = 0, meY = 0;

static void toXY(double lat, double lon, float& x, float& y) {
  x = (float)((lon - lon0) * 111320.0 * cosLat0);
  y = (float)((lat - lat0) * 110540.0);
}
static void toLL(float x, float y, double& lat, double& lon) {
  lat = lat0 + y / 110540.0;
  lon = lon0 + x / (111320.0 * cosLat0);
}
static bool gpsAlive() { return gpsLastOk && millis() - gpsLastOk < 3000; }
static bool fixFresh() { return meValid && gps.location.isValid() && gps.location.age() < 3000; }

// -------------------------------------------------------------- runtime --
M5Canvas cv(&M5Cardputer.Display);

enum View { V_RADAR = 0, V_MAP, V_LIST, V_HUNT, V_SPEC, V_STATS, V_SETUP, V_PICK, V_COUNT };
static const char* VIEW_TITLE[] = {"01 RADAR", "02 MAP", "03 NODES", "04 HUNT", "05 SPECTRUM", "06 AUDIT", "07 CONFIG", "TARGET"};
int view = V_RADAR;

enum MapMode { M_BEST = 0, M_DOM, M_SINGLE, M_ZONES, M_OVERLAP, M_DENSITY, M_COUNT };
static const char* MODE_NAME[] = {"BEST RSSI", "SERVING AP", "SINGLE AP", "DEAD ZONES", "OVERLAP", "SAMPLES"};
int mapMode = M_BEST;
static const float ZOOMS[] = {0.4f, 0.6f, 0.8f, 1.0f, 1.5f, 2.0f, 3.0f, 4.0f, 6.0f, 8.0f};
static const int ZOOM_N = sizeof(ZOOMS) / sizeof(ZOOMS[0]);
int zoomIdx = 4;
bool follow = true, showTrail = true, showAPs = true, showGrid = true, showLegend = true, showOthers = true;
float viewX = 0, viewY = 0;

int selAP = 0, listTop = 0, setupSel = 0, setupTop = 0, pickSel = 0, pickTop = 0;

bool textMode = false;
char textBuf[17];
int textLen = 0;

char toastMsg[44] = {0};
uint32_t toastUntil = 0;
uint16_t toastCol = COL_CYAN;

bool sdOk = false;
char sessDir[24] = {0};
File logF;
uint32_t lastFlush = 0;

bool scanning = false;
uint32_t scanStart = 0, lastScanDone = 0, scanCount = 0;
float scanPeriod = 0;

uint32_t sessionStart = 0, lastStatusCheck = 0, lastStatsCalc = 0, lastBeep = 0, lastTick = 0, lastLed = 0;
uint32_t heldSince = 0, lastRepeat = 0, lastFrame = 0, frameNo = 0;
int glitchFrames = 0;
int battery = -1;
uint32_t lastBat = 0;

struct Stats { int good, weak, dead, total; int live, fade, lost, down, seen; } STS;

// ---------------------------------------------------------------- helpers --
static void beep(float f, uint32_t ms) {
  if (S.sound) M5Cardputer.Speaker.tone(f, ms);
}
static void toast(const char* msg, uint16_t col) {
  strncpy(toastMsg, msg, sizeof(toastMsg) - 1);
  toastMsg[sizeof(toastMsg) - 1] = 0;
  toastUntil = millis() + 2600;
  toastCol = col;
  glitchFrames = 6;
}
static void macStr(const uint8_t* m, char* out) {
  sprintf(out, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
}
static uint8_t apStatus(const APInfo& a) {
  if (!a.seen) return ST_DOWN;
  uint32_t age = millis() - a.lastSeen;
  if (age < 10000) return ST_LIVE;
  if (age < 45000) return ST_FADE;
  return ST_LOST;
}
static uint16_t statusColor(uint8_t st) {
  switch (st) {
    case ST_LIVE: return COL_GRN;
    case ST_FADE: return COL_YEL;
    case ST_LOST: return COL_ORG;
    default: return COL_RED;
  }
}
static const char* quality(int r) {
  if (r >= -55) return "EXCELLENT";
  if (r >= S.goodTh) return "GOOD";
  if (r >= -75) return "FAIR";
  if (r >= S.deadTh) return "WEAK";
  return "DEAD";
}
static bool blink(uint32_t period = 500) { return (millis() / period) & 1; }

static bool apEstimate(int i, float& x, float& y) {
  const APInfo& a = aps[i];
  if (a.pinned) { x = a.pinX; y = a.pinY; return true; }
  if (a.wSum > 0) { x = (float)(a.wX / a.wSum); y = (float)(a.wY / a.wSum); return true; }
  return false;
}
static int strongestLive() {
  int bi = -1;
  float bv = -999;
  for (int i = 0; i < apCount; i++) {
    if (apStatus(aps[i]) == ST_LIVE && aps[i].ema > bv) { bv = aps[i].ema; bi = i; }
  }
  return bi;
}

// ------------------------------------------------------------------ APs ---
static int findAP(const uint8_t* m) {
  for (int i = 0; i < apCount; i++)
    if (memcmp(aps[i].mac, m, 6) == 0) return i;
  return -1;
}
static int addAP(const uint8_t* m, const char* name, bool known) {
  if (apCount >= MAX_AP) return -1;
  APInfo& a = aps[apCount];
  memset(&a, 0, sizeof(a));
  memcpy(a.mac, m, 6);
  if (name && name[0]) {
    strncpy(a.name, name, sizeof(a.name) - 1);
  } else {
    snprintf(a.name, sizeof(a.name), "AP-%02d", apCount + 1);
  }
  a.known = known;
  a.best = NO_SIG;
  a.ema = -100;
  a.prevStatus = ST_DOWN;
  memset(a.hist, -100, sizeof(a.hist));
  return apCount++;
}

// ----------------------------------------------------------------- grid ---
static void clearMap() {
  if (gridIdx) memset(gridIdx, 0xFF, GRID * GRID * sizeof(uint16_t));
  cellCount = 0;
  gridOverflow = false;
}
static Cell* cellFor(float x, float y, bool create) {
  if (!gridIdx || !cells) return nullptr;
  int gx = (int)floorf(x / S.cellM) + GRID / 2;
  int gy = (int)floorf(y / S.cellM) + GRID / 2;
  if (gx < 0 || gy < 0 || gx >= GRID || gy >= GRID) { gridOverflow = true; return nullptr; }
  uint16_t& ix = gridIdx[gy * GRID + gx];
  if (ix != 0xFFFF) return &cells[ix];
  if (!create || cellCount >= maxCells) return nullptr;
  Cell& c = cells[cellCount];
  c.gx = gx; c.gy = gy; c.n = 0; c.dom = 0xFF; c.best = NO_SIG;
  memset(c.r, 0x80, sizeof(c.r));
  ix = cellCount++;
  return &c;
}
static void resetAPs() {
  apCount = 0;
  selAP = 0;
  listTop = 0;
  clearMap();
}

// ------------------------------------------------------------------- SD ---
static void baselinePath(char* out, size_t n) {
  char s[24];
  int j = 0;
  for (int i = 0; S.target[i] && j < 20; i++) {
    char c = S.target[i];
    s[j++] = (isalnum((unsigned char)c) || c == '-' || c == '_') ? c : '_';
  }
  s[j] = 0;
  snprintf(out, n, "/survey/base_%s.txt", s);
}
static void loadBaseline() {
  if (!sdOk || !S.target[0]) return;
  char p[48];
  baselinePath(p, sizeof(p));
  File f = SD.open(p, FILE_READ);
  if (!f) return;
  int added = 0;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() < 17 || line[0] == '#') continue;
    unsigned v[6];
    if (sscanf(line.c_str(), "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) continue;
    uint8_t m[6];
    for (int k = 0; k < 6; k++) m[k] = (uint8_t)v[k];
    String nm;
    int comma = line.indexOf(',');
    if (comma > 0) { nm = line.substring(comma + 1); nm.trim(); }
    int i = findAP(m);
    if (i < 0) {
      i = addAP(m, nm.c_str(), true);
      if (i >= 0) added++;
    } else {
      aps[i].known = true;
      if (nm.length()) strncpy(aps[i].name, nm.c_str(), sizeof(aps[i].name) - 1);
    }
  }
  f.close();
  if (added) {
    char b[44];
    snprintf(b, sizeof(b), "BASELINE: %d NODES LOADED", added);
    toast(b, COL_CYAN);
  }
}
static void saveBaseline() {
  if (!sdOk) { toast("NO SD CARD", COL_RED); beep(300, 150); return; }
  if (!S.target[0]) return;
  char p[48];
  baselinePath(p, sizeof(p));
  File f = SD.open(p, FILE_WRITE);
  if (!f) { toast("SD WRITE FAILED", COL_RED); return; }
  f.printf("# GRIDRUNNER baseline for SSID: %s\n# MAC,NAME  (edit names freely)\n", S.target);
  int n = 0;
  for (int i = 0; i < apCount; i++) {
    char m[18];
    macStr(aps[i].mac, m);
    f.printf("%s,%s\n", m, aps[i].name);
    aps[i].known = true;
    n++;
  }
  f.close();
  char b[44];
  snprintf(b, sizeof(b), "BASELINE SAVED: %d NODES", n);
  toast(b, COL_GRN);
  beep(2400, 40);
}
static void openLog() {
  if (!sdOk || !S.log || logF || !sessDir[0]) return;
  char p[48];
  snprintf(p, sizeof(p), "%s/log.csv", sessDir);
  logF = SD.open(p, FILE_APPEND);
  if (logF && logF.size() == 0)
    logF.print("ms,utc,lat,lon,alt_m,hdop,sats,x_m,y_m,bssid,name,ch,rssi\n");
}
static void sdInit() {
  pinMode(LORA_NSS, OUTPUT);
  digitalWrite(LORA_NSS, HIGH);
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  sdOk = SD.begin(SD_CS, SPI, 20000000);
  if (!sdOk) return;
  if (!SD.exists("/survey")) SD.mkdir("/survey");
  for (int i = 1; i < 1000; i++) {
    snprintf(sessDir, sizeof(sessDir), "/survey/s%03d", i);
    if (!SD.exists(sessDir)) { SD.mkdir(sessDir); break; }
  }
}
static void utcStr(char* out, size_t n) {
  if (gps.date.isValid() && gps.time.isValid() && gps.date.year() > 2000)
    snprintf(out, n, "%04d-%02d-%02dT%02d:%02d:%02dZ", gps.date.year(), gps.date.month(), gps.date.day(),
             gps.time.hour(), gps.time.minute(), gps.time.second());
  else
    out[0] = 0;
}
static void xmlEsc(const char* in, char* out, size_t n) {
  size_t j = 0;
  for (size_t i = 0; in[i] && j + 6 < n; i++) {
    const char* rep = nullptr;
    switch (in[i]) {
      case '&': rep = "&amp;"; break;
      case '<': rep = "&lt;"; break;
      case '>': rep = "&gt;"; break;
      case '"': rep = "&quot;"; break;
    }
    if (rep) { while (*rep) out[j++] = *rep++; }
    else out[j++] = in[i];
  }
  out[j] = 0;
}

// ---------------------------------------------------------------- stats ---
static void computeStats() {
  STS.good = STS.weak = STS.dead = 0;
  STS.total = cellCount;
  for (int i = 0; i < cellCount; i++) {
    int b = cells[i].best;
    if (b >= S.goodTh) STS.good++;
    else if (b >= S.deadTh) STS.weak++;
    else STS.dead++;
  }
  STS.live = STS.fade = STS.lost = STS.down = STS.seen = 0;
  for (int i = 0; i < apCount; i++) {
    switch (apStatus(aps[i])) {
      case ST_LIVE: STS.live++; break;
      case ST_FADE: STS.fade++; break;
      case ST_LOST: STS.lost++; break;
      default: STS.down++; break;
    }
    if (aps[i].seen) STS.seen++;
  }
}

// ------------------------------------------------------------------ KML ---
static int bandOf(int r) {
  static const int bands[] = {-50, -55, -60, -65, -70, -75, -80, -85};
  int b = 0;
  while (b < 8 && r < bands[b]) b++;
  return b;  // 0..8
}
static void writeCellPoly(File& f, const Cell& c, const char* style, const char* label) {
  float x0 = (c.gx - GRID / 2) * (float)S.cellM, y0 = (c.gy - GRID / 2) * (float)S.cellM;
  float x1 = x0 + S.cellM, y1 = y0 + S.cellM;
  double la0, lo0, la1, lo1;
  toLL(x0, y0, la0, lo0);
  toLL(x1, y1, la1, lo1);
  f.printf("<Placemark><name>%s</name><styleUrl>#%s</styleUrl><Polygon><outerBoundaryIs><LinearRing><coordinates>"
           "%.7f,%.7f %.7f,%.7f %.7f,%.7f %.7f,%.7f %.7f,%.7f</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>\n",
           label, style, lo0, la0, lo1, la0, lo1, la1, lo0, la1, lo0, la0);
}
static void drawExportingScreen();
static void exportAll() {
  if (!sdOk) { toast("NO SD CARD", COL_RED); beep(300, 150); return; }
  if (!haveOrigin) { toast("NO GNSS FIX YET", COL_RED); beep(300, 150); return; }
  drawExportingScreen();
  if (logF) logF.flush();
  char p[48], esc[80], m[18];
  xmlEsc(S.target, esc, sizeof(esc));

  // ---------- map.kml
  snprintf(p, sizeof(p), "%s/map.kml", sessDir);
  File f = SD.open(p, FILE_WRITE);
  if (!f) { toast("SD WRITE FAILED", COL_RED); return; }
  f.print("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\"><Document>\n");
  f.printf("<name>GRIDRUNNER - %s</name>\n", esc);
  static const int bandVal[] = {-50, -55, -60, -65, -70, -75, -80, -85, -90};
  for (int b = 0; b < 9; b++) {
    uint8_t R, G, B;
    rssiRGB(bandVal[b], R, G, B);
    f.printf("<Style id=\"b%d\"><LineStyle><width>0</width></LineStyle><PolyStyle><color>b0%02x%02x%02x</color><outline>0</outline></PolyStyle></Style>\n", b, B, G, R);
  }
  f.print("<Style id=\"bd\"><PolyStyle><color>c01c0070</color><outline>0</outline></PolyStyle></Style>\n");
  for (int i = 0; i < apCount; i++) {
    const uint8_t* c = AP_RGB[i & 15];
    f.printf("<Style id=\"ap%d\"><IconStyle><color>ff%02x%02x%02x</color><scale>1.3</scale><Icon><href>http://maps.google.com/mapfiles/kml/shapes/target.png</href></Icon></IconStyle></Style>\n", i, c[2], c[1], c[0]);
    f.printf("<Style id=\"d%d\"><PolyStyle><color>a0%02x%02x%02x</color><outline>0</outline></PolyStyle></Style>\n", i, c[2], c[1], c[0]);
  }
  f.print("<Style id=\"trk\"><LineStyle><color>fffaff78</color><width>2</width></LineStyle></Style>\n");

  f.print("<Folder><name>Coverage - best RSSI</name>\n");
  for (int i = 0; i < cellCount; i++) {
    const Cell& c = cells[i];
    char st[6], lb[24];
    if (c.best == NO_SIG) { strcpy(st, "bd"); strcpy(lb, "NO SIGNAL"); }
    else { snprintf(st, sizeof(st), "b%d", bandOf(c.best)); snprintf(lb, sizeof(lb), "%d dBm", c.best); }
    writeCellPoly(f, c, st, lb);
  }
  f.print("</Folder>\n<Folder><name>Serving AP</name><visibility>0</visibility>\n");
  for (int i = 0; i < cellCount; i++) {
    const Cell& c = cells[i];
    if (c.best == NO_SIG || c.dom >= apCount) continue;
    char st[6];
    char nm[40];
    snprintf(st, sizeof(st), "d%d", c.dom);
    xmlEsc(aps[c.dom].name, nm, sizeof(nm));
    writeCellPoly(f, c, st, nm);
  }
  f.print("</Folder>\n<Folder><name>Access points</name>\n");
  for (int i = 0; i < apCount; i++) {
    float x, y;
    char nm[40];
    xmlEsc(aps[i].name, nm, sizeof(nm));
    macStr(aps[i].mac, m);
    uint8_t stt = apStatus(aps[i]);
    if (!apEstimate(i, x, y)) continue;
    double la, lo;
    toLL(x, y, la, lo);
    f.printf("<Placemark><name>%s [%s]</name><description>%s  ch%d  best %d dBm  hits %lu  location %s</description>"
             "<styleUrl>#ap%d</styleUrl><Point><coordinates>%.7f,%.7f</coordinates></Point></Placemark>\n",
             nm, ST_NAME[stt], m, aps[i].ch, aps[i].best, (unsigned long)aps[i].hits,
             aps[i].pinned ? "PINNED" : "estimated", i, lo, la);
  }
  f.print("</Folder>\n");
  if (trailN > 1) {
    f.print("<Placemark><name>Walk track</name><styleUrl>#trk</styleUrl><LineString><tessellate>1</tessellate><coordinates>\n");
    for (int i = 0; i < trailN; i++) {
      double la, lo;
      toLL(trail[i].x, trail[i].y, la, lo);
      f.printf("%.7f,%.7f ", lo, la);
    }
    f.print("\n</coordinates></LineString></Placemark>\n");
  }
  if (wpCount) {
    f.print("<Folder><name>Waypoints</name>\n");
    for (int i = 0; i < wpCount; i++) {
      double la, lo;
      toLL(wps[i].x, wps[i].y, la, lo);
      f.printf("<Placemark><name>WP%d</name><Point><coordinates>%.7f,%.7f</coordinates></Point></Placemark>\n", i + 1, lo, la);
    }
    f.print("</Folder>\n");
  }
  f.print("</Document></kml>\n");
  f.close();

  // ---------- cells.csv
  snprintf(p, sizeof(p), "%s/cells.csv", sessDir);
  f = SD.open(p, FILE_WRITE);
  if (f) {
    f.print("lat,lon,best_rssi,serving_ap,samples");
    for (int i = 0; i < apCount; i++) f.printf(",%s", aps[i].name);
    f.print("\n");
    for (int k = 0; k < cellCount; k++) {
      const Cell& c = cells[k];
      double la, lo;
      toLL((c.gx - GRID / 2 + 0.5f) * S.cellM, (c.gy - GRID / 2 + 0.5f) * S.cellM, la, lo);
      f.printf("%.7f,%.7f,%d,%s,%d", la, lo, c.best == NO_SIG ? -100 : c.best,
               (c.dom < apCount) ? aps[c.dom].name : "", c.n);
      for (int i = 0; i < apCount; i++) {
        if (c.r[i] == NO_SIG) f.print(",");
        else f.printf(",%d", c.r[i]);
      }
      f.print("\n");
    }
    f.close();
  }

  // ---------- summary.txt
  computeStats();
  snprintf(p, sizeof(p), "%s/summary.txt", sessDir);
  f = SD.open(p, FILE_WRITE);
  if (f) {
    char u[32];
    utcStr(u, sizeof(u));
    f.printf("GRIDRUNNER survey summary  %s\nSSID: %s\n", u, S.target);
    f.printf("Origin: %.7f, %.7f   cell %d m\n", lat0, lon0, S.cellM);
    f.printf("Cells: %d  area %.0f m2  walked %.0f m  scans %lu\n", STS.total, (double)STS.total * S.cellM * S.cellM,
             walked, (unsigned long)scanCount);
    if (STS.total)
      f.printf("Good(>=%d): %.1f%%  Weak: %.1f%%  Dead(<%d): %.1f%%\n", S.goodTh, 100.0 * STS.good / STS.total,
               100.0 * STS.weak / STS.total, S.deadTh, 100.0 * STS.dead / STS.total);
    f.print("\nNODE          MAC                CH  BEST  HITS  STATUS  LOCATION\n");
    for (int i = 0; i < apCount; i++) {
      macStr(aps[i].mac, m);
      float x, y;
      char loc[40] = "-";
      if (apEstimate(i, x, y)) {
        double la, lo;
        toLL(x, y, la, lo);
        snprintf(loc, sizeof(loc), "%.6f,%.6f%s", la, lo, aps[i].pinned ? " (pinned)" : "");
      }
      f.printf("%-13s %s %3d  %4d  %4lu  %-6s  %s\n", aps[i].name, m, aps[i].ch,
               aps[i].best == NO_SIG ? 0 : aps[i].best, (unsigned long)aps[i].hits, ST_NAME[apStatus(aps[i])], loc);
    }
    if (S.expected && STS.seen < S.expected)
      f.printf("\nExpected %d nodes, heard %d -> %d MISSING\n", S.expected, STS.seen, S.expected - STS.seen);
    f.close();
  }
  toast("EXPORTED KML+CSV TO SD", COL_GRN);
  beep(1800, 40);
  delay(50);
  beep(2600, 60);
}

// ------------------------------------------------------------ scanning ---
static void startScan() {
  WiFi.scanNetworks(true, false, false, S.dwell);
  scanStart = millis();
  scanning = true;
}
static void catalogAdd(const char* s, int r) {
  if (!s[0]) return;
  for (int k = 0; k < ssidCount; k++) {
    if (strcmp(ssids[k].ssid, s) == 0) {
      ssids[k].cur++;
      if (r > ssids[k].best) ssids[k].best = r;
      return;
    }
  }
  if (ssidCount >= MAX_SSIDS) return;
  SsidEntry& e = ssids[ssidCount++];
  strncpy(e.ssid, s, 32);
  e.ssid[32] = 0;
  e.count = 0;
  e.cur = 1;
  e.best = r;
}
static void addTrail(float x, float y) {
  if (trailN > 0) {
    float dx = x - trail[trailN - 1].x, dy = y - trail[trailN - 1].y;
    float d = sqrtf(dx * dx + dy * dy);
    if (d < 1.5f) return;
    if (d < 60) walked += d;
  }
  if (trailN >= TRAIL_MAX) {  // decimate: keep every other point
    int j = 0;
    for (int i = 0; i < trailN; i += 2) trail[j++] = trail[i];
    trailN = j;
  }
  trail[trailN].x = x;
  trail[trailN].y = y;
  trailN++;
}
static void processScan(int n) {
  uint32_t now = millis();
  int8_t scanR[MAX_AP];
  memset(scanR, 0x80, sizeof(scanR));
  otherCount = 0;
  for (int k = 0; k < ssidCount; k++) ssids[k].cur = 0;

  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    int r = WiFi.RSSI(i);
    int ch = WiFi.channel(i);
    uint8_t* b = WiFi.BSSID(i);
    if (!b) continue;
    catalogAdd(s.c_str(), r);
    if (S.target[0] && s.equals(S.target)) {
      int idx = findAP(b);
      if (idx < 0) idx = addAP(b, nullptr, false);
      if (idx < 0) continue;
      APInfo& a = aps[idx];
      if (!a.seen) { a.seen = true; a.firstSeen = now; }
      if (r > scanR[idx]) scanR[idx] = (int8_t)r;
      a.ch = (uint8_t)ch;
    } else if (otherCount < MAX_OTHER) {
      OtherNet& o = others[otherCount++];
      strncpy(o.ssid, s.length() ? s.c_str() : "<hidden>", sizeof(o.ssid) - 1);
      o.ssid[sizeof(o.ssid) - 1] = 0;
      o.rssi = (int8_t)r;
      o.ch = (uint8_t)ch;
    }
  }
  for (int k = 0; k < ssidCount; k++)
    if (ssids[k].cur > ssids[k].count) ssids[k].count = ssids[k].cur;

  bool pos = fixFresh() && (!gps.hdop.isValid() || gps.hdop.hdop() < 6.0);
  Cell* c = nullptr;
  if (pos && S.target[0]) {
    c = cellFor(meX, meY, true);
    if (c && c->n < 255) c->n++;
  }
  char utc[32] = "";
  if (logF) utcStr(utc, sizeof(utc));

  for (int i = 0; i < apCount; i++) {
    APInfo& a = aps[i];
    int8_t r = scanR[i];
    a.hist[a.histN % HIST] = (r == NO_SIG) ? -100 : r;
    a.histN++;
    if (r == NO_SIG) continue;
    a.rssi = r;
    a.ema = (a.hits == 0) ? r : a.ema * 0.55f + r * 0.45f;
    a.hits++;
    a.lastSeen = now;
    if (r > a.best) {
      a.best = r;
      if (pos) { a.bestX = meX; a.bestY = meY; a.bestPos = true; }
    }
    if (pos) {
      double w = pow(10.0, (r + 100) / 12.0);
      a.wSum += w;
      a.wX += w * meX;
      a.wY += w * meY;
    }
    if (c) {
      if (r > c->r[i]) c->r[i] = r;
      if (r > c->best) { c->best = r; c->dom = (uint8_t)i; }
    }
    if (logF) {
      char m[18];
      macStr(a.mac, m);
      if (fixFresh())
        logF.printf("%lu,%s,%.7f,%.7f,%.1f,%.1f,%u,%.1f,%.1f,%s,%s,%d,%d\n", (unsigned long)now, utc, gps.location.lat(),
                    gps.location.lng(), gps.altitude.meters(), gps.hdop.hdop(), (unsigned)gps.satellites.value(), meX, meY,
                    m, a.name, a.ch, r);
      else
        logF.printf("%lu,%s,,,,,,,,%s,%s,%d,%d\n", (unsigned long)now, utc, m, a.name, a.ch, r);
    }
  }
  if (logF && now - lastFlush > 4000) { logF.flush(); lastFlush = now; }

  scanCount++;
  if (lastScanDone) {
    float p = (now - lastScanDone) / 1000.0f;
    scanPeriod = scanPeriod == 0 ? p : scanPeriod * 0.8f + p * 0.2f;
  }
  lastScanDone = now;
}
static void pollScan() {
  int16_t n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) {
    if (millis() - scanStart > 15000) { WiFi.scanDelete(); startScan(); }
    return;
  }
  if (n >= 0) processScan(n);
  WiFi.scanDelete();
  startScan();
}

// ------------------------------------------------------------------ GPS ---
static void pollGPS() {
  while (GPSSerial.available()) gps.encode(GPSSerial.read());
  uint32_t passed = gps.passedChecksum();
  if (passed != gpsLastPassed) { gpsLastPassed = passed; gpsLastOk = millis(); }
  if (passed == 0 && millis() > gpsBaudSwitchAt) {  // auto-baud: 115200 <-> 9600
    gpsBaud = (gpsBaud == 115200) ? 9600 : 115200;
    GPSSerial.updateBaudRate(gpsBaud);
    gpsBaudSwitchAt = millis() + 3000;
  }
  if (gps.location.isUpdated() && gps.location.isValid()) {
    double la = gps.location.lat(), lo = gps.location.lng();
    if (!haveOrigin) {
      lat0 = la; lon0 = lo;
      cosLat0 = cos(la * DEG_TO_RAD);
      haveOrigin = true;
      viewX = viewY = 0;
      toast("GNSS LOCK ACQUIRED", COL_GRN);
      beep(1200, 50);
      delay(10);
      beep(2400, 80);
    }
    toXY(la, lo, meX, meY);
    meValid = true;
    if (!gps.hdop.isValid() || gps.hdop.hdop() < 6.0) addTrail(meX, meY);
  }
}

// ---------------------------------------------------------------- status --
static void checkTransitions() {
  uint32_t now = millis();
  for (int i = 0; i < apCount; i++) {
    uint8_t st = apStatus(aps[i]);
    uint8_t pv = aps[i].prevStatus;
    if (st != pv) {
      char b[44];
      if (st == ST_LIVE && pv == ST_DOWN) {
        snprintf(b, sizeof(b), "NODE ONLINE  %s", aps[i].name);
        toast(b, COL_GRN);
        if (now - lastBeep > 600) { beep(1800, 40); lastBeep = now; }
      } else if (st == ST_LIVE && pv == ST_LOST) {
        snprintf(b, sizeof(b), "REACQUIRED  %s", aps[i].name);
        toast(b, COL_CYAN);
        if (now - lastBeep > 600) { beep(2200, 30); lastBeep = now; }
      } else if (st == ST_LOST) {
        snprintf(b, sizeof(b), "SIGNAL LOST  %s", aps[i].name);
        toast(b, COL_ORG);
        if (now - lastBeep > 600) { beep(380, 160); lastBeep = now; }
      }
      aps[i].prevStatus = st;
    }
  }
}
static void updateLed() {
  if (!S.led) { M5.Led.setAllColor(0, 0, 0); return; }
  int idx = (view == V_HUNT && selAP < apCount) ? selAP : strongestLive();
  if (idx < 0 || apStatus(aps[idx]) != ST_LIVE) {
    uint8_t v = blink(700) ? 40 : 0;
    M5.Led.setAllColor(v, 0, 0);
    return;
  }
  uint8_t R, G, B;
  rssiRGB((int)aps[idx].ema, R, G, B);
  M5.Led.setAllColor(R, G, B);
}

// ============================================================ rendering ===
static void brackets(int x, int y, int w, int h, uint16_t c, int l = 5) {
  cv.drawFastHLine(x, y, l, c);             cv.drawFastVLine(x, y, l, c);
  cv.drawFastHLine(x + w - l, y, l, c);     cv.drawFastVLine(x + w - 1, y, l, c);
  cv.drawFastHLine(x, y + h - 1, l, c);     cv.drawFastVLine(x, y + h - l, l, c);
  cv.drawFastHLine(x + w - l, y + h - 1, l, c); cv.drawFastVLine(x + w - 1, y + h - l, l, c);
}
static void glitchString(const char* s, int x, int y, uint16_t col) {
  if (glitchFrames > 0) {
    int o = (int)random(1, 3);
    cv.setTextColor(COL_CYAN);
    cv.drawString(s, x - o, y);
    cv.setTextColor(COL_MAG);
    cv.drawString(s, x + o, y + (random(0, 2) ? 1 : 0));
  }
  cv.setTextColor(col);
  cv.drawString(s, x, y);
}
static void rssiBar(int x, int y, int w, int h, int r, int segs) {
  float frac = (r + 95) / 60.0f;
  if (frac < 0) frac = 0;
  if (frac > 1) frac = 1;
  int sw = (w - (segs - 1)) / segs;
  int lit = (int)roundf(frac * segs);
  for (int i = 0; i < segs; i++) {
    uint16_t c = rssiColor(-95 + (i + 1) * 60 / segs);
    if (i < lit) cv.fillRect(x + i * (sw + 1), y, sw, h, c);
    else cv.drawRect(x + i * (sw + 1), y, sw, h, COL_DIM2);
  }
}
static void backdrop(bool grid) {
  cv.fillRect(0, TOP_H, SCR_W, MAP_H, COL_BG);
  if (grid) {
    for (int x = 0; x < SCR_W; x += 12) cv.drawFastVLine(x, TOP_H, MAP_H, COL_GRID);
    for (int y = TOP_H; y < TOP_H + MAP_H; y += 12) cv.drawFastHLine(0, y, SCR_W, COL_GRID);
  }
  int sy = TOP_H + (millis() / 25) % MAP_H;
  cv.drawFastHLine(0, sy, SCR_W, COL_SCAN);
}
static void drawBattery(int x, int y) {
  // x,y = top-left of a 14x7 icon
  uint16_t c = battery < 0 ? COL_DIM : (battery < 20 ? COL_RED : (battery < 50 ? COL_YEL : COL_CYAN));
  cv.drawRect(x, y, 13, 7, c);
  cv.fillRect(x + 13, y + 2, 2, 3, c);
  if (battery >= 0) cv.fillRect(x + 2, y + 2, (9 * battery) / 100, 3, c);
}
static void drawTopBar() {
  cv.fillRect(0, 0, SCR_W, TOP_H, COL_PANEL);
  cv.drawFastHLine(0, TOP_H - 1, SCR_W, COL_MAG);
  const char* title = VIEW_TITLE[view];
  cv.setFont(&fonts::Font0);
  cv.setTextDatum(top_left);
  int tw = cv.textWidth(title) + 8;
  cv.fillRect(0, 0, tw, TOP_H - 1, COL_MAG);
  cv.fillTriangle(tw, 0, tw, TOP_H - 2, tw + 7, 0, COL_MAG);
  int gx = 3 + ((glitchFrames > 0) ? (int)random(-1, 2) : 0);
  cv.setTextColor(COL_BG);
  cv.drawString(title, gx, 2);


  // right cluster: [rec] [scan] [gnss] [bat]
  int x = SCR_W - 16;
  drawBattery(x, 2);
  x -= 4;
  char g[12];
  uint16_t gc;
  if (!gpsAlive()) { strcpy(g, "GNSS?"); gc = blink(300) ? COL_RED : COL_DIM; }
  else if (!fixFresh()) { snprintf(g, sizeof(g), "SAT%d", (int)gps.satellites.value()); gc = COL_ORG; }
  else {
    snprintf(g, sizeof(g), "SAT%d", (int)gps.satellites.value());
    gc = (gps.hdop.hdop() < 2.0) ? COL_GRN : COL_YEL;
  }
  cv.setTextDatum(top_right);
  cv.setTextColor(gc);
  int w = cv.drawString(g, x, 2);
  x -= w + 4;
  // scan pulse
  bool pulse = millis() - lastScanDone < 180;
  cv.fillCircle(x - 2, 5, 2, pulse ? COL_CYAN : COL_DIM2);
  x -= 8;
  if (logF) {
    cv.fillCircle(x - 2, 5, 2, blink(500) ? COL_RED : COL_DEAD);
    cv.setTextColor(COL_RED);
    w = cv.drawString("REC", x - 6, 2);
    x -= w + 8;
  }
  cv.setTextDatum(top_left);
  // target ssid in whatever space is left
  int sx = tw + 11;
  if (x - sx > 12) {
    cv.setClipRect(sx, 0, x - sx, TOP_H - 1);
    cv.setTextColor(COL_CYAN);
    cv.drawString(S.target[0] ? S.target : "NO TARGET", sx, 2);
    cv.clearClipRect();
  }
}
static void drawBottomBar(const char* hint) {
  int y = SCR_H - BOT_H;
  cv.fillRect(0, y, SCR_W, BOT_H, COL_PANEL);
  cv.drawFastHLine(0, y, SCR_W, COL_GRID2);
  cv.setFont(&fonts::Font0);
  cv.setTextDatum(top_left);
  cv.setTextColor(COL_DIM);
  int tw = cv.textWidth(hint);
  if (tw <= SCR_W - 4) {
    cv.drawString(hint, 2, y + 2);
  } else {
    int span = tw + 40;
    int off = (millis() / 40) % span;
    cv.setClipRect(0, y + 1, SCR_W, BOT_H - 1);
    cv.drawString(hint, 2 - off, y + 2);
    cv.drawString(hint, 2 - off + span, y + 2);
    cv.clearClipRect();
  }
}
static void drawToast() {
  if (millis() > toastUntil) return;
  cv.setFont(&fonts::Font0);
  cv.setTextDatum(top_left);
  int tw = cv.textWidth(toastMsg);
  int w = tw + 16, x = (SCR_W - w) / 2, y = TOP_H + 4;
  cv.fillRect(x, y, w, 14, COL_BG);
  cv.drawRect(x, y, w, 14, toastCol);
  cv.fillRect(x, y, 3, 14, toastCol);
  cv.fillRect(x + w - 3, y, 3, 14, toastCol);
  glitchString(toastMsg, x + 8, y + 3, toastCol);
}
static void drawNoTarget() {
  cv.setFont(&fonts::Font2);
  cv.setTextDatum(middle_center);
  cv.setTextColor(blink(400) ? COL_MAG : COL_CYAN);
  cv.drawString("NO TARGET SSID", SCR_W / 2, TOP_H + MAP_H / 2 - 8);
  cv.setFont(&fonts::Font0);
  cv.setTextColor(COL_DIM);
  cv.drawString("press 7 > TARGET SSID > ENTER", SCR_W / 2, TOP_H + MAP_H / 2 + 10);
  cv.setTextDatum(top_left);
}

// ---------------------------------------------------------------- RADAR ---
static void drawRadar() {
  backdrop(true);
  const int cx = 60, cy = TOP_H + MAP_H / 2, R = 50;
  for (int k = 1; k <= 4; k++) cv.drawCircle(cx, cy, R * k / 4, COL_GRID2);
  cv.drawFastHLine(cx - R, cy, 2 * R + 1, COL_GRID2);
  cv.drawFastVLine(cx, cy - R, 2 * R + 1, COL_GRID2);
  float sw = fmodf(millis() * 0.18f, 360.0f);
  for (int t = 13; t >= 0; t--) {
    float a = (sw - t * 2.5f) * DEG_TO_RAD;
    uint16_t c = lerp565(COL_CYAN, COL_BG, t / 14.0f);
    cv.drawLine(cx, cy, cx + (int)(cosf(a) * R), cy + (int)(sinf(a) * R), c);
  }
  cv.setFont(&fonts::Font0);
  cv.setTextColor(COL_DIM2);
  cv.drawString("-50", cx + 2, cy - R / 4 - 8);
  cv.drawString("-80", cx + 2, cy - 3 * R / 4 - 8);

  for (int i = 0; i < apCount; i++) {
    const APInfo& a = aps[i];
    uint8_t st = apStatus(a);
    float ang = fmodf(i * 137.508f + 20, 360.0f);
    float rad;
    if (st == ST_DOWN) rad = R;
    else {
      float s = (a.ema + 95) / 60.0f;
      if (s < 0) s = 0;
      if (s > 1) s = 1;
      rad = (1 - s) * (R - 6) + 4;
    }
    int px = cx + (int)(cosf(ang * DEG_TO_RAD) * rad), py = cy + (int)(sinf(ang * DEG_TO_RAD) * rad);
    float diff = fmodf(sw - ang + 720.0f, 360.0f);
    bool hot = diff < 45;
    uint16_t col = apColor(i);
    if (st == ST_DOWN) {
      if (blink(400)) {
        cv.drawLine(px - 3, py - 3, px + 3, py + 3, COL_RED);
        cv.drawLine(px - 3, py + 3, px + 3, py - 3, COL_RED);
      }
    } else if (st == ST_LIVE) {
      cv.fillCircle(px, py, hot ? 3 : 2, hot ? COL_WHITE : col);
      if (hot) cv.drawCircle(px, py, 4 + (int)(diff / 9), lerp565(col, COL_BG, diff / 45.0f));
    } else if (st == ST_FADE) {
      cv.drawCircle(px, py, 2, col);
    } else {
      cv.drawCircle(px, py, 2, COL_ORG);
    }
    if (i == selAP && st != ST_DOWN) brackets(px - 5, py - 5, 11, 11, COL_WHITE, 3);
  }
  cv.fillCircle(cx, cy, 2, COL_MAG);
  brackets(cx - R - 4, cy - R - 4, 2 * R + 9, 2 * R + 9, COL_MAG, 7);

  // ---- right panel
  const int x0 = 122;
  cv.setFont(&fonts::Font0);
  cv.setTextColor(COL_DIM);
  cv.drawString("// STRONGEST NODE", x0, TOP_H + 2);
  int top = strongestLive();
  if (!S.target[0]) {
    cv.setTextColor(blink(400) ? COL_MAG : COL_CYAN);
    cv.drawString("NO TARGET SSID", x0, TOP_H + 16);
    cv.setTextColor(COL_DIM);
    cv.drawString("press 7 to pick", x0, TOP_H + 28);
  } else if (top >= 0) {
    const APInfo& a = aps[top];
    cv.setFont(&fonts::Font2);
    glitchString(a.name, x0, TOP_H + 11, apColor(top));
    char b[8];
    int r = (int)lroundf(a.ema);
    snprintf(b, sizeof(b), "%d", r);
    cv.setFont(&fonts::Font4);
    cv.setTextColor(rssiColor(r));
    int w = cv.drawString(b, x0, TOP_H + 28);
    cv.setFont(&fonts::Font0);
    cv.setTextColor(COL_DIM);
    cv.drawString("dBm", x0 + w + 3, TOP_H + 31);
    cv.setTextColor(rssiColor(r));
    cv.drawString(quality(r), x0 + w + 3, TOP_H + 42);
    rssiBar(x0, TOP_H + 54, 114, 5, r, 14);
  } else {
    cv.setFont(&fonts::Font2);
    cv.setTextColor(blink(350) ? COL_RED : COL_DEAD);
    cv.drawString("NO SIGNAL", x0, TOP_H + 18);
    cv.setFont(&fonts::Font0);
    cv.setTextColor(COL_DIM);
    cv.drawString("no node heard <10s", x0, TOP_H + 38);
  }

  // node matrix
  cv.setFont(&fonts::Font0);
  char b[32];
  int expN = S.expected ? S.expected : apCount;
  snprintf(b, sizeof(b), "NODES %02d/%02d LIVE", STS.live, expN);
  cv.setTextColor(STS.live >= expN && expN > 0 ? COL_GRN : COL_YEL);
  cv.drawString(b, x0, TOP_H + 63);
  int sq = 0;
  for (int i = 0; i < apCount && sq < 24; i++, sq++) {
    int qx = x0 + (sq % 12) * 9, qy = TOP_H + 73 + (sq / 12) * 9;
    uint8_t st = apStatus(aps[i]);
    if (st == ST_LIVE) cv.fillRect(qx, qy, 7, 7, apColor(i));
    else if (st == ST_FADE) cv.drawRect(qx, qy, 7, 7, apColor(i));
    else if (st == ST_LOST) cv.fillRect(qx, qy, 7, 7, COL_ORG);
    else {
      cv.drawRect(qx, qy, 7, 7, COL_RED);
      if (blink(400)) { cv.drawLine(qx, qy, qx + 6, qy + 6, COL_RED); cv.drawLine(qx, qy + 6, qx + 6, qy, COL_RED); }
    }
  }
  for (int i = apCount; i < S.expected && sq < 24; i++, sq++) {  // expected but unknown
    int qx = x0 + (sq % 12) * 9, qy = TOP_H + 73 + (sq / 12) * 9;
    cv.drawRect(qx, qy, 7, 7, blink(400) ? COL_RED : COL_DIM2);
  }
  // gnss + cells
  if (!gpsAlive()) {
    cv.setTextColor(blink(300) ? COL_RED : COL_DIM);
    cv.drawString("GNSS: NO DATA - CAP?", x0, TOP_H + 93);
  } else if (!fixFresh()) {
    static const char spin[] = "|/-\\";
    snprintf(b, sizeof(b), "GNSS: SEARCHING %c %d", spin[(millis() / 150) % 4], (int)gps.satellites.value());
    cv.setTextColor(COL_ORG);
    cv.drawString(b, x0, TOP_H + 93);
  } else {
    snprintf(b, sizeof(b), "GNSS: %dsat hdop %.1f", (int)gps.satellites.value(), gps.hdop.hdop());
    cv.setTextColor(COL_GRN);
    cv.drawString(b, x0, TOP_H + 93);
  }
  snprintf(b, sizeof(b), "CELLS %d  %dm2", cellCount, cellCount * S.cellM * S.cellM);
  cv.setTextColor(COL_CYAN);
  cv.drawString(b, x0, TOP_H + 103);
}

// ------------------------------------------------------------------ MAP ---
static uint16_t cellColor(const Cell& c) {
  switch (mapMode) {
    case M_BEST:
      return c.best == NO_SIG ? COL_DEAD : rssiColor(c.best);
    case M_DOM:
      if (c.best == NO_SIG || c.dom >= apCount || c.best < S.deadTh) return COL_DEAD;
      return lerp565(COL_BG, apColor(c.dom), 0.35f + 0.65f * constrain((c.best + 90) / 40.0f, 0.0f, 1.0f));
    case M_SINGLE: {
      if (selAP >= apCount) return COL_NOSIG;
      int r = c.r[selAP];
      return r == NO_SIG ? COL_NOSIG : rssiColor(r);
    }
    case M_ZONES:
      if (c.best >= S.goodTh) return COL_GRN;
      if (c.best >= S.deadTh) return COL_YEL;
      return COL_RED;
    case M_OVERLAP: {
      int k = 0;
      for (int i = 0; i < apCount; i++)
        if (c.r[i] != NO_SIG && c.r[i] >= S.goodTh - 5) k++;
      if (k == 0) return COL_RED;
      if (k == 1) return COL_ORG;
      if (k == 2) return COL_CYAN;
      return COL_GRN;
    }
    default: {  // density
      float t = constrain(c.n / 12.0f, 0.0f, 1.0f);
      return lerp565(C565(40, 0, 70), COL_CYAN, t);
    }
  }
}
static bool cellIsDead(const Cell& c) {
  if (mapMode == M_SINGLE) return selAP < apCount && (c.r[selAP] == NO_SIG || c.r[selAP] < S.deadTh);
  if (mapMode == M_DENSITY) return false;
  return c.best == NO_SIG || c.best < S.deadTh;
}
static void fitMap() {
  if (cellCount == 0) { follow = true; return; }
  int minx = 999, miny = 999, maxx = -1, maxy = -1;
  for (int i = 0; i < cellCount; i++) {
    minx = min(minx, (int)cells[i].gx); maxx = max(maxx, (int)cells[i].gx);
    miny = min(miny, (int)cells[i].gy); maxy = max(maxy, (int)cells[i].gy);
  }
  float wx = (maxx - minx + 1) * (float)S.cellM + 8, wy = (maxy - miny + 1) * (float)S.cellM + 8;
  viewX = ((minx + maxx + 1) / 2.0f - GRID / 2) * S.cellM;
  viewY = ((miny + maxy + 1) / 2.0f - GRID / 2) * S.cellM;
  zoomIdx = 0;
  for (int z = ZOOM_N - 1; z >= 0; z--) {
    if (wx * ZOOMS[z] <= SCR_W && wy * ZOOMS[z] <= MAP_H) { zoomIdx = z; break; }
  }
  follow = false;
}
static void drawLegend() {
  int y = SCR_H - BOT_H - 11;
  cv.setFont(&fonts::Font0);
  if (mapMode == M_BEST || mapMode == M_SINGLE) {
    int x = SCR_W - 86;
    cv.fillRect(x - 2, y - 1, 88, 11, COL_BG);
    for (int i = 0; i < 60; i++) cv.drawFastVLine(x + 12 + i, y + 1, 7, rssiColor(-95 + i));
    cv.setTextColor(COL_DIM);
    cv.drawString("-95", x - 1, y + 1);
    cv.drawString("-35", x + 73, y + 1);
  } else if (mapMode == M_ZONES || mapMode == M_OVERLAP) {
    const char* l[4];
    uint16_t c[4];
    int n;
    if (mapMode == M_ZONES) { l[0] = "OK"; l[1] = "WEAK"; l[2] = "DEAD"; c[0] = COL_GRN; c[1] = COL_YEL; c[2] = COL_RED; n = 3; }
    else { l[0] = "0"; l[1] = "1"; l[2] = "2"; l[3] = "3+"; c[0] = COL_RED; c[1] = COL_ORG; c[2] = COL_CYAN; c[3] = COL_GRN; n = 4; }
    int x = SCR_W - 2 - n * 26;
    cv.fillRect(x - 2, y - 1, n * 26 + 4, 11, COL_BG);
    for (int i = 0; i < n; i++) {
      cv.fillRect(x + i * 26, y + 1, 6, 7, c[i]);
      cv.setTextColor(COL_DIM);
      cv.drawString(l[i], x + i * 26 + 8, y + 1);
    }
  } else if (mapMode == M_DOM) {
    int x = SCR_W - 2 - min(apCount, 8) * 8;
    cv.fillRect(x - 2, y - 1, min(apCount, 8) * 8 + 4, 11, COL_BG);
    for (int i = 0; i < apCount && i < 8; i++) cv.fillRect(x + i * 8, y + 1, 6, 7, apColor(i));
  }
}
static void drawMap() {
  cv.fillRect(0, MAP_Y, SCR_W, MAP_H, COL_MAPBG);
  if (!haveOrigin) {
    backdrop(true);
    int cx = SCR_W / 2, cy = MAP_Y + MAP_H / 2;
    float a = millis() * 0.006f;
    for (int k = 0; k < 3; k++) {
      float a0 = fmodf(a * 57.3f * (k + 1), 360.0f);
      cv.drawArc(cx, cy - 6, 22 - k * 6, 20 - k * 6, a0, a0 + 220, k == 1 ? COL_MAG : COL_CYAN);
    }
    cv.setFont(&fonts::Font2);
    cv.setTextDatum(middle_center);
    cv.setTextColor(COL_CYAN);
    cv.drawString(gpsAlive() ? "ACQUIRING SATELLITES" : "WAITING FOR GNSS DATA", cx, cy + 28);
    cv.setFont(&fonts::Font0);
    char b[40];
    snprintf(b, sizeof(b), "sats in use: %d   baud %lu", (int)gps.satellites.value(), (unsigned long)gpsBaud);
    cv.setTextColor(COL_DIM);
    cv.drawString(b, cx, cy + 42);
    cv.setTextDatum(top_left);
    return;
  }
  if (follow && meValid) { viewX = meX; viewY = meY; }
  float ppm = ZOOMS[zoomIdx];
  int cx = SCR_W / 2, cy = MAP_Y + MAP_H / 2;
  cv.setClipRect(0, MAP_Y, SCR_W, MAP_H);

  // grid lines
  if (showGrid) {
    float step = ppm < 1.0f ? 25.0f : 10.0f;
    float sx0 = viewX - (SCR_W / 2) / ppm, sx1 = viewX + (SCR_W / 2) / ppm;
    for (float gx = floorf(sx0 / step) * step; gx <= sx1; gx += step) {
      int px = cx + (int)lroundf((gx - viewX) * ppm);
      cv.drawFastVLine(px, MAP_Y, MAP_H, COL_GRID);
    }
    float sy0 = viewY - (MAP_H / 2) / ppm, sy1 = viewY + (MAP_H / 2) / ppm;
    for (float gy = floorf(sy0 / step) * step; gy <= sy1; gy += step) {
      int py = cy - (int)lroundf((gy - viewY) * ppm);
      cv.drawFastHLine(0, py, SCR_W, COL_GRID);
    }
  }

  // cells
  float cm = S.cellM;
  int px = max(1, (int)ceilf(cm * ppm));
  for (int i = 0; i < cellCount; i++) {
    const Cell& c = cells[i];
    float x0 = (c.gx - GRID / 2) * cm, y1 = (c.gy - GRID / 2 + 1) * cm;
    int sx = cx + (int)lroundf((x0 - viewX) * ppm);
    int sy = cy - (int)lroundf((y1 - viewY) * ppm);
    if (sx + px < 0 || sx >= SCR_W || sy + px < MAP_Y || sy >= MAP_Y + MAP_H) continue;
    uint16_t col = cellColor(c);
    if (px >= 6) {
      cv.fillRect(sx, sy, px - 1, px - 1, col);
      cv.drawFastHLine(sx, sy, px - 1, lerp565(col, COL_WHITE, 0.35f));
      if (cellIsDead(c)) {
        cv.drawLine(sx + 1, sy + 1, sx + px - 3, sy + px - 3, COL_DEADX);
        cv.drawLine(sx + 1, sy + px - 3, sx + px - 3, sy + 1, COL_DEADX);
      }
    } else {
      cv.fillRect(sx, sy, px, px, col);
    }
  }

  // trail
  if (showTrail && trailN > 1) {
    for (int i = 1; i < trailN; i++) {
      int ax = cx + (int)lroundf((trail[i - 1].x - viewX) * ppm), ay = cy - (int)lroundf((trail[i - 1].y - viewY) * ppm);
      int bx = cx + (int)lroundf((trail[i].x - viewX) * ppm), by = cy - (int)lroundf((trail[i].y - viewY) * ppm);
      uint16_t c = lerp565(COL_DIM2, COL_TRAIL, (float)i / trailN);
      cv.drawLine(ax, ay, bx, by, c);
    }
  }
  // waypoints
  for (int i = 0; i < wpCount; i++) {
    int wx = cx + (int)lroundf((wps[i].x - viewX) * ppm), wy = cy - (int)lroundf((wps[i].y - viewY) * ppm);
    cv.drawFastVLine(wx, wy - 8, 8, COL_YEL);
    cv.fillTriangle(wx, wy - 8, wx + 5, wy - 6, wx, wy - 4, COL_YEL);
  }
  // AP markers
  if (showAPs) {
    cv.setFont(&fonts::Font0);
    for (int i = 0; i < apCount; i++) {
      float ax, ay;
      if (!apEstimate(i, ax, ay)) continue;
      int sx = cx + (int)lroundf((ax - viewX) * ppm), sy = cy - (int)lroundf((ay - viewY) * ppm);
      uint8_t st = apStatus(aps[i]);
      uint16_t col = apColor(i);
      bool sel = (i == selAP);
      if (st == ST_DOWN || st == ST_LOST) {
        uint16_t xc = st == ST_DOWN ? COL_RED : COL_ORG;
        if (blink(400)) {
          cv.drawLine(sx - 4, sy - 4, sx + 4, sy + 4, xc);
          cv.drawLine(sx - 4, sy + 4, sx + 4, sy - 4, xc);
        }
        cv.drawCircle(sx, sy, 6, xc);
      } else {
        cv.fillTriangle(sx, sy - 5, sx + 5, sy, sx - 5, sy, col);
        cv.fillTriangle(sx, sy + 5, sx + 5, sy, sx - 5, sy, col);
        cv.drawLine(sx, sy - 5, sx + 5, sy, COL_WHITE);
        if (st == ST_LIVE) {
          int rr = 6 + (int)((millis() / 70 + i * 5) % 8);
          cv.drawCircle(sx, sy, rr, lerp565(col, COL_MAPBG, (rr - 6) / 8.0f));
        }
      }
      if (aps[i].pinned) cv.drawRect(sx - 7, sy - 7, 15, 15, COL_WHITE);
      if (sel) brackets(sx - 9, sy - 9, 19, 19, COL_WHITE, 4);
      int tw = cv.textWidth(aps[i].name);
      cv.fillRect(sx + 7, sy - 4, tw + 3, 9, COL_BG);
      cv.setTextColor(st == ST_DOWN ? COL_RED : col);
      cv.drawString(aps[i].name, sx + 8, sy - 3);
    }
  }
  // me
  if (meValid) {
    int mx = cx + (int)lroundf((meX - viewX) * ppm), my = cy - (int)lroundf((meY - viewY) * ppm);
    int pr = 4 + (int)((millis() / 50) % 12);
    cv.drawCircle(mx, my, pr, lerp565(COL_MAG, COL_MAPBG, (pr - 4) / 12.0f));
    if (gps.course.isValid() && gps.speed.kmph() > 1.0) {
      float a = (float)gps.course.deg() * DEG_TO_RAD;  // 0 = north, clockwise
      int tx = mx + (int)(sinf(a) * 9), ty = my - (int)(cosf(a) * 9);
      int lx = mx + (int)(sinf(a + 2.5f) * 5), ly = my - (int)(cosf(a + 2.5f) * 5);
      int rx = mx + (int)(sinf(a - 2.5f) * 5), ry = my - (int)(cosf(a - 2.5f) * 5);
      cv.fillTriangle(tx, ty, lx, ly, rx, ry, COL_MAG);
    }
    cv.fillCircle(mx, my, 3, fixFresh() ? COL_WHITE : COL_DIM);
    cv.drawCircle(mx, my, 3, COL_MAG);
  }
  cv.clearClipRect();

  // overlays
  cv.setFont(&fonts::Font0);
  char b[40];
  if (mapMode == M_SINGLE && selAP < apCount) snprintf(b, sizeof(b), "%s:%s", MODE_NAME[mapMode], aps[selAP].name);
  else snprintf(b, sizeof(b), "%s", MODE_NAME[mapMode]);
  int tw = cv.textWidth(b);
  cv.fillRect(0, MAP_Y, tw + 6, 10, COL_BG);
  cv.drawFastVLine(0, MAP_Y, 10, COL_MAG);
  cv.setTextColor(COL_MAG);
  cv.drawString(b, 3, MAP_Y + 1);
  if (!follow) {
    cv.setTextColor(COL_YEL);
    cv.drawString("FREE", 3, MAP_Y + 11);
  }

  // live readout
  int top = strongestLive();
  if (top >= 0) snprintf(b, sizeof(b), "%s %d", aps[top].name, (int)lroundf(aps[top].ema));
  else snprintf(b, sizeof(b), "NO SIGNAL");
  tw = cv.textWidth(b);
  cv.fillRect(SCR_W - tw - 6, MAP_Y, tw + 6, 10, COL_BG);
  cv.setTextColor(top >= 0 ? rssiColor((int)aps[top].ema) : (blink(300) ? COL_RED : COL_DEAD));
  cv.drawString(b, SCR_W - tw - 3, MAP_Y + 1);
  if (!fixFresh()) {
    cv.setTextColor(blink(300) ? COL_RED : COL_ORG);
    cv.drawString("FIX LOST", SCR_W - 51, MAP_Y + 11);
  }
  if (gridOverflow || cellCount >= maxCells) {
    cv.setTextColor(COL_RED);
    cv.drawString(cellCount >= maxCells ? "CELL MEMORY FULL" : "EDGE OF GRID", 3, MAP_Y + 21);
  }

  // scale bar
  static const int nice[] = {2, 5, 10, 20, 25, 50, 100, 200};
  int len = 10;
  for (int k = 0; k < 8; k++) { if (nice[k] * ppm >= 24) { len = nice[k]; break; } }
  int bl = (int)(len * ppm), by = SCR_H - BOT_H - 6;
  cv.fillRect(1, by - 9, bl + 6, 13, COL_BG);
  cv.drawFastHLine(4, by, bl, COL_CYAN);
  cv.drawFastVLine(4, by - 3, 4, COL_CYAN);
  cv.drawFastVLine(4 + bl, by - 3, 4, COL_CYAN);
  snprintf(b, sizeof(b), "%dm", len);
  cv.setTextColor(COL_CYAN);
  cv.drawString(b, 6, by - 9);
  // north arrow
  cv.fillTriangle(SCR_W - 8, MAP_Y + 22, SCR_W - 12, MAP_Y + 30, SCR_W - 4, MAP_Y + 30, COL_DIM);
  cv.setTextColor(COL_DIM);
  cv.drawString("N", SCR_W - 10, MAP_Y + 31);
  if (showLegend) drawLegend();
}

// ---------------------------------------------------------------- NODES ---
static void drawList() {
  backdrop(false);
  if (!S.target[0]) { drawNoTarget(); return; }
  cv.setFont(&fonts::Font0);
  cv.setTextColor(COL_DIM);
  int y = TOP_H + 2;
  cv.drawString("NODE", 12, y);
  cv.drawString("MAC", 68, y);
  cv.drawString("CH", 100, y);
  cv.drawString("NOW", 116, y);
  cv.drawString("BEST", 140, y);
  cv.drawString("HISTORY", 164, y);
  cv.drawString("ST", 212, y);
  cv.drawFastHLine(0, y + 9, SCR_W, COL_GRID2);
  if (apCount == 0) {
    cv.setTextDatum(middle_center);
    cv.setTextColor(blink(500) ? COL_CYAN : COL_DIM);
    cv.drawString("NO NODES HEARD YET - KEEP WALKING", SCR_W / 2, TOP_H + 55);
    cv.setTextDatum(top_left);
    return;
  }
  const int rows = 10, rh = 10;
  if (selAP < listTop) listTop = selAP;
  if (selAP >= listTop + rows) listTop = selAP - rows + 1;
  for (int k = 0; k < rows && listTop + k < apCount; k++) {
    int i = listTop + k;
    const APInfo& a = aps[i];
    int ry = TOP_H + 13 + k * rh;
    uint8_t st = apStatus(a);
    if (i == selAP) {
      cv.fillRect(0, ry - 1, SCR_W, rh, COL_SELBG);
      cv.fillRect(0, ry - 1, 2, rh, COL_MAG);
    }
    cv.fillRect(4, ry + 1, 5, 5, apColor(i));
    char b[16];
    snprintf(b, sizeof(b), "%.9s", a.name);
    cv.setTextColor(st == ST_DOWN ? COL_RED : COL_WHITE);
    cv.drawString(b, 12, ry);
    snprintf(b, sizeof(b), "%02X:%02X", a.mac[4], a.mac[5]);
    cv.setTextColor(COL_DIM);
    cv.drawString(b, 68, ry);
    if (a.seen) {
      snprintf(b, sizeof(b), "%2d", a.ch);
      cv.drawString(b, 100, ry);
      bool live = st == ST_LIVE;
      snprintf(b, sizeof(b), "%d", live ? (int)lroundf(a.ema) : a.rssi);
      cv.setTextColor(live ? rssiColor((int)a.ema) : COL_DIM2);
      cv.drawString(b, 116, ry);
      snprintf(b, sizeof(b), "%d", a.best);
      cv.setTextColor(rssiColor(a.best));
      cv.drawString(b, 140, ry);
    } else {
      cv.setTextColor(COL_DIM2);
      cv.drawString("--  ---  ---", 100, ry);
    }
    // sparkline: last 22 samples
    for (int s = 0; s < 22; s++) {
      int idx = (int)a.histN - 22 + s;
      if (idx < 0) continue;
      int v = a.hist[idx % HIST];
      int hgt = constrain((v + 95) * 8 / 60, 0, 8);
      if (v <= -100) cv.drawPixel(164 + s * 2, ry + 7, COL_DEADX);
      else cv.drawFastVLine(164 + s * 2, ry + 8 - hgt, hgt, rssiColor(v));
    }
    uint16_t sc = statusColor(st);
    if (st == ST_DOWN && !blink(400)) sc = COL_DEAD;
    cv.setTextColor(sc);
    cv.drawString(ST_NAME[st], 212, ry);
    if (a.pinned) cv.drawPixel(237, ry + 3, COL_WHITE);
  }
  if (apCount > rows) {  // scrollbar
    int h = MAP_H - 14;
    int bh = max(6, h * rows / apCount), byy = TOP_H + 12 + (h - bh) * listTop / max(1, apCount - rows);
    cv.fillRect(SCR_W - 1, byy, 1, bh, COL_MAG);
  }
}
static void drawTextModal() {
  int w = 180, h = 44, x = (SCR_W - w) / 2, y = 40;
  cv.fillRect(x, y, w, h, COL_BG);
  cv.drawRect(x, y, w, h, COL_MAG);
  brackets(x - 2, y - 2, w + 4, h + 4, COL_CYAN, 6);
  cv.setFont(&fonts::Font0);
  cv.setTextColor(COL_MAG);
  cv.drawString("RENAME NODE  (ENTER=ok  `=cancel)", x + 6, y + 5);
  cv.setFont(&fonts::Font2);
  cv.setTextColor(COL_CYAN);
  int tw = cv.drawString(textBuf, x + 8, y + 20);
  if (blink(300)) cv.fillRect(x + 9 + tw, y + 21, 7, 14, COL_MAG);
}

// ----------------------------------------------------------------- HUNT ---
static void drawHunt() {
  backdrop(true);
  if (!S.target[0]) { drawNoTarget(); return; }
  if (apCount == 0) {
    cv.setFont(&fonts::Font2);
    cv.setTextDatum(middle_center);
    cv.setTextColor(COL_DIM);
    cv.drawString("NO NODES TO HUNT", SCR_W / 2, TOP_H + MAP_H / 2);
    cv.setTextDatum(top_left);
    return;
  }
  if (selAP >= apCount) selAP = 0;
  const APInfo& a = aps[selAP];
  uint8_t st = apStatus(a);
  bool have = (st == ST_LIVE || st == ST_FADE);
  int r = (int)lroundf(a.ema);
  uint16_t col = have ? rssiColor(r) : COL_DEAD;

  // giant 7-seg readout
  cv.setFont(&fonts::Font7);
  cv.setTextColor(col);
  if (have) {
    char b[12];
    snprintf(b, sizeof(b), "%d", -r);
    cv.fillRect(4, TOP_H + 26, 13, 5, col);
    cv.drawString(b, 21, TOP_H + 4);
  } else {
    cv.fillRect(8, TOP_H + 26, 26, 5, blink(400) ? COL_RED : COL_DEAD);
    cv.fillRect(42, TOP_H + 26, 26, 5, blink(400) ? COL_RED : COL_DEAD);
  }
  // side info
  int ix = 92;
  cv.setFont(&fonts::Font0);
  cv.setTextColor(COL_DIM);
  cv.drawString("dBm", ix, TOP_H + 5);
  cv.fillRect(ix + 22, TOP_H + 3, 26, 10, statusColor(st));
  cv.setTextColor(COL_BG);
  cv.drawString(ST_NAME[st], ix + 24, TOP_H + 5);
  cv.setFont(&fonts::Font2);
  cv.setTextColor(col);
  cv.drawString(have ? quality(r) : "NO SIGNAL", ix, TOP_H + 16);

  // trend: mean of last 3 valid vs previous 3 valid
  int vals[6], nv = 0;
  for (int k = 1; k <= HIST && nv < 6 && (int)a.histN - k >= 0; k++) {
    int v = a.hist[(a.histN - k) % HIST];
    if (v > -100) vals[nv++] = v;
  }
  cv.setFont(&fonts::Font0);
  if (nv == 6 && have) {
    float d = (vals[0] + vals[1] + vals[2] - vals[3] - vals[4] - vals[5]) / 3.0f;
    int ty = TOP_H + 38;
    if (d > 1.5f) {
      cv.fillTriangle(ix, ty + 7, ix + 4, ty, ix + 8, ty + 7, COL_GRN);
      cv.setTextColor(COL_GRN);
      cv.drawString("HOTTER", ix + 12, ty);
    } else if (d < -1.5f) {
      cv.fillTriangle(ix, ty, ix + 8, ty, ix + 4, ty + 7, COL_RED);
      cv.setTextColor(COL_RED);
      cv.drawString("COLDER", ix + 12, ty);
    } else {
      cv.fillRect(ix, ty + 3, 8, 2, COL_YEL);
      cv.setTextColor(COL_YEL);
      cv.drawString("STEADY", ix + 12, ty);
    }
  }
  if (have) {
    float dist = powf(10.0f, (-40.0f - r) / 28.0f);
    if (dist < 1) dist = 1;
    char b[24];
    snprintf(b, sizeof(b), "EST ~%.0fm", dist);
    cv.setTextColor(COL_DIM);
    cv.drawString(b, ix, TOP_H + 49);
  }
  if (a.pinned) {
    cv.setTextColor(COL_WHITE);
    cv.drawString("PINNED", ix + 60, TOP_H + 49);
  }

  // reactor (pulse rate tracks signal)
  int rx = 210, ry = TOP_H + 30;
  float s = have ? constrain((r + 95) / 60.0f, 0.0f, 1.0f) : 0;
  float speed = 0.02f + s * 0.25f;
  for (int k = 0; k < 4; k++) {
    float ph = fmodf(millis() * speed / 10.0f + k * 7.0f, 28.0f);
    cv.drawCircle(rx, ry, (int)ph, lerp565(col, COL_BG, ph / 28.0f));
  }
  cv.fillCircle(rx, ry, 3 + (int)(s * 6), col);
  float sp = fmodf(millis() * 0.23f, 360.0f);
  cv.drawArc(rx, ry, 27, 25, sp, sp + 60, COL_MAG);
  cv.drawArc(rx, ry, 27, 25, sp + 180, sp + 240, COL_MAG);

  // name line
  cv.setFont(&fonts::Font2);
  cv.setTextColor(apColor(selAP));
  int nw = cv.drawString(a.name, 4, TOP_H + 56);
  char m[18], b[40];
  macStr(a.mac, m);
  cv.setFont(&fonts::Font0);
  snprintf(b, sizeof(b), "%s ch%d best%d", m, a.ch, a.best == NO_SIG ? 0 : a.best);
  if (nw + 10 + cv.textWidth(b) > SCR_W - 2) snprintf(b, sizeof(b), "ch%d best%d", a.ch, a.best == NO_SIG ? 0 : a.best);
  cv.setTextColor(COL_DIM);
  cv.drawString(b, nw + 10, TOP_H + 61);

  // history graph
  int gx = 4, gy = TOP_H + 75, gw = 232, gh = 35;
  cv.drawRect(gx - 1, gy - 1, gw + 2, gh + 2, COL_GRID2);
  auto yOf = [&](int v) { return gy + gh - 1 - constrain((v + 100) * (gh - 1) / 65, 0, gh - 1); };
  int yg = yOf(S.goodTh), yd = yOf(S.deadTh);
  for (int x = gx; x < gx + gw; x += 4) {
    cv.drawPixel(x, yg, COL_GRN);
    cv.drawPixel(x, yd, COL_RED);
  }
  int n = min((int)a.histN, HIST);
  float colw = gw / (float)HIST;
  for (int k = 0; k < n; k++) {
    int idx = (int)a.histN - n + k;
    int v = a.hist[idx % HIST];
    int x = gx + (int)((HIST - n + k) * colw);
    int w = max(1, (int)colw);
    if (v <= -100) cv.fillRect(x, gy + gh - 2, w, 2, COL_DEADX);
    else {
      int yy = yOf(v);
      cv.fillRect(x, yy, w, gy + gh - yy, lerp565(COL_BG, rssiColor(v), 0.55f));
      cv.drawFastHLine(x, yy, w, rssiColor(v));
    }
  }
}

// ------------------------------------------------------------- SPECTRUM ---
static void drawHump(int ch, int r, uint16_t col, bool fill, const char* label) {
  const int x0 = 22, x1 = 232, base = SCR_H - BOT_H - 12, topY = TOP_H + 14;
  float spc = (x1 - x0) / 12.0f;
  int cxp = x0 + (int)((ch - 1) * spc);
  float hmax = (base - topY) * constrain((r + 100) / 70.0f, 0.02f, 1.0f);
  int half = (int)(2.2f * spc);
  int py = -1, ppx = -1;
  for (int px = cxp - half; px <= cxp + half; px++) {
    if (px < x0 - 8 || px > x1 + 6) continue;
    float t = (px - cxp) / (float)half;
    int y = base - (int)(hmax * cosf(t * 1.5707963f));
    if (fill) cv.drawFastVLine(px, y, base - y, lerp565(COL_BG, col, 0.22f));
    if (ppx >= 0) cv.drawLine(ppx, py, px, y, col);
    ppx = px;
    py = y;
  }
  if (label) {
    cv.setTextColor(col);
    cv.setTextDatum(bottom_center);
    cv.drawString(label, cxp, base - (int)hmax - 1);
    cv.setTextDatum(top_left);
  }
}
static void drawSpectrum() {
  backdrop(false);
  const int x0 = 22, x1 = 232, base = SCR_H - BOT_H - 12, topY = TOP_H + 14;
  float spc = (x1 - x0) / 12.0f;
  cv.setFont(&fonts::Font0);
  for (int db = -90; db <= -40; db += 10) {
    int y = base - (int)((base - topY) * (db + 100) / 70.0f);
    cv.drawFastHLine(x0 - 4, y, x1 - x0 + 8, COL_GRID);
    char b[6];
    snprintf(b, sizeof(b), "%d", db);
    cv.setTextColor(COL_DIM2);
    cv.drawString(b, 0, y - 3);
  }
  cv.drawFastHLine(x0 - 6, base, x1 - x0 + 12, COL_GRID2);
  for (int ch = 1; ch <= 13; ch++) {
    int x = x0 + (int)((ch - 1) * spc);
    char b[4];
    snprintf(b, sizeof(b), "%d", ch);
    cv.setTextDatum(top_center);
    cv.setTextColor((ch == 1 || ch == 6 || ch == 11) ? COL_CYAN : COL_DIM);
    cv.drawString(b, x, base + 2);
  }
  cv.setTextDatum(top_left);
  if (showOthers)
    for (int i = 0; i < otherCount; i++)
      if (others[i].ch >= 1 && others[i].ch <= 14) drawHump(others[i].ch, others[i].rssi, COL_DIM2, false, nullptr);
  for (int i = 0; i < apCount; i++) {
    uint8_t st = apStatus(aps[i]);
    if (st != ST_LIVE || aps[i].ch < 1) continue;
    drawHump(aps[i].ch, (int)aps[i].ema, apColor(i), true, aps[i].name);
  }
  // channel load row
  int load[14] = {0};
  for (int i = 0; i < otherCount; i++) if (others[i].ch >= 1 && others[i].ch <= 13) load[others[i].ch]++;
  for (int i = 0; i < apCount; i++) if (apStatus(aps[i]) == ST_LIVE && aps[i].ch >= 1 && aps[i].ch <= 13) load[aps[i].ch]++;
  char b[48];
  snprintf(b, sizeof(b), "LOAD ch1:%d  ch6:%d  ch11:%d  other nets:%d", load[1], load[6], load[11], otherCount);
  cv.setTextColor(COL_MAG);
  cv.drawString(b, 2, TOP_H + 2);
}

// ---------------------------------------------------------------- AUDIT ---
static void drawStats() {
  backdrop(true);
  cv.setFont(&fonts::Font0);
  int cx = 40, cy = TOP_H + 42;
  if (STS.total > 0) {
    float a = -90;
    float g = 360.0f * STS.good / STS.total, w = 360.0f * STS.weak / STS.total, d = 360.0f * STS.dead / STS.total;
    if (g > 0) cv.fillArc(cx, cy, 24, 34, a, a + g, COL_GRN);
    a += g;
    if (w > 0) cv.fillArc(cx, cy, 24, 34, a, a + w, COL_YEL);
    a += w;
    if (d > 0) cv.fillArc(cx, cy, 24, 34, a, a + d, COL_RED);
    float rot = fmodf(millis() * 0.05f, 360.0f);
    cv.drawArc(cx, cy, 38, 37, rot, rot + 40, COL_MAG);
    cv.drawArc(cx, cy, 38, 37, rot + 180, rot + 220, COL_MAG);
    char b[8];
    snprintf(b, sizeof(b), "%d%%", (int)lroundf(100.0f * (STS.good + STS.weak) / STS.total));
    cv.setFont(&fonts::Font2);
    cv.setTextDatum(middle_center);
    cv.setTextColor(COL_WHITE);
    cv.drawString(b, cx, cy - 2);
    cv.setFont(&fonts::Font0);
    cv.setTextColor(COL_DIM);
    cv.drawString("COVERED", cx, cy + 11);
    cv.setTextDatum(top_left);
  } else {
    cv.drawCircle(cx, cy, 34, COL_GRID2);
    cv.drawCircle(cx, cy, 24, COL_GRID2);
    cv.setTextDatum(middle_center);
    cv.setTextColor(COL_DIM);
    cv.drawString("NO DATA", cx, cy);
    cv.setTextDatum(top_left);
  }
  int x = 86, y = TOP_H + 3;
  char b[48];
  auto line = [&](const char* k, const char* v, uint16_t c) {
    cv.setTextColor(COL_DIM);
    cv.drawString(k, x, y);
    cv.setTextColor(c);
    cv.drawString(v, x + 62, y);
    y += 10;
  };
  float area = (float)STS.total * S.cellM * S.cellM;
  snprintf(b, sizeof(b), "%.0fm2 %.2fac", area, area / 4046.86f);
  line("AREA", b, COL_CYAN);
  snprintf(b, sizeof(b), "%.0f m", walked);
  line("WALKED", b, COL_CYAN);
  uint32_t e = (millis() - sessionStart) / 1000;
  snprintf(b, sizeof(b), "%02lu:%02lu:%02lu", (unsigned long)(e / 3600), (unsigned long)((e / 60) % 60), (unsigned long)(e % 60));
  line("ELAPSED", b, COL_CYAN);
  snprintf(b, sizeof(b), "%lu  @%.1fs", (unsigned long)scanCount, scanPeriod);
  line("SCANS", b, COL_CYAN);
  if (STS.total)
    snprintf(b, sizeof(b), "%d%% / %d%% / %d%%", 100 * STS.good / STS.total, 100 * STS.weak / STS.total, 100 * STS.dead / STS.total);
  else
    strcpy(b, "-");
  line("OK/WK/DEAD", b, COL_WHITE);
  // node status chips
  y += 2;
  const char* nm[] = {"LIVE", "FADE", "LOST", "DOWN"};
  int vv[] = {STS.live, STS.fade, STS.lost, STS.down};
  uint16_t cc[] = {COL_GRN, COL_YEL, COL_ORG, COL_RED};
  for (int k = 0; k < 4; k++) {
    int cxk = x + k * 38;
    cv.drawRect(cxk, y, 35, 20, cc[k]);
    if (k == 3 && STS.down > 0 && blink(400)) cv.fillRect(cxk, y, 35, 20, COL_DEAD);
    cv.setTextColor(cc[k]);
    cv.drawString(nm[k], cxk + 6, y + 2);
    snprintf(b, sizeof(b), "%d", vv[k]);
    cv.setTextColor(COL_WHITE);
    cv.drawString(b, cxk + 14, y + 11);
  }

  // alert ticker
  int ay = TOP_H + 86;
  char alert[200] = "";
  int problems = 0;
  for (int i = 0; i < apCount; i++) {
    uint8_t s = apStatus(aps[i]);
    if (s == ST_DOWN || s == ST_LOST) {
      char t[40];
      snprintf(t, sizeof(t), "%s%s %s", problems ? "  //  " : "", aps[i].name, s == ST_DOWN ? "NOT HEARD" : "LOST");
      strncat(alert, t, sizeof(alert) - strlen(alert) - 1);
      problems++;
    }
  }
  int heard = STS.seen;
  if (S.expected > heard) {
    char t[64];
    snprintf(t, sizeof(t), "%s%d OF %d EXPECTED NODES NEVER HEARD", problems ? "  //  " : "", S.expected - heard, S.expected);
    strncat(alert, t, sizeof(alert) - strlen(alert) - 1);
    problems++;
  }
  uint16_t ac = problems ? COL_RED : COL_GRN;
  cv.fillRect(0, ay, SCR_W, 26, COL_BG);
  cv.drawRect(0, ay, SCR_W, 26, ac);
  cv.fillRect(0, ay, 4, 26, ac);
  cv.setTextColor(ac);
  cv.drawString(problems ? "!! ATTENTION" : ">> STATUS", 8, ay + 3);
  if (!problems) {
    cv.setTextColor(COL_GRN);
    cv.drawString(apCount ? "ALL KNOWN NODES ACCOUNTED FOR" : "NO NODES YET", 8, ay + 14);
  } else {
    cv.setClipRect(6, ay + 12, SCR_W - 8, 11);
    int tw = cv.textWidth(alert);
    cv.setTextColor(blink(600) ? COL_WHITE : COL_RED);
    if (tw < SCR_W - 12) cv.drawString(alert, 8, ay + 14);
    else {
      int span = tw + 30, off = (millis() / 35) % span;
      cv.drawString(alert, 8 - off, ay + 14);
      cv.drawString(alert, 8 - off + span, ay + 14);
    }
    cv.clearClipRect();
  }
}

// --------------------------------------------------------------- CONFIG ---
enum { SI_TARGET = 0, SI_EXPECTED, SI_CELL, SI_GOOD, SI_DEAD, SI_DWELL, SI_SOUND, SI_LED, SI_BRIGHT, SI_ROT, SI_LOG,
       SI_BASELINE, SI_EXPORT, SI_WAYPOINT, SI_CLEARMAP, SI_RESETAP, SI_COUNT };
static void setupValue(int i, char* out, size_t n) {
  switch (i) {
    case SI_TARGET: snprintf(out, n, "%.16s", S.target[0] ? S.target : "<pick>"); break;
    case SI_EXPECTED: if (S.expected) snprintf(out, n, "%d", S.expected); else snprintf(out, n, "unknown"); break;
    case SI_CELL: snprintf(out, n, "%d m", S.cellM); break;
    case SI_GOOD: snprintf(out, n, "%d dBm", S.goodTh); break;
    case SI_DEAD: snprintf(out, n, "%d dBm", S.deadTh); break;
    case SI_DWELL: snprintf(out, n, "%d ms/ch", S.dwell); break;
    case SI_SOUND: snprintf(out, n, "%s", S.sound ? "ON" : "OFF"); break;
    case SI_LED: snprintf(out, n, "%s", S.led ? "ON" : "OFF"); break;
    case SI_BRIGHT: snprintf(out, n, "%d%%", S.bright * 100 / 255); break;
    case SI_ROT: if (S.rot < 0) snprintf(out, n, "auto (%d)", (int)M5Cardputer.Display.getRotation()); else snprintf(out, n, "%d", S.rot); break;
    case SI_LOG: snprintf(out, n, "%s", !sdOk ? "NO SD" : (S.log ? "ON" : "OFF")); break;
    case SI_BASELINE: snprintf(out, n, "%d nodes", apCount); break;
    case SI_EXPORT: snprintf(out, n, "%s", sdOk ? "KML+CSV" : "NO SD"); break;
    case SI_WAYPOINT: snprintf(out, n, "%d set", wpCount); break;
    case SI_CLEARMAP: snprintf(out, n, "%d cells", cellCount); break;
    case SI_RESETAP: snprintf(out, n, "!"); break;
    default: out[0] = 0;
  }
}
static const char* SETUP_LABEL[] = {"TARGET SSID", "EXPECTED APS", "CELL SIZE", "GOOD >=", "DEAD <", "SCAN DWELL",
                                    "SOUND", "RGB LED", "BRIGHTNESS", "ROTATION", "SD LOGGING", "SAVE BASELINE", "EXPORT NOW",
                                    "DROP WAYPOINT", "CLEAR MAP", "FORGET NODES"};
static void drawSetup() {
  backdrop(false);
  cv.setFont(&fonts::Font0);
  const int rows = 10, rh = 11;
  if (setupSel < setupTop) setupTop = setupSel;
  if (setupSel >= setupTop + rows) setupTop = setupSel - rows + 1;
  for (int k = 0; k < rows && setupTop + k < SI_COUNT; k++) {
    int i = setupTop + k, y = TOP_H + 3 + k * rh;
    bool sel = i == setupSel;
    if (sel) {
      cv.fillRect(0, y - 2, SCR_W, rh, COL_SELBG);
      cv.fillRect(0, y - 2, 3, rh, COL_MAG);
      cv.setTextColor(COL_MAG);
      cv.drawString(">", 6, y);
    }
    bool action = i >= SI_BASELINE;
    cv.setTextColor(sel ? COL_WHITE : (action ? COL_CYAN : COL_DIM));
    cv.drawString(SETUP_LABEL[i], 14, y);
    char v[24];
    setupValue(i, v, sizeof(v));
    cv.setTextDatum(top_right);
    cv.setTextColor(sel ? COL_YEL : COL_CYAN);
    cv.drawString(v, SCR_W - 6, y);
    cv.setTextDatum(top_left);
  }
  int h = MAP_H - 4;
  int bh = h * rows / SI_COUNT, by = TOP_H + 2 + (h - bh) * setupTop / (SI_COUNT - rows);
  cv.fillRect(SCR_W - 2, by, 2, bh, COL_MAG);
}
static void cycleRotation();
static void setupAdjust(int dir) {
  switch (setupSel) {
    case SI_EXPECTED: S.expected = (uint8_t)constrain((int)S.expected + dir, 0, MAX_AP); break;
    case SI_CELL: {
      int v = constrain((int)S.cellM + dir, 2, 10);
      if (v != S.cellM) { S.cellM = v; clearMap(); toast("CELL SIZE CHANGED - MAP CLEARED", COL_ORG); }
      break;
    }
    case SI_GOOD: S.goodTh = (int8_t)constrain((int)S.goodTh + dir, -75, -45); break;
    case SI_DEAD: S.deadTh = (int8_t)constrain((int)S.deadTh + dir, -95, -70); break;
    case SI_DWELL: S.dwell = (uint16_t)constrain((int)S.dwell + dir * 20, 40, 300); break;
    case SI_SOUND: S.sound = !S.sound; break;
    case SI_LED: S.led = !S.led; break;
    case SI_BRIGHT:
      S.bright = (uint8_t)constrain((int)S.bright + dir * 25, 30, 255);
      M5Cardputer.Display.setBrightness(S.bright);
      break;
    case SI_ROT: cycleRotation(); return;
    case SI_LOG:
      S.log = !S.log;
      if (!S.log && logF) { logF.close(); }
      else openLog();
      break;
    default: return;
  }
  saveSettings();
}
static uint32_t confirmUntil = 0;
static int confirmItem = -1;
static void setupActivate() {
  switch (setupSel) {
    case SI_TARGET: view = V_PICK; pickSel = 0; pickTop = 0; break;
    case SI_BASELINE: saveBaseline(); break;
    case SI_EXPORT: exportAll(); break;
    case SI_WAYPOINT:
      if (fixFresh() && wpCount < MAX_WP) { wps[wpCount].x = meX; wps[wpCount].y = meY; wpCount++; toast("WAYPOINT DROPPED", COL_YEL); beep(1500, 30); }
      else toast("NEED GNSS FIX", COL_RED);
      break;
    case SI_CLEARMAP:
    case SI_RESETAP:
      if (confirmItem == setupSel && millis() < confirmUntil) {
        if (setupSel == SI_CLEARMAP) { clearMap(); trailN = 0; walked = 0; toast("MAP CLEARED", COL_ORG); }
        else { resetAPs(); loadBaseline(); toast("NODES FORGOTTEN", COL_ORG); }
        confirmItem = -1;
      } else {
        confirmItem = setupSel;
        confirmUntil = millis() + 3000;
        toast("PRESS ENTER AGAIN TO CONFIRM", COL_RED);
      }
      break;
    default: setupAdjust(1); break;
  }
}

// ----------------------------------------------------------------- PICK ---
static int pickOrder[MAX_SSIDS];
static void sortPick() {
  for (int i = 0; i < ssidCount; i++) pickOrder[i] = i;
  for (int i = 1; i < ssidCount; i++) {  // insertion sort: count desc, then rssi desc
    int v = pickOrder[i], j = i - 1;
    while (j >= 0 && (ssids[pickOrder[j]].count < ssids[v].count ||
                      (ssids[pickOrder[j]].count == ssids[v].count && ssids[pickOrder[j]].best < ssids[v].best))) {
      pickOrder[j + 1] = pickOrder[j];
      j--;
    }
    pickOrder[j + 1] = v;
  }
}
static void drawPick() {
  backdrop(true);
  sortPick();
  cv.setFont(&fonts::Font0);
  cv.setTextColor(COL_MAG);
  cv.drawString("SELECT THE SSID YOUR APS BROADCAST", 4, TOP_H + 2);
  cv.setTextColor(COL_DIM);
  cv.drawString("APS", 176, TOP_H + 2);
  cv.drawString("BEST", 204, TOP_H + 2);
  if (ssidCount == 0) {
    cv.setTextDatum(middle_center);
    cv.setTextColor(blink(400) ? COL_CYAN : COL_DIM);
    cv.drawString("SCANNING THE AIRWAVES...", SCR_W / 2, TOP_H + 55);
    cv.setTextDatum(top_left);
    return;
  }
  const int rows = 9, rh = 11;
  if (pickSel >= ssidCount) pickSel = ssidCount - 1;
  if (pickSel < pickTop) pickTop = pickSel;
  if (pickSel >= pickTop + rows) pickTop = pickSel - rows + 1;
  for (int k = 0; k < rows && pickTop + k < ssidCount; k++) {
    int i = pickTop + k, y = TOP_H + 14 + k * rh;
    const SsidEntry& e = ssids[pickOrder[i]];
    if (i == pickSel) {
      cv.fillRect(0, y - 2, SCR_W, rh, COL_SELBG);
      cv.fillRect(0, y - 2, 3, rh, COL_MAG);
    }
    char b[28];
    snprintf(b, sizeof(b), "%.27s", e.ssid);
    cv.setTextColor(strcmp(e.ssid, S.target) == 0 ? COL_GRN : COL_WHITE);
    cv.drawString(b, 8, y);
    snprintf(b, sizeof(b), "x%d", e.count);
    cv.setTextColor(e.count > 1 ? COL_CYAN : COL_DIM);
    cv.drawString(b, 178, y);
    snprintf(b, sizeof(b), "%d", e.best);
    cv.setTextColor(rssiColor(e.best));
    cv.drawString(b, 206, y);
  }
}
static void pickSelect() {
  if (ssidCount == 0) return;
  sortPick();
  const char* s = ssids[pickOrder[pickSel]].ssid;
  if (strcmp(s, S.target) != 0) {
    strncpy(S.target, s, 32);
    S.target[32] = 0;
    resetAPs();
    saveSettings();
    loadBaseline();
    openLog();
  }
  char b[44];
  snprintf(b, sizeof(b), "TARGET LOCKED: %.24s", S.target);
  toast(b, COL_GRN);
  beep(2000, 40);
  view = V_RADAR;
}

// ------------------------------------------------------------- frame ---
static const char* hintFor(int v) {
  switch (v) {
    case V_RADAR: return "1-7 views  TAB next  ENTER hunt strongest  x export  w waypoint  s sound  r rotate screen";
    case V_MAP: return "; . , / pan  = - zoom  c follow  f fit  m mode  [ ] AP  t trail  a APs  g grid  l legend  w waypoint  x export";
    case V_LIST: return "; . select  ENTER hunt  n rename  b save baseline  x export";
    case V_HUNT: return "[ ] or , / switch AP  p pin AP here  u unpin  s sound  ` back";
    case V_SPEC: return "o toggle neighbour networks  1-7 views";
    case V_STATS: return "x export KML/CSV  b save baseline  1-7 views";
    case V_SETUP: return "; . select  , / adjust  ENTER apply";
    case V_PICK: return "; . select  ENTER lock target  ` cancel";
  }
  return "";
}
static void drawExportingScreen() {
  cv.fillRect(40, 50, 160, 34, COL_BG);
  cv.drawRect(40, 50, 160, 34, COL_CYAN);
  brackets(37, 47, 166, 40, COL_MAG, 8);
  cv.setFont(&fonts::Font2);
  cv.setTextDatum(middle_center);
  cv.setTextColor(COL_CYAN);
  cv.drawString("WRITING TO SD...", 120, 67);
  cv.setTextDatum(top_left);
  cv.pushSprite(0, 0);
}
static void render() {
  switch (view) {
    case V_RADAR: drawRadar(); break;
    case V_MAP: drawMap(); break;
    case V_LIST: drawList(); break;
    case V_HUNT: drawHunt(); break;
    case V_SPEC: drawSpectrum(); break;
    case V_STATS: drawStats(); break;
    case V_SETUP: drawSetup(); break;
    case V_PICK: drawPick(); break;
  }
  drawTopBar();
  drawBottomBar(hintFor(view));
  if (textMode) drawTextModal();
  drawToast();
  cv.pushSprite(0, 0);
  if (glitchFrames > 0) glitchFrames--;
  else if (random(0, 220) == 0) glitchFrames = 3;
  frameNo++;
}

// ------------------------------------------------------------ ROTATION ---
static void applyRotation() {
  auto& d = M5Cardputer.Display;
  if (S.rot >= 0) {
    d.setRotation(S.rot);
  } else {
    static const uint8_t order[] = {1, 3, 0, 2};  // first one that reports landscape
    for (uint8_t r : order) {
      d.setRotation(r);
      if (d.width() > d.height()) break;
    }
  }
  Serial.printf("[GRIDRUNNER] rotation %d -> %dx%d\n", (int)d.getRotation(), (int)d.width(), (int)d.height());
}
static void cycleRotation() {
  S.rot = (int8_t)((M5Cardputer.Display.getRotation() + 1) & 3);
  applyRotation();
  M5Cardputer.Display.fillScreen(0);
  saveSettings();
  char b[44];
  snprintf(b, sizeof(b), "SCREEN ROTATION %d  (r = next)", S.rot);
  toast(b, COL_CYAN);
}

// ---------------------------------------------------------------- BOOT ---
static void bootSplash(const char** lines, int nlines) {
  uint32_t t0 = millis();
  while (millis() - t0 < 3200) {
    uint32_t t = millis() - t0;
    cv.fillScreen(COL_BG);
    const int hz = 74;
    // sky glow
    for (int y = 0; y < hz; y += 2) cv.drawFastHLine(0, y, SCR_W, lerp565(COL_BG, C565(60, 0, 60), y / (float)hz));
    // sun
    int sr = 30, scx = 120, scy = hz - 2;
    for (int dy = -sr; dy <= 0; dy++) {
      int yy = scy + dy;
      if (dy > -14 && ((-dy) % 5) < 2) continue;  // stripes
      int hw = (int)sqrtf((float)(sr * sr - dy * dy));
      cv.drawFastHLine(scx - hw, yy, 2 * hw, lerp565(COL_YEL, COL_MAG, (dy + sr) / (float)sr));
    }
    // perspective grid
    cv.fillRect(0, hz, SCR_W, SCR_H - hz, C565(10, 0, 22));
    cv.drawFastHLine(0, hz, SCR_W, COL_MAG);
    float off = fmodf(t * 0.03f, 1.0f);
    for (int k = 0; k < 8; k++) {
      float z = (k + off) / 8.0f;
      int y = hz + (int)(z * z * (SCR_H - hz));
      cv.drawFastHLine(0, y, SCR_W, lerp565(COL_BG, COL_MAG, z));
    }
    for (int k = -8; k <= 8; k++) cv.drawLine(120 + k * 6, hz, 120 + k * 46, SCR_H, C565(140, 0, 110));
    // title
    cv.setFont(&fonts::FreeSansBoldOblique12pt7b);
    cv.setTextDatum(top_center);
    int jit = (t < 600 || random(0, 12) == 0) ? (int)random(-3, 4) : 0;
    cv.setTextColor(COL_CYAN);
    cv.drawString("GRIDRUNNER", 120 - 2 + jit, 10);
    cv.setTextColor(COL_MAG);
    cv.drawString("GRIDRUNNER", 120 + 2 - jit, 11);
    cv.setTextColor(COL_WHITE);
    cv.drawString("GRIDRUNNER", 120, 10);
    cv.setFont(&fonts::Font0);
    cv.setTextColor(COL_CYAN);
    cv.drawString("WI-FI COVERAGE SURVEYOR // CARDPUTER-ADV", 120, 34);
    cv.setTextDatum(top_left);
    // boot log
    int shown = min(nlines, (int)(t / 350));
    for (int i = 0; i < shown; i++) {
      cv.fillRect(2, 82 + i * 10, cv.textWidth(lines[i]) + 4, 9, COL_BG);
      cv.setTextColor(strstr(lines[i], "FAIL") || strstr(lines[i], "NONE") ? COL_RED : COL_GRN);
      cv.drawString(lines[i], 4, 83 + i * 10);
    }
    cv.pushSprite(0, 0);
    M5Cardputer.update();
    M5Cardputer.Keyboard.isChange();
    if (t > 800 && M5Cardputer.Keyboard.isPressed()) break;
    delay(16);
  }
}

// ---------------------------------------------------------------- INPUT ---
enum { K_NONE = 0, K_UP, K_DOWN, K_LEFT, K_RIGHT, K_ENTER, K_BACK, K_TAB, K_BKSP };
static void selectAP(int dir) {
  if (apCount == 0) return;
  selAP = (selAP + dir + apCount) % apCount;
}
static void onKey(int code, char ch, bool rep) {
  // ---- text entry (rename)
  if (textMode) {
    if (rep) return;
    if (code == K_ENTER) {
      textBuf[textLen] = 0;
      if (textLen > 0 && selAP < apCount) {
        strncpy(aps[selAP].name, textBuf, sizeof(aps[selAP].name) - 1);
        if (sdOk) saveBaseline();
      }
      textMode = false;
    } else if (code == K_BACK || ch == '`') {
      textMode = false;
    } else if (code == K_BKSP) {
      if (textLen > 0) textBuf[--textLen] = 0;
    } else if (ch >= 32 && ch < 127 && ch != ',' && textLen < 16) {
      textBuf[textLen++] = ch;
      textBuf[textLen] = 0;
    }
    return;
  }
  // ---- translate bare keys to navigation
  if (code == K_NONE) {
    switch (ch) {
      case ';': code = K_UP; break;
      case '.': code = K_DOWN; break;
      case ',': code = K_LEFT; break;
      case '/': code = K_RIGHT; break;
      case '`': code = K_BACK; break;
    }
  }
  bool nav = (code == K_UP || code == K_DOWN || code == K_LEFT || code == K_RIGHT);
  if (rep && !nav && ch != '=' && ch != '-' && ch != '[' && ch != ']') return;
  if (!rep) beep(3800, 4);

  // ---- global
  if (code == K_NONE && ch >= '1' && ch <= '7') { view = ch - '1'; return; }
  if (code == K_TAB) { view = (view >= V_SETUP) ? V_RADAR : view + 1; return; }
  if (code == K_BACK) { view = (view == V_PICK) ? V_SETUP : V_RADAR; return; }
  if (code == K_NONE && ch == 'x') { exportAll(); return; }
  if (code == K_NONE && ch == 'r') { cycleRotation(); return; }
  if (code == K_NONE && ch == 's' && view != V_SETUP) {
    S.sound = !S.sound;
    saveSettings();
    toast(S.sound ? "SOUND ON" : "SOUND OFF", COL_CYAN);
    return;
  }
  if (code == K_NONE && ch == 'w') {
    if (fixFresh() && wpCount < MAX_WP) { wps[wpCount].x = meX; wps[wpCount].y = meY; wpCount++; toast("WAYPOINT DROPPED", COL_YEL); beep(1500, 30); }
    else toast(fixFresh() ? "WAYPOINT LIST FULL" : "NEED GNSS FIX", COL_RED);
    return;
  }
  if (code == K_NONE && ch == 'b' && (view == V_LIST || view == V_STATS)) { saveBaseline(); return; }

  switch (view) {
    case V_RADAR:
      if (code == K_ENTER) { int t = strongestLive(); if (t >= 0) selAP = t; view = V_HUNT; }
      break;
    case V_MAP: {
      float step = 30.0f / ZOOMS[zoomIdx];
      if (code == K_UP) { viewY += step; follow = false; }
      else if (code == K_DOWN) { viewY -= step; follow = false; }
      else if (code == K_LEFT) { viewX -= step; follow = false; }
      else if (code == K_RIGHT) { viewX += step; follow = false; }
      else if (ch == '=' || ch == '+') { if (zoomIdx < ZOOM_N - 1) zoomIdx++; }
      else if (ch == '-' || ch == '_') { if (zoomIdx > 0) zoomIdx--; }
      else if (ch == 'c' || code == K_ENTER) { follow = true; toast("FOLLOW MODE", COL_CYAN); }
      else if (ch == 'f') { fitMap(); toast("FIT SURVEY", COL_CYAN); }
      else if (ch == 'm') { mapMode = (mapMode + 1) % M_COUNT; toast(MODE_NAME[mapMode], COL_MAG); }
      else if (ch == 'M') { mapMode = (mapMode + M_COUNT - 1) % M_COUNT; toast(MODE_NAME[mapMode], COL_MAG); }
      else if (ch == '[') { selectAP(-1); if (apCount) { mapMode = M_SINGLE; toast(aps[selAP].name, apColor(selAP)); } }
      else if (ch == ']') { selectAP(1); if (apCount) { mapMode = M_SINGLE; toast(aps[selAP].name, apColor(selAP)); } }
      else if (ch == 't') showTrail = !showTrail;
      else if (ch == 'a') showAPs = !showAPs;
      else if (ch == 'g') showGrid = !showGrid;
      else if (ch == 'l') showLegend = !showLegend;
      break;
    }
    case V_LIST:
      if (code == K_UP) selectAP(-1);
      else if (code == K_DOWN) selectAP(1);
      else if (code == K_ENTER && apCount) view = V_HUNT;
      else if (ch == 'n' && apCount) {
        textMode = true;
        strncpy(textBuf, aps[selAP].name, 16);
        textBuf[16] = 0;
        textLen = strlen(textBuf);
      }
      break;
    case V_HUNT:
      if (code == K_LEFT || code == K_UP || ch == '[') selectAP(-1);
      else if (code == K_RIGHT || code == K_DOWN || ch == ']') selectAP(1);
      else if (ch == 'p' && apCount) {
        if (fixFresh()) {
          aps[selAP].pinned = true;
          aps[selAP].pinX = meX;
          aps[selAP].pinY = meY;
          toast("AP LOCATION PINNED", COL_GRN);
          beep(2600, 50);
        } else toast("NEED GNSS FIX", COL_RED);
      } else if (ch == 'u' && apCount) { aps[selAP].pinned = false; toast("PIN REMOVED", COL_ORG); }
      break;
    case V_SPEC:
      if (ch == 'o') showOthers = !showOthers;
      break;
    case V_SETUP:
      if (code == K_UP) setupSel = (setupSel + SI_COUNT - 1) % SI_COUNT;
      else if (code == K_DOWN) setupSel = (setupSel + 1) % SI_COUNT;
      else if (code == K_LEFT) setupAdjust(-1);
      else if (code == K_RIGHT) setupAdjust(1);
      else if (code == K_ENTER) setupActivate();
      break;
    case V_PICK:
      if (code == K_UP && pickSel > 0) pickSel--;
      else if (code == K_DOWN && pickSel < ssidCount - 1) pickSel++;
      else if (code == K_ENTER) pickSelect();
      break;
  }
}
static void dispatchKeys(bool rep) {
  // only fields present in every M5Cardputer release: word / enter / del / tab
  Keyboard_Class::KeysState ks = M5Cardputer.Keyboard.keysState();
  if (ks.enter) onKey(K_ENTER, 0, rep);
  if (ks.del) onKey(K_BKSP, 0, rep);
  if (ks.tab) onKey(K_TAB, 0, rep);
  for (auto c : ks.word) onKey(K_NONE, c, rep);
}
static void pollKeys() {
  uint32_t now = millis();
  if (M5Cardputer.Keyboard.isChange()) {
    if (M5Cardputer.Keyboard.isPressed()) {
      heldSince = now;
      lastRepeat = now;
      dispatchKeys(false);
    } else {
      heldSince = 0;
    }
  } else if (heldSince && M5Cardputer.Keyboard.isPressed() && now - heldSince > 380 && now - lastRepeat > 90) {
    lastRepeat = now;
    dispatchKeys(true);
  }
}

// ================================================================ SETUP ===
void setup() {
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  Serial.begin(115200);
  Serial.printf("\n[GRIDRUNNER] boot, reset reason %d, free heap %u\n", (int)esp_reset_reason(), (unsigned)ESP.getFreeHeap());

  prefs.begin("gridrun", false);
  loadSettings();
  applyRotation();
  M5Cardputer.Display.setBrightness(S.bright);
  M5Cardputer.Speaker.setVolume(110);

  cv.setColorDepth(16);
  if (!cv.createSprite(SCR_W, SCR_H)) {
    cv.setPsram(false);
    cv.createSprite(SCR_W, SCR_H);
  }
  cv.setTextWrap(false);

  Serial.printf("[GRIDRUNNER] sprite ok, heap %u\n", (unsigned)ESP.getFreeHeap());
  // grid memory
  gridIdx = (uint16_t*)malloc(GRID * GRID * sizeof(uint16_t));
  for (int n = MAX_CELLS; n >= 250 && !cells; n /= 2) {
    cells = (Cell*)malloc(sizeof(Cell) * n);
    if (cells) maxCells = n;
  }
  clearMap();
  Serial.printf("[GRIDRUNNER] grid %d cells, heap %u\n", maxCells, (unsigned)ESP.getFreeHeap());

  // hardware bring-up
  static char l1[40], l2[40], l3[40], l4[40], l5[40];
  sdInit();
  GPSSerial.begin(gpsBaud, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  delay(200);
  GPSSerial.print("$PCAS03,1,1,1,1,1,1,0,0*02\r\n");  // ATGM336H: enable GGA/GLL/GSA/GSV/RMC/VTG
  gpsBaudSwitchAt = millis() + 3500;
  Serial.printf("[GRIDRUNNER] sd=%d gnss uart up\n", (int)sdOk);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(50);

  snprintf(l1, sizeof(l1), "> RADIO 2.4GHz STA ........ OK");
  snprintf(l2, sizeof(l2), "> GNSS UART G15/G13 ....... %s", "OK");
  snprintf(l3, sizeof(l3), "> SD CARD ................. %s", sdOk ? "OK" : "NONE");
  snprintf(l4, sizeof(l4), "> GRID %dx%d / %d CELLS .. %s", GRID, GRID, maxCells, (cells && gridIdx) ? "OK" : "FAIL");
  snprintf(l5, sizeof(l5), "> TARGET: %.20s", S.target[0] ? S.target : "<none>");
  const char* lines[] = {l1, l2, l3, l4, l5};
  startScan();
  Serial.printf("[GRIDRUNNER] wifi scan started, heap %u\n", (unsigned)ESP.getFreeHeap());
  bootSplash(lines, 5);
  Serial.println("[GRIDRUNNER] setup done");

  sessionStart = millis();
  if (S.target[0]) {
    loadBaseline();
    openLog();
    view = V_RADAR;
  } else {
    view = V_PICK;
  }
}

// ================================================================= LOOP ===
void loop() {
  M5Cardputer.update();
  pollKeys();
  pollGPS();
  pollScan();
  uint32_t now = millis();
  if (now - lastStatusCheck > 500) { lastStatusCheck = now; checkTransitions(); computeStats(); }
  if (now - lastBat > 5000 || lastBat == 0) { lastBat = now; battery = M5.Power.getBatteryLevel(); }
  if (now - lastLed > 120) { lastLed = now; updateLed(); }
  // geiger clicks in HUNT view
  if (view == V_HUNT && S.sound && selAP < apCount && apStatus(aps[selAP]) == ST_LIVE) {
    float s = constrain((aps[selAP].ema + 95) / 60.0f, 0.0f, 1.0f);
    uint32_t interval = (uint32_t)(1400 - s * 1340);
    if (now - lastTick > interval) {
      lastTick = now;
      M5Cardputer.Speaker.tone(900 + s * 2600, 7);
    }
  }
  if (now - lastFrame >= 33) { lastFrame = now; render(); }
  delay(1);
}
