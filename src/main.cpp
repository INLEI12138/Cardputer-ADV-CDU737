// 737 CDU simulator for M5Stack Cardputer Adv (240x135)
// Demo nav data and performance numbers are approximate. Not for real-world navigation.
#include <M5Cardputer.h>
#include <vector>
#include <map>
#include <math.h>
#include "cdufont.h"
#ifndef HOST
#include <SD.h>
#include <SPI.h>
#endif

// ---------------------------------------------------------------- colours
#define RGB(r, g, b) (uint16_t)((((r)&0xF8) << 8) | (((g)&0xFC) << 3) | ((b) >> 3))
static const uint16_t CWH = RGB(238, 243, 238), CLAB = RGB(167, 182, 171), CGR = RGB(75, 227, 122),
                      CMG = RGB(239, 108, 240), CCY = RGB(95, 216, 239), CDIM = RGB(111, 124, 115),
                      CBG = 0x0000;  // pure black

static const char *INV = "INVALID ENTRY", *NDB = "NOT IN DATA BASE", *NA = "NOT AVAILABLE", *IDEL = "INVALID DELETE";
// internal glyphs: '`' = degree sign, '#' = entry box
static String BX(int n) { String s; while (n--) s += '#'; return s; }

// ---------------------------------------------------------------- demo database
struct Apt { const char *id; double lat, lon; int elev; const char *rw[6]; int nrw; };
struct Wp { const char *id; double lat, lon; };
struct Co { const char *id, *o, *d; const char *w[6]; int n; };
static const Apt APTS[] = {
    {"KJFK", 40.640, -73.779, 13, {"04L", "22R", "13R", "31L"}, 4},
    {"KBOS", 42.364, -71.005, 20, {"04R", "22L", "09", "27", "15R", "33L"}, 6},
    {"KORD", 41.978, -87.904, 680, {"04R", "22L", "09L", "27R", "10L", "28R"}, 6},
    {"KSFO", 37.619, -122.375, 13, {"28L", "28R", "10L", "10R", "01L", "19R"}, 6},
    {"KLAX", 33.942, -118.408, 128, {"24R", "24L", "25R", "25L", "06L", "07R"}, 6},
    {"EGLL", 51.470, -0.454, 83, {"09L", "27R", "09R", "27L"}, 4},
    {"ZBAA", 40.080, 116.585, 116, {"01", "19", "18L", "36R", "18R", "36L"}, 6},
    {"ZSPD", 31.143, 121.805, 13, {"16R", "34L", "17L", "35R"}, 4}};
static const Wp WPTS[] = {{"BDR", 41.161, -73.124}, {"HFD", 41.641, -72.547}, {"PUT", 41.956, -71.844},
                          {"SNS", 36.664, -121.603}, {"BSR", 36.181, -121.642}, {"RZS", 34.510, -119.771},
                          {"FIM", 34.357, -118.881}, {"GIJ", 41.769, -86.319}, {"OBK", 42.221, -87.951},
                          {"HTO", 40.919, -72.316}};
static const Co COS[] = {{"JFKBOS1", "KJFK", "KBOS", {"BDR", "HFD", "PUT"}, 3},
                         {"SFOLAX1", "KSFO", "KLAX", {"SNS", "BSR", "RZS", "FIM"}, 4}};
static const double LAST_LAT = 40.6413, LAST_LON = -73.7781;  // JFK, used until GPS has a fix

// runtime database: built-in demo entries + /cdu/navdata.txt + waypoints from imported flight plans.
// Later entries win, so user data overrides the demo data.
struct AptD { String id; double lat, lon; int elev; std::vector<String> rw; };
struct WpD { String id; double lat, lon; };
static std::vector<AptD> APTV;
static std::vector<WpD> WPV;
static void initDB() {
  APTV.clear(); WPV.clear();
  for (auto &a : APTS) { AptD d{a.id, a.lat, a.lon, a.elev, {}}; for (int i = 0; i < a.nrw; i++) d.rw.push_back(a.rw[i]); APTV.push_back(d); }
  for (auto &w : WPTS) WPV.push_back({w.id, w.lat, w.lon});
}
static const AptD *apt(const String &id) { if (!id.length()) return nullptr; for (int i = APTV.size() - 1; i >= 0; i--) if (APTV[i].id == id) return &APTV[i]; return nullptr; }
static const WpD *wpt(const String &id) { if (!id.length()) return nullptr; for (int i = WPV.size() - 1; i >= 0; i--) if (WPV[i].id == id) return &WPV[i]; return nullptr; }
static void addWpt(const String &id, double lat, double lon) {
  for (auto &w : WPV) if (w.id == id) { w.lat = lat; w.lon = lon; return; }
  WPV.push_back({id, lat, lon});
}
static void addApt(const String &id, double lat, double lon, int elev) {
  for (auto &a : APTV) if (a.id == id) { a.lat = lat; a.lon = lon; if (elev) a.elev = elev; return; }
  APTV.push_back({id, lat, lon, elev, {}});
}
static bool rwFormat(const String &rw) {
  if (rw.length() < 2 || rw.length() > 3 || !isdigit((unsigned char)rw[0]) || !isdigit((unsigned char)rw[1])) return false;
  int n = rw.substring(0, 2).toInt(); if (n < 1 || n > 36) return false;
  return rw.length() == 2 || rw[2] == 'L' || rw[2] == 'R' || rw[2] == 'C';
}
static const Co *coRoute(const String &id) { for (auto &c : COS) if (id == c.id) return &c; return nullptr; }
static bool look(const String &id, double &lat, double &lon, const char **type = nullptr) {
  if (auto w = wpt(id)) { lat = w->lat; lon = w->lon; if (type) { *type = "WAYPOINT"; for (auto &d : WPTS) if (id == d.id) *type = "VOR"; } return true; }
  if (auto a = apt(id)) { lat = a->lat; lon = a->lon; if (type) *type = "AIRPORT"; return true; }
  return false;
}
// airports without a runway list (user-defined) accept any well-formed runway
static bool aptHasRw(const AptD *a, const String &rw) { if (a->rw.empty()) return rwFormat(rw); for (auto &r : a->rw) if (rw == r) return true; return false; }

// ---------------------------------------------------------------- state
struct Cons { int spd = 0; int alt = -1; char ab = 0; };
struct Hold { String fix; int crs = 360; char dir = 'R'; float time = 1.0f; };
struct Rte {
  String orig, dest, rwy, co, flt, app;
  std::vector<String> wps;
  std::map<String, Cons> cons;
  bool hasHold = false; Hold hold;
  int seq = 0;  // index into legs() of the active leg (advanced by GPS sequencing)
};
enum Pg { IDENT, INDEX, POS, RTE, DA, DEP, ARR, LEGS, PERF, N1, TKO, APP, PROG, CLB, CRZ, DES, MENU, HOLD, FIX, NAV, FPL, KEYS };
struct St {
  Pg page = IDENT, last = IDENT; int sub = 0;
  String scratch, msg;
  bool exec = false, pend = false, act = false, hasSnap = false;
  Rte rte, snap;
  String ref, gate; bool irs = false; double irsLat = 0, irsLon = 0;
  float zfw = -1, fuel = 12.4f, res = -1; int ci = -1, crz = -1, trans = 18000; String wind;
  int sel = -100, oat = 15, to = 0, clb = 0;
  int flaps = 0; float cg = -1; int v1 = 0, vr = 0, v2 = 0;
  String apprSel, spdClb, spdCrz, spdDes, fix, nav, arrApt;
};
static St S;
static Pg keysBack = IDENT;  // page to return to from KEY MAP

static const char *ok() { S.scratch = ""; return nullptr; }
static void go(Pg p, int sub = 0) { S.page = p; S.sub = sub; }

// ---------------------------------------------------------------- maths / formats
static double rad(double d) { return d * M_PI / 180.0; }
static double deg(double r) { return r * 180.0 / M_PI; }
static void gc(double la1, double lo1, double la2, double lo2, double &d, int &c) {
  double f1 = rad(la1), f2 = rad(la2), dl = rad(lo2 - lo1), df = f2 - f1;
  double h = pow(sin(df / 2), 2) + cos(f1) * cos(f2) * pow(sin(dl / 2), 2);
  d = 2 * asin(sqrt(h)) * 3440.065;
  double b = fmod(deg(atan2(sin(dl) * cos(f2), cos(f1) * sin(f2) - sin(f1) * cos(f2) * cos(dl))) + 360.0, 360.0);
  c = (int)lround(b) % 360; if (c == 0) c = 360;
}
static String pad(int n, int w) { String s(n); while ((int)s.length() < w) s = "0" + s; return s; }
static String p3(int n) { return pad(n, 3); }
static String f1(double v) { return String(v, 1); }
static String fmtPos(double lat, double lon) {
  auto f = [](double v, char h, int n) {
    double a = fabs(v); int D = (int)floor(a); double m = round((a - D) * 600.0) / 10.0;
    if (m >= 60.0) { D++; m = 0; }
    String ms = String(m, 1); if (m < 10) ms = "0" + ms;
    return String(h) + pad(D, n) + "`" + ms;
  };
  return f(lat, lat >= 0 ? 'N' : 'S', 2) + " " + f(lon, lon >= 0 ? 'E' : 'W', 3);
}
static bool allDigits(const String &s, int from = 0, int to = -1) {
  if (to < 0) to = s.length(); if (to <= from) return false;
  for (int i = from; i < to; i++) if (!isdigit((unsigned char)s[i])) return false;
  return true;
}
static bool isNum(const String &s, float &out) {  // ^\d+(\.\d+)?$
  int dot = s.indexOf('.');
  if (dot < 0) { if (!allDigits(s)) return false; }
  else if (!allDigits(s, 0, dot) || !allDigits(s, dot + 1)) return false;
  out = s.toFloat(); return true;
}
static bool parsePos(String s, double &lat, double &lon) {
  String t; for (char c : s) if (c != '`' && c != ' ') t += c;
  // N3959.9W08253.5 (tenths optional)
  if (t.length() < 11) return false;
  char ns = t[0]; if (ns != 'N' && ns != 'S') return false;
  int ew = -1; for (int i = 1; i < (int)t.length(); i++) if (t[i] == 'E' || t[i] == 'W') { ew = i; break; }
  if (ew < 0) return false;
  String A = t.substring(1, ew), B = t.substring(ew + 1);
  auto part = [](const String &p, int dd, double &deg_) {
    if ((int)p.length() < dd + 2) return false;
    String D = p.substring(0, dd), M = p.substring(dd); float m;
    if (!allDigits(D) || !isNum(M, m) || M.indexOf('.') > 2 || (M.indexOf('.') < 0 && M.length() != 2)) return false;
    if (M.indexOf('.') >= 0 && (M.length() - M.indexOf('.') - 1) != 1) return false;
    if (m >= 60) return false; deg_ = D.toInt() + m / 60.0; return true;
  };
  double la, lo; if (!part(A, 2, la) || !part(B, 3, lo) || la > 90 || lo > 180) return false;
  lat = ns == 'S' ? -la : la; lon = t[ew] == 'W' ? -lo : lo; return true;
}
static int parseAlt(const String &s) {
  if (s.startsWith("FL") && s.length() == 5 && allDigits(s, 2)) return s.substring(2).toInt() * 100;
  if (s.length() == 3 && allDigits(s)) return s.toInt() * 100;
  if ((s.length() == 4 || s.length() == 5) && allDigits(s)) return s.toInt();
  return -1;
}
static String fmtAlt(int a) { if (a < 0) return "-----"; return a >= S.trans ? "FL" + p3((a + 50) / 100) : String(a); }
static float gw() { return S.zfw >= 0 ? S.zfw + S.fuel : -1; }
static float burn(double d) { return d > 0 ? 0.8f + d * 0.0055f : 0; }
static float mach() { return fminf(.79f, .76f + (S.ci < 0 ? 0 : S.ci) * 0.0003f); }
static int kias() { return (int)lround(fminf(310, 280 + (S.ci < 0 ? 0 : S.ci) * 0.3f)); }
static String mtx() { return "." + String((int)lround(mach() * 1000)); }

// ---------------------------------------------------------------- GPS (Cap LoRa-1262 / any NMEA receiver)
// Cardputer Adv Grove/Cap UART: RX=G15 <- GPS TX, TX=G13 -> GPS RX. Baud and RX/TX swap are auto-detected.
#define GPS_RX 15
#define GPS_TX 13
struct Gps {
  bool valid = false; double lat = 0, lon = 0; float altM = 0, gsKt = 0, trk = 0, hdop = 99;
  int used = 0, quality = 0; uint32_t fixMs = 0;
  bool timeValid = false; int y = 0, mo = 0, d = 0; uint32_t daySec = 0, timeMs = 0;
  uint32_t sentences = 0, baud = 115200; int rx = GPS_RX, tx = GPS_TX;
  std::map<String, int> inView;  // satellites in view per talker (GP, GB, GL, GA ...)
  char buf[128]; int len = 0;
  bool ok() const { return valid && millis() - fixMs < 5000; }
  bool alive() const { return sentences && millis() - lastMs < 3000; }
  uint32_t lastMs = 0;
  int visible() const { int n = 0; for (auto &kv : inView) n += kv.second; return n; }
} GPS;

static bool nmeaLatLon(const char *v, const char *h, double &out) {
  if (!v || !*v || !h || !*h) return false; double raw = atof(v); int D = (int)(raw / 100);
  out = D + (raw - D * 100) / 60.0; if (*h == 'S' || *h == 'W') out = -out; return true;
}
static int hexv(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; }
static void nmeaLine(char *line) {
  char *star = strchr(line, '*'); if (!star || !star[1] || !star[2]) return;
  uint8_t cs = 0; for (char *p = line + 1; p < star; p++) cs ^= (uint8_t)*p;
  int h1 = hexv(star[1]), h2 = hexv(star[2]); if (h1 < 0 || h2 < 0 || cs != h1 * 16 + h2) return;
  *star = 0; char *f[32]; int n = 0; f[n++] = line;
  for (char *p = line; *p && n < 32; p++) if (*p == ',') { *p = 0; f[n++] = p + 1; }
  if (strlen(f[0]) < 6) return;
  GPS.sentences++; GPS.lastMs = millis();
  String talker = String(f[0][1]) + f[0][2]; const char *ty = f[0] + 3;
  if (!strcmp(ty, "RMC") && n >= 10) {
    if (strlen(f[1]) >= 6 && strlen(f[9]) == 6) {
      GPS.daySec = ((f[1][0] - '0') * 10 + f[1][1] - '0') * 3600 + ((f[1][2] - '0') * 10 + f[1][3] - '0') * 60 + (f[1][4] - '0') * 10 + f[1][5] - '0';
      GPS.d = (f[9][0] - '0') * 10 + f[9][1] - '0'; GPS.mo = (f[9][2] - '0') * 10 + f[9][3] - '0'; GPS.y = 2000 + (f[9][4] - '0') * 10 + f[9][5] - '0';
      GPS.timeValid = GPS.y >= 2024 && GPS.mo >= 1 && GPS.mo <= 12; GPS.timeMs = millis();
    }
    double la, lo;
    if (f[2][0] == 'A' && nmeaLatLon(f[3], f[4], la) && nmeaLatLon(f[5], f[6], lo)) {
      GPS.lat = la; GPS.lon = lo; GPS.valid = true; GPS.fixMs = millis();
      if (*f[7]) GPS.gsKt = atof(f[7]); if (*f[8]) GPS.trk = atof(f[8]);
    } else if (f[2][0] == 'V') GPS.valid = false;
  } else if (!strcmp(ty, "GGA") && n >= 10) {
    GPS.quality = atoi(f[6]); GPS.used = atoi(f[7]); if (*f[8]) GPS.hdop = atof(f[8]); if (*f[9]) GPS.altM = atof(f[9]);
  } else if (!strcmp(ty, "GSV") && n >= 4) {
    GPS.inView[talker] = atoi(f[3]);
  }
}
static void gpsFeed(char c) {
  if (c == '$') { GPS.len = 0; GPS.buf[GPS.len++] = '$'; return; }
  if (c == '\r') return;
  if (c == '\n') { if (GPS.len > 6) { GPS.buf[GPS.len] = 0; nmeaLine(GPS.buf); } GPS.len = 0; return; }
  if (GPS.len > 0 && GPS.len < 127) GPS.buf[GPS.len++] = c; else GPS.len = 0;
}
#ifndef HOST
static void gpsBegin() { Serial1.setRxBufferSize(4096); Serial1.begin(GPS.baud, SERIAL_8N1, GPS.rx, GPS.tx); }
static void gpsPoll() {
  while (Serial1.available()) gpsFeed((char)Serial1.read());
  // no valid sentences: cycle baud rates, then swap RX/TX
  static uint32_t tryStart = 0, atTry = 0; static int tryIdx = 0;
  if (GPS.sentences > atTry + 2) { tryStart = millis(); atTry = GPS.sentences; return; }
  if (millis() - tryStart < 3500) return;
  static const uint32_t B[] = {115200, 9600, 38400, 57600};
  tryIdx = (tryIdx + 1) % 8; if (tryIdx == 0 || tryIdx == 4) { int t = GPS.rx; GPS.rx = GPS.tx; GPS.tx = t; }
  GPS.baud = B[tryIdx % 4]; Serial1.end(); gpsBegin(); GPS.len = 0; tryStart = millis(); atTry = GPS.sentences;
}
#else
static void gpsBegin() {}
static void gpsPoll() {}
#endif

// clock: GPS UTC when available, otherwise build time advancing with millis()
static uint32_t baseSec = 0; static int baseMon = 12, baseDay = 5;
static void initClock() {
  const char *t = __TIME__; baseSec = ((t[0] - '0') * 10 + t[1] - '0') * 3600 + ((t[3] - '0') * 10 + t[4] - '0') * 60;
  const char *d = __DATE__; static const char *M = "JanFebMarAprMayJunJulAugSepOctNovDec";
  for (int i = 0; i < 12; i++) if (!strncmp(d, M + i * 3, 3)) baseMon = i + 1;
  baseDay = atoi(d + 4);
}
static bool gpsTime() { return GPS.timeValid && millis() - GPS.timeMs < 600000; }
static uint32_t nowSec() { return gpsTime() ? GPS.daySec + (millis() - GPS.timeMs) / 1000 : baseSec + millis() / 1000; }
static int curMon() { return gpsTime() ? GPS.mo : baseMon; }
static int curDay() { return gpsTime() ? GPS.d : baseDay; }
static String utc(double addMin = 0) {
  uint32_t s = (nowSec() + (uint32_t)(addMin * 60)) % 86400; return pad(s / 3600, 2) + pad((s / 60) % 60, 2);
}

// ---------------------------------------------------------------- route legs
struct Leg { String id; double lat, lon; int kind; int k; int crs; double dist, cum; };  // kind 0 rwy 1 wp 2 dest
static std::vector<Leg> legs() {
  std::vector<Leg> out; const Rte &r = S.rte; const AptD *o = apt(r.orig); if (!o) return out;
  if (r.rwy.length()) out.push_back({"RW" + r.rwy, o->lat, o->lon, 0, -1, 0, 0, 0});
  for (int k = 0; k < (int)r.wps.size(); k++) { double la, lo; if (look(r.wps[k], la, lo)) out.push_back({r.wps[k], la, lo, 1, k, 0, 0, 0}); }
  if (const AptD *d = apt(r.dest)) out.push_back({r.app.length() ? "RW" + r.app.substring(3) : r.dest, d->lat, d->lon, 2, -1, 0, 0, 0});
  double pla = o->lat, plo = o->lon, cum = 0;
  for (auto &p : out) {
    if (p.kind == 0) { p.crs = r.rwy.toInt() * 10; p.dist = 0; } else gc(pla, plo, p.lat, p.lon, p.dist, p.crs);
    cum += p.dist; p.cum = cum; pla = p.lat; plo = p.lon;
  }
  return out;
}
// legs still to fly: from the active leg on; with a GPS fix the first leg is measured from present position
static std::vector<Leg> navLegs() {
  auto L = legs(); int seq = min(S.rte.seq, max(0, (int)L.size() - 1));
  std::vector<Leg> out(L.begin() + seq, L.end());
  if (GPS.ok() && S.act && out.size()) {
    double pla = GPS.lat, plo = GPS.lon, cum = 0;
    for (auto &p : out) { if (p.kind != 0) gc(pla, plo, p.lat, p.lon, p.dist, p.crs); else p.dist = 0; cum += p.dist; p.cum = cum; pla = p.lat; plo = p.lon; }
  }
  return out;
}
static void seqTick() {
  static double minD = 1e9; static int lastSeq = -1;
  if (!S.act || !GPS.ok()) return;
  auto L = legs(); int &seq = S.rte.seq; if (L.empty() || seq >= (int)L.size() - 1) return;
  if (seq != lastSeq) { minD = 1e9; lastSeq = seq; }
  const Leg &a = L[seq];
  if (a.kind == 0) { if (GPS.gsKt > 40) seq++; return; }  // takeoff roll: runway leg done
  double d; int c; gc(GPS.lat, GPS.lon, a.lat, a.lon, d, c);
  if (d < 1.0 || (minD < 6 && d > minD + 0.5)) seq++;  // overhead, or passed abeam
  else minD = fmin(minD, d);
}
static double total() { auto L = legs(); return L.size() && S.rte.dest.length() ? L.back().cum : -1; }
static float trip() { double t = total(); return t < 0 ? -1 : burn(t); }

// ---------------------------------------------------------------- exec / mod
template <typename F> static void modR(F fn) {
  if (S.act && !S.exec) { S.snap = S.rte; S.hasSnap = true; }
  fn(); if (S.act) S.exec = true;
}
static bool erasable() { return S.act && S.exec && S.hasSnap; }
static void erase() { if (S.hasSnap) S.rte = S.snap; S.hasSnap = false; S.exec = false; S.pend = false; }
static void execKey() { if (!S.exec) return; if (S.pend) { S.act = true; S.pend = false; } S.exec = false; S.hasSnap = false; }
static String modT() { return S.act ? (S.exec ? "MOD " : "ACT ") : ""; }

// ---------------------------------------------------------------- SD card: user nav data + flight plan import
// /cdu/navdata.txt   IDENT LAT LON                      (waypoint, decimal degrees)
//                    APT IDENT LAT LON ELEV_FT 10L,28R   (airport)
// /cdu/*.fms *.fpl *.txt and /*.fms *.fpl                 (X-Plane FMS, Garmin FPL, plain route text)
#define SD_SCK 40
#define SD_MISO 39
#define SD_MOSI 14
#define SD_CS 12
#define LORA_NSS 5
struct FplFile { String path, name, type; };
static std::vector<FplFile> FPLS;
static bool sdOk = false; static int userNav = 0;
static String upper(String x) { String o; for (char c : x) o += (char)toupper((unsigned char)c); return o; }
static String lower(String x) { String o; for (char c : x) o += (char)tolower((unsigned char)c); return o; }

#ifdef HOST
#include <dirent.h>
#include <fstream>
#include <sstream>
static std::string sdRoot() { const char *r = getenv("SDROOT"); return r ? r : "/tmp/sd"; }
static bool sdBegin() { DIR *d = opendir(sdRoot().c_str()); if (d) closedir(d); return d != nullptr; }
static void sdList(const String &dir, std::vector<String> &names) {
  DIR *d = opendir((sdRoot() + dir.c_str()).c_str()); if (!d) return;
  while (auto e = readdir(d)) if (e->d_type == DT_REG) names.push_back(e->d_name);
  closedir(d);
}
static bool sdRead(const String &path, String &out) {
  std::ifstream f(sdRoot() + path.c_str()); if (!f) return false; std::stringstream ss; ss << f.rdbuf(); out = ss.str(); return true;
}
#else
static bool sdBegin() {
  pinMode(LORA_NSS, OUTPUT); digitalWrite(LORA_NSS, HIGH);  // the LoRa radio on the Cap shares the SPI bus
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  static const uint32_t F[] = {20000000, 10000000, 4000000};
  for (uint32_t fq : F) { if (SD.begin(SD_CS, SPI, fq, "/sd", 8)) return true; SD.end(); delay(50); }
  return false;
}
static void sdList(const String &dir, std::vector<String> &names) {
  File d = SD.open(dir); if (!d || !d.isDirectory()) return;
  for (File e = d.openNextFile(); e; e = d.openNextFile()) {
    if (!e.isDirectory()) { String n = e.name(); int sl = n.lastIndexOf('/'); names.push_back(sl >= 0 ? n.substring(sl + 1) : n); }
    e.close();
  }
  d.close();
}
static bool sdRead(const String &path, String &out) {
  File f = SD.open(path); if (!f) return false;
  size_t n = min((size_t)f.size(), (size_t)65536); out = ""; out.reserve(n);
  while (f.available() && out.length() < n) out += (char)f.read();
  f.close(); return true;
}
#endif

static std::vector<String> lines(const String &txt) {
  std::vector<String> out; String cur;
  for (char c : txt) { if (c == '\n' || c == '\r') { if (cur.length()) out.push_back(cur); cur = ""; } else cur += c; }
  if (cur.length()) out.push_back(cur);
  return out;
}
static std::vector<String> toks(const String &l) {
  std::vector<String> out; String cur;
  for (char c : l) { if (c == ' ' || c == '\t' || c == ',') { if (cur.length()) out.push_back(cur); cur = ""; } else cur += c; }
  if (cur.length()) out.push_back(cur);
  return out;
}
static bool isReal(const String &x, double &v) {  // signed decimal
  if (!x.length()) return false; int i = (x[0] == '-' || x[0] == '+') ? 1 : 0; bool dig = false, dot = false;
  for (; i < (int)x.length(); i++) { char c = x[i]; if (isdigit((unsigned char)c)) dig = true; else if (c == '.' && !dot) dot = true; else return false; }
  if (!dig) return false; v = atof(x.c_str()); return true;
}
static String tagVal(const String &blk, const char *tag) {
  String o = String("<") + tag + ">", c = String("</") + tag + ">";
  int a = blk.indexOf(o), b = a >= 0 ? blk.indexOf(c, a) : -1;
  return a >= 0 && b > a ? blk.substring(a + o.length(), b) : String("");
}

static void loadNavData() {
  initDB(); userNav = 0; String txt;
  if (!sdOk || !sdRead("/cdu/navdata.txt", txt)) return;
  for (auto &l : lines(txt)) {
    if (l[0] == '#') continue; auto t = toks(upper(l)); double la, lo, el;
    if (t.size() >= 5 && t[0] == "APT" && isReal(t[2], la) && isReal(t[3], lo) && isReal(t[4], el)) {
      addApt(t[1], la, lo, (int)el); AptD *a = (AptD *)apt(t[1]); a->rw.clear();
      for (size_t j = 5; j < t.size(); j++) if (rwFormat(t[j])) a->rw.push_back(t[j]);
      userNav++;
    } else if (t.size() >= 3 && isReal(t[1], la) && isReal(t[2], lo) && fabs(la) <= 90 && fabs(lo) <= 180) { addWpt(t[0].substring(0, 7), la, lo); userNav++; }
  }
}
static void scanFpl() {
  FPLS.clear(); if (!sdOk) return;
  const char *dirs[] = {"/cdu", "/"};
  for (const char *d : dirs) {
    std::vector<String> names; sdList(d, names); std::sort(names.begin(), names.end());
    for (auto &n : names) {
      if (n[0] == '.') continue;
      int dot = n.lastIndexOf('.'); if (dot <= 0) continue; String ext = lower(n.substring(dot + 1));
      String ty = ext == "fms" ? "X-PLANE FMS" : ext == "fpl" ? "GARMIN FPL" : (ext == "txt" && String(d) == "/cdu" && lower(n) != "navdata.txt") ? "ROUTE TEXT" : "";
      if (!ty.length() || FPLS.size() >= 40) continue;
      FPLS.push_back({String(d) == "/" ? "/" + n : String(d) + "/" + n, upper(n.substring(0, dot)), ty});
    }
  }
}

struct PWp { String id; double lat = 0, lon = 0; bool pos = false; int alt = 0; };
static String msgBuf;
static const char *importFpl(const FplFile &f) {
  String txt; if (!sdRead(f.path, txt)) return "SD READ ERROR";
  std::vector<PWp> P; String depRwy; int maxAlt = 0;
  if (f.type == "X-PLANE FMS") {
    for (auto &l : lines(txt)) {
      auto t = toks(upper(l)); if (t.empty()) continue;
      if (t[0] == "DEPRWY" && t.size() > 1) { depRwy = t[1].startsWith("RW") ? t[1].substring(2) : t[1]; continue; }
      if (t.size() < 5 || !allDigits(t[0])) continue;
      PWp w; double a, la, lo; bool v11 = t.size() >= 6;
      w.id = t[1]; if (!isReal(t[v11 ? 3 : 2], a) || !isReal(t[v11 ? 4 : 3], la) || !isReal(t[v11 ? 5 : 4], lo)) continue;
      if (w.id == "----" || fabs(la) > 90 || fabs(lo) > 180) continue;
      w.lat = la; w.lon = lo; w.pos = true; w.alt = (int)a; maxAlt = max(maxAlt, w.alt); P.push_back(w);
    }
  } else if (f.type == "GARMIN FPL") {
    std::map<String, PWp> table; int at = 0;
    while (true) {
      int a = txt.indexOf("<waypoint>", at); if (a < 0) break; int b = txt.indexOf("</waypoint>", a); if (b < 0) break;
      String blk = txt.substring(a, b); PWp w; double la, lo;
      w.id = upper(tagVal(blk, "identifier"));
      if (w.id.length() && isReal(tagVal(blk, "lat"), la) && isReal(tagVal(blk, "lon"), lo)) { w.lat = la; w.lon = lo; w.pos = true; table[w.id] = w; }
      at = b + 1;
    }
    at = 0;
    while (true) {
      int a = txt.indexOf("<waypoint-identifier>", at); if (a < 0) break; int b = txt.indexOf("</waypoint-identifier>", a); if (b < 0) break;
      String id = upper(txt.substring(a + 21, b)); PWp w; w.id = id; auto it = table.find(id); if (it != table.end()) w = it->second;
      P.push_back(w); at = b + 1;
    }
  } else {
    for (auto &l : lines(txt)) {
      if (l[0] == '#') continue; auto t = toks(upper(l)); double la, lo;
      if (t.size() >= 3 && isReal(t[1], la) && isReal(t[2], lo)) { PWp w; w.id = t[0]; w.lat = la; w.lon = lo; w.pos = true; P.push_back(w); continue; }
      for (auto &x : t) {
        if (x == "DCT" || x == "DIRECT") continue;
        PWp w; int sl = x.indexOf('/');
        if (sl > 0) { w.id = x.substring(0, sl); if (P.empty()) { String rw = x.substring(sl + 1); depRwy = rw.startsWith("RW") ? rw.substring(2) : rw; } }
        else w.id = x;
        P.push_back(w);
      }
    }
  }
  if (P.size() < 2) return "INVALID FPL FILE";
  PWp &o = P.front(), &d = P.back();
  for (PWp *e : {&o, &d}) {
    if (e->pos && !apt(e->id)) addApt(e->id.substring(0, 7), e->lat, e->lon, e->alt);
    else if (!apt(e->id)) return NDB;
  }
  std::vector<String> wps; int skipped = 0;
  for (size_t j = 1; j + 1 < P.size(); j++) {
    String id = P[j].id.substring(0, 7);
    if (P[j].pos) { addWpt(id, P[j].lat, P[j].lon); wps.push_back(id); }
    else { double la, lo; if (look(id, la, lo)) wps.push_back(id); else skipped++; }
  }
  String orig = o.id.substring(0, 7), dest = d.id.substring(0, 7), name = f.name.substring(0, 10);
  modR([&] {
    Rte &r = S.rte; r.co = name; r.orig = orig; r.dest = dest; r.wps = wps; r.cons.clear(); r.app = ""; r.hasHold = false; r.seq = 0;
    const AptD *a = apt(orig); r.rwy = a && depRwy.length() && aptHasRw(a, depRwy) ? depRwy : String("");
  });
  if (!S.ref.length()) S.ref = orig;
  if (S.crz < 0 && maxAlt >= 10000) S.crz = min(41000, (maxAlt + 50) / 100 * 100);
  msgBuf = skipped ? String(skipped) + " WPT NOT IN DATA BASE" : String("FPL LOADED ") + String((int)wps.size() + 2) + " WPT";
  return msgBuf.c_str();
}

// ---------------------------------------------------------------- screen grid
struct Seg { int col; String t; uint16_t c; bool sm; };
struct G {
  std::vector<Seg> r[14];
  void put(int row, int col, const String &t, uint16_t c = CWH, bool sm = false) { r[row].push_back({col, t, c, sm}); }
  void L(int i, const String &t, uint16_t c = CWH, bool sm = false) { put(2 * i, 0, t, c, sm); }
  void R(int i, const String &t, uint16_t c = CWH, bool sm = false) { put(2 * i, 24 - t.length(), t, c, sm); }
  void lL(int i, const String &t, uint16_t c = CLAB) { put(2 * i - 1, 1, t, c, true); }
  void lR(int i, const String &t, uint16_t c = CLAB) { put(2 * i - 1, 23 - t.length(), t, c, true); }
  void C(int row, const String &t, uint16_t c = CWH, bool sm = false) { put(row, max(0, (24 - (int)t.length()) / 2), t, c, sm); }
  void putR(int row, int end, const String &t, uint16_t c = CWH, bool sm = false) { put(row, end - t.length() + 1, t, c, sm); }
  void sep() { put(11, 0, "------------------------", CDIM, true); }
};

static bool perfOK() { return S.zfw >= 0 && S.res >= 0 && S.ci >= 0 && S.crz > 0; }
static bool tkoOK() { return S.flaps && S.cg >= 0 && S.v1 && S.vr && S.v2; }
static int pfMissing() {
  if (!S.ref.length() || !S.irs) return POS;
  if (!S.act || S.exec) return RTE;
  if (!perfOK()) return PERF;
  if (!tkoOK()) return TKO;
  return -1;
}

// ---------------------------------------------------------------- page helpers
static const char *RAT[3] = {"26K", "24K", "22K"};
static const float TOB[3] = {98.2f, 96.0f, 93.6f}, CLBN[3] = {96.4f, 94.1f, 91.8f};
static String n1to() { return f1(TOB[S.to] - (S.sel != -100 ? (S.sel - S.oat) * 0.18f : 0)); }
static bool vsug(int &v1, int &vr, int &v2) {
  float w = gw(); if (!S.flaps || w < 0) return false;
  int adj = S.flaps == 1 ? 8 : S.flaps == 5 ? 0 : S.flaps == 10 ? -3 : S.flaps == 15 ? -6 : -8;
  v2 = (int)lround(145 + (w - 60) * 1.0f + adj); vr = v2 - 6; v1 = vr - 3 - (S.sel != -100 ? 2 : 0); return true;
}
static String consTxt(const Cons &c) {
  return (c.spd ? String(c.spd) : String("---")) + "/" + (c.alt >= 0 ? fmtAlt(c.alt) : String("-----")) + (c.ab ? String(c.ab) : String(""));
}
static bool parseCons(const String &sp, Cons &c) {
  c = Cons(); String a = sp;
  int sl = sp.indexOf('/');
  if (sl >= 0) {
    String x = sp.substring(0, sl); a = sp.substring(sl + 1);
    if (x.length()) { if (x.length() != 3 || !allDigits(x) || x.toInt() < 100 || x.toInt() > 340) return false; c.spd = x.toInt(); }
  } else if (sp.length() == 3 && allDigits(sp) && sp.toInt() <= 340) return false;
  if (a.length()) {
    char last = a[a.length() - 1];
    if (last == 'A' || last == 'B') { c.ab = last; a = a.substring(0, a.length() - 1); }
    c.alt = parseAlt(a); if (c.alt < 0 || c.alt > 41000) return false;
  }
  return c.spd || c.alt >= 0;
}
static String predict(const Leg &p, double tot) {
  if (S.crz <= 0 || tot < 0) return "";
  int eo = apt(S.rte.orig)->elev, ed = apt(S.rte.dest)->elev;
  double cl = eo + p.cum / 3 * 1000, de = ed + (tot - p.cum) / 3 * 1000, a = fmin(S.crz, fmin(cl, de));
  String spd = a < 10000 ? String("250") : a >= S.crz - 50 ? mtx() : String(kias());
  return spd + "/" + fmtAlt((int)(lround(a / 100) * 100));
}

// ---------------------------------------------------------------- pages
static int pageCount() {
  switch (S.page) {
    case RTE: return 1 + ((int)S.rte.wps.size() + 1 + 4) / 5;
    case DEP: { auto a = apt(S.rte.orig); return a ? max(1, ((int)a->rw.size() + 4) / 5) : 1; }
    case ARR: { auto a = apt(S.arrApt); return a ? max(1, ((int)a->rw.size() + 4) / 5) : 1; }
    case LEGS: return max(1, ((int)navLegs().size() + 1 + 4) / 5);
    case POS: return 3;
    case FPL: return max(1, ((int)FPLS.size() + 4) / 5);
    case KEYS: return 3;
    default: return 1;
  }
}
static String title() {
  switch (S.page) {
    case IDENT: return "IDENT"; case INDEX: return "INIT/REF INDEX";
    case POS: return S.sub == 0 ? "POS INIT" : S.sub == 1 ? "POS REF" : "GPS STATUS";
    case FPL: return "FPL IMPORT"; case KEYS: return "KEY MAP";
    case RTE: return modT() + "RTE 1"; case DA: return "DEP/ARR INDEX";
    case DEP: return S.rte.orig + " DEPARTURES"; case ARR: return S.arrApt + " ARRIVALS";
    case LEGS: return modT() + "RTE 1 LEGS"; case PERF: return "PERF INIT"; case N1: return "N1 LIMIT";
    case TKO: return "TAKEOFF REF"; case APP: return "APPROACH REF";
    case PROG: return (S.rte.flt.length() ? S.rte.flt + " " : String("")) + "PROGRESS";
    case CLB: return (S.spdClb.length() ? "" : "ECON ") + String("CLB");
    case CRZ: return (S.spdCrz.length() ? "" : "ECON ") + String("CRZ");
    case DES: return (S.spdDes.length() ? "" : "ECON ") + String("PATH DES");
    case MENU: return "MENU"; case HOLD: return modT() + (S.rte.hasHold ? "RTE 1 HOLD" : "RTE 1 LEGS");
    case FIX: return "FIX INFO"; case NAV: return "REF NAV DATA";
  }
  return "";
}

static void rIdent(G &g) {
  g.lL(1, "MODEL"); g.L(1, "737-800W"); g.lR(1, "ENG RATING"); g.R(1, "26K");
  g.lL(2, "NAV DATA"); g.L(2, "DEMO2612"); g.lR(2, "ACTIVE"); g.R(2, "DEC04JAN01/27");
  g.lL(3, "USER NAV DATA"); g.L(3, sdOk ? String(userNav) + " ENTRIES" : String("NO SD CARD"));
  g.lL(4, "OP PROGRAM"); g.L(4, "CARDPUTER-U2");
  g.lL(5, "SUPP DATA"); g.L(5, "---------");
  g.sep(); g.L(6, "<INDEX"); g.R(6, "POS INIT>");
}
static const char *kIdent(char s, int i, const String &) { if (i == 6) go(s == 'L' ? INDEX : POS); return nullptr; }

static void rIndex(G &g) {
  const char *L[] = {"<IDENT", "<POS", "<PERF", "<TAKEOFF", "<APPROACH", "<OFFSET"};
  for (int i = 0; i < 6; i++) g.L(i + 1, L[i]);
  g.R(1, "NAV DATA>"); g.R(2, "FPL IMPORT>"); g.R(3, "GPS STATUS>"); g.R(5, "KEY MAP>"); g.R(6, "MSG RECALL>");
}
static const char *kIndex(char s, int i, const String &) {
  if (s == 'L') { const Pg P[] = {IDENT, POS, PERF, TKO, APP}; if (i <= 5) { go(P[i - 1]); return nullptr; } return NA; }
  if (i == 1) { go(NAV); return nullptr; }
  if (i == 2) { go(FPL); return nullptr; }
  if (i == 3) { go(POS, 2); return nullptr; }
  if (i == 5) { keysBack = INDEX; go(KEYS); return nullptr; }
  return NA;
}

static void ppos(double &la, double &lo) { if (GPS.ok()) { la = GPS.lat; lo = GPS.lon; } else { la = LAST_LAT; lo = LAST_LON; } }
static void rPos(G &g) {
  if (S.sub == 0) {
    double la, lo; ppos(la, lo);
    g.lR(1, GPS.ok() ? "GPS POS" : "LAST POS"); g.R(1, fmtPos(la, lo), GPS.ok() ? CGR : CWH);
    g.lL(2, "REF AIRPORT"); g.L(2, S.ref.length() ? S.ref : BX(4));
    if (auto a = apt(S.ref)) g.R(2, fmtPos(a->lat, a->lon));
    g.lL(3, "GATE"); g.L(3, S.gate.length() ? S.gate : String("-----"));
    g.lR(4, "SET IRS POS"); g.R(4, S.irs ? fmtPos(S.irsLat, S.irsLon) : String("###`##.# ####`##.#"));
    g.lL(5, gpsTime() ? "GPS GMT-MON/DY" : "GMT-MON/DY");
    g.L(5, utc() + "." + String((nowSec() % 60) / 6) + "Z " + pad(curMon(), 2) + "/" + pad(curDay(), 2));
    g.sep(); g.L(6, "<INDEX"); g.R(6, "ROUTE>");
  } else if (S.sub == 1) {
    g.lL(1, "FMC POS (GPS L)"); g.L(1, GPS.ok() ? fmtPos(GPS.lat, GPS.lon) : String("-----------------"), GPS.ok() ? CGR : CWH);
    g.lL(2, "IRS L"); g.L(2, S.irs ? fmtPos(S.irsLat, S.irsLon) : String("-----------------"));
    g.lL(3, "GPS L"); g.L(3, GPS.ok() ? fmtPos(GPS.lat, GPS.lon) : String("NO FIX"));
    g.lL(4, "GS"); g.L(4, GPS.ok() ? String((int)lround(GPS.gsKt)) + "KT" : String("---KT"));
    g.lR(4, "TRK"); g.R(4, GPS.ok() && GPS.gsKt > 2 ? p3((int)lround(GPS.trk) % 360) + "`T" : String("---`"));
    g.lL(5, "GPS ALT"); g.L(5, GPS.ok() ? String((int)lround(GPS.altM * 3.28084)) + "FT" : String("-----FT"));
    g.lR(5, "HDOP"); g.R(5, GPS.ok() ? f1(GPS.hdop) : String("--.-"));
    g.sep(); g.L(6, "<INDEX"); g.R(6, "GPS STATUS>");
  } else {
    bool alive = GPS.alive();
    String mode = !alive ? "NO DATA" : !GPS.ok() ? "NO FIX" : GPS.used >= 4 ? "3D FIX" : "2D FIX";
    g.lL(1, "MODE"); g.L(1, mode, GPS.ok() ? CGR : alive ? CWH : CMG);
    g.lR(1, "SATS USED/VIS"); g.R(1, String(GPS.used) + "/" + String(GPS.visible()));
    g.lL(2, "HDOP"); g.L(2, GPS.quality ? f1(GPS.hdop) : String("--.-"));
    g.lR(2, "TIME SRC"); g.R(2, gpsTime() ? "GPS" : "BUILD");
    g.lL(3, "PORT"); g.L(3, "RX" + String(GPS.rx) + " TX" + String(GPS.tx));
    g.lR(3, "BAUD"); g.R(3, String(GPS.baud));
    g.lL(4, "SENTENCES"); g.L(4, String(GPS.sentences));
    g.lR(4, "UTC"); g.R(4, utc() + ":" + pad(nowSec() % 60, 2) + "Z");
    g.lL(5, "SD CARD"); g.L(5, sdOk ? String(FPLS.size()) + " FPL" : String("NONE"));
    g.lR(5, "USER NAV"); g.R(5, String(userNav));
    g.sep(); g.L(6, "<INDEX"); g.R(6, "FPL IMPORT>");
  }
}
static const char *kPos(char s, int i, const String &sp) {
  if (S.sub == 1) { if (i == 6) { if (s == 'L') go(INDEX); else S.sub = 2; } if (s == 'L' && i <= 3 && !sp.length() && GPS.ok()) S.scratch = fmtPos(GPS.lat, GPS.lon); return nullptr; }
  if (S.sub == 2) { if (i == 6) go(s == 'L' ? INDEX : FPL); return nullptr; }
  if (s == 'L' && i == 2) { if (sp == "DELETE") { S.ref = ""; return ok(); } if (!sp.length()) return nullptr;
    if (!apt(sp)) return NDB; S.ref = sp; S.gate = ""; return ok(); }
  if (s == 'L' && i == 3) { if (!S.ref.length()) return INV; if (sp == "DELETE") { S.gate = ""; return ok(); }
    if (!sp.length()) return nullptr; if (sp.length() <= 5) { for (char c : sp) if (!isalnum((unsigned char)c)) return INV; S.gate = sp; return ok(); } return INV; }
  if (s == 'R' && i == 1 && !sp.length()) { double la, lo; ppos(la, lo); S.scratch = fmtPos(la, lo); return nullptr; }
  if (s == 'R' && i == 2 && !sp.length()) { if (auto a = apt(S.ref)) S.scratch = fmtPos(a->lat, a->lon); return nullptr; }
  if (s == 'R' && i == 4) { if (!sp.length()) return nullptr; double la, lo; if (!parsePos(sp, la, lo)) return INV;
    S.irs = true; S.irsLat = la; S.irsLon = lo; return ok(); }
  if (i == 6) go(s == 'L' ? INDEX : RTE);
  return nullptr;
}

static void rRte(G &g) {
  const Rte &r = S.rte;
  if (S.sub == 0) {
    g.lL(1, "ORIGIN"); g.L(1, r.orig.length() ? r.orig : BX(4)); g.lR(1, "DEST"); g.R(1, r.dest.length() ? r.dest : BX(4));
    g.lL(2, "CO ROUTE"); g.L(2, r.co.length() ? r.co : String("----------"));
    g.lR(2, "FLT NO."); g.R(2, r.flt.length() ? r.flt : String("----------"));
    g.lL(3, "RUNWAY"); g.L(3, r.rwy.length() ? "RW" + r.rwy : String("-----"));
    g.lR(3, "SD CARD"); g.R(3, "FPL IMPORT>");
  } else {
    int b = (S.sub - 1) * 5;
    for (int i = 1; i <= 5; i++) {
      int k = b + i - 1; if (i == 1) { g.lL(1, "VIA"); g.lR(1, "TO"); }
      if (k < (int)r.wps.size()) { g.L(i, "DIRECT"); g.R(i, r.wps[k]); }
      else if (k == (int)r.wps.size()) { g.L(i, "-----"); g.R(i, "-----"); }
    }
  }
  g.sep(); g.L(6, erasable() ? "<ERASE" : "<RTE 2");
  g.R(6, (!S.act || S.pend) ? "ACTIVATE>" : "PERF INIT>");
}
static const char *kRte(char s, int i, const String &sp) {
  Rte &r = S.rte;
  if (i == 6) {
    if (s == 'L') { if (erasable()) { erase(); return nullptr; } return NA; }
    if (!S.act || S.pend) { if (!r.orig.length() || !r.dest.length()) return INV; S.pend = true; S.exec = true; return nullptr; }
    go(PERF); return nullptr;
  }
  if (S.sub == 0) {
    if (s == 'L' && i == 1) { if (!sp.length()) return nullptr; if (!apt(sp)) return NDB;
      modR([&] { r.orig = sp; r.rwy = ""; r.wps.clear(); r.co = ""; r.cons.clear(); r.hasHold = false; r.seq = 0; });
      if (!S.ref.length()) S.ref = sp; return ok(); }
    if (s == 'R' && i == 1) { if (!sp.length()) return nullptr; if (!apt(sp)) return NDB; modR([&] { r.dest = sp; r.app = ""; }); return ok(); }
    if (s == 'R' && i == 3) { go(FPL); return nullptr; }
    if (s == 'L' && i == 2 && sp.length() && !coRoute(sp)) {  // not a built-in company route: look for a file on SD
      for (auto &f : FPLS) if (f.name == sp || f.name.substring(0, 10) == sp) { const char *m = importFpl(f); if (m) S.scratch = ""; return m; }
      return NDB;
    }
    if (s == 'L' && i == 2) { if (!sp.length()) return nullptr; auto c = coRoute(sp); if (!c) return NDB;
      modR([&] { r.co = sp; r.orig = c->o; r.dest = c->d; r.wps.clear(); for (int j = 0; j < c->n; j++) r.wps.push_back(c->w[j]); r.app = ""; r.rwy = ""; r.seq = 0; });
      return ok(); }
    if (s == 'R' && i == 2) { if (sp == "DELETE") { r.flt = ""; return ok(); } if (!sp.length()) return nullptr;
      if (sp.length() > 10) return INV; for (char c : sp) if (!isalnum((unsigned char)c)) return INV; r.flt = sp; return ok(); }
    if (s == 'L' && i == 3) { if (!sp.length()) return nullptr; auto o = apt(r.orig); if (!o) return INV;
      String rw = sp.startsWith("RW") ? sp.substring(2) : sp; if (!aptHasRw(o, rw)) return NDB; modR([&] { r.rwy = rw; }); return ok(); }
    return nullptr;
  }
  int k = (S.sub - 1) * 5 + i - 1;
  if (s == 'R') {
    if (!sp.length()) { if (k < (int)r.wps.size()) S.scratch = r.wps[k]; return nullptr; }
    if (sp == "DELETE") { if (k >= (int)r.wps.size()) return IDEL; modR([&] { r.wps.erase(r.wps.begin() + k); }); return ok(); }
    if (!r.orig.length()) return INV; if (!wpt(sp)) return NDB; if (k > (int)r.wps.size()) return INV;
    modR([&] { if (k < (int)r.wps.size()) r.wps[k] = sp; else r.wps.push_back(sp); }); return ok();
  }
  if (!sp.length()) return nullptr;
  if (sp == "DIRECT" && k <= (int)r.wps.size()) return ok();
  return NDB;
}

static void rDa(G &g) {
  const Rte &r = S.rte;
  if (r.orig.length()) { g.L(1, "<DEP"); g.C(2, r.orig); g.R(1, "ARR>"); }
  if (r.dest.length()) { g.C(4, r.dest); g.R(2, "ARR>"); }
  if (!r.orig.length() && !r.dest.length()) g.C(6, "NO ROUTE", CLAB, true);
  g.sep(); g.L(6, "<INDEX");
}
static const char *kDa(char s, int i, const String &) {
  const Rte &r = S.rte;
  if (s == 'L' && i == 1 && r.orig.length()) go(DEP);
  else if (s == 'R' && i == 1 && r.orig.length()) { S.arrApt = r.orig; go(ARR); }
  else if (s == 'R' && i == 2 && r.dest.length()) { S.arrApt = r.dest; go(ARR); }
  else if (s == 'L' && i == 6) go(INDEX);
  return nullptr;
}

static void rDep(G &g) {
  auto a = apt(S.rte.orig); if (!a) return;
  g.lL(1, "SIDS"); g.L(1, "-NONE-", CLAB, true); g.lR(1, "RUNWAYS");
  for (int j = 0; j < 5; j++) { int k = S.sub * 5 + j; if (k >= (int)a->rw.size()) break; bool sel = S.rte.rwy == a->rw[k];
    g.R(j + 1, String(sel ? "<SEL> " : "") + "RW" + a->rw[k], sel ? CGR : CWH); }
  g.sep(); g.L(6, erasable() ? "<ERASE" : "<INDEX"); g.R(6, "ROUTE>");
}
static const char *kDep(char s, int i, const String &) {
  if (i == 6) { if (s == 'L') { if (erasable()) erase(); else go(DA); } else go(RTE); return nullptr; }
  auto a = apt(S.rte.orig);
  if (s == 'R' && a) { int k = S.sub * 5 + i - 1; if (k < (int)a->rw.size()) { String rw = a->rw[k]; modR([&] { S.rte.rwy = rw; }); } }
  return nullptr;
}
static void rArr(G &g) {
  auto a = apt(S.arrApt); if (!a) return;
  g.lL(1, "STARS"); g.L(1, "-NONE-", CLAB, true); g.lR(1, "APPROACHES");
  for (int j = 0; j < 5; j++) { int k = S.sub * 5 + j; if (k >= (int)a->rw.size()) break; String ap = String("ILS") + a->rw[k];
    bool sel = S.rte.app == ap && S.rte.dest == S.arrApt; g.R(j + 1, (sel ? "<SEL> " : "") + ap, sel ? CGR : CWH); }
  g.sep(); g.L(6, erasable() ? "<ERASE" : "<INDEX"); g.R(6, "ROUTE>");
}
static const char *kArr(char s, int i, const String &) {
  if (i == 6) { if (s == 'L') { if (erasable()) erase(); else go(DA); } else go(RTE); return nullptr; }
  if (s == 'R') { if (S.arrApt != S.rte.dest) return INV; auto a = apt(S.arrApt); int k = S.sub * 5 + i - 1;
    if (a && k < (int)a->rw.size()) { String ap = String("ILS") + a->rw[k]; modR([&] { S.rte.app = ap; }); } }
  return nullptr;
}

static void rLegs(G &g) {
  auto F = legs(), L = navLegs(); double tot = total(); int off = F.size() - L.size();
  if (L.empty()) g.C(6, "NO ROUTE", CLAB, true);
  for (int i = 1; i <= 5; i++) {
    int k = S.sub * 5 + i - 1; if (k >= (int)L.size()) continue; const Leg &p = L[k];
    g.put(2 * i - 1, 1, p3(p.crs) + "`", CLAB, true);
    if (p.kind != 0) g.put(2 * i - 1, 8, String((int)lround(p.dist)) + "NM", CLAB, true);
    g.L(i, p.id, S.act && k == 0 ? CMG : CWH);
    auto it = S.rte.cons.find(p.id);
    if (p.kind == 1 && it != S.rte.cons.end()) g.R(i, consTxt(it->second));
    else if (p.kind == 0) g.R(i, "---/" + String(apt(S.rte.orig)->elev), CCY, true);
    else if (p.kind == 2) g.R(i, "---/" + String(apt(S.rte.dest)->elev), CCY, true);
    else { String pr = predict(F[off + k], tot); g.R(i, pr.length() ? pr : String("---/-----"), CCY, true); }
  }
  g.sep(); g.L(6, erasable() ? "<ERASE" : "<RTE 2 LEGS"); g.R(6, "RTE DATA>");
}
static const char *kLegs(char s, int i, const String &sp) {
  if (i == 6) { if (s == 'L' && erasable()) { erase(); return nullptr; } return NA; }
  auto L = navLegs(); int k = S.sub * 5 + i - 1; const Leg *p = k < (int)L.size() ? &L[k] : nullptr; Rte &r = S.rte;
  if (s == 'L') {
    if (!sp.length()) { if (p) S.scratch = p->kind == 2 ? r.dest : p->id; return nullptr; }
    if (sp == "DELETE") { if (p && p->kind == 1) { int wk = p->k; String id = p->id; modR([&] { r.wps.erase(r.wps.begin() + wk); r.cons.erase(id); }); return ok(); } return IDEL; }
    if (!r.orig.length()) return INV; if (!wpt(sp)) return NDB;
    int pos = !p ? r.wps.size() : p->kind == 0 ? 0 : p->kind == 1 ? p->k : r.wps.size();
    bool directFromRwy = k == 0 && p && p->kind == 0;
    modR([&] {
      if (directFromRwy) r.seq = 1;  // direct-to while the runway leg is active
      int j = -1; for (int q = 0; q < (int)r.wps.size(); q++) if (r.wps[q] == sp) { j = q; break; }
      if (j >= pos) r.wps.erase(r.wps.begin() + pos, r.wps.begin() + j); else r.wps.insert(r.wps.begin() + pos, sp);
    });
    return ok();
  }
  if (!p || p->kind != 1) return sp.length() ? INV : nullptr;
  String id = p->id;
  if (!sp.length()) { auto it = r.cons.find(id); if (it != r.cons.end()) {
      const Cons &c = it->second; S.scratch = (c.spd ? String(c.spd) : String("")) + "/" + (c.alt >= 0 ? fmtAlt(c.alt) : String("")) + (c.ab ? String(c.ab) : String("")); }
    return nullptr; }
  if (sp == "DELETE") { modR([&] { r.cons.erase(id); }); return ok(); }
  Cons c; if (!parseCons(sp, c)) return INV; modR([&] { r.cons[id] = c; }); return ok();
}

static void rPerf(G &g) {
  float w = gw(), t = trip();
  g.lL(1, "GW/CRZ CG"); g.L(1, (w >= 0 ? f1(w) : String("---.-")) + "/ 25.0%");
  g.lR(1, "TRIP/CRZ ALT"); g.R(1, (t >= 0 ? f1(t) : String("--.-")) + "/" + (S.crz > 0 ? fmtAlt(S.crz) : BX(5)));
  g.lL(2, "PLAN/FUEL"); g.L(2, "--.-/ " + f1(S.fuel));
  g.lL(3, "ZFW"); g.L(3, S.zfw >= 0 ? f1(S.zfw) : String("###.#"));
  g.lR(3, "CRZ WIND"); g.R(3, S.wind.length() ? S.wind : String("---`/---"));
  g.lL(4, "RESERVES"); g.L(4, S.res >= 0 ? f1(S.res) : String("##.#"));
  g.lR(4, "T/C OAT");
  g.R(4, (S.crz > 0 ? String(max(-57, (int)lround(15 - 1.98 * S.crz / 1000))) + "`C" : String("---`C")));
  g.lL(5, "COST INDEX"); g.L(5, S.ci >= 0 ? String(S.ci) : BX(3));
  g.lR(5, "TRANS ALT"); g.R(5, String(S.trans));
  g.C(11, "---- KG X 1000 ----", CDIM, true); g.L(6, "<INDEX"); g.R(6, "N1 LIMIT>");
}
static const char *kPerf(char s, int i, const String &sp) {
  if (i == 6) { go(s == 'L' ? INDEX : N1); return nullptr; }
  if (!sp.length()) return nullptr; float v;
  if (s == 'L') {
    if (i == 1) { if (!isNum(sp, v) || v < 40 || v > 79) return INV; float z = v - S.fuel; if (z < 35 || z > 62.7f) return INV; S.zfw = roundf(z * 10) / 10; return ok(); }
    if (i == 2) { String x = sp.startsWith("/") ? sp.substring(1) : sp; if (!isNum(x, v) || v < 0.5f || v > 20.8f) return INV;
      if (S.zfw >= 0 && S.zfw + v > 79) return INV; S.fuel = v; return ok(); }
    if (i == 3) { if (sp == "DELETE") { S.zfw = -1; return ok(); } if (!isNum(sp, v) || v < 35 || v > 62.7f || v + S.fuel > 79) return INV; S.zfw = v; return ok(); }
    if (i == 4) { if (!isNum(sp, v) || v > 20 || v >= S.fuel) return INV; S.res = v; return ok(); }
    if (i == 5) { if (sp.length() > 3 || !allDigits(sp) || sp.toInt() > 500) return INV; S.ci = sp.toInt(); return ok(); }
    return nullptr;
  }
  if (i == 1) { int sl = sp.lastIndexOf('/'); int a = parseAlt(sl >= 0 ? sp.substring(sl + 1) : sp); if (a < 1000 || a > 41000) return INV; S.crz = a; return ok(); }
  if (i == 3) { if (sp == "DELETE") { S.wind = ""; return ok(); } int sl = sp.indexOf('/');
    if (sl != 3 || !allDigits(sp, 0, 3) || !allDigits(sp, 4) || sp.length() > 7 || sp.substring(0, 3).toInt() > 360) return INV;
    S.wind = sp.substring(0, 3) + "`/" + sp.substring(4); return ok(); }
  if (i == 5) { int a = parseAlt(sp); if (a < 2000 || a > 18000) return INV; S.trans = a; return ok(); }
  return nullptr;
}

static void rN1(G &g) {
  String v = n1to();
  g.lL(1, "SEL/OAT"); g.L(1, (S.sel != -100 ? String(S.sel) + "`C" : String("--")) + "/" + (S.oat >= 0 ? "+" : "") + String(S.oat) + "`C");
  g.lR(1, String(S.sel != -100 ? "D-" : "") + RAT[S.to] + " N1"); g.R(1, v + "/" + v, CGR);
  for (int j = 0; j < 3; j++) {
    int i = j + 2; g.lL(i, RAT[j]);
    g.L(i, String("<TO") + (j ? "-" + String(j) : String("")) + (S.to == j ? " <ACT>" : ""), S.to == j ? CGR : CWH);
    g.lR(i, f1(CLBN[j]));
    g.R(i, String(S.clb == j ? "<SEL> " : "") + "CLB" + (j ? "-" + String(j) : String("")) + ">", S.clb == j ? CGR : CWH);
  }
  g.sep(); g.L(6, "<PERF INIT"); g.R(6, "TAKEOFF>");
}
static const char *kN1(char s, int i, const String &sp) {
  if (i == 6) { go(s == 'L' ? PERF : TKO); return nullptr; }
  if (s == 'L' && i == 1) {
    if (!sp.length()) return nullptr; if (sp == "DELETE") { S.sel = -100; return ok(); }
    String x = sp.startsWith("+") ? sp.substring(1) : sp; int sl = x.indexOf('/');
    String a = sl >= 0 ? x.substring(0, sl) : x, b = sl >= 0 ? x.substring(sl + 1) : String("");
    if (a.length() > 2 || (a.length() && !allDigits(a))) return INV;
    bool hasB = sl >= 0 && b.length(); if (hasB) { String bb = (b[0] == '+' || b[0] == '-') ? b.substring(1) : b; if (bb.length() > 2 || !allDigits(bb)) return INV; }
    if (!a.length() && !hasB) return INV;
    int oat = hasB ? b.toInt() : S.oat, sel = a.length() ? a.toInt() : S.sel;
    if (oat < -40 || oat > 55 || (sel != -100 && (sel <= oat || sel > 70))) return INV;
    S.oat = oat; S.sel = sel; return ok();
  }
  if (i >= 2 && i <= 4) { int j = i - 2; if (s == 'L') { S.to = j; S.clb = j; } else S.clb = j; }
  return nullptr;
}

static const char *PFN[] = {"<POS INIT", "<ROUTE", "<PERF INIT", "<TAKEOFF"};
static int pfIdx(int m) { return m == POS ? 0 : m == RTE ? 1 : m == PERF ? 2 : 3; }
static void rTko(G &g) {
  int a1, a2, a3; bool hv = vsug(a1, a2, a3); float w = gw(); String n = n1to();
  g.lL(1, "FLAPS"); g.L(1, S.flaps ? String(S.flaps) + "`" : BX(2));
  const char *labs[] = {"V1", "VR", "V2"}; int acc[] = {S.v1, S.vr, S.v2}, sug[] = {a1, a2, a3};
  for (int j = 0; j < 3; j++) { g.lR(j + 1, labs[j]);
    if (acc[j]) g.R(j + 1, String(acc[j])); else if (hv) g.R(j + 1, String(sug[j]) + ">", CCY, true); else g.R(j + 1, "---"); }
  g.lL(2, String(S.sel != -100 ? "D-" : "") + RAT[S.to] + " N1"); g.L(2, n + "/" + n, CGR);
  g.put(5, 1, "CG", CLAB, true); g.put(5, 10, "TRIM", CLAB, true); g.L(3, S.cg >= 0 ? f1(S.cg) + "%" : String("##.#%"));
  if (S.cg >= 0 && w >= 0) g.put(6, 10, String(fminf(8.5f, fmaxf(0.5f, 10.5f - S.cg * 0.23f + (w - 60) * 0.03f)), 2));
  g.lL(4, "RUNWAY"); g.L(4, S.rte.rwy.length() ? "RW" + S.rte.rwy : String("-----"));
  g.lR(4, "GW  /  TOW"); g.R(4, w >= 0 ? f1(w) + "/" + f1(w - 0.2f) : String("---.-/---.-"));
  int m = pfMissing();
  if (m >= 0 && m != TKO) { g.put(11, 0, "------- PRE-FLT --------", CDIM, true); g.L(6, PFN[pfIdx(m)]); }
  else if (m < 0) { g.C(11, "PRE-FLT COMPLETE", CGR, true); g.L(6, "<INDEX"); }
  else { g.sep(); g.L(6, "<INDEX"); }
  g.R(6, "N1 LIMIT>");
}
static const char *kTko(char s, int i, const String &sp) {
  if (i == 6) { if (s == 'R') { go(N1); return nullptr; } int m = pfMissing(); go(m >= 0 && m != TKO ? (Pg)m : INDEX); return nullptr; }
  if (s == 'L' && i == 1) { if (!sp.length()) return nullptr; if (sp.length() > 2 || !allDigits(sp)) return INV; int v = sp.toInt();
    if (v != 1 && v != 5 && v != 10 && v != 15 && v != 25) return INV; S.flaps = v; S.v1 = S.vr = S.v2 = 0; return ok(); }
  if (s == 'L' && i == 3) { if (!sp.length()) return nullptr; String x = sp; if (x.endsWith("%")) x = x.substring(0, x.length() - 1);
    float v; if (!isNum(x, v) || v < 5 || v > 35) return INV; S.cg = v; return ok(); }
  if (s == 'R' && i <= 3) {
    int *t = i == 1 ? &S.v1 : i == 2 ? &S.vr : &S.v2;
    if (!sp.length()) { int a1, a2, a3; if (!vsug(a1, a2, a3)) return nullptr; *t = i == 1 ? a1 : i == 2 ? a2 : a3; return nullptr; }
    if (sp == "DELETE") { *t = 0; return ok(); }
    if (sp.length() != 3 || !allDigits(sp) || sp.toInt() < 100 || sp.toInt() > 200) return INV; *t = sp.toInt(); return ok();
  }
  return nullptr;
}

static float landW() { float w = gw(), t = trip(); return w >= 0 ? w - (t > 0 ? t : 0) : -1; }
static void rApp(G &g) {
  float lw = landW();
  g.lL(1, "GROSS WT"); g.L(1, lw >= 0 ? f1(lw) : String("---.-"));
  g.lR(1, "FLAPS    VREF");
  int fl[3] = {15, 30, 40};
  for (int j = 0; j < 3; j++) {
    if (lw >= 0) { int v40 = (int)lround(133 + (lw - 60) * 0.95f); int v = j == 0 ? v40 + 14 : j == 1 ? v40 + 6 : v40; g.R(j + 1, String(fl[j]) + "`  " + String(v) + "KT"); }
    else g.R(j + 1, String(fl[j]) + "`  ---KT");
  }
  g.lL(4, (S.rte.app.length() ? S.rte.app + " " : String("")) + S.rte.dest);
  if (auto d = apt(S.rte.dest)) g.L(4, String(d->elev) + "FT");
  g.lR(4, "FLAP/SPD"); g.R(4, S.apprSel.length() ? S.apprSel : String("##/###"));
  g.sep(); g.L(6, "<INDEX"); g.R(6, "THRUST LIM>");
}
static const char *kApp(char s, int i, const String &sp) {
  if (i == 6) { go(s == 'L' ? INDEX : N1); return nullptr; }
  float lw = landW();
  if (s == 'R' && i <= 3 && !sp.length() && lw >= 0) {
    int v40 = (int)lround(133 + (lw - 60) * 0.95f); int fl[3] = {15, 30, 40}, v[3] = {v40 + 14, v40 + 6, v40};
    S.scratch = String(fl[i - 1]) + "/" + String(v[i - 1]); return nullptr;
  }
  if (s == 'R' && i == 4) {
    if (!sp.length()) return nullptr; if (sp == "DELETE") { S.apprSel = ""; return ok(); }
    if (sp.length() != 6 || sp[2] != '/' || !allDigits(sp, 3)) return INV;
    String f = sp.substring(0, 2); if (f != "15" && f != "30" && f != "40") return INV; S.apprSel = sp; return ok();
  }
  return nullptr;
}

static void rProg(G &g) {
  auto all = navLegs(); std::vector<Leg> L; for (auto &p : all) if (p.kind != 0) L.push_back(p);
  double tot = total(); float f = S.fuel; bool live = GPS.ok();
  float gs = live && GPS.gsKt > 60 ? GPS.gsKt : 450; float taxi = live && GPS.gsKt > 40 ? 0 : 15;
  g.put(1, 1, "TO", CLAB, true); g.put(1, 9, "DTG", CLAB, true); g.put(1, 14, "ETA", CLAB, true); g.put(1, 20, "FUEL", CLAB, true);
  auto row = [&](int r, const Leg &p) {
    g.put(r, 0, p.id, r == 2 && S.act ? CMG : CWH); g.putR(r, 11, String((int)lround(p.cum)));
    g.put(r, 13, utc(taxi + p.cum / gs * 60) + "Z"); g.putR(r, 23, f1(f - burn(p.cum)));
  };
  if (L.empty() || tot < 0) g.C(6, "NO ROUTE", CLAB, true);
  else {
    if (L.size() > 1) row(2, L[0]); if (L.size() > 2) row(4, L[1]);
    g.lL(3, "DEST"); row(6, L.back());
    double rem = L.back().cum, done = tot - rem, climb = S.crz / 1000.0 * 3, desc = S.crz / 1000.0 * 3.2;
    g.lL(4, "TO T/C"); g.L(4, S.crz > 0 ? String((int)lround(fmax(0, climb - done))) + "NM" : String("---NM"));
    g.lR(4, "TO T/D"); g.R(4, S.crz > 0 ? String((int)lround(fmax(0, rem - desc))) + "NM" : String("---NM"));
  }
  g.lL(5, "FUEL QTY"); g.L(5, f1(f));
  g.lR(5, live ? "GPS GS/ALT" : "GS"); g.R(5, live ? String((int)lround(GPS.gsKt)) + "KT/" + String((int)lround(GPS.altM * 3.28084)) : String("---KT"), live ? CGR : CWH);
  g.sep(); g.L(6, "<POS REF"); g.R(6, "GPS STATUS>");
}
static const char *kProg(char s, int i, const String &) { if (i == 6) { go(POS, s == 'L' ? 1 : 2); return nullptr; } return NA; }

// built-in key map (fn+k)
static void rKeys(G &g) {
  static const char *T[3][10] = {
    {"LEFT LSK", "OPT+1...6", "RIGHT LSK", "OPT+7 8 9 0 - =", "EXEC", "ENTER", "CLR/HOLD:ALL", "DEL", "+/-   SP", "-   SPACE"},
    {"INIT REF", "FN+I", "RTE", "FN+R", "LEGS", "FN+L", "DEP ARR", "FN+D", "CLB  CRZ  DES", "FN+C  FN+Z  FN+E"},
    {"PROG", "FN+P", "N1 LIMIT", "FN+N", "HOLD  FIX", "FN+H  FN+F", "MENU", "TAB / FN+M", "PREV/NEXT PAGE", "FN+,  FN+/"}};
  static const char *T2[3][4] = {{"DEL", "FN+DEL", "", ""}, {"GPS STATUS", "FN+G", "FPL IMPORT", "FN+O"}, {"BRIGHT +/-", "FN+;  FN+.", "KEY MAP", "FN+K"}};
  static const char *T3[2] = {"HOME", "FN+ESC"};
  for (int i = 0; i < 5; i++) { g.lL(i + 1, T[S.sub][i * 2]); g.L(i + 1, T[S.sub][i * 2 + 1], CGR); }
  if (T2[S.sub][0][0]) { g.lR(1, T2[S.sub][0]); g.R(1, T2[S.sub][1], CGR); }
  if (S.sub == 0) { g.lR(2, T3[0]); g.R(2, T3[1], CGR); }
  if (T2[S.sub][2][0]) { g.lR(2, T2[S.sub][2]); g.R(2, T2[S.sub][3], CGR); }
  g.sep(); g.L(6, "<RETURN"); g.R(6, S.sub < 2 ? "NEXT>" : "");
}
static const char *kKeys(char s, int i, const String &) {
  if (i == 6) { if (s == 'L') go(keysBack); else if (S.sub < 2) S.sub++; }
  return nullptr;
}

static void rFpl(G &g) {
  if (!sdOk) { g.C(4, "NO SD CARD", CLAB, true); g.C(6, "INSERT CARD, THEN RELOAD", CDIM, true); }
  else if (FPLS.empty()) { g.C(4, "NO FLIGHT PLANS FOUND", CLAB, true); g.C(6, "/CDU/ *.FMS *.FPL *.TXT", CDIM, true); }
  for (int i = 1; i <= 5; i++) {
    int k = S.sub * 5 + i - 1; if (k >= (int)FPLS.size()) break; const FplFile &f = FPLS[k];
    g.lL(i, f.type); g.L(i, "<" + f.name.substring(0, 20));
    if (f.name.substring(0, 10) == S.rte.co) g.lR(i, "LOADED", CGR);
  }
  g.sep(); g.L(6, "<ROUTE"); g.R(6, "RELOAD SD>");
}
static const char *kFpl(char s, int i, const String &) {
  if (i == 6) {
    if (s == 'L') { go(RTE); return nullptr; }
    sdOk = sdBegin(); loadNavData(); scanFpl(); return nullptr;
  }
  int k = S.sub * 5 + i - 1;
  if (s == 'L' && k < (int)FPLS.size()) { const char *m = importFpl(FPLS[k]); go(RTE); return m; }
  return nullptr;
}

// CLB / CRZ / DES share a layout
static String &spdRef() { return S.page == CLB ? S.spdClb : S.page == CRZ ? S.spdCrz : S.spdDes; }
static void rSpd(G &g) {
  bool des = S.page == DES;
  g.lL(1, des ? "E/D ALT" : "CRZ ALT");
  if (des) { auto d = apt(S.rte.dest); g.L(1, d ? String((int)lround((d->elev + 1500) / 100.0) * 100) : String("-----")); }
  else g.L(1, S.crz > 0 ? fmtAlt(S.crz) : BX(5));
  String def = S.page == CLB ? String(kias()) + "/" + mtx() : S.page == CRZ ? mtx() : mtx() + "/" + String(kias());
  g.lL(2, "TGT SPD"); g.L(2, spdRef().length() ? spdRef() : def);
  if (S.page == CLB) { g.lL(3, "SPD REST"); g.L(3, "250/10000"); g.lR(1, "CLB N1"); g.R(1, f1(CLBN[S.clb]) + "%", CGR); }
  if (S.page == CRZ) {
    float w = gw(); int opt = w >= 0 ? max(290, min(410, (int)lround((410 - (w - 55) * 1.6) / 10) * 10)) : 0;
    g.lR(1, "STEP TO"); g.R(1, "NONE"); g.lR(2, "OPT    MAX");
    g.R(2, opt ? "FL" + String(opt) + "  FL" + String(min(410, opt + 20)) : String("-----  -----"));
    g.lL(3, "TURB N1"); g.L(3, "88.5/88.5%"); float t = trip();
    g.lR(3, "FUEL AT " + (S.rte.dest.length() ? S.rte.dest : String("----"))); g.R(3, t >= 0 ? f1(S.fuel - t) : String("--.-"));
  }
  if (des) { g.lL(3, "SPD REST"); g.L(3, "240/10000"); g.lR(1, "AT");
    g.R(1, S.rte.dest.length() ? (S.rte.app.length() ? "RW" + S.rte.app.substring(3) : S.rte.dest) : String("-----")); }
  g.sep(); g.L(6, spdRef().length() ? "<ECON" : ""); g.R(6, "ENG OUT>");
}
static const char *kSpd(char s, int i, const String &sp) {
  if (s == 'L' && i == 6) { spdRef() = ""; return nullptr; }
  if (s == 'R' && i == 6) return NA;
  if (s == 'L' && i == 1 && S.page != DES) { if (!sp.length()) return nullptr; int a = parseAlt(sp); if (a < 1000 || a > 41000) return INV; S.crz = a; return ok(); }
  if (s == 'L' && i == 2) {
    if (!sp.length()) return nullptr;
    auto isK = [](const String &x) { return x.length() == 3 && allDigits(x); };
    auto isM = [](const String &x) { return x.length() == 4 && x[0] == '.' && allDigits(x, 1); };
    int sl = sp.indexOf('/'); bool good;
    if (sl < 0) good = isK(sp) || isM(sp);
    else { String a = sp.substring(0, sl), b = sp.substring(sl + 1); good = (isK(a) && isM(b)) || (isM(a) && isK(b)); }
    if (!good) return INV; spdRef() = sp; return ok();
  }
  return nullptr;
}

static void rMenu(G &g) {
  g.L(1, "<FMC"); g.put(2, 6, "<ACT>", CGR); g.L(2, "<ACARS"); g.L(3, "<DFDAU"); g.L(4, "<SAT");
  g.R(1, "EFIS CP>"); g.R(2, "EICAS CP>"); g.R(3, "KEY MAP>"); g.sep();
}
static const char *kMenu(char s, int i, const String &) {
  if (s == 'L' && i == 1) { go(S.last == MENU ? IDENT : S.last); return nullptr; }
  if (s == 'R' && i == 3) { keysBack = MENU; go(KEYS); return nullptr; }
  return NA;
}

static void rHold(G &g) {
  if (!S.rte.hasHold) { g.C(4, "NO HOLD IN ROUTE", CLAB, true); g.lL(6, "HOLD AT"); g.put(11, 9, "---------------", CDIM, true); g.L(6, BX(5)); return; }
  const Hold &h = S.rte.hold;
  g.lL(1, "FIX"); g.L(1, h.fix); g.lR(1, "SPD/TGT ALT"); g.R(1, "230/" + (S.crz > 0 ? fmtAlt(min(S.crz, 15000)) : String("-----")));
  g.lL(2, "QUAD/RADIAL"); g.L(2, "--/---`"); g.lR(2, "FIX ETA"); g.R(2, "----Z");
  g.lL(3, "INBD CRS/DIR"); g.L(3, p3(h.crs) + "`/" + String(h.dir) + " TURN"); g.lR(3, "EFC TIME"); g.R(3, "----Z");
  g.lL(4, "LEG TIME"); g.L(4, f1(h.time) + " MIN"); g.lR(4, "HOLD AVAIL"); g.R(4, "0+45");
  g.lL(5, "LEG DIST"); g.L(5, "--.-NM"); g.lR(5, "BEST SPEED"); g.R(5, "210KT");
  g.sep(); g.L(6, erasable() ? "<ERASE" : "<NEXT HOLD"); g.R(6, "EXIT HOLD>");
}
static const char *kHold(char s, int i, const String &sp) {
  Rte &r = S.rte;
  if (!r.hasHold) {
    if (s == 'L' && i == 6) {
      if (!sp.length()) return nullptr; if (!r.orig.length()) return INV; double la, lo; if (!look(sp, la, lo)) return NDB;
      int crs = 360; for (auto &p : legs()) if (p.id == sp) { crs = p.crs; break; }
      modR([&] { r.hasHold = true; r.hold = Hold(); r.hold.fix = sp; r.hold.crs = crs; }); return ok();
    }
    return nullptr;
  }
  if (i == 6) { if (s == 'L' && erasable()) { erase(); return nullptr; } return NA; }
  if (s == 'L' && i == 1 && sp == "DELETE") { modR([&] { r.hasHold = false; }); return ok(); }
  if (s == 'L' && i == 3) {
    if (!sp.length()) return nullptr; int sl = sp.indexOf('/'); String a = sl >= 0 ? sp.substring(0, sl) : sp, b = sl >= 0 ? sp.substring(sl + 1) : String("");
    if (a.length() && (a.length() != 3 || !allDigits(a) || a.toInt() > 360)) return INV;
    if (b.length() && b != "L" && b != "R") return INV; if (!a.length() && !b.length()) return INV;
    modR([&] { if (a.length()) r.hold.crs = a.toInt(); if (b.length()) r.hold.dir = b[0]; }); return ok();
  }
  if (s == 'L' && i == 4) { if (!sp.length()) return nullptr; float v; if (!isNum(sp, v) || v < 0.5f || v > 3) return INV; modR([&] { r.hold.time = v; }); return ok(); }
  return sp.length() ? INV : nullptr;
}

static void rFix(G &g) {
  g.lL(1, "FIX"); g.L(1, S.fix.length() ? S.fix : BX(5));
  double rla = 0, rlo = 0; bool hr = false;
  if (GPS.ok()) { rla = GPS.lat; rlo = GPS.lon; hr = true; } else if (S.irs) { rla = S.irsLat; rlo = S.irsLon; hr = true; } else if (auto a = apt(S.ref)) { rla = a->lat; rlo = a->lon; hr = true; }
  g.lR(1, "RAD/DIS FR"); double la, lo;
  if (S.fix.length() && hr && look(S.fix, la, lo)) { double d; int c; gc(la, lo, rla, rlo, d, c); g.R(1, p3(c) + "`/" + f1(d)); }
  else g.R(1, "---`/---");
  g.lL(2, "RAD/DIS"); g.L(2, "---/---"); g.lR(2, "ETA  DTG  ALT"); g.R(2, "----Z  ---  -----"); g.sep();
}
static const char *kFix(char s, int i, const String &sp) {
  if (s == 'L' && i == 1) { if (sp == "DELETE") { S.fix = ""; return ok(); } if (!sp.length()) return nullptr;
    double la, lo; if (!look(sp, la, lo)) return NDB; S.fix = sp; return ok(); }
  return nullptr;
}
static void rNav(G &g) {
  g.lL(1, "IDENT"); g.L(1, S.nav.length() ? S.nav : BX(5));
  double la, lo; const char *ty;
  if (S.nav.length() && look(S.nav, la, lo, &ty)) {
    String p = fmtPos(la, lo); int sp = p.indexOf(' ');
    g.lL(2, "LATITUDE"); g.L(2, p.substring(0, sp)); g.lR(2, "LONGITUDE"); g.R(2, p.substring(sp + 1));
    g.lL(3, "TYPE"); g.L(3, ty);
    if (auto a = apt(S.nav)) { g.lR(3, "ELEVATION"); g.R(3, String(a->elev) + "FT"); g.lL(4, "RUNWAYS");
      String rw; for (int j = 0; j < (int)a->rw.size(); j++) { if (j) rw += " "; rw += a->rw[j]; } g.L(4, rw, CWH, true); }
  }
  g.sep(); g.L(6, "<INDEX");
}
static const char *kNav(char s, int i, const String &sp) {
  if (i == 6 && s == 'L') { go(INDEX); return nullptr; }
  if (s == 'L' && i == 1) { if (!sp.length()) return nullptr; double la, lo; if (!look(sp, la, lo)) return NDB; S.nav = sp; return ok(); }
  return nullptr;
}
static const char *kNone(char, int, const String &) { return NA; }

typedef void (*RenderFn)(G &);
typedef const char *(*KeyFn)(char, int, const String &);
static RenderFn renderFn() {
  switch (S.page) {
    case IDENT: return rIdent; case INDEX: return rIndex; case POS: return rPos; case RTE: return rRte; case DA: return rDa;
    case DEP: return rDep; case ARR: return rArr; case LEGS: return rLegs; case PERF: return rPerf; case N1: return rN1;
    case TKO: return rTko; case APP: return rApp; case PROG: return rProg; case CLB: case CRZ: case DES: return rSpd;
    case MENU: return rMenu; case HOLD: return rHold; case FIX: return rFix; case NAV: return rNav; case FPL: return rFpl; case KEYS: return rKeys;
  }
  return rIdent;
}
static KeyFn keyFn() {
  switch (S.page) {
    case IDENT: return kIdent; case INDEX: return kIndex; case POS: return kPos; case RTE: return kRte; case DA: return kDa;
    case DEP: return kDep; case ARR: return kArr; case LEGS: return kLegs; case PERF: return kPerf; case N1: return kN1;
    case TKO: return kTko; case APP: return kApp; case PROG: return kProg; case CLB: case CRZ: case DES: return kSpd;
    case MENU: return kMenu; case HOLD: return kHold; case FIX: return kFix; case NAV: return kNav; case FPL: return kFpl; case KEYS: return kKeys;
  }
  return kNone;
}

// ---------------------------------------------------------------- drawing
static M5Canvas cv(&M5Cardputer.Display);
static const float ROWY[14] = {6, 15, 24.5, 34, 43.5, 53, 62.5, 72, 81.5, 91, 100.5, 110, 119.5, 130};

// 24 columns of FONT_CW px, centred; the side margins hold the (1)-(6) line-select markers
static const int XOFF = (240 - 24 * FONT_CW) / 2;
static int cellX(int col) { return XOFF + col * FONT_CW; }
static void drawChar(int x, float yc, char ch, uint16_t col, bool sm, uint16_t bg = CBG) {
  if (ch <= 32 || ch > 126) return;
  const uint8_t *F = sm ? FONT_S : FONT_L; const int h = sm ? FONT_S_H : FONT_L_H;
  const uint8_t *gl = F + (ch - 32) * (sm ? FONT_S_BYTES : FONT_L_BYTES);
  int y0 = (int)lroundf(yc - h / 2.0f);
  int r5 = col >> 11, g6 = (col >> 5) & 63, b5 = col & 31, br = bg >> 11, bgg = (bg >> 5) & 63, bb = bg & 31;
  for (int p = 0; p < FONT_CW * h; p++) {
    uint8_t a = (p & 1) ? (gl[p >> 1] & 15) : (gl[p >> 1] >> 4);
    if (!a) continue;
    int px = x + p % FONT_CW, py = y0 + p / FONT_CW; if (px < 0 || px >= 240 || py < 0 || py >= 135) continue;
    int r = br + (r5 - br) * a / 15, gg = bgg + (g6 - bgg) * a / 15, b = bb + (b5 - bb) * a / 15;
    cv.drawPixel(px, py, (uint16_t)((r << 11) | (gg << 5) | b));
  }
}

static void draw() {
  int n = pageCount(); if (S.sub >= n) S.sub = n - 1; if (S.sub < 0) S.sub = 0;
  G g; renderFn()(g);
  String t = title(), pg = String(S.sub + 1) + "/" + String(n);
  g.put(0, max(0, (21 - (int)t.length()) / 2), t); g.put(0, 24 - pg.length(), pg, CLAB, true);
  String sc = S.msg.length() ? S.msg : S.scratch; if (sc.length()) g.put(13, 0, sc);
  cv.fillSprite(CBG);
  for (int row = 0; row < 14; row++)
    for (auto &s : g.r[row])
      for (int j = 0; j < (int)s.t.length(); j++) { int col = s.col + j; if (col >= 0 && col < 24) drawChar(cellX(col), ROWY[row] + 0.5f, s.t[j], s.c, s.sm); }
  // line-select key markers (1)..(6) in both margins, beside each data line
  const uint16_t mk = RGB(96, 108, 100);
  for (int i = 1; i <= 6; i++) {
    float y = ROWY[2 * i] + 0.5f; char d = '0' + i;
    for (int cx : {XOFF / 2, 240 - XOFF / 2}) {
      drawChar(cx - 4 - 4, y, '(', mk, true); drawChar(cx - 4, y, d, CLAB, true); drawChar(cx - 4 + 4, y, ')', mk, true);
    }
  }
  if (S.msg.length()) cv.drawRect(XOFF - 1, 125, min(24 * FONT_CW + 2, (int)S.msg.length() * FONT_CW + 2), 10, RGB(80, 86, 82));
  // EXEC annunciator: lit tag at the right end of the scratchpad line
  if (S.exec && sc.length() <= 19) {
    const uint16_t lit = RGB(246, 243, 210), ink = RGB(30, 32, 26);
    cv.fillRoundRect(cellX(20) - 1, 126, 4 * FONT_CW + 2, 9, 2, lit);
    const char *e = "EXEC"; for (int j = 0; j < 4; j++) drawChar(cellX(20 + j), 130.5f, e[j], ink, true, lit);
  }
  cv.pushSprite(0, 0);
}

// ---------------------------------------------------------------- input
static void lsk(char side, int i) { S.msg = ""; const char *r = keyFn()(side, i, S.scratch); if (r) S.msg = r; }
static void ch(char c) { if (S.msg.length()) S.msg = ""; if (S.scratch == "DELETE") S.scratch = ""; if (S.scratch.length() < 24) S.scratch += c; }
static void clr(bool all) {
  if (S.msg.length()) S.msg = "";
  else if (all || S.scratch == "DELETE") S.scratch = "";
  else if (S.scratch.length()) S.scratch.remove(S.scratch.length() - 1);
}
static void delKey() { if (!S.scratch.length() && !S.msg.length()) S.scratch = "DELETE"; }
static void pm() {
  String &s = S.scratch;
  if (s.endsWith("-")) s.setCharAt(s.length() - 1, '+');
  else if (s.endsWith("+")) s.setCharAt(s.length() - 1, '-');
  else ch('-');
}
static void initRef() {
  int m = pfMissing();
  go(m == POS || m == RTE ? POS : m == PERF ? PERF : m == TKO ? TKO : APP);
}
static void fnKey(char c) {
  if (S.msg.startsWith("FPL LOADED")) S.msg = "";  // advisory, not an error: clear on page change
  switch (c) {
    case 'i': initRef(); break; case 'r': go(RTE); break; case 'c': go(CLB); break; case 'z': go(CRZ); break;
    case 'e': go(DES); break; case 'm': if (S.page != MENU) S.last = S.page; go(MENU); break;
    case 'l': go(LEGS); break; case 'd': go(DA); break; case 'h': go(HOLD); break; case 'p': go(PROG); break;
    case 'n': go(N1); break; case 'f': go(FIX); break; case 'x': execKey(); break;
    case 'g': go(POS, 2); break; case 'o': go(FPL); break;
    case 'k': if (S.page != KEYS) keysBack = S.page; go(KEYS); break;
    case '`': case '~': go(INDEX); break;  // fn+esc: home (INIT/REF INDEX) from anywhere
    case ',': { int n = pageCount(); S.sub = (S.sub - 1 + n) % n; break; }
    case '/': { int n = pageCount(); S.sub = (S.sub + 1) % n; break; }
    case ';': { int b = M5Cardputer.Display.getBrightness(); M5Cardputer.Display.setBrightness(min(255, b + 32)); break; }
    case '.': { int b = M5Cardputer.Display.getBrightness(); M5Cardputer.Display.setBrightness(max(16, b - 32)); break; }
  }
}
static void click() { M5Cardputer.Speaker.tone(4200, 6); }

static uint32_t delDown = 0; static bool delHeld = false, delLong = false;
static void handleKeys() {
  auto ks = M5Cardputer.Keyboard.keysState();
  bool fn = ks.fn, mod = ks.opt || ks.alt;
  if (ks.del) { if (fn) delKey(); else { clr(false); delDown = millis(); delHeld = true; delLong = false; } return; }
  if (ks.enter) { execKey(); return; }
  if (ks.tab) { fnKey('m'); return; }
  bool any = false;
  for (char c : ks.word) {
    any = true; char lc = tolower((unsigned char)c);
    if (mod) {
      const char *Lk = "123456", *Rk = "7890-=";
      const char *a = strchr(Lk, c), *b = strchr(Rk, c);
      if (a && c) lsk('L', a - Lk + 1); else if (b && c) lsk('R', b - Rk + 1);
    } else if (fn) fnKey(lc);
    else if (c == '-') pm();
    else if (c == ' ') ch(' ');
    else if (isalnum((unsigned char)c) || c == '.' || c == '/') ch(toupper((unsigned char)c));
  }
  if (!any && ks.space && !fn && !mod) ch(' ');
}

static void splash() {
  cv.fillSprite(CBG);
  const char *L[] = {"BOEING 737-800W", "FLIGHT MANAGEMENT", "COMPUTER", "FN+K  KEY MAP", "SELF TEST ... OK"};
  float y[] = {30, 50, 62, 82, 100};
  for (int i = 0; i < 5; i++) { String t = L[i]; int c0 = (24 - t.length()) / 2;
    for (int j = 0; j < (int)t.length(); j++) drawChar(cellX(c0 + j), y[i], t[j], i == 4 ? CGR : i == 3 ? CCY : CWH, i >= 1 && i <= 3); }
  cv.pushSprite(0, 0); delay(1100);
}

void setup() {
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  // newer M5GFX already rotates the Cardputer Adv panel; pick whichever rotation gives landscape
  M5Cardputer.Display.setRotation(1);
  if (M5Cardputer.Display.width() < M5Cardputer.Display.height()) M5Cardputer.Display.setRotation(0);
  M5Cardputer.Display.fillScreen(0x0000);
  M5Cardputer.Display.setBrightness(160);
  M5Cardputer.Speaker.setVolume(40);
  cv.setColorDepth(16);
  cv.createSprite(240, 135);
  initClock();
  splash();
  initDB();
  sdOk = sdBegin(); loadNavData(); scanFpl();
  gpsBegin();
  draw();
}

void loop() {
  M5Cardputer.update();
  static uint32_t lastTick = 0; bool dirty = false;
  if (M5Cardputer.Keyboard.isChange()) {
    if (M5Cardputer.Keyboard.isPressed()) { handleKeys(); click(); dirty = true; }
    else delHeld = false;
  }
  if (delHeld && !delLong && millis() - delDown > 600) {
    auto ks = M5Cardputer.Keyboard.keysState();
    if (M5Cardputer.Keyboard.isPressed() && ks.del) { delLong = true; clr(true); dirty = true; } else delHeld = false;
  }
  gpsPoll();
  if (millis() - lastTick > 1000) {
    lastTick = millis(); int before = S.rte.seq; seqTick(); if (S.rte.seq != before) dirty = true;
    if (S.page == POS || S.page == PROG || S.page == LEGS || S.page == FIX) dirty = true;
  }
  if (dirty) draw();
  delay(5);
}
