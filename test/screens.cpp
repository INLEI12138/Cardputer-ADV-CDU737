// Host-side test: runs the firmware logic with a fake display/GPS/SD and writes screenshots.
// g++ -std=c++17 -Ishim -I../src -include shim/M5Cardputer.h screens.cpp -o screens && SDROOT=../examples ./screens out/
#include "../src/main.cpp"
#include <string>
static std::string OUT = "./";
static void dump(const char *name) {
  std::string fn = OUT + name + ".ppm"; FILE *f = fopen(fn.c_str(), "wb"); fprintf(f, "P6 240 135 255\n");
  for (auto &r : FB) for (auto p : r) { unsigned char c[3] = {(unsigned char)((p >> 11) << 3), (unsigned char)(((p >> 5) & 63) << 2), (unsigned char)((p & 31) << 3)}; fwrite(c, 1, 3, f); }
  fclose(f);
}
static void shot(const char *name) { draw(); dump(name); }
static void type(const char *t) { for (; *t; t++) ch(*t); }
static void L(int i) { lsk('L', i); }
static void R(int i) { lsk('R', i); }
static void nmea(const char *body) {
  unsigned char cs = 0; for (const char *p = body; *p; p++) cs ^= *p;
  char line[200]; snprintf(line, 200, "$%s*%02X\r\n", body, cs); for (char *p = line; *p; p++) gpsFeed(*p);
}
static void fixAt(double lat, double lon, double kt, double trk, int altm) {
  auto dm = [](double v, int w) { double a = fabs(v); int d = (int)a; char o[20]; snprintf(o, 20, "%0*d%07.4f", w, d, (a - d) * 60); return std::string(o); };
  char b[160];
  snprintf(b, 160, "GPRMC,183015.00,A,%s,%c,%s,%c,%.1f,%.1f,051226,,,A", dm(lat, 2).c_str(), lat >= 0 ? 'N' : 'S', dm(lon, 3).c_str(), lon >= 0 ? 'E' : 'W', kt, trk); nmea(b);
  snprintf(b, 160, "GNGGA,183015.00,%s,%c,%s,%c,1,10,0.8,%d.0,M,-33.0,M,,", dm(lat, 2).c_str(), lat >= 0 ? 'N' : 'S', dm(lon, 3).c_str(), lon >= 0 ? 'E' : 'W', altm); nmea(b);
  nmea("GPGSV,3,1,11,01,40,083,46,02,17,308,41,12,07,344,39,14,22,228,45");
  nmea("BDGSV,2,1,08,01,40,083,46,02,17,308,41,12,07,344,39,14,22,228,45");
  fakeMillis += 1000;
}
static int fails = 0;
static void expect(bool c, const char *what) { if (!c) { printf("FAIL: %s\n", what); fails++; } }
int main(int argc, char **argv) {
  if (argc > 1) OUT = argv[1];
  initClock(); initDB(); sdOk = sdBegin(); loadNavData(); scanFpl();
  expect(sdOk && FPLS.size() == 3, "SD scan finds 3 flight plans");
  expect(userNav == 2, "navdata.txt loads 2 entries");
  splash(); dump("00_splash"); shot("01_ident");
  fixAt(40.6413, -73.7781, 0, 0, 4);
  R(6); type("KJFK"); L(2); R(1); R(4); shot("02_pos_init");
  expect(S.irs, "IRS set from GPS position");
  S.sub = 2; shot("03_gps_status");
  fnKey('o'); shot("04_fpl_import");
  L(1); shot("05_rte_loaded");  // JFKBOS.fpl
  expect(S.rte.orig == "KJFK" && S.rte.dest == "KBOS" && S.rte.wps.size() == 2, "Garmin FPL import");
  type("31L"); L(3); R(6); execKey(); expect(S.act, "route activated");
  fnKey('l'); shot("06_legs");
  fnKey('i'); type("58.5"); L(3); type("2.4"); L(4); type("30"); L(5); type("FL240"); R(1); shot("07_perf_init");
  expect(perfOK(), "perf init complete");
  R(6); type("40"); L(1); R(6); type("5"); L(1); type("22"); L(3); R(1); R(2); R(3); shot("08_takeoff_ref");
  expect(pfMissing() < 0, "preflight complete");
  // fly: takeoff roll, then toward BDR
  fixAt(40.65, -73.80, 140, 310, 5); seqTick(); fixAt(40.90, -73.50, 300, 45, 2500); seqTick();
  fnKey('l'); shot("09_legs_airborne"); fnKey('p'); shot("10_prog");
  expect(S.rte.seq == 1, "runway leg sequenced on takeoff");
  fixAt(41.16, -73.12, 320, 45, 4000); seqTick(); fixAt(41.25, -73.00, 320, 45, 4200); seqTick();
  expect(S.rte.seq == 2, "BDR sequenced when passed");
  fnKey('l'); type("PUT"); L(1); shot("11_direct_to"); execKey();
  expect(S.rte.wps[S.rte.seq - 1] == "PUT", "direct-to PUT");
  // text route with an airway that is skipped, X-Plane FMS with user waypoint
  fnKey('o'); L(2); expect(S.msg == "1 WPT NOT IN DATA BASE", "text route skips airway"); execKey();
  fnKey('o'); L(3); expect(S.rte.orig == "KSFO" && S.rte.rwy == "28R" && S.rte.wps.size() == 5, "X-Plane FMS import"); execKey();
  fnKey('k'); shot("12_key_map");
  fnKey('`'); expect(S.page == INDEX, "fn+esc goes home"); shot("13_index");
  printf(fails ? "%d FAILED\n" : "all checks passed\n", fails);
  return fails != 0;
}
