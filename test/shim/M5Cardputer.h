// host-side shim for testing the CDU logic and rendering
#pragma once
#define HOST 1
#include <string>
#include <vector>
#include <cstring>
#include <cmath>
#include <cstdlib>
#include <cctype>
#include <cstdint>
#include <algorithm>
#include <cstdio>
using std::max; using std::min;
class String {
 public:
  std::string s;
  String() {}
  String(const char *c) : s(c ? c : "") {}
  String(const std::string &x) : s(x) {}
  String(char c) : s(1, c) {}
  String(int v) : s(std::to_string(v)) {}
  String(unsigned v) : s(std::to_string(v)) {}
  String(long v) : s(std::to_string(v)) {}
  String(unsigned long v) : s(std::to_string(v)) {}
  String(double v, int d = 2) { char b[64]; snprintf(b, 64, "%.*f", d, v); s = b; }
  String(float v, int d = 2) : String((double)v, d) {}
  unsigned length() const { return s.size(); }
  String substring(unsigned a, unsigned b = (unsigned)-1) const { if (a > s.size()) return String(); b = std::min<unsigned>(b, s.size()); return s.substr(a, b - a); }
  int indexOf(char c) const { auto p = s.find(c); return p == std::string::npos ? -1 : (int)p; }
  int indexOf(const String &x, unsigned from = 0) const { auto p = s.find(x.s, from); return p == std::string::npos ? -1 : (int)p; }
  int indexOf(const char *x, unsigned from = 0) const { return indexOf(String(x), from); }
  void reserve(unsigned) {}
  int lastIndexOf(char c) const { auto p = s.rfind(c); return p == std::string::npos ? -1 : (int)p; }
  bool startsWith(const String &x) const { return s.rfind(x.s, 0) == 0; }
  bool endsWith(const String &x) const { return s.size() >= x.s.size() && s.compare(s.size() - x.s.size(), x.s.size(), x.s) == 0; }
  long toInt() const { return atol(s.c_str()); }
  float toFloat() const { return atof(s.c_str()); }
  void remove(unsigned i) { s.erase(i); }
  void setCharAt(unsigned i, char c) { s[i] = c; }
  char operator[](unsigned i) const { return s[i]; }
  const char *c_str() const { return s.c_str(); }
  std::string::const_iterator begin() const { return s.begin(); }
  std::string::const_iterator end() const { return s.end(); }
  String &operator+=(const String &o) { s += o.s; return *this; }
  String &operator+=(char c) { s += c; return *this; }
  bool operator==(const String &o) const { return s == o.s; }
  bool operator==(const char *o) const { return s == o; }
  bool operator!=(const String &o) const { return s != o.s; }
  bool operator!=(const char *o) const { return s != o; }
  bool operator<(const String &o) const { return s < o.s; }
};
inline String operator+(const String &a, const String &b) { return String(a.s + b.s); }
inline String operator+(const String &a, const char *b) { return String(a.s + b); }
inline String operator+(const char *a, const String &b) { return String(a + b.s); }
inline String operator+(const String &a, char b) { return String(a.s + b); }
static uint32_t fakeMillis = 0;
inline uint32_t millis() { return fakeMillis; }
inline void delay(int) {}
struct KS { bool fn = 0, opt = 0, alt = 0, del = 0, enter = 0, tab = 0, space = 0; std::vector<char> word; };
static uint16_t FB[135][240];
struct Disp { int b = 128; int width() { return 240; } int height() { return 135; } void fillScreen(uint16_t) {} void setRotation(int) {} void setBrightness(int v) { b = v; } int getBrightness() { return b; } };
struct Kb { KS ks; bool isChange() { return false; } bool isPressed() { return false; } KS keysState() { return ks; } };
struct Spk { void tone(int, int) {} void setVolume(int) {} };
struct M5C { Disp Display; Kb Keyboard; Spk Speaker; void begin(int, bool) {} void update() {} };
static M5C M5Cardputer;
struct { int config() { return 0; } } M5;
struct M5Canvas {
  M5Canvas(Disp *) {}
  void setColorDepth(int) {} void createSprite(int, int) {}
  void fillSprite(uint16_t c) { for (auto &r : FB) for (auto &p : r) p = c; }
  void drawPixel(int x, int y, uint16_t c) { if (x >= 0 && x < 240 && y >= 0 && y < 135) FB[y][x] = c; }
  void fillRect(int x, int y, int w, int h, uint16_t c) { for (int j = y; j < y + h; j++) for (int i = x; i < x + w; i++) drawPixel(i, j, c); }
  void drawRect(int x, int y, int w, int h, uint16_t c) { for (int i = x; i < x + w; i++) { drawPixel(i, y, c); drawPixel(i, y + h - 1, c); } for (int j = y; j < y + h; j++) { drawPixel(x, j, c); drawPixel(x + w - 1, j, c); } }
  void fillRoundRect(int x, int y, int w, int h, int, uint16_t c) { fillRect(x, y, w, h, c); }
  void pushSprite(int, int) {}
};
