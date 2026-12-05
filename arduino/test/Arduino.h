// Bilgisayarda test icin sahte (mock) Arduino kutuphanesi.
#pragma once
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <string>
#include <deque>
#include <map>

#define A0 14
#define A1 15
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2

namespace sahte {
extern unsigned long zaman;
extern std::map<int, int> analog;
extern std::map<int, int> dijital_giris;
extern std::map<int, int> pwm;
extern std::map<int, int> dijital_cikis;
extern int ton;  // 0 = sessiz
}

inline unsigned long millis() { return sahte::zaman; }
inline int analogRead(int pin) { return sahte::analog[pin]; }
inline int digitalRead(int pin) {
  return sahte::dijital_giris.count(pin) ? sahte::dijital_giris[pin] : HIGH;
}
inline void digitalWrite(int pin, int v) { sahte::dijital_cikis[pin] = v; }
inline void analogWrite(int pin, int v) { sahte::pwm[pin] = v; }
inline void pinMode(int, int) {}
inline void tone(int, int f) { sahte::ton = f; }
inline void noTone(int) { sahte::ton = 0; }

struct SahteSeri {
  std::deque<char> gelen;
  std::string giden;
  void begin(long) {}
  int available() { return (int)gelen.size(); }
  int read() {
    if (gelen.empty()) return -1;
    char c = gelen.front();
    gelen.pop_front();
    return c;
  }
  void print(const char *s) { giden += s; }
  void print(int v) { giden += std::to_string(v); }
  void print(unsigned long v) { giden += std::to_string(v); }
  void println(const char *s) { giden += s; giden += "\n"; }
  void println(int v) { giden += std::to_string(v) + "\n"; }
  void println(unsigned long v) { giden += std::to_string(v) + "\n"; }
  void yaz(const std::string &s) { for (char c : s) gelen.push_back(c); }
};
extern SahteSeri Serial;
