#pragma once
// In-memory hardware for the native build only. Arduino IDE ignores tests/.
#include <cstdint>
#include <iostream>
#include <string>
#define _BV(n) (1u << (n))
#define F(s) (s)
const int OUTPUT=1, INPUT_PULLUP=2, CHANGE=3, HIGH=1, LOW=0, A1=15;
inline uint32_t timeMs;
inline uint8_t PIND, PINB, PINC;
inline int pins[20];
inline unsigned long millis() { return timeMs; }
inline void delayMicroseconds(int) {}
inline void pinMode(int,int) {}
inline void analogWrite(int p,int v) { pins[p]=v; }
inline void digitalWrite(int p,int v) { pins[p]=v; }
inline int digitalPinToInterrupt(int p) { return p; }
inline void attachInterrupt(int,void (*)(),int) {}
inline struct SerialStub {
  std::string in;
  void begin(int) {}
  bool available() { return !in.empty(); }
  char read() { char c=in.at(0); in.erase(0,1); return c; }
  template<typename T> void print(T x) { std::cout << x; }
  template<typename T> void println(T x) { std::cout << x << std::endl; }
} Serial;
