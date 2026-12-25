#pragma once
#include <cstdint>
#include <cstring>
inline struct WireStub {
  int inputs[3] = {1000, 1500, 2000};
  bool pcaMissing = false, adcMissing = false;
  uint8_t out[32], data[256], rx[32], cfg[2], addr, reg;
  int n, idx;
  void begin() {}
  void setWireTimeout(int,bool) {}
  void clearWireTimeoutFlag() {}
  bool getWireTimeoutFlag() { return false; }
  void beginTransmission(uint8_t dev) { addr=dev; n=0; }
  void write(uint8_t v) { out[n++]=v; }
  void write(const uint8_t *p, uint8_t count) { while (count--) write(*p++); }
  uint8_t endTransmission() {
    if ((addr==0x40 && pcaMissing) || (addr==0x48 && adcMissing)) return 2;
    reg=out[0];
    if (n==1) return 0;
    if (addr==0x40) {
      if (reg==0xFD) {
        for (int i=0;i<16;++i) data[9+4*i]=out[1];
      } else std::memcpy(data+reg, out+1, n-1);
    } else if (addr==0x48 && reg==1) std::memcpy(cfg, out+1, 2);
    else return 2;
    return 0;
  }
  uint8_t requestFrom(uint8_t dev, uint8_t count) {
    idx=0;
    if (dev==0x40) std::memcpy(rx, data+reg, count);
    else if (reg==1) std::memcpy(rx, cfg, 2);
    else {
      const int mv=inputs[(cfg[0]>>4)&3];
      int raw=(mv*16 + 1)/3;
      rx[0]=raw>>8; rx[1]=raw;
    }
    return count;
  }
  uint8_t read() { return rx[idx++]; }
} Wire;
