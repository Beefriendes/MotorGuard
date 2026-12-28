#pragma once
#include "Arduino.h"
#include <vector>
class TwoWire {
public:
    bool begin(int, int) { return true; }
    void setClock(uint32_t hz) { hz_ = hz; }
    void beginTransmission(int addr) { addr_ = addr; tx_.clear(); }
    size_t write(uint8_t b) { tx_.push_back(b); return 1; }
    uint8_t endTransmission(bool stop = true);
    size_t requestFrom(int addr, int n);
    int read() { return pos_ < rx_.size() ? rx_[pos_++] : -1; }
    uint32_t hz_ = 100000;
private:
    int addr_ = 0; std::vector<uint8_t> tx_, rx_; size_t pos_ = 0;
};
extern TwoWire Wire;
