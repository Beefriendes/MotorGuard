#pragma once
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <vector>
#include <deque>
#include <cstdlib>
namespace sim { extern uint64_t now_us; void advance(uint64_t us); }
inline uint32_t micros() { return (uint32_t)sim::now_us; }
inline uint32_t millis() { return (uint32_t)(sim::now_us/1000); }
inline void delay(uint32_t ms) { sim::advance((uint64_t)ms*1000); }
inline void delayMicroseconds(uint32_t us) { sim::advance(us); }
#define SERIAL_8N1 0x800001c
// Host serial: TX bandwidth limited by baud (10 bits/byte), 128-byte hardware FIFO like ESP32 UART.
class HardwareSerial {
public:
    void begin(unsigned long baud, uint32_t = 0, int = -1, int = -1) { baud_ = baud; if (baud == 500000 && getenv("USB_BAUD")) baud_ = strtoul(getenv("USB_BAUD"), nullptr, 10); last_us_ = sim::now_us; }
    void setRxBufferSize(size_t) {}
    int available() { return (int)rx.size(); }
    int read() { if (rx.empty()) return -1; int v = rx.front(); rx.pop_front(); return v; }
#ifdef FAKE_TXBUF
    size_t setTxBufferSize(size_t n) { cap_ = 128 + n; return n; }   // interrupt-driven: drains by time, not by loop()
#endif
    int availableForWrite() { drain(); return int(cap_ - fifo_); }
    size_t write(const uint8_t* p, size_t n) { drain(); size_t k = n < cap_ - fifo_ ? n : cap_ - fifo_; tx.insert(tx.end(), p, p + k); fifo_ += k; return k; }
    std::deque<uint8_t> rx; std::vector<uint8_t> tx;
    unsigned long baud_ = 115200;
private:
    void drain() { uint64_t dt = sim::now_us - last_us_; size_t can = size_t(dt * baud_ / 10 / 1000000); if (can) { fifo_ = can >= fifo_ ? 0 : fifo_ - can; last_us_ = sim::now_us; } }
    size_t fifo_ = 0, cap_ = 128; uint64_t last_us_ = 0;
};
extern HardwareSerial Serial, Serial1;
