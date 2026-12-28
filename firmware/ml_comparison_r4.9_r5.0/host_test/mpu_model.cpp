// MPU6050 FIFO model for host tests: 1 kHz accel-only FIFO fed from a recorded raw int16 stream,
// 1024-byte FIFO, burst reads pop bytes, empty FIFO reads return 0xFF without popping.
// Fault injection: lose one byte inside a FIFO burst (extra pop), duplicate one byte (missed pop),
// misread FIFO_COUNT (bit flip), failed transaction.
// R4.5c2 additions: register file with read-back (PWR_MGMT_1 device reset, USER_CTRL self-clearing FIFO_RESET),
// timed faults: every write fails [wf_t, wf_t+wf_d), writes ACKed but ignored [ro_t, ro_t+ro_d),
// whole bus dead [out_t, out_t+out_d), WHO_AM_I reads 0x00 [who_t, who_t+who_d), one FIFO_COUNT bit flip at kick_t.
#include "fake/Wire.h"
#include <deque>
#include <random>
#include <cstdio>
#include <cstring>
#include <cstdlib>
TwoWire Wire;
namespace sim {
uint64_t now_us = 0;
std::vector<int16_t> src;          // x,y,z interleaved
size_t src_pos = 0;                // next frame index
uint64_t next_sample_us = 0; double period_us = 1e6/1000.5;
std::deque<uint8_t> fifo; bool fifo_en=false, ovf=false;
uint8_t reg_ptr=0;
uint8_t regs[128]={0};
double wf_t=-1,wf_d=0, ro_t=-1,ro_d=0, out_t=-1,out_d=0, who_t=-1,who_d=0, kick_t=-1; int kicked=0;
uint64_t n_wf=0,n_ro=0,n_out=0,n_who=0;
static bool in(double t,double d){ double s=now_us/1e6; return t>=0 && s>=t && s<t+d; }
double p_pop=0, p_dup=0, p_cnt=0, p_fail=0; std::mt19937 rng(getenv("SEED")?atoi(getenv("SEED")):1234);
uint64_t n_pop=0, n_dup=0, n_cnt=0, n_fail=0;
std::vector<size_t> frame_of_byte; // not used
double u() { return std::uniform_real_distribution<double>(0,1)(rng); }
void produce() {
    while (next_sample_us <= now_us) {
        if (fifo_en) {
            if (fifo.size() + 6 > 1024) { ovf = true; for (int i=0;i<6;++i) fifo.pop_front(); }
            for (int a=0;a<3;++a) { int16_t v = src[(src_pos%(src.size()/3))*3+a]; fifo.push_back(uint8_t(uint16_t(v)>>8)); fifo.push_back(uint8_t(v)); }
            ++src_pos;
        }
        next_sample_us += (uint64_t)period_us; if ((next_sample_us % 2)==0) next_sample_us += 0; // ~1000 Hz
    }
}
void advance(uint64_t us) { now_us += us; produce(); }
}
using namespace sim;
uint8_t TwoWire::endTransmission(bool) {
    advance(40 + (tx_.size()+1)*9*1000000ull/hz_);
    if (in(out_t,out_d)) { ++n_out; return 2; }
    if (p_fail && u() < p_fail) { ++n_fail; return 2; }
    if (tx_.size() >= 2 && in(wf_t,wf_d)) { ++n_wf; return 2; }
    if (tx_.size() >= 1) reg_ptr = tx_[0];
    if (tx_.size() >= 2) {
        if (in(ro_t,ro_d)) { ++n_ro; return 0; }               // ACKed, not applied
        uint8_t v = tx_[1];
        if (reg_ptr == 0x6B && (v & 0x80)) { memset(regs,0,sizeof regs); regs[0x6B]=0x40; fifo_en=false; fifo.clear(); ovf=false; return 0; }
        regs[reg_ptr] = v;
        if (reg_ptr == 0x6A) { if (v & 0x04) { fifo.clear(); ovf=false; } regs[0x6A] = v & ~0x05; }
        if (reg_ptr == 0x23) fifo_en = (v & 0x08) != 0;
    }
    return 0;
}
size_t TwoWire::requestFrom(int, int n) {
    advance(40 + (n+1)*9*1000000ull/hz_);
    rx_.clear(); pos_ = 0;
    if (in(out_t,out_d)) { ++n_out; return 0; }
    if (p_fail && u() < p_fail) { ++n_fail; return 0; }
    if (reg_ptr == 0x75) { if (in(who_t,who_d)) { ++n_who; rx_.push_back(0x00); } else rx_.push_back(0x68); }
    else if (reg_ptr == 0x72) {
        uint16_t c = fifo.size();
        if (kick_t>=0 && kicked<2 && now_us/1e6>=kick_t) { ++kicked; c ^= 1; ++n_cnt; }   // twice: survives the 300 us re-read
        else if (p_cnt && u() < p_cnt) { ++n_cnt; c ^= uint16_t(1u << (std::uniform_int_distribution<int>(0,9)(rng))); }
        rx_.push_back(c>>8); rx_.push_back(c&0xFF);
    } else if (reg_ptr == 0x3A) { rx_.push_back(ovf?0x10:0); ovf=false; }
    else if (reg_ptr == 0x74) {
        int lose_at = (p_pop && u() < p_pop) ? std::uniform_int_distribution<int>(0,n-1)(rng) : -1;
        int dup_at  = (lose_at<0 && p_dup && u() < p_dup) ? std::uniform_int_distribution<int>(0,n-1)(rng) : -1;
        for (int i=0;i<n;++i) {
            if (i == lose_at && !fifo.empty()) { fifo.pop_front(); ++n_pop; }   // glitch: one byte clocked out and lost
            uint8_t b = 0xFF;
            if (!fifo.empty()) { b = fifo.front(); if (i != dup_at) fifo.pop_front(); else ++n_dup; }
            rx_.push_back(b);
        }
    } else for (int i=0;i<n;++i) rx_.push_back(regs[(reg_ptr+i)&127]);
    return rx_.size();
}
