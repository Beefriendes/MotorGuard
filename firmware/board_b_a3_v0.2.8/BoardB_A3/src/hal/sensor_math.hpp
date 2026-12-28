#pragma once
#include "hal.hpp"
#include <limits>
namespace a3 {
inline std::int64_t signed_delta(u32 n,u32 o){
    u32 d=n-o;return d<=0x7fffffffu?std::int64_t(d):std::int64_t(d)-0x100000000LL;
}
struct Quadrature {
    u32 total=0,illegal=0;u8 prior=0;
    void reset(u8 state){total=illegal=0;prior=state&3;}
    inline void observe(u8 state){
        state&=3;u8 d=state^prior;
        if(d==3)++illegal;
        else if(d!=0){if(((prior>>1)^(state&1))&1)++total;else --total;}
        prior=state;
    }
};
inline SupplyObs ina219_decode(u16 bus,u16 shunt,u32 sample_ms){
    if(!(bus&2))return {Status::PENDING,0,0,sample_ms};
    if(bus&1)return {Status::ERROR,0,0,sample_ms};
    std::int32_t n=shunt<=0x7fff?shunt:std::int32_t(shunt)-65536;
    // SEN0291 nominal 10 mOhm, INA219 shunt LSB 10 uV: 1 mA/count.
    // Not calibrated; reject outside the identified module measurement range.
    double mv=double(bus>>3)*4.0;
    if(n < -8000 || n > 8000 || mv>26000)return {Status::ERROR,0,0,sample_ms};
    return {Status::OK,double(n),mv,sample_ms};
}
}
