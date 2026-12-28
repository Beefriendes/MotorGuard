#pragma once
#include "../datapath/mg1.hpp"
#include <cstdint>
namespace a3 {
using mg1::u8; using mg1::u16; using mg1::u32;
inline u32 age(u32 now,u32 then){return now-then;}
inline bool newer(u32 n,u32 o){return age(n,o)>0 && age(n,o)<0x80000000u;}
enum class Status {OK,SKIP,PENDING,ERROR,TIMEOUT};
struct EncoderObs {Status status=Status::PENDING;std::int32_t delta=0;u32 elapsed_ms=0,sample_ms=0;};
struct SupplyObs {Status status=Status::PENDING;double ma=0,mv=0;u32 sample_ms=0;};
struct Ops {bool start=false,stop=false,reset=false;};
struct Safety {bool hard=false,cutoff=false,overrun=false;};
struct Sent {mg1::Frame frame;u32 completed_ms;};
class Hal {
public:
    virtual ~Hal()=default;
    virtual u32 clock_ms()const=0;
    virtual bool is_mock()const=0;
    virtual bool motion_permitted()const=0;
    virtual bool initialized()const=0;
    virtual bool hardware_fault()const=0;
    virtual Safety safety_state()const=0;
    virtual double counts_per_rev()const=0; // 0 means NOT calibrated
    virtual int direction_sign()const=0; // 0 means NOT characterized
    virtual EncoderObs encoder()=0;
    virtual SupplyObs supply()=0;
    virtual Ops take_edges()=0;
    virtual bool poll_late_stop()=0; // may latch safety/STOP for next scan
    virtual Status apply(bool en,u16 duty)=0;
    virtual bool recv(u8& b)=0;
    virtual bool overflow_pending()const=0;
    virtual bool take_overflow()=0;
    virtual bool tx_inflight()const=0;
    // PENDING may be started; same immutable frame must be polled until terminal
    virtual Status transmit(mg1::Frame const& f)=0;
};
}
