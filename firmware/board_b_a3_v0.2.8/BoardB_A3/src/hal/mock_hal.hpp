#pragma once
#include "hal.hpp"
#include "fixed_queue.hpp"
#include <algorithm>
#include <cmath>
#ifndef ARDUINO
#include <vector>
#endif
namespace a3 {
// Phase 5 host-only HAL. No Arduino, GPIO, PWM peripheral or physical I/O exists.
class MockHal final:public Hal {
    double frac=0;u32 sample_elapsed=0;
    std::int64_t counts=0;
    bool bench_fixed_model=false;
    FixedQueue<u8,512> rx;
public:
    u32 now=0;
    Ops edges{}, late_edges{};
    Safety safety{}, late_safety{};
    bool init_ok=true, enable_fail=false, disable_fail=false, tx_blocked=false, tx_fail=false;
    bool rx_overflow=false, enabled=false, fail_next_enable=false, fail_next_disable=false;
    u16 duty=0;
    double plant_rpm=0, voltage=6000, current_override=0, rpm_override=0;
    bool force_current=false, force_rpm=false;
    Status encoder_status=Status::OK, supply_status=Status::OK;
    unsigned enable_calls=0, disable_calls=0, send_drops=0;
    #ifdef ARDUINO
    FixedLog<Sent,16> sent; // drained by the on-board Mock Peer each scan
#else
    std::vector<Sent> sent; // bounded host test capture
#endif
    u32 clock_ms()const override{return now;}
    bool is_mock()const override{return true;}
    bool motion_permitted()const override{return true;}
    bool initialized()const override{return init_ok;}
    bool hardware_fault()const override{return enable_fail||disable_fail;}
    Safety safety_state()const override{return safety;}
    double counts_per_rev()const override{return 840;}
    int direction_sign()const override{return 1;}
    bool overflow_pending()const override{return rx_overflow;}
    bool tx_inflight()const override{return false;}
    bool poll_late_stop() override{bool stop=late_edges.stop||edges.stop;take_late();return stop;}
    // Approximate SIMULATED model only, anchored to A1's reported 450/600 data.
    void use_bench_fixed_model(){bench_fixed_model=true;}
    double demand_rpm()const{
        if(!enabled)return 0;
        if(!bench_fixed_model)return 500.0*duty/1000.0;
        if(duty<=450)return 209.0*duty/450.0;
        return 209.0+(double(duty)-450.0)*(287.0-209.0)/150.0;
    }
    void elapse(u32 ms){
        now+=ms;
        // Simple first-order simulated plant, not identified from real hardware.
        double demand=demand_rpm();
        plant_rpm=demand+(plant_rpm-demand)*std::exp(-double(ms)/180.0);
        if(force_rpm)plant_rpm=rpm_override;
        double q=plant_rpm*counts_per_rev()*double(ms)/60000.0+frac;
        // Extreme synthetic input is rejected by the encoder action.
        if(!std::isfinite(q)||std::abs(q)>1e8){counts=-1;frac=0;}
        else {auto n=static_cast<std::int64_t>(q);counts+=n;frac=q-double(n);}
        sample_elapsed+=ms;
    }
    EncoderObs encoder() override{
        if(encoder_status!=Status::OK)return {encoder_status,0,0,now};
        if(sample_elapsed<20)return {Status::SKIP,0,0,now};
        EncoderObs out{Status::OK,0,sample_elapsed,now};
        if(counts<0||counts>INT32_MAX)out.status=Status::ERROR;
        else out.delta=static_cast<std::int32_t>(counts);
        counts=0;sample_elapsed=0;return out;
    }
    SupplyObs supply() override {
        // Nothing here is a physical sensor measurement.
        double synthetic=enabled?(bench_fixed_model?(duty<=450?17.0*duty/450.0:17.0+7.0*(duty-450.0)/150.0):50+0.4*duty):0;
        return {supply_status,force_current?current_override:synthetic,voltage,now};
    }
    Ops take_edges() override{Ops e=edges;edges={};return e;}
    // Called only at final A324. Deferred STOP must be visible again next snapshot.
    Safety take_late(){
        Safety s=late_safety;late_safety={};
        if(late_edges.stop)edges.stop=true;
        if(late_edges.start)edges.start=true;
        if(late_edges.reset)edges.reset=true;
        late_edges={};
        if(s.hard)safety.hard=true;
        if(s.cutoff)safety.cutoff=true;
        if(s.overrun)safety.overrun=true;
        return s;
    }
    Status apply(bool en,u16 d) override{
        if(en){++enable_calls;if(enable_fail||fail_next_enable){fail_next_enable=false;return Status::ERROR;}enabled=true;duty=d;}
        else {++disable_calls;if(disable_fail||fail_next_disable){fail_next_disable=false;return Status::ERROR;}enabled=false;duty=0;}
        return Status::OK;
    }
    void inject(mg1::Frame const& f){
        for(std::size_t i=0;i<f.size && i<f.bytes.size();++i){
            if(rx.size()==512){rx_overflow=true;break;}rx.push_back(f.bytes[i]);
        }
    }
    bool rx_pending() const {return !rx.empty();}
    bool recv(u8& b) override{if(rx.empty())return false;b=rx.front();rx.pop_front();return true;}
    bool take_overflow() override{bool b=rx_overflow;rx_overflow=false;if(b)rx.clear();return b;}
    Status transmit(mg1::Frame const& f) override{
        if(tx_fail)return Status::ERROR;
        if(tx_blocked)return Status::PENDING; // no bytes started in this Mock implementation
        #ifdef ARDUINO
        if(!sent.push_back({f,now}))++send_drops;
#else
        if(sent.size()<8192)sent.push_back({f,now});else ++send_drops;
#endif
        return Status::OK; // logical mock completion
    }
};
}
