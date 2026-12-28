#pragma once
#ifdef ARDUINO
#include "esp32_hal.hpp"
#include "mock_hal.hpp"
namespace a3 {
// Logical Motor = simulation, Communication = actual UART1.
// No simulated frames are sent to the internal mock RX or sourced from a local peer.
// Physical GPIO commands can ONLY be disable; commissioning gate is unchanged.
class MockMotorRealUartHal final : public Hal {
    MockHal plant;
    Esp32Hal uart;
    bool started=false;
public:
    void use_bench_fixed_model(){plant.use_bench_fixed_model();}
    bool begin(){
        started=uart.begin_uart_only();
        plant.now=uart.clock_ms();
        plant.init_ok=started;
        return started;
    }
    void service(u32 scan_gap_ms){
        uart.service(scan_gap_ms);
        if(scan_gap_ms>50&&plant.enabled)plant.safety.overrun=true;
        plant.elapse(age(uart.clock_ms(),plant.now));
    }
    void request(Ops e){
        plant.edges.start|=e.start;plant.edges.stop|=e.stop;plant.edges.reset|=e.reset;
    }
    bool mock_enabled() const {return plant.enabled;}
    u32 clock_ms() const override {return plant.clock_ms();}
    bool is_mock() const override {return true;}
    bool motion_permitted() const override {
        // This authorizes ONLY the software plant; never the real H-bridge.
        return started&&plant.motion_permitted()&&!hardware_fault();
    }
    bool initialized() const override {return started&&uart.initialized();}
    bool hardware_fault() const override {return uart.hardware_fault()||plant.hardware_fault();}
    Safety safety_state() const override {
        auto a=plant.safety_state(),b=uart.safety_state();
        return {a.hard||b.hard,a.cutoff||b.cutoff,a.overrun||b.overrun};
    }
    double counts_per_rev() const override {return plant.counts_per_rev();}
    int direction_sign() const override {return plant.direction_sign();}
    EncoderObs encoder() override {return plant.encoder();}
    SupplyObs supply() override {return plant.supply();}
    Ops take_edges() override {return plant.take_edges();}
    bool poll_late_stop() override {
        // Poll UART errors too, but not the Real-only physical button path.
        uart.service(0);
        return plant.poll_late_stop();
    }
    Status apply(bool en,u16 duty) override {
        // Explicit force-disable of the private physical adapter on EVERY action.
        // Never forward en or duty to it, including on faults or reset.
        Status low=uart.apply(false,0);
        if(low!=Status::OK||(en&&(!motion_permitted()||duty>1000))){
            plant.apply(false,0);return Status::ERROR;
        }
        return plant.apply(en,duty);
    }
    bool recv(u8& b) override {return uart.recv(b);}
    bool overflow_pending() const override {return uart.overflow_pending();}
    bool take_overflow() override {return uart.take_overflow();}
    bool tx_inflight() const override {return uart.tx_inflight();}
    Status transmit(mg1::Frame const& f) override {return uart.transmit(f);}
};
}
#endif
