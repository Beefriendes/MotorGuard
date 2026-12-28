#pragma once
#ifdef ARDUINO
#include <Arduino.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include "hal.hpp"
#include "sensor_math.hpp"
#include "commissioning.hpp"
#include "real_motor_limits.hpp"
namespace a3 {
// Board B private pin mapping (prior Phase 3) — logic-level only.
struct Pins {
    static constexpr gpio_num_t pwma=GPIO_NUM_10,ain1=GPIO_NUM_11,ain2=GPIO_NUM_12,stby=GPIO_NUM_13;
    static constexpr int enc_a=4,enc_b=5,sda=8,scl=9,start=14,stop=15,reset=16,tx=17,rx=18;
};
class Esp32Hal final:public Hal {
    static Esp32Hal* singleton;
    portMUX_TYPE enc_mux=portMUX_INITIALIZER_UNLOCKED;
    portMUX_TYPE sample_mux=portMUX_INITIALIZER_UNLOCKED;
    Quadrature quad{};
    u32 last_count=0,last_illegal=0,last_encoder_ms=0;
    SupplyObs sample{};u32 sample_version=0,consumed=0;
    QueueHandle_t uart_events=nullptr;
    bool pin_ok=false,uart_ok=false,init_ok=false,driver_fault=false,uart_fault=false,rx_overflow=false;
    bool low_command_ok=false;
    u32 denied_drive_requests=0;
    // Only explicit begin_real() selects this candidate. The default/mocks never do.
    bool real_mode=false,pwm_attached=false,armed=false,drive_on=false,run_started=false;
    bool trial_mode=false,trial_started=false,trial_expired=false,trial_closed=false;
    u32 trial_at=0,trial_duration=0;
    bool trial_due()const{return trial_mode&&trial_started&&!trial_closed&&age(clock_ms(),trial_at)>=real_motor::trial_ms;}
    int real_sign=0;
    u16 physical_duty=0;
    u32 armed_at=0,started_at=0,last_apply_ms=0,stall_at=0;
    bool stall_tracking=false;
    EncoderObs latest_encoder{};
    bool real_feedback_ok(bool stationary=false);
    bool begin_impl(bool release_candidate,int encoder_sign);
    void trip(bool overrun=false);

    bool tx_started=false,tx_attempt=false;std::size_t tx_offset=0;u32 tx_since=0;
    mg1::Frame tx_frame{};
    Safety safety{};
    Ops pending{};
    struct Button {int pin;bool raw=false,stable=false;u32 changed=0;};
    Button start{Pins::start},stop{Pins::stop},reset{Pins::reset};
    static void IRAM_ATTR encoder_isr();
    void IRAM_ATTR observe_encoder();
    static void meter_entry(void* arg);
    void meter_loop();
    void publish_supply(SupplyObs s);
    bool write_reg(u8 reg,u16 value);
    bool read_reg(u8 reg,u16& value);
    bool uart_begin();
    void drain_uart_events();
    bool button_update(Button& b,u32 now);
    void sample_buttons();
    Status force_disable();
public:
    static bool hold_pins_low();
    bool begin();
    bool begin_real(int encoder_sign);
    bool begin_real_pi(int encoder_sign);
    bool trial_timed_out()const{return trial_expired;}
    u32 trial_elapsed()const{return trial_started?(trial_closed?trial_duration:age(clock_ms(),trial_at)):0;}
    bool arm_real();
    void disarm_real();
    void request_start_real(){if(motion_permitted()&&!run_started&&!trial_started){if(trial_mode){trial_started=true;trial_at=clock_ms();}pending.start=true;}}
    bool output_enabled()const{return drive_on;}
    bool real_selected()const{return real_mode;}
    #if defined(A3_HOST_TEST) && !defined(ARDUINO_ARCH_ESP32)
    // Test samples never compiled into target.
    void host_publish_supply(SupplyObs s){publish_supply(s);}
    #endif
    bool begin_uart_only(); // no sensor tasks or encoder/button initialization
    void service(u32 scan_gap_ms);
    void test_start_locked(){if(!motion_permitted())pending.start=true;}
    void request_stop_locked(){pending.stop=true;if(real_mode)force_disable();}
    void request_reset_locked(){pending.reset=true;}
    bool last_low_command_ok()const{return low_command_ok;}
    u32 denied_requests()const{return denied_drive_requests;}
    bool probe_drive_lock(); // local USB-only dry run; never raises an output
    u32 clock_ms()const override{return static_cast<u32>(millis());}
    bool is_mock()const override{return false;}
    bool motion_permitted()const override;
    bool initialized()const override{return init_ok;}
    bool hardware_fault()const override{return driver_fault||uart_fault;}
    Safety safety_state()const override{return safety;}
    double counts_per_rev()const override{return real_mode?real_motor::cpr:commissioning::output_counts_per_rev;}
    int direction_sign()const override{return real_mode?real_sign:commissioning::encoder_forward_sign;}
    EncoderObs encoder() override;
    SupplyObs supply() override;
    Ops take_edges() override;
    bool poll_late_stop() override;
    Status apply(bool en,u16 duty) override;
    bool recv(u8& b) override;
    bool overflow_pending()const override{return rx_overflow;}
    bool take_overflow() override;
    bool tx_inflight()const override{return tx_started;}
    Status transmit(mg1::Frame const& f) override;
    void encoder_debug(std::int64_t& total,u32& illegal);
};
}
#endif
