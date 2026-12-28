#ifdef ARDUINO
#include "esp32_hal.hpp"
#include <esp_arduino_version.h>
#include <esp_err.h>
#include <algorithm>
#include <cmath>
#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "MotorGuard Phase 6 targets Arduino-ESP32 3.x (LEDC pin API, ESP-IDF 5.x)."
#endif
namespace a3 {
Esp32Hal* Esp32Hal::singleton=nullptr;
bool Esp32Hal::hold_pins_low(){
    // Set STBY first and retain low. External pull-down/isolation still required at reset.
    bool ok=true;
    for(auto p:{Pins::stby,Pins::pwma,Pins::ain1,Pins::ain2}){
        if(gpio_set_level(p,0)!=ESP_OK)ok=false;
        if(gpio_set_direction(p,GPIO_MODE_OUTPUT)!=ESP_OK)ok=false;
        if(gpio_set_level(p,0)!=ESP_OK)ok=false;
    }
    return ok;
}
Status Esp32Hal::force_disable(){
    // STBY first, then zero PWM and both direction inputs. Never short-brake on fault.
    bool ok=gpio_set_level(Pins::stby,0)==ESP_OK;
    if(pwm_attached){if(!ledcWrite(static_cast<uint8_t>(Pins::pwma),0))ok=false;}
    else if(gpio_set_level(Pins::pwma,0)!=ESP_OK)ok=false;
    if(gpio_set_level(Pins::ain1,0)!=ESP_OK)ok=false;
    if(gpio_set_level(Pins::ain2,0)!=ESP_OK)ok=false;
    drive_on=false;physical_duty=0;stall_tracking=false;low_command_ok=ok;
    if(!ok){driver_fault=true;armed=false;}
    return ok?Status::OK:Status::ERROR;
}
bool Esp32Hal::motion_permitted()const{
    return !trial_due()&&real_mode&&pwm_attached&&armed&&init_ok&&!hardware_fault()&&!safety.hard&&
        !safety.cutoff&&!safety.overrun&&(run_started||age(clock_ms(),armed_at)<real_motor::arm_ms);
}
bool Esp32Hal::real_feedback_ok(bool stationary){
    SupplyObs s;portENTER_CRITICAL(&sample_mux);s=sample;portEXIT_CRITICAL(&sample_mux);
    auto const& e=latest_encoder;u32 now=clock_ms();
    if(s.status!=Status::OK||e.status!=Status::OK||!e.elapsed_ms||
        age(now,s.sample_ms)>real_motor::max_age_ms||age(now,e.sample_ms)>real_motor::max_age_ms)return false;
    double rpm=60000.0*double(e.delta)*real_sign/(real_motor::cpr*e.elapsed_ms);
    return std::isfinite(rpm)&&rpm>=0&&rpm<=(stationary?5.0:real_motor::max_rpm)&&
        std::isfinite(s.mv)&&s.mv>=real_motor::min_mv&&s.mv<=real_motor::max_mv&&
        std::isfinite(s.ma)&&s.ma>=real_motor::min_ma&&s.ma<=real_motor::max_ma&&
        (!stationary||std::abs(s.ma)<=15.0);
}
bool Esp32Hal::arm_real(){
    if(!real_mode||drive_on||run_started||(trial_mode&&trial_started)||!init_ok||!pwm_attached||hardware_fault()||
        safety.hard||safety.cutoff||safety.overrun||rx_overflow||digitalRead(Pins::stop)==LOW||
        !real_feedback_ok(true))return false;
    if(force_disable()!=Status::OK)return false;
    armed=true;armed_at=clock_ms();return true;
}
void Esp32Hal::disarm_real(){
    if(trial_mode&&trial_started&&!trial_closed){trial_duration=age(clock_ms(),trial_at);trial_closed=true;}
    armed=false;run_started=false;pending.start=false;force_disable();
}
void Esp32Hal::trip(bool overrun){
    if(overrun)safety.overrun=true;else safety.hard=true;
    disarm_real();
}
Status Esp32Hal::apply(bool en,u16 duty){
    if(trial_due()&&!trial_expired){trial_expired=true;trip();return en||!low_command_ok?Status::ERROR:Status::OK;}
    if(!en)return force_disable();
    if(!motion_permitted()||duty>real_motor::normal_duty||rx_overflow||
        pending.stop||digitalRead(Pins::stop)==LOW||!real_feedback_ok()){
        ++denied_drive_requests;
        // Rejected real actuation cannot silently rearm on a subsequent apply.
        if(real_mode&&!pending.stop)disarm_real();else force_disable();
        return Status::ERROR;
    }
    // A zero-duty control scan is a physically disabled output; still a valid command.
    if(!duty)return force_disable();
    if(!run_started){run_started=true;started_at=clock_ms();}
    if(age(clock_ms(),started_at)>=real_motor::max_run_ms){trip();return Status::ERROR;}
    bool ok=true;
    if(!drive_on){
        ok=gpio_set_level(Pins::stby,0)==ESP_OK;
        if(ok)ok=gpio_set_level(Pins::ain1,1)==ESP_OK;
        if(ok)ok=gpio_set_level(Pins::ain2,0)==ESP_OK;
        if(ok)ok=ledcWrite(static_cast<uint8_t>(Pins::pwma),duty*1023u/1000u);
        if(ok)ok=gpio_set_level(Pins::stby,1)==ESP_OK;
    }else if(duty!=physical_duty){
        // Direction fixed; no STBY chatter while updating PWM.
        ok=ledcWrite(static_cast<uint8_t>(Pins::pwma),duty*1023u/1000u);
    }
    if(!ok){driver_fault=true;disarm_real();return Status::ERROR;}
    drive_on=true;physical_duty=duty;low_command_ok=false;last_apply_ms=clock_ms();
    return Status::OK;
}
bool Esp32Hal::probe_drive_lock(){
    // Deliberately exercise the actual HAL rejection API with VM and motor isolated.
    // This is a software negative test, not a physical emergency-stop test.
    if(real_mode)return false;
    bool pass=!motion_permitted()&&!hardware_fault()&&initialized();
    const u32 before=denied_requests();
    for(u16 d:{0,1,600,1000,1001,65535}){
        if(apply(true,d)!=Status::ERROR||!last_low_command_ok())pass=false;
    }
    if(apply(false,0)!=Status::OK)pass=false;
    return pass && !hardware_fault() && !motion_permitted() &&
           denied_requests()-before==6 && last_low_command_ok();
}
bool Esp32Hal::uart_begin(){
    uart_config_t cfg{};
    cfg.baud_rate=115200;cfg.data_bits=UART_DATA_8_BITS;cfg.parity=UART_PARITY_DISABLE;
    cfg.stop_bits=UART_STOP_BITS_1;cfg.flow_ctrl=UART_HW_FLOWCTRL_DISABLE;cfg.source_clk=UART_SCLK_DEFAULT;
    if(uart_param_config(UART_NUM_1,&cfg)!=ESP_OK)return false;
    if(uart_set_pin(UART_NUM_1,Pins::tx,Pins::rx,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE)!=ESP_OK)return false;
    return uart_driver_install(UART_NUM_1,512,0,32,&uart_events,0)==ESP_OK;
}
bool Esp32Hal::begin_uart_only(){
    pin_ok=hold_pins_low();
    low_command_ok=pin_ok;
    if(!pin_ok)driver_fault=true;
    uart_ok=uart_begin();if(!uart_ok)uart_fault=true;
    init_ok=pin_ok&&uart_ok;
    return init_ok;
}
bool Esp32Hal::begin(){return begin_impl(false,0);}
bool Esp32Hal::begin_real(int sign){return begin_impl(true,sign);}
bool Esp32Hal::begin_real_pi(int sign){trial_mode=true;return begin_impl(true,sign); }
bool Esp32Hal::begin_impl(bool release_candidate,int sign){
    real_mode=release_candidate;real_sign=sign;
    pin_ok=hold_pins_low();
    low_command_ok=pin_ok;
    if(!pin_ok)driver_fault=true;
    pinMode(Pins::enc_a,INPUT_PULLUP);pinMode(Pins::enc_b,INPUT_PULLUP);
    quad.reset(u8((digitalRead(Pins::enc_a)<<1)|digitalRead(Pins::enc_b)));
    last_encoder_ms=clock_ms();singleton=this;
    attachInterrupt(digitalPinToInterrupt(Pins::enc_a),encoder_isr,CHANGE);
    attachInterrupt(digitalPinToInterrupt(Pins::enc_b),encoder_isr,CHANGE);
    for(auto* b:{&start,&stop,&reset}){
        pinMode(b->pin,INPUT_PULLUP);b->raw=b->stable=digitalRead(b->pin)==LOW;b->changed=clock_ms();
    }
    if(real_mode){
        if(!pin_ok||(sign!=1&&sign!=-1))driver_fault=true;
        else {
            pwm_attached=ledcAttach(static_cast<uint8_t>(Pins::pwma),real_motor::pwm_hz,real_motor::pwm_bits);
            if(!pwm_attached)driver_fault=true;
        }
        if(force_disable()!=Status::OK)driver_fault=true;
    }
    uart_ok=uart_begin();if(!uart_ok)uart_fault=true;
    // Meter task alone owns Wire; sensor failures do not stop USB/UART read-only diagnostics.
    if(xTaskCreate(meter_entry,"a3_ina219",4096,this,1,nullptr)!=pdPASS)
        publish_supply({Status::ERROR,0,0,clock_ms()});
    init_ok=pin_ok&&uart_ok&&!driver_fault;
    return init_ok;
}
void IRAM_ATTR Esp32Hal::encoder_isr(){if(singleton)singleton->observe_encoder();}
void IRAM_ATTR Esp32Hal::observe_encoder(){
    portENTER_CRITICAL_ISR(&enc_mux);
    quad.observe(u8((digitalRead(Pins::enc_a)<<1)|digitalRead(Pins::enc_b)));
    portEXIT_CRITICAL_ISR(&enc_mux);
}
EncoderObs Esp32Hal::encoder(){
    u32 t=clock_ms();u32 dt=age(t,last_encoder_ms);
    if(dt<(real_mode?real_motor::encoder_ms:20))return {Status::SKIP,0,0,t};
    u32 total,bad;
    portENTER_CRITICAL(&enc_mux);total=quad.total;bad=quad.illegal;portEXIT_CRITICAL(&enc_mux);
    auto delta=signed_delta(total,last_count);bool good=(bad==last_illegal)&&dt<=100&&delta>=INT32_MIN&&delta<=INT32_MAX;
    last_count=total;last_illegal=bad;last_encoder_ms=t;
    latest_encoder={good?Status::OK:Status::ERROR,good?static_cast<std::int32_t>(delta):0,dt,t};
    return latest_encoder;
}
void Esp32Hal::encoder_debug(std::int64_t& total,u32& illegal){
    u32 raw;portENTER_CRITICAL(&enc_mux);raw=quad.total;illegal=quad.illegal;portEXIT_CRITICAL(&enc_mux);total=signed_delta(raw,0);
}
void Esp32Hal::publish_supply(SupplyObs s){
    portENTER_CRITICAL(&sample_mux);sample=s;++sample_version;portEXIT_CRITICAL(&sample_mux);
}
SupplyObs Esp32Hal::supply(){
    SupplyObs s;u32 ver;
    portENTER_CRITICAL(&sample_mux);s=sample;ver=sample_version;portEXIT_CRITICAL(&sample_mux);
    if(ver==consumed)return {Status::PENDING,0,0,clock_ms()};
    consumed=ver;return s;
}
bool Esp32Hal::write_reg(u8 reg,u16 value){
    Wire.beginTransmission(0x45);Wire.write(reg);Wire.write(u8(value>>8));Wire.write(u8(value));
    return Wire.endTransmission()==0;
}
bool Esp32Hal::read_reg(u8 reg,u16& value){
    Wire.beginTransmission(0x45);Wire.write(reg);
    if(Wire.endTransmission(false)!=0)return false;
    if(Wire.requestFrom(static_cast<uint8_t>(0x45),static_cast<size_t>(2),true)!=2)return false;
    int hi=Wire.read(),lo=Wire.read();if(hi<0||lo<0)return false;
    value=u16((u16(hi)<<8)|u16(lo));return true;
}
void Esp32Hal::meter_entry(void* arg){static_cast<Esp32Hal*>(arg)->meter_loop();vTaskDelete(nullptr);}
void Esp32Hal::meter_loop(){
    if(!Wire.begin(Pins::sda,Pins::scl,real_mode?400000:100000)){publish_supply({Status::ERROR,0,0,clock_ms()});return;}
    Wire.setTimeOut(4);
    for(;;){
        u32 at=clock_ms();
        // 32V bus range, PGA ±320mV, 12-bit ADCs, triggered shunt + bus.
        // Use signed shunt raw and bus raw, not library calibration-dependent current register.
        SupplyObs out{Status::ERROR,0,0,at};
        if(write_reg(0,real_mode?real_motor::ina_config:0x399b)){
            out.status=Status::TIMEOUT;
            for(unsigned tries=0;tries<(real_mode?36u:12u)&&age(clock_ms(),at)<(real_mode?40u:20u);++tries){
                vTaskDelay(1);
                u16 bus=0,shunt=0;
                if(!read_reg(2,bus)){out.status=Status::ERROR;break;}
                if(!(bus&2))continue;
                if(!read_reg(1,shunt)){out.status=Status::ERROR;break;}
                out=ina219_decode(bus,shunt,at);break;
            }
        }
        publish_supply(out);
        // FreeRTOS task independent of scan. No stale read can refresh time.
        u32 elapsed=age(clock_ms(),at);
        u32 wait=real_mode?(elapsed<50?50-elapsed:1):20;
        vTaskDelay(pdMS_TO_TICKS(wait)>0?pdMS_TO_TICKS(wait):1);
    }
}
bool Esp32Hal::button_update(Button& b,u32 now){
    bool raw=digitalRead(b.pin)==LOW;
    if(raw!=b.raw){b.raw=raw;b.changed=now;}
    if(raw!=b.stable&&age(now,b.changed)>=20){b.stable=raw;return raw;}
    return false;
}
void Esp32Hal::sample_buttons(){
    u32 n=clock_ms();
    // Real candidate START/RESET are USB commands only. Optional STOP pin is still a veto.
    if(!real_mode){
        pending.start=button_update(start,n)||pending.start;
        pending.reset=button_update(reset,n)||pending.reset;
    }
    // STOP immediate and held, rising edge debouncing is only for other buttons.
    button_update(stop,n);pending.stop=pending.stop||stop.raw||stop.stable;
}
Ops Esp32Hal::take_edges(){sample_buttons();Ops e=pending;pending={};return e;}
bool Esp32Hal::poll_late_stop(){sample_buttons();drain_uart_events();return pending.stop;}
void Esp32Hal::drain_uart_events(){
    if(!uart_ok)return;
    uart_event_t e{};
    for(unsigned i=0;i<32&&xQueueReceive(uart_events,&e,0)==pdTRUE;++i){
        if(e.type==UART_FIFO_OVF||e.type==UART_BUFFER_FULL||e.type==UART_FRAME_ERR||e.type==UART_PARITY_ERR){
            rx_overflow=true; // fail closed on UART hardware error; no execution of partial packet
        }
    }
    if(uxQueueMessagesWaiting(uart_events)>=31)rx_overflow=true;
}
void Esp32Hal::service(u32 scan_gap_ms){
    drain_uart_events();
    if(!real_mode){force_disable();return;}
    if(trial_due()&&!trial_expired){trial_expired=true;trip();return;}
    sample_buttons();
    if(pending.stop){force_disable();return;}
    if(!drive_on){
        if(armed&&!motion_permitted())disarm_real();
        return;
    }
    if(scan_gap_ms>real_motor::max_scan_ms||age(clock_ms(),last_apply_ms)>real_motor::max_scan_ms){trip(true);return;}
    if(!motion_permitted()||rx_overflow||!real_feedback_ok()||
        age(clock_ms(),started_at)>=real_motor::max_run_ms){trip();return;}
    double rpm=60000.0*double(latest_encoder.delta)*real_sign/(real_motor::cpr*latest_encoder.elapsed_ms);
    if(physical_duty>=real_motor::stall_duty&&rpm<real_motor::stall_rpm){
        if(!stall_tracking){stall_tracking=true;stall_at=clock_ms();}
        else if(age(clock_ms(),stall_at)>=real_motor::stall_ms)trip();
    }else stall_tracking=false;
}
bool Esp32Hal::take_overflow(){
    if(!rx_overflow)return false;
    rx_overflow=false;if(uart_ok){uart_flush_input(UART_NUM_1);xQueueReset(uart_events);}return true;
}
bool Esp32Hal::recv(u8& b){return uart_ok&&uart_read_bytes(UART_NUM_1,&b,1,0)==1;}
Status Esp32Hal::transmit(mg1::Frame const& f){
    if(!uart_ok||uart_fault||f.size==0||f.size>84)return Status::ERROR;
    bool same=tx_attempt&&f.size==tx_frame.size&&std::equal(f.bytes.begin(),f.bytes.begin()+f.size,tx_frame.bytes.begin());
    if(tx_started&&!same){uart_fault=true;tx_started=tx_attempt=false;return Status::ERROR;}
    if(!same){tx_frame=f;tx_offset=0;tx_since=clock_ms();tx_attempt=true;}
    if(age(clock_ms(),tx_since)>50){uart_fault=true;tx_started=tx_attempt=false;return Status::TIMEOUT;}
    if(tx_offset<tx_frame.size){
        int n=uart_tx_chars(UART_NUM_1,reinterpret_cast<const char*>(tx_frame.bytes.data()+tx_offset),tx_frame.size-tx_offset);
        if(n<0||static_cast<std::size_t>(n)>tx_frame.size-tx_offset){uart_fault=true;tx_started=tx_attempt=false;return Status::ERROR;}
        if(n==0)return Status::PENDING;
        tx_offset+=static_cast<std::size_t>(n);tx_started=true;
    }
    if(tx_offset==tx_frame.size){
        auto rc=uart_wait_tx_done(UART_NUM_1,0);
        if(rc==ESP_OK){tx_started=tx_attempt=false;tx_offset=0;return Status::OK;}
        if(rc!=ESP_ERR_TIMEOUT){uart_fault=true;tx_started=tx_attempt=false;return Status::ERROR;}
    }
    return Status::PENDING;
}
}
#endif
