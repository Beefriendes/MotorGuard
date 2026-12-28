#include <Arduino.h>
#include <esp_random.h>
#include "build_profile.hpp"
#include "src/controller/controller.hpp"
#include "src/datapath/datapath.hpp"
#include "src/hal/mock_hal.hpp"
#include "src/hal/esp32_hal.hpp"
#include "src/hal/mock_motor_real_uart.hpp"
#include "src/hal/alpha_diagnostics.hpp"
#include <cstdio>
#include <new>
#include <cstring>
#include <algorithm>
using namespace a3;
#if MG_HAL_PROFILE == MG_PROFILE_REAL_COMMISSIONING_LOCKED
Esp32Hal hw;
AlphaEncoderWindow alpha_window;
unsigned alpha_probe=0;
u32 alpha_start_tests=0;
#elif MG_HAL_PROFILE == MG_PROFILE_REAL_READ_ONLY || (MG_HAL_PROFILE == MG_PROFILE_FIXED_DUTY_REAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_TRIAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_H6B)
Esp32Hal hw;
#elif (MG_HAL_PROFILE == MG_PROFILE_MOCK_MOTOR_REAL_UART || MG_HAL_PROFILE == MG_PROFILE_FIXED_DUTY_MOCK_REAL_UART)
MockMotorRealUartHal hw;
#else
MockHal hw;
#endif
// ESP generates fresh nonzero boot ID each boot; construct once after Arduino init.
alignas(Datapath) static unsigned char dp_mem[sizeof(Datapath)];
alignas(Controller) static unsigned char ctrl_mem[sizeof(Controller)];
Datapath* dp=nullptr;
Controller* ctrl=nullptr;
u32 last_scan=0,last_print=0,max_scan_gap=0;
int prior_mode=-1;
char console_out[512];int console_pending=0,console_offset=0;
#if MG_HAL_PROFILE == MG_PROFILE_SIMULATED
u32 peer_seq=0,window=0,last_hb=0,last_diag=0,tele_seq=0,tele_run=0,tele_boot=0;
bool peer_ready=true,have_tele=false,script=false;
unsigned script_idx=0;
void mock_rx(){
    for(auto const& x:hw.sent){
        mg1::Packet p;if(mg1::decode(x.frame,p)&&p.type==2){
            tele_boot=p.boot;tele_run=mg1::get32(p.p.data());tele_seq=p.seq;have_tele=true;
        }
    }
    hw.sent.clear();
}
void mock_peer(){
    auto n=hw.now;
    if(peer_ready&&age(n,last_hb)>=100){
        hw.inject(mg1::encode(mg1::heartbeat(0x11223344,peer_seq++,n,1,1,tele_run)));last_hb=n;
    }
    if(active(dp->f6().mode)&&have_tele&&tele_run==dp->f6().run&&age(n,last_diag)>=512){
        const u8 seqs[]={0,1,2,2,2,2,2,2};
        u8 sev=script?seqs[script_idx<8?script_idx++:7]:0;
        hw.inject(mg1::encode(mg1::diagnosis(0x11223344,peer_seq++,n,tele_boot,tele_run,++window,tele_seq,sev,true)));
        last_diag=n;
    }
}
#endif
void setup(){
    // First software operation; electronics still must be physically isolated.
    bool pins=Esp32Hal::hold_pins_low();
    Serial.begin(115200);
#if MG_HAL_PROFILE == MG_PROFILE_REAL_COMMISSIONING_LOCKED
    bool init=hw.begin();
    Config cfg=Config::real_read_only();
    Serial.printf("A3_PHASE6 v0.2.0-beta_FixedDuty_REAL REAL_COMMISSIONING_LOCKED,IO_INIT=%d,LOW_COMMAND=%d,DRIVE_GATE=0,CPR=0.0,CANDIDATE_CPR=840,NO_PWM_OUTPUT=1\n",int(init),int(pins));
    Serial.println("USB: t=HAL lock probe; s=denied START test; x=STOP; r=RESET request; ?=status. USB only; VM/motor disconnected.");
#elif (MG_HAL_PROFILE == MG_PROFILE_FIXED_DUTY_REAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_TRIAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_H6B)
#if MG_HAL_PROFILE == MG_PROFILE_REAL_PI_TRIAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_H6B
    bool init=hw.begin_real_pi(MG_REAL_ENCODER_SIGN);
    Config cfg=MG_HAL_PROFILE==MG_PROFILE_REAL_PI_H6B?Config::real_pi_h6b():Config::real_pi_candidate();
    if(cfg.h6b)Serial.printf("A3 v0.2.8 REAL_PI_H6B,STRICT=1,TRIAL_MS=24000,REQUAL_MS=4000,ONE_SHOT=1,TELEMETRY_SOURCE=MEASURED,IO_INIT=%d,LOW_COMMAND=%d\n",int(init),int(pins&&hw.last_low_command_ok()));
    else Serial.printf("A3 v0.2.7 REAL_PI_TRIAL,STRICT=1,TRIAL_MS=24000,WARNING_ABORT=1,ONE_SHOT=1,TELEMETRY_SOURCE=MEASURED,IO_INIT=%d,LOW_COMMAND=%d\n",int(init),int(pins&&hw.last_low_command_ok()));
#else
    bool init=hw.begin_real(MG_REAL_ENCODER_SIGN);
    Config cfg=Config::fixed_duty_real(MG_REAL_TRANSITION_GRACE!=0);
    Serial.printf("A3_PHASE6 v0.2.0-beta_FixedDuty_REAL FIXED_DUTY_REAL,IO_INIT=%d,LOW_COMMAND=%d,DRIVE_GATE=0,CPR=840,SIGN=%d,PWM_HZ=20000,PWM_BITS=10,TELEMETRY_SOURCE=MEASURED\n",int(init),int(pins&&hw.last_low_command_ok()),MG_REAL_ENCODER_SIGN);
    Serial.println("USB: e=arm (after checklist), s=START, x=STOP, r=RESET, ?=status. No raw duty command. Independent OUTPUT cutoff required.");
#endif
#elif MG_HAL_PROFILE == MG_PROFILE_REAL_READ_ONLY
    bool init=hw.begin();
    Config cfg=Config::real_read_only();
    Serial.printf("A3_PHASE6 v0.2.0-beta_FixedDuty_REAL REAL_READ_ONLY,IO_INIT=%d,LOW_COMMAND=%d,DRIVE_GATE=0,CPR=%.1f\n",int(init),int(pins),hw.counts_per_rev());
    Serial.println("USB console: s=TEST denied START (read-only); ?=status. GPIO14/15/16 local inputs, not required.");
#elif (MG_HAL_PROFILE == MG_PROFILE_MOCK_MOTOR_REAL_UART || MG_HAL_PROFILE == MG_PROFILE_FIXED_DUTY_MOCK_REAL_UART)
#if MG_HAL_PROFILE == MG_PROFILE_FIXED_DUTY_MOCK_REAL_UART
    hw.use_bench_fixed_model();
    bool init=hw.begin();
    Config cfg=Config::fixed_duty_mock();cfg.transition_grace=MG_A3_TRANSITION_GRACE!=0;
    Serial.printf("A3_PHASE6 v0.2.0-beta_FixedDuty_REAL FIXED_DUTY_MOCK_REAL_UART,IO_INIT=%d,LOW_COMMAND=%d,PHYSICAL_DRIVE_GATE=0,TELEMETRY_SOURCE=SIMULATED\n",int(init),int(pins));
#else
    bool init=hw.begin();
    Config cfg=Config::anchor_mock();cfg.transition_grace=MG_A3_TRANSITION_GRACE!=0;
    Serial.printf("A3_PHASE6 v0.2.0-beta_FixedDuty_REAL MOCK_MOTOR_REAL_UART,IO_INIT=%d,LOW_COMMAND=%d,PHYSICAL_DRIVE_GATE=0,TELEMETRY_SOURCE=SIMULATED\n",int(init),int(pins));
#endif
    Serial.println("USB console: s=sim start, x=sim stop, r=reset, ?=status; Board A supplies all HEARTBEAT/DIAGNOSIS_RESULT.");
#else
    Config cfg=Config::anchor_mock();cfg.transition_grace=MG_A3_TRANSITION_GRACE!=0;hw.init_ok=pins;
    Serial.println("A3_PHASE6 v0.2.0-beta_FixedDuty_REAL SIMULATED,PHYSICAL_DRIVE_GATE=0");
    Serial.println("USB console: d=staged Mock demo, s=normal Mock start, x=stop, r=reset, h=toggle fake heartbeat.");
#endif
    Serial.printf("A3_BUILD,v0.2.8,profile=%d,real_pi=%d,h6b=%d\n",MG_HAL_PROFILE,int(cfg.real_pi),int(cfg.h6b));
    Serial.printf("A3_POLICY,anchor_transition=%d,normal_rpm=%.1f,derate_rpm=%.1f,physical_gate=0\n",int(cfg.transition_grace),cfg.target,cfg.derate_target);
    Serial.printf("A3_CONTROL_LAW,fixed_duty=%d,normal_duty=%u,derate_duty=%u,physical_gate=0\n",int(cfg.fixed_duty),unsigned(cfg.fixed_duty?cfg.normal_duty:0),unsigned(cfg.fixed_duty?cfg.derate_duty:0));
    u32 boot=esp_random();if(!boot)boot=1;
    dp=new(dp_mem) Datapath(hw,boot,cfg);
    ctrl=new(ctrl_mem) Controller(*dp);
    last_scan=millis();last_print=last_scan;
}
void command(char c){
#if MG_HAL_PROFILE == MG_PROFILE_REAL_COMMISSIONING_LOCKED
    if(c=='t'){alpha_probe=hw.probe_drive_lock()?1u:2u;prior_mode=-1;}
    else if(c=='s'){++alpha_start_tests;hw.test_start_locked();prior_mode=-1;}
    else if(c=='x'){hw.request_stop_locked();prior_mode=-1;}
    else if(c=='r'){hw.request_reset_locked();prior_mode=-1;}
    else if(c=='?')prior_mode=-1;
#elif (MG_HAL_PROFILE == MG_PROFILE_FIXED_DUTY_REAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_TRIAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_H6B)
    if(c=='x'){
        hw.request_stop_locked();
        if(!active(dp->f6().mode))hw.disarm_real();
        prior_mode=-1;
    }else if(c=='e' && dp->f6().mode==Mode::IDLE){
        auto const& l=dp->f2();
        if(l.peer_ready&&l.peer_fresh&&dp->f1().rpm_ok&&dp->f1().current_ok&&dp->f1().supply_ok)
            hw.arm_real();
        prior_mode=-1;
    }else if(c=='s'&&dp->f6().mode==Mode::IDLE && hw.motion_permitted()){
        hw.request_start_real();prior_mode=-1;
    }else if(MG_HAL_PROFILE!=MG_PROFILE_REAL_PI_TRIAL&&MG_HAL_PROFILE!=MG_PROFILE_REAL_PI_H6B&&c=='r'&&dp->f6().mode==Mode::FAULT_LATCHED){
        hw.disarm_real();hw.request_reset_locked();prior_mode=-1;
    }else if(c=='?')prior_mode=-1;
#elif MG_HAL_PROFILE == MG_PROFILE_REAL_READ_ONLY
    if(c=='s')hw.test_start_locked();
    if(c=='?')prior_mode=-1;
#elif (MG_HAL_PROFILE == MG_PROFILE_MOCK_MOTOR_REAL_UART || MG_HAL_PROFILE == MG_PROFILE_FIXED_DUTY_MOCK_REAL_UART)
    if(c=='s')hw.request({true,false,false});
    else if(c=='x')hw.request({false,true,false});
    else if(c=='r')hw.request({false,false,true});
    else if(c=='?')prior_mode=-1;
#else
    if(c=='d'||c=='s'){
        if(dp->f6().mode==Mode::IDLE){script=(c=='d');script_idx=0;last_diag=hw.now;hw.edges.start=true;}
    }else if(c=='x'){hw.edges.stop=true;script=false;}
    else if(c=='r')hw.edges.reset=true;
    else if(c=='h')peer_ready=!peer_ready;
#endif
}
void loop(){
    u32 t=millis();u32 gap=age(t,last_scan);
    if(!gap){delay(1);return;}
    last_scan=t;if(gap>max_scan_gap)max_scan_gap=gap;
    for(unsigned i=0;i<8&&Serial.available();++i)command(char(Serial.read()));
#if MG_HAL_PROFILE != MG_PROFILE_SIMULATED
    hw.service(gap);
#else
    hw.elapse(gap);mock_rx();mock_peer();
#endif
#if (MG_HAL_PROFILE == MG_PROFILE_FIXED_DUTY_REAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_TRIAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_H6B)
    Mode before=dp->f6().mode;
#endif
    bool ok=ctrl->tick();
#if (MG_HAL_PROFILE == MG_PROFILE_FIXED_DUTY_REAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_TRIAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_H6B)
    if(!ok||dp->f6().mode==Mode::FAULT_LATCHED||(active(before)&&!active(dp->f6().mode)))
        hw.disarm_real();
#endif
    auto const& f=dp->f1();auto const& mode=dp->f6();
#if MG_HAL_PROFILE == MG_PROFILE_REAL_COMMISSIONING_LOCKED
    std::int64_t count=0;u32 illegal=0;hw.encoder_debug(count,illegal);
    alpha_window.observe(t,count,illegal);
    constexpr u32 print_period=1000;
#else
    constexpr u32 print_period=250;
#endif
    if(!console_pending&&(age(t,last_print)>=print_period||prior_mode!=int(mode.mode))){
        char line[512];
#if MG_HAL_PROFILE == MG_PROFILE_REAL_COMMISSIONING_LOCKED
        auto const& e=alpha_window.report();
        int n=snprintf(line,sizeof(line),"REAL_COMMISSIONING_LOCKED,%lu,state=%d,run=%lu,count=%lld,illegal=%lu,delta=%lld,dt_ms=%lu,win_ok=%d,rpm840_raw=%.1f,rpm_valid=%d,mV=%.1f,mA=%.1f,power_valid=%d,power_age_ms=%lu,peer=%d,duty=%u,physical_gate=0,low_cmd_ok=%d,hal_fault=%d,probe=%u,denied=%lu,start_tests=%lu,reason=%lu,gap_max_ms=%lu,ctrl=%d\n",
          (unsigned long)t,int(mode.mode),(unsigned long)mode.run,(long long)count,(unsigned long)illegal,(long long)e.delta,(unsigned long)e.elapsed_ms,int(e.window_ok),e.rpm840_raw,int(f.rpm_ok),f.mv,f.ma,int(f.supply_ok&&f.current_ok),(unsigned long)age(hw.clock_ms(),f.supply_ms),int(dp->f2().peer_fresh),unsigned(dp->f5().duty),int(hw.last_low_command_ok()),int(hw.hardware_fault()),alpha_probe,(unsigned long)hw.denied_requests(),(unsigned long)alpha_start_tests,(unsigned long)mode.reason,(unsigned long)max_scan_gap,int(ok));
#elif (MG_HAL_PROFILE == MG_PROFILE_FIXED_DUTY_REAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_TRIAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_H6B)
        std::int64_t total=0;u32 bad=0;hw.encoder_debug(total,bad);
        auto const& link=dp->f2();auto const& stats=dp->stats();
        int n=snprintf(line,sizeof(line),"%s,%lu,state=%d,run=%lu,target=%.1f,rpm=%.1f,rpm_valid=%d,count=%lld,illegal=%lu,mV=%.1f,mA=%.1f,power_valid=%d,duty=%u,armed=%d,physical_gate=%d,output_cmd=%d,peer=%d,ready=%d,diag_fresh=%d,grace=%d,settled=%d,grace_ms=%lu,accepted=%lu,bad=%lu,reason=%lu,hal_fault=%d,gap_max_ms=%lu,ctrl=%d,trial_ms=%lu,trial_timeout=%d,h6b_normals=%u,h6b_confirmed=%d\n",
          MG_HAL_PROFILE==MG_PROFILE_REAL_PI_H6B?"REAL_PI_H6B":MG_HAL_PROFILE==MG_PROFILE_REAL_PI_TRIAL?"REAL_PI_TRIAL":"FIXED_DUTY_REAL",(unsigned long)t,int(mode.mode),(unsigned long)mode.run,mode.target,f.rpm,int(f.rpm_ok),(long long)total,(unsigned long)bad,f.mv,f.ma,int(f.current_ok&&f.supply_ok),
          unsigned(dp->f5().duty),int(hw.motion_permitted()),int(hw.motion_permitted()),int(hw.output_enabled()),int(link.peer_fresh),int(link.peer_ready),int(link.diag_fresh),int(dp->grace_active()),int(dp->target_settled()),(unsigned long)dp->grace_elapsed(),(unsigned long)stats.accepted,(unsigned long)stats.bad_frame,(unsigned long)mode.reason,int(hw.hardware_fault()),(unsigned long)max_scan_gap,int(ok),(unsigned long)hw.trial_elapsed(),int(hw.trial_timed_out()),dp->h6b_normal_count(),int(dp->h6b_requalified()));
#elif MG_HAL_PROFILE == MG_PROFILE_REAL_READ_ONLY
        std::int64_t total=0;u32 bad=0;hw.encoder_debug(total,bad);
        int n=snprintf(line,sizeof(line),"REAL_READ_ONLY,%lu,state=%d,run=%lu,count=%lld,illegal=%lu,rpm=%.1f,rpm_valid=%d,mV=%.1f,mA=%.1f,power_valid=%d,peer=%d,duty=%u,physical_gate=0,reason=%lu,gap_max_ms=%lu,ctrl=%d\n",
          (unsigned long)t,int(mode.mode),(unsigned long)mode.run,(long long)total,(unsigned long)bad,f.rpm,int(f.rpm_ok),f.mv,f.ma,int(f.supply_ok&&f.current_ok),int(dp->f2().peer_fresh),unsigned(dp->f5().duty),(unsigned long)mode.reason,(unsigned long)max_scan_gap,int(ok));
#elif (MG_HAL_PROFILE == MG_PROFILE_MOCK_MOTOR_REAL_UART || MG_HAL_PROFILE == MG_PROFILE_FIXED_DUTY_MOCK_REAL_UART)
        auto const& link=dp->f2();auto const& stats=dp->stats();
        const char* mode_name=MG_HAL_PROFILE==MG_PROFILE_FIXED_DUTY_MOCK_REAL_UART?"FIXED_DUTY_MOCK_REAL_UART":"MOCK_MOTOR_REAL_UART";
        int n=snprintf(line,sizeof(line),"%s,%lu,state=%d,run=%lu,target=%.1f,rpm=%.1f,duty=%u,mock_enabled=%d,physical_gate=0,peer=%d,ready=%d,diag_fresh=%d,grace=%d,settled=%d,grace_ms=%lu,accepted=%lu,invalid=%lu,rejected=%lu,bad=%lu,reason=%lu,gap_max_ms=%lu,ctrl=%d\n",
          mode_name,(unsigned long)t,int(mode.mode),(unsigned long)mode.run,mode.target,f.rpm,unsigned(dp->f5().duty),int(hw.mock_enabled()),int(link.peer_fresh),int(link.peer_ready),int(link.diag_fresh),int(dp->grace_active()),int(dp->target_settled()),(unsigned long)dp->grace_elapsed(),(unsigned long)stats.accepted,(unsigned long)stats.invalid_diag,(unsigned long)stats.rejected,(unsigned long)stats.bad_frame,(unsigned long)mode.reason,(unsigned long)max_scan_gap,int(ok));
#else
        int n=snprintf(line,sizeof(line),"SIMULATED,%lu,state=%d,run=%lu,target=%.1f,rpm=%.1f,duty=%u,mock_enabled=%d,physical_gate=0,grace=%d,settled=%d,grace_ms=%lu,reason=%lu,gap_max_ms=%lu,ctrl=%d\n",
          (unsigned long)t,int(mode.mode),(unsigned long)mode.run,mode.target,f.rpm,unsigned(dp->f5().duty),int(hw.enabled),int(dp->grace_active()),int(dp->target_settled()),(unsigned long)dp->grace_elapsed(),(unsigned long)mode.reason,(unsigned long)max_scan_gap,int(ok));
#endif
        // Avoid waiting on a blocked console; short lines may exceed underlying USB TX capacity.
        // A single nonblocking budgeted write is handled by the outbox below.
        if(n>0&&n<int(sizeof(console_out))){memcpy(console_out,line,n);console_pending=n;console_offset=0;last_print=t;prior_mode=int(mode.mode);}
    }
    int cap=Serial.availableForWrite();
    if(console_pending&&cap>0){
        unsigned chunk=static_cast<unsigned>(std::min(cap,console_pending));
        unsigned done=Serial.write(reinterpret_cast<const uint8_t*>(console_out+console_offset),chunk);
        if(done<=chunk){console_pending-=int(done);console_offset+=int(done);}
    }
}
