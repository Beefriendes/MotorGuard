#pragma once
#include "../controller/controller.hpp"
#include "../hal/hal.hpp"
#include "../hal/fixed_queue.hpp"
#include "../hal/real_motor_limits.hpp"
#include <array>
#include "phase7_pi_mock.hpp"

namespace a3 {
enum class Mode : u8 {IDLE=0, STARTUP=1, NORMAL=2, WARNING=3, DERATING=4, FAULT_LATCHED=5, BOOT=255};
inline bool active(Mode m){return m>=Mode::STARTUP && m<=Mode::DERATING;}
enum Reason : u32 {LOCAL=1, SENSOR=2, HAL=4, HEARTBEAT=8, DIAG=16, STARTUP_TIMEOUT=32, REBOOT=64,
    SEVERE=128, PERSISTENT=256, OVERFLOW=512, OVERRUN=1024, CONFIG=2048, TRIAL_LIMIT=4096, TRIAL_WARNING=8192, H6B_REQUAL_TIMEOUT=16384};
enum class Request {NONE,WARNING,DERATE,CLEAR_WARNING,FAULT};
// A3-local logical interfaces; never serialized by copying struct memory.
struct MeasurementSnapshot {u32 generation=0,rpm_ms=0,current_ms=0,supply_ms=0;double rpm=0,ma=0,mv=0;bool rpm_ok=false,current_ok=false,supply_ok=false;u32 error=0;};
struct Accepted {bool valid=false;u32 peer_boot=0, motor_boot=0,run=0,window=0,telemetry=0,rx_ms=0;u8 severity=255;u16 score=65535;u8 label=255;};
struct Supervision {bool peer_present=false,peer_ready=false,peer_fresh=false,peer_reboot=false,have_valid_diag=false,diag_fresh=false,
    startup_expired=false,heartbeat_expired=false,diag_expired=false,overflow=false;u32 peer_boot=0;Accepted accepted{};};
struct ProtectionRequest {u32 generation=0,run=0,reason=0;Request request=Request::NONE;bool local_start_ok=false,local_reset_ok=false;};
struct SafetyVeto {u32 generation=0,run=0,reason=0;bool inhibit=true;};
struct DriveAuthorization {u32 generation=0,run=0;double target=0;bool allow=false,ramp_active=false;Mode mode=Mode::BOOT;};
struct ActuationReport {u32 generation=0,run=0,applied_ms=0;u16 duty=0,last_confirmed=0;bool enable=false,known=false;Status status=Status::PENDING;};
struct RunContext {u32 generation=0,boot=0,run=0,start_ms=0,derate_ms=0,reason=0;Mode mode=Mode::BOOT;double target=0;bool latched=false;};
struct Config {
    // SIMULATED ONLY. Not real motor safety ratings or tuned gains.
    double target=287, derate_target=209, ramp_rpm_s=250, max_rpm=600, max_ma=800, min_mv=4500,max_mv=7500;
    double kp=1.25,ki=2.0,kd=0.0;
    u16 duty_max=700;u32 max_sample_age=100,pid_ms=20;
    bool allow_mock=true;
    bool real_limits_verified=false;
    // Candidate A3-local timing policy; real opt-in requires recorded team approval.
    bool transition_grace=false;
    // Candidate A32 law; real commissioning uses the same bounded law.
    bool fixed_duty=false;
    bool real_pi=false;
    bool h6b=false;
    u16 normal_duty=600, derate_duty=450;
    double ramp_duty_per_s=1000.0;
    static constexpr u32 transition_limit_ms=4000, stable_ms=200;
    static constexpr double anchor_band_rpm=5.0;
#ifndef ARDUINO
    bool phase7_pi=false;
    bool mvp2_estimator=false, mvp3_transition=false, mvp24_derate_ff=false, mvp25_pi=false, mvp26_guard=false, mvp26_ident=false;
    static Config phase7_pi_mock(){
        Config r;r.phase7_pi=true;r.transition_grace=false;r.fixed_duty=false;
        r.target=287;r.derate_target=209;r.duty_max=600;r.normal_duty=600;r.derate_duty=450;
        r.max_rpm=real_motor::max_rpm;r.max_ma=real_motor::max_ma;
        r.min_mv=real_motor::min_mv;r.max_mv=real_motor::max_mv;
        r.max_sample_age=100;r.pid_ms=50;
        r.kp=1.25;r.ki=3.0;r.kd=0;
        return r;
    }
    static Config r35e_pi_mock(){Config r=phase7_pi_mock();r.target=279.66;r.derate_target=203.58;return r;}
    static Config r35e_mvp2_mock(){auto r=r35e_pi_mock();r.mvp2_estimator=true;return r;}
    static Config r35e_mvp3_mock(){auto r=r35e_mvp2_mock();r.mvp3_transition=true;return r;}
#endif
    static Config anchor_mock(){Config r;r.transition_grace=true;r.ki=6.0;return r;}
    static Config fixed_duty_mock(){
        Config r=anchor_mock();r.fixed_duty=true;r.duty_max=600;
        return r;
    }
    static Config fixed_duty_real(bool approved_grace=false){
        Config r=fixed_duty_mock();r.allow_mock=false;
        // Means candidate constraints selected, not measured safety certification.
        r.real_limits_verified=true;r.transition_grace=approved_grace;
        r.max_rpm=real_motor::max_rpm;r.max_ma=real_motor::max_ma;
        r.min_mv=real_motor::min_mv;r.max_mv=real_motor::max_mv;
        r.duty_max=real_motor::normal_duty;r.max_sample_age=real_motor::max_age_ms;
        return r;
    }
    static Config real_pi_candidate(){
        auto r=fixed_duty_real(false);r.fixed_duty=false;r.real_pi=true;
        r.target=279.66;r.derate_target=203.58;r.kp=2.5;r.ki=6;r.kd=0;r.pid_ms=50;
        return r;
    }
    static Config real_pi_h6b(){auto r=real_pi_candidate();r.h6b=true;return r;}
    static Config real_read_only(){
        Config r;r.allow_mock=false;r.real_limits_verified=false;
        r.target=r.derate_target=r.ramp_rpm_s=r.max_rpm=r.max_ma=r.min_mv=r.max_mv=r.kp=r.ki=r.kd=0;r.duty_max=0;return r;
    }
};
struct Statistics {u32 bad_frame=0,rejected=0,invalid_diag=0,accepted=0,tx_drops=0,trace_drops=0;std::array<u32,TRANSITION_COUNT> fired{};};
struct LifecycleEvent {u32 ms;Mode mode;u32 run,reason;double target;};
class Datapath final:public ActionPort {
    Hal& h; Config c;
    u32 round=0,now=0,run_allocator=0;
    bool boot_ok=false,boot_terminal=false,initialization_fault=false,late_stop=false;
    u32 late_reason=0,local_reason=0,policy_reason=0,prior_late=0;
    bool local_ok=false,config_ok=false,calc_due=false,candidate_valid=false;
    bool bounded_enable=false;
    u16 bounded_duty=0;
    u32 candidate_generation=0,candidate_run=0;
    Ops ops{};
    MeasurementSnapshot f1_{}; Supervision f2_{}; ProtectionRequest f3a_{};SafetyVeto f3b_{};
    DriveAuthorization f4_{};ActuationReport f5_{};RunContext f6_{};
    EncoderObs encoder{}; SupplyObs supply{};
    bool peer=false,ready=false,have_diag=false,have_window=false,packet_ok=false;
    u32 peer_boot=0,peer_seq=0,hb_ms=0,diag_ms=0,window=0;
    mg1::Packet packet{}; mg1::Frame parse{};bool discard=false;
    struct History {bool valid=false;u32 seq=0,run=0,ms=0;};
    std::array<History,64> history{};std::size_t hist_next=0;
    struct Tx {mg1::Frame frame;u8 type;u32 seq,run,generation;};
    FixedQueue<Tx,4> tx;u32 send_seq=0,last_hb=0,last_tele=0;bool hb_due_init=true,tele_due_init=true;
    unsigned high=0,normal=0,post_high=0;
    // H6b evidence only. Does not renew or defer MG/1 deadlines.
    bool h6b_band=false,h6b_ref_ok=false,h6b_confirmed=false;
    u32 h6b_band_ms=0,h6b_last_ref=0;unsigned h6b_normals=0;
    static constexpr u32 h6b_requal_ms=4000,h6b_stable_ms=512;
    // Local transition epoch, never serialized. One absolute deadline per target change.
    bool transition_open=false, transition_settled=false, band_tracking=false, post_settle_frame=false;
    u32 transition_ms=0, band_ms=0;
    // Only selectable in the isolated host candidate. Never enabled by Arduino.
    bool mvp_epoch() const {
#ifndef ARDUINO
        return c.mvp3_transition&&h.is_mock()&&config_ok;
#else
        return false;
#endif
    }
    u32 stable_requirement()const{return mvp_epoch()?512u:Config::stable_ms;}
    void begin_transition();
    void update_transition();
    bool first_normal=false,first_warn=false,warn=false,derate=false,clear_warn=false;
    double ref=0,integ=0,prev_error=0,candidate=0;u32 pid_at=0,pid_generation=0,pid_run=0;bool pid_valid=false;
    Phase7PiMock phase7_pi_{};
    void phase7_pi_candidate();
    bool pi_selected()const {
#ifndef ARDUINO
        return c.real_pi||c.phase7_pi;
#else
        return c.real_pi;
#endif
    }
    Statistics stats_{}; FixedLog<LifecycleEvent,128> events_;
    bool valid_config() const;
    bool drive_gate()const;
    bool enforce_limits()const;
    bool within_limits()const;
    void snapshot();
    bool samples_ok(u32 at) const;
    u32 safety_reason(bool running)const;
    bool persistent_fault()const;
    void read_rpm();void read_supply();void publish_measurement();
    void parse_rx();void supervise();
    void count_diag();void evaluate_policy();void protection();void rebind();
    void commit(Mode m);
    void clear_run();
    void reset_pid();
    void reference();void pid();void fixed_duty_candidate();void hold();void bound();void actuate();void disable(u32 cause=0);
    void build_tx();void poll_tx();
public:
    Datapath(Hal& hw,u32 board_boot=0x55667788,Config config={}):h(hw),c(config){f6_.boot=board_boot;}
    void enter(Step s,Guards& r) override;
    Guards lifecycle_guards(bool boot) override;
    void transition(Transition t) override {++stats_.fired[static_cast<unsigned>(t)];}
    void fail_closed() override {late_reason|=OVERRUN;disable(OVERRUN);}
    const MeasurementSnapshot& f1()const{return f1_;}
    const Supervision& f2()const{return f2_;}
    const ProtectionRequest& f3a()const{return f3a_;}
    const SafetyVeto& f3b()const{return f3b_;}
    const DriveAuthorization& f4()const{return f4_;}
    const ActuationReport& f5()const{return f5_;}
    const RunContext& f6()const{return f6_;}
    const Statistics& stats()const{return stats_;}
    const FixedLog<LifecycleEvent,128>& events()const{return events_;}
    unsigned high_count()const{return high;} unsigned post_count()const{return post_high;}
    const Phase7PiMock& phase7_pi_state()const{return phase7_pi_;}
    bool h6b_requalified()const{return h6b_confirmed;}
    unsigned h6b_normal_count()const{return h6b_normals;}
    double reference_rpm()const{return ref;}
    bool grace_active()const{return transition_open;}
    bool target_settled()const{return transition_settled;}
    u32 grace_elapsed()const{return transition_open?age(now,transition_ms):0;}
};
}
