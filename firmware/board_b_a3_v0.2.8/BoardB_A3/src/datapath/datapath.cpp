#include "datapath.hpp"
#include <cmath>
#include <algorithm>
#include <limits>
namespace a3 {
bool Datapath::drive_gate()const{
    return h.motion_permitted() && (h.is_mock()?c.allow_mock:c.real_limits_verified);
}
bool Datapath::enforce_limits()const{return h.is_mock()||c.real_limits_verified;}
bool Datapath::valid_config()const{
    if(c.h6b&&!c.real_pi)return false;
#ifndef ARDUINO
    if((c.mvp26_guard||c.mvp26_ident)&&!c.mvp25_pi)return false;
    if(c.mvp25_pi&&(!c.phase7_pi||!c.mvp2_estimator||!c.mvp24_derate_ff||c.mvp3_transition||c.transition_grace||!h.is_mock()||c.real_limits_verified))return false;
    if(c.mvp24_derate_ff&&(!c.phase7_pi||!c.mvp2_estimator||c.mvp3_transition||c.transition_grace||!h.is_mock()||c.real_limits_verified))return false;
    if((c.mvp2_estimator||c.mvp3_transition)&&(!c.phase7_pi||!h.is_mock()||c.real_limits_verified||
       c.target!=279.66||c.derate_target!=203.58||(!c.mvp2_estimator&&c.mvp3_transition)))return false;
    // Cannot authorize even a host or shim HAL which reports itself as real.
    if(c.phase7_pi&&(!h.is_mock()||!c.allow_mock||c.real_limits_verified||
       c.fixed_duty||c.transition_grace||!((c.target==287&&c.derate_target==209)||(c.target==279.66&&c.derate_target==203.58))||
       c.normal_duty!=600||c.derate_duty!=450||c.duty_max!=600||
       c.ramp_duty_per_s!=1000||c.ramp_rpm_s!=250||c.pid_ms!=50||c.max_sample_age!=100||c.kd!=0||
       c.max_rpm>real_motor::max_rpm||c.max_ma>real_motor::max_ma||
       c.min_mv<real_motor::min_mv||c.max_mv>real_motor::max_mv))return false;
#endif
    if(c.real_pi&&(h.is_mock()||!c.real_limits_verified||c.allow_mock||c.fixed_duty||c.transition_grace||
       c.target!=279.66||c.derate_target!=203.58||c.kp!=2.5||c.ki!=6||c.kd!=0||
       c.pid_ms!=50||c.max_sample_age!=100||c.ramp_rpm_s!=250||c.ramp_duty_per_s!=1000))return false;
    // Real read-only may acquire/report without any assumed motor ratings.
    if(!h.is_mock()&&!c.real_limits_verified)
        return f6_.boot!=0&&c.max_sample_age>=20&&c.max_sample_age<0x80000000u&&c.pid_ms>0&&c.pid_ms<=100;

    if(c.fixed_duty&&(c.normal_duty==0||c.normal_duty>600||
        c.normal_duty>c.duty_max||c.derate_duty==0||c.derate_duty>=c.normal_duty||
        !std::isfinite(c.ramp_duty_per_s)||c.ramp_duty_per_s<=0||c.ramp_duty_per_s>1000))
        return false;
    if(!h.is_mock()&&((!c.fixed_duty&&!c.real_pi)||c.allow_mock||c.normal_duty!=real_motor::normal_duty||
        c.derate_duty!=real_motor::derate_duty||c.duty_max!=real_motor::normal_duty||
        c.max_rpm>real_motor::max_rpm||c.max_ma>real_motor::max_ma||
        c.min_mv<real_motor::min_mv||c.max_mv>real_motor::max_mv))return false;
    return f6_.boot!=0 && std::isfinite(c.target) && c.target>0 && std::isfinite(c.derate_target) && c.derate_target>0 && c.derate_target<c.target &&
        (!c.transition_grace||((h.is_mock()||c.real_limits_verified)&&c.target==287&&c.derate_target==209)) && std::isfinite(c.max_rpm) && c.max_rpm>=c.target &&
        std::isfinite(c.ramp_rpm_s)&&c.ramp_rpm_s>0 && std::isfinite(c.max_ma)&&c.max_ma>0 &&
        std::isfinite(c.min_mv)&&std::isfinite(c.max_mv)&&c.min_mv>0&&c.max_mv>=c.min_mv &&
        std::isfinite(c.kp)&&c.kp>=0&&std::isfinite(c.ki)&&c.ki>=0&&std::isfinite(c.kd)&&c.kd>=0 &&
        c.duty_max>0&&c.duty_max<=1000&&c.max_sample_age>=20&&c.max_sample_age<0x80000000u&&c.pid_ms>0&&c.pid_ms<=100;
}
void Datapath::snapshot(){
    ++round;now=h.clock_ms();ops=h.take_edges();late_stop=false;
    prior_late=late_reason;late_reason=0;config_ok=valid_config();
}
bool Datapath::samples_ok(u32 at)const{
    return f1_.rpm_ok&&f1_.current_ok&&f1_.supply_ok &&
      age(at,f1_.rpm_ms)<=c.max_sample_age&&age(at,f1_.current_ms)<=c.max_sample_age&&age(at,f1_.supply_ms)<=c.max_sample_age;
}
bool Datapath::within_limits()const{
    return f1_.rpm<=c.max_rpm&&std::abs(f1_.ma)<=c.max_ma&&
        (h.is_mock()||f1_.ma>=real_motor::min_ma)&&f1_.mv>=c.min_mv&&f1_.mv<=c.max_mv;
}
u32 Datapath::safety_reason(bool running)const{
    u32 reason=0;
    if(running&&c.real_pi&&age(h.clock_ms(),f6_.start_ms)>=real_motor::trial_ms)reason|=TRIAL_LIMIT;
    if(h.safety_state().hard||h.safety_state().cutoff)reason|=LOCAL;
    if(running&&!h.is_mock()&&c.real_limits_verified&&!h.motion_permitted())reason|=LOCAL;
    if(h.safety_state().overrun)reason|=OVERRUN;
    if(initialization_fault || h.hardware_fault() || !f5_.known)reason|=HAL;
    if(running&&(!samples_ok(h.clock_ms())||!config_ok))reason|=(!config_ok?CONFIG:SENSOR);
    if(enforce_limits()&&(h.is_mock()||running)&&((f1_.rpm_ok&&f1_.rpm>c.max_rpm)||(f1_.current_ok&&(std::abs(f1_.ma)>c.max_ma||(!h.is_mock()&&f1_.ma<real_motor::min_ma)))||
       (f1_.supply_ok&&(f1_.mv<c.min_mv||f1_.mv>c.max_mv))))reason|=LOCAL;
    return reason;
}
bool Datapath::persistent_fault()const {
    return safety_reason(false)!=0 || !config_ok || !samples_ok(h.clock_ms()) || h.overflow_pending() ||
        (!h.is_mock()&&c.real_limits_verified&&!within_limits());
}
void Datapath::read_rpm(){
    if(encoder.status==Status::OK){
        double cpr=h.counts_per_rev();int sign=h.direction_sign();
        double rpm=(encoder.elapsed_ms&&cpr>0&&(sign==1||sign==-1))?60000.0*double(encoder.delta)*sign/(cpr*encoder.elapsed_ms):-1;
        f1_.rpm_ok=std::isfinite(rpm)&&rpm>=0&&rpm<=6553.5;
        if(f1_.rpm_ok){f1_.rpm=rpm;f1_.rpm_ms=encoder.sample_ms;}
    }else if(encoder.status==Status::ERROR||encoder.status==Status::TIMEOUT)f1_.rpm_ok=false;
}
void Datapath::read_supply(){
    if(supply.status==Status::OK){
        f1_.current_ok=std::isfinite(supply.ma)&&supply.ma>=-32768&&supply.ma<=32767;
        f1_.supply_ok=std::isfinite(supply.mv)&&supply.mv>=0&&supply.mv<=65535;
        if(f1_.current_ok){f1_.ma=supply.ma;f1_.current_ms=supply.sample_ms;}
        if(f1_.supply_ok){f1_.mv=supply.mv;f1_.supply_ms=supply.sample_ms;}
    }else if(supply.status==Status::ERROR||supply.status==Status::TIMEOUT)f1_.current_ok=f1_.supply_ok=false;
}
void Datapath::publish_measurement(){
    f1_.rpm_ok=f1_.rpm_ok&&age(h.clock_ms(),f1_.rpm_ms)<=c.max_sample_age;
    f1_.current_ok=f1_.current_ok&&age(h.clock_ms(),f1_.current_ms)<=c.max_sample_age;
    f1_.supply_ok=f1_.supply_ok&&age(h.clock_ms(),f1_.supply_ms)<=c.max_sample_age;
    f1_.error=(f1_.rpm_ok?0u:1u)|(f1_.current_ok?0u:2u)|(f1_.supply_ok?0u:4u);
    f1_.generation=round;
}
void Datapath::parse_rx(){
    packet_ok=false;f2_={};
    if(h.take_overflow()){parse={};discard=true;f2_.overflow=true;return;}
    u8 b=0;
    // At most 84 bytes and one complete nonempty frame each scan.
    for(unsigned i=0;i<84 && h.recv(b);++i){
        if(b==0){
            if(discard){discard=false;parse={};return;}
            if(!parse.size)continue;
            parse.bytes[parse.size++]=0;
            packet_ok=mg1::decode(parse,packet);parse={};
            if(!packet_ok)++stats_.bad_frame;
            return;
        }
        if(discard)continue;
        if(parse.size>=83){discard=true;parse={};++stats_.bad_frame;}
        else parse.bytes[parse.size++]=b;
    }
}
void Datapath::begin_transition(){
    // A derate entered before startup qualification cannot renew the existing epoch.
    const bool carry=mvp_epoch()&&transition_open;
    transition_open=(c.transition_grace&&(h.is_mock()||c.real_limits_verified))||mvp_epoch();
    transition_settled=false;band_tracking=false;post_settle_frame=false;
    if(!carry)transition_ms=now;
    band_ms=now;
}
void Datapath::update_transition(){
    if(!transition_open)return;
    bool in_band=samples_ok(now)&&std::abs(f1_.rpm-f6_.target)<=Config::anchor_band_rpm;
    if(!in_band){band_tracking=false;transition_settled=false;return;}
    if(!band_tracking){band_tracking=true;band_ms=now;}
    transition_settled=age(now,band_ms)>=stable_requirement();
}
void Datapath::supervise(){
    bool running=active(f6_.mode);
    // CR-04 deadline before accepting this scan's frame.
    f2_.heartbeat_expired=running&&(!peer||age(now,hb_ms)>=500);
    update_transition();post_settle_frame=false;
    h6b_ref_ok=false;
    if(c.h6b&&f6_.mode==Mode::DERATING){
        const bool in_band=samples_ok(now)&&std::abs(f1_.rpm-c.derate_target)<=Config::anchor_band_rpm;
        if(!in_band){h6b_band=false;h6b_normals=0;}
        else if(!h6b_band){h6b_band=true;h6b_band_ms=now;}
    }
    // Never extend the heartbeat, local safety, history age, or true diagnosis freshness.
    // A transition may defer ONLY the diagnosis timeout, to a non-renewable absolute deadline.
    bool hard_deadline=transition_open&&age(now,transition_ms)>=Config::transition_limit_ms;
    f2_.startup_expired=running&&!have_diag&&(transition_open?hard_deadline:age(now,f6_.start_ms)>=2500);
    f2_.diag_expired=running&&have_diag&&(transition_open?hard_deadline:age(now,diag_ms)>=1500);
    if(packet_ok){
        auto b=packet.p.data();
        if(packet.type==1&&b[0]==1){
            bool new_peer=!peer||peer_boot!=packet.boot;
            if(new_peer || newer(packet.seq,peer_seq)){
                if(new_peer){f2_.peer_reboot=peer&&running;have_window=false;peer_boot=packet.boot;}
                peer=true;peer_seq=packet.seq;ready=(b[1]&1)!=0;hb_ms=now;
            }else ++stats_.rejected;
        }else if(packet.type==3&&peer&&packet.boot==peer_boot&&newer(packet.seq,peer_seq)){
            peer_seq=packet.seq; // legal packet sequence consumed, even if diagnosis rejected
            if(b[19]!=1){++stats_.invalid_diag;}
            else {
                u32 boot=mg1::get32(b),run=mg1::get32(b+4),w=mg1::get32(b+8),tele=mg1::get32(b+12);
                bool hist=false, post_hist=false, h6b_hist=false;
                for(auto const& x:history)
                    if(x.valid&&x.run==run&&x.seq==tele&&age(now,x.ms)<=1200){
                        hist=true;
                        // Telemetry reference must come after an uninterrupted 512 ms in the low-speed band.
                        if(c.h6b&&f6_.mode==Mode::DERATING&&h6b_band&&age(now,h6b_band_ms)>=h6b_stable_ms&&
                           age(now,x.ms)<=age(now,h6b_band_ms)-h6b_stable_ms)h6b_hist=true;
                        // Reference TELEMETRY must have been sent at/after stable qualification.
                        if(transition_settled&&age(now,band_ms)>=stable_requirement()&&
                           age(now,x.ms)<=age(now,band_ms)-stable_requirement())post_hist=true;
                    }
                if(running&&boot==f6_.boot&&run==f6_.run&&hist&&(!have_window||newer(w,window))
                    && !f2_.heartbeat_expired&&!f2_.startup_expired&&!f2_.diag_expired
                    // Do not accept a healthy result from the wrong or unqualified stage.
                    && !(mvp_epoch()&&transition_open&&b[18]==0&&!post_hist)){
                    have_window=true;window=w;have_diag=true;diag_ms=now;
                    f2_.accepted={true,peer_boot,boot,run,w,tele,now,b[18],mg1::get16(b+16),b[20]};++stats_.accepted;
                    // A valid result actually received after target settling closes the epoch.
                    // Replay results verify this handshake, not real-speed diagnostic accuracy.
                    h6b_ref_ok=h6b_hist;
                    post_settle_frame=post_hist;
                    if(transition_open&&post_settle_frame&&
                      (f6_.mode!=Mode::DERATING||age(now,f6_.derate_ms)>=1000))
                        transition_open=false;
                }else ++stats_.rejected;
            }
        }else ++stats_.rejected;
    }
    f2_.peer_present=peer;f2_.peer_boot=peer_boot;f2_.peer_ready=ready;
    f2_.peer_fresh=peer&&age(now,hb_ms)<500;
    f2_.have_valid_diag=have_diag;f2_.diag_fresh=have_diag&&age(now,diag_ms)<1500;
}
void Datapath::count_diag(){
    first_normal=first_warn=warn=derate=clear_warn=false;policy_reason=0;
    auto const& a=f2_.accepted;
    if(!a.valid)return;
    if(c.real_pi&&!c.h6b&&a.severity>=1&&a.severity<=3)policy_reason|=TRIAL_WARNING;
    if(a.severity==3){policy_reason|=SEVERE;return;}
    if(f6_.mode==Mode::DERATING){
        if(c.h6b){
            if(a.severity!=0||!h6b_ref_ok)h6b_normals=0;
            else if(h6b_normals==0||newer(a.telemetry,h6b_last_ref)){
                h6b_last_ref=a.telemetry;h6b_normals=std::min(2u,h6b_normals+1);
            }else h6b_normals=0; // Reused telemetry reference is not independent confirmation.
            if(h6b_normals>=2&&age(now,f6_.derate_ms)<h6b_requal_ms)h6b_confirmed=true;
        }
        if(age(a.rx_ms,f6_.derate_ms)>=1000&&(!c.transition_grace||post_settle_frame)){
            post_high=a.severity==2?std::min(2u,post_high+1):0;
            if(post_high>=2)policy_reason|=PERSISTENT;
        }
        return;
    }
    high=a.severity==2?std::min(2u,high+1):0;
    normal=a.severity==0?std::min(2u,normal+1):0;
    first_normal=a.severity==0;first_warn=a.severity==1||a.severity==2;
    warn=a.severity==1||a.severity==2;derate=high>=2;clear_warn=normal>=2;
}
void Datapath::evaluate_policy(){
    // Extra fail-closed H6b trial budget; not a grace period.
    // Strict link/diagnosis protection remains effective throughout the transition.
    if(c.h6b&&f6_.mode==Mode::DERATING&&!h6b_confirmed&&age(now,f6_.derate_ms)>=h6b_requal_ms)
        policy_reason|=H6B_REQUAL_TIMEOUT;
    if(f2_.heartbeat_expired)policy_reason|=HEARTBEAT;
    if(f2_.startup_expired)policy_reason|=STARTUP_TIMEOUT;
    if(f2_.diag_expired)policy_reason|=DIAG;
    if(f2_.peer_reboot)policy_reason|=REBOOT;
    if(f2_.overflow)policy_reason|=OVERFLOW;
}
void Datapath::protection(){
    u32 reason=local_reason|policy_reason|prior_late;
    Request req=reason?Request::FAULT:derate?Request::DERATE:warn?Request::WARNING:clear_warn?Request::CLEAR_WARNING:Request::NONE;
    f3a_={f6_.generation,f6_.run,reason,req,local_ok,local_ok};
    f3b_={f6_.generation,f6_.run,reason,reason!=0||!active(f6_.mode)};
}
void Datapath::rebind(){
    // Do not consume F2 again. Current local safety plus this scan's hard evidence.
    u32 reason=safety_reason(active(f6_.mode))|f3a_.reason;
    if(active(f6_.mode)&&reason)late_reason|=reason;
    f3b_={f6_.generation,f6_.run,reason,reason!=0||!f4_.allow||!samples_ok(h.clock_ms())};
}
void Datapath::clear_run(){
    have_diag=have_window=false;diag_ms=window=0;high=normal=post_high=0;
    for(auto& x:history)x={};
    h6b_band=h6b_ref_ok=h6b_confirmed=false;h6b_normals=0;h6b_band_ms=h6b_last_ref=0;
    hist_next=0;transition_open=transition_settled=band_tracking=false;reset_pid();
}
void Datapath::reset_pid(){
    ref=integ=prev_error=candidate=0;pid_valid=false;candidate_valid=false;
    phase7_pi_.reset();
}
void Datapath::commit(Mode m){
    Mode prior=f6_.mode;
    f6_.mode=m;++f6_.generation;
    if(m==Mode::IDLE){
        f6_.run=0;f6_.target=0;f6_.reason=0;f6_.latched=false;clear_run();
    }else if(m==Mode::STARTUP){
        clear_run();f6_.run=++run_allocator;f6_.start_ms=now;f6_.target=c.target;f6_.reason=0;f6_.latched=false;begin_transition();
    }else if(m==Mode::DERATING){
        f6_.target=c.derate_target;begin_transition();f6_.derate_ms=now;post_high=0;ref=std::min(ref,f6_.target);integ=0;
    }else if(m==Mode::FAULT_LATCHED){
        f6_.latched=true;f6_.reason=f3a_.reason|late_reason|prior_late;
        if(prior==Mode::BOOT&&!boot_ok)f6_.reason|=(!valid_config()?CONFIG:HAL);
        f6_.target=0;transition_open=transition_settled=band_tracking=false;reset_pid();
    }
    f4_={f6_.generation,f6_.run,f6_.target,active(m),m==Mode::STARTUP,m};
    if(!events_.push_back({now,m,f6_.run,f6_.reason,f6_.target}))++stats_.trace_drops;
}
Guards Datapath::lifecycle_guards(bool boot){
    Guards r{};
    if(boot){r.boot_terminal=boot_terminal;r.boot_ok=boot_ok;return r;}
    r.H=f3a_.reason!=0||f3a_.generation!=f6_.generation||f3a_.run!=f6_.run;
    r.start=ops.start;r.stop=ops.stop;r.reset=ops.reset;
    r.peer_ready_fresh=f2_.peer_ready&&f2_.peer_fresh;
    r.local_start_ok=f3a_.local_start_ok;r.local_reset_ok=f3a_.local_reset_ok;
    r.profile_gate=drive_gate();r.config_ok=config_ok&&run_allocator!=UINT32_MAX;
    r.fault_latched=f6_.latched;r.disable_confirmed=f5_.known&&!f5_.enable;
    r.persistent_fault=persistent_fault()||f2_.overflow;
    r.first_normal=first_normal;r.first_warn=first_warn;r.warn=warn;r.derate=derate;r.clear_warn=clear_warn;
    return r;
}
void Datapath::reference(){
    if(!f4_.allow||f3b_.inhibit){reset_pid();return;}
    double dt=pid_valid?double(age(now,pid_at))/1000.0:0.0;
    ref=std::min(f4_.target,ref+c.ramp_rpm_s*dt);
}
void Datapath::fixed_duty_candidate(){
    // Reuse existing GRAFCET timing/generation and confirmed actuation reports.
    // No feedback adjustment, no PID gain. Independent HAL gate remains necessary.
    candidate_generation=f4_.generation;candidate_run=f4_.run;candidate_valid=false;
    if((!h.is_mock()&&!c.real_limits_verified)||!config_ok||!f4_.allow||f3b_.inhibit||!samples_ok(h.clock_ms())){
        reset_pid();return;
    }
    const u32 elapsed=pid_valid&&pid_run==f4_.run?age(now,pid_at):0;
    if(elapsed>100){reset_pid();return;}
    const u16 previous=f5_.known&&f5_.enable&&f5_.run==f4_.run?f5_.duty:0;
    const bool derate=f4_.mode==Mode::DERATING;
    const double limit=derate?c.derate_duty:c.normal_duty;
    // Limit upward slew, never increase after entering DERATING even if it occurred
    // early in startup. Stop/fault bypass this candidate and command zero immediately.
    candidate=derate?std::min(double(previous),limit):
        std::min(limit,double(previous)+std::floor(c.ramp_duty_per_s*elapsed/1000.0));
    candidate_valid=std::isfinite(candidate);
    pid_valid=candidate_valid;pid_at=now;pid_run=f4_.run;pid_generation=f4_.generation;
}
void Datapath::phase7_pi_candidate(){
    candidate_generation=f4_.generation;candidate_run=f4_.run;candidate_valid=false;
    if((c.real_pi?h.is_mock():!h.is_mock())||!config_ok||!f4_.allow||f3b_.inhibit||!samples_ok(h.clock_ms())){
        reset_pid();return;
    }
    if(pid_valid&&pid_run!=f4_.run){reset_pid();late_reason|=CONFIG;return;}
    const auto action_elapsed=pid_valid?age(now,pid_at):0u;
    const auto sample_elapsed=phase7_pi_.have_sample?age(f1_.rpm_ms,phase7_pi_.sample_ms):0u;
    if(action_elapsed>100||sample_elapsed>100){reset_pid();late_reason|=SENSOR;return;}
    const double prior=f5_.known&&f5_.enable&&f5_.run==f4_.run?f5_.duty:0;
    const bool derate=f4_.mode==Mode::DERATING;
    const auto integration_elapsed=std::min(sample_elapsed,age(now,f6_.start_ms));
    bool est=c.real_pi,ff=c.real_pi,pi=c.real_pi,guard=c.real_pi,ident=c.real_pi;
#ifndef ARDUINO
    est|=c.mvp2_estimator;ff|=c.mvp24_derate_ff;pi|=c.mvp25_pi;guard|=c.mvp26_guard;ident|=c.mvp26_ident;
#endif
    candidate=phase7_pi_.compute(ref,f1_.rpm,f1_.rpm_ms,integration_elapsed/1000.0,action_elapsed/1000.0,
                                 prior,derate,derate&&age(now,f6_.derate_ms)<1000,
                                 c.kp,c.ki,c.ramp_duty_per_s,c.duty_max,c.derate_duty,c.target,c.derate_target,est,ff,pi,guard,ident);
    candidate_valid=std::isfinite(candidate)&&std::isfinite(phase7_pi_.integral)&&
                    candidate>=0&&candidate<=phase7_pi_.cap;
    if(!candidate_valid){reset_pid();late_reason|=CONFIG;return;}
    pid_valid=true;pid_at=now;pid_run=f4_.run;pid_generation=f4_.generation;
}
void Datapath::pid(){
    if(pi_selected()){phase7_pi_candidate();return;}
    if(c.fixed_duty){fixed_duty_candidate();return;}
    candidate_generation=f4_.generation;candidate_run=f4_.run;candidate_valid=false;
    if(!f4_.allow||f3b_.inhibit||!samples_ok(h.clock_ms())){reset_pid();return;}
    double e=ref-f1_.rpm, dt=pid_valid?double(age(now,pid_at))/1000.0:0;
    if(pid_valid&&(dt<=0||dt>0.1)){reset_pid();return;}
    double p=c.kp*e,d=pid_valid?c.kd*(e-prev_error)/dt:0.0;
    double trial=integ+c.ki*e*dt;
    // Conditional integration; also honor the confirmed prior saturation.
    double u=p+trial+d;
    if((u>=0&&u<=c.duty_max) || (u>c.duty_max&&e<0) || (u<0&&e>0))
        if(!(f5_.known&&f5_.last_confirmed>=c.duty_max&&e>0))integ=trial;
    candidate=p+integ+d;
    candidate_valid=std::isfinite(candidate);
    pid_valid=candidate_valid;pid_at=now;pid_run=f4_.run;pid_generation=f4_.generation;prev_error=e;
}
void Datapath::hold(){
    candidate_generation=f4_.generation;candidate_run=f4_.run;
    candidate_valid=f4_.allow&&f5_.known&&f5_.enable&&f5_.generation==f4_.generation&&f5_.run==f4_.run&&f5_.duty<=c.duty_max;
    candidate=f5_.duty;
}
void Datapath::bound(){
    bounded_enable=candidate_valid&&f4_.allow&&!f3b_.inhibit&&candidate_generation==f4_.generation&&candidate_run==f4_.run&&
      f3b_.generation==f4_.generation&&f3b_.run==f4_.run&&samples_ok(h.clock_ms());
    if(pi_selected()&&f4_.mode==Mode::DERATING){
        // A323 enforces independently of A322, including X325 held values.
        const double prior=f5_.known&&f5_.enable&&f5_.run==f4_.run?f5_.duty:0;
        if(candidate>std::min(prior,double(c.derate_duty)))bounded_enable=false;
    }
    bounded_duty=bounded_enable?static_cast<u16>(std::lround(std::clamp(candidate,0.0,double(c.duty_max)))):0;
}
void Datapath::disable(u32 cause){
    // This path belongs to A324, including boot and fail-closed wrapper.
    auto s=h.apply(false,0);
    f5_={f4_.generation,f4_.run,h.clock_ms(),0,0,false,s==Status::OK,s};
    if(s!=Status::OK)late_reason|=HAL;
    late_reason|=cause;
}
void Datapath::actuate(){
    bool stop_late=h.poll_late_stop();
    late_stop=stop_late;
    u32 reason=safety_reason(active(f6_.mode));
    if(h.overflow_pending())reason|=OVERFLOW;
    if(reason||late_reason||stop_late||!bounded_enable||!f4_.allow||f3b_.inhibit||
        f4_.generation!=f6_.generation||f4_.run!=f6_.run||f3b_.generation!=f4_.generation||f3b_.run!=f4_.run||
        candidate_generation!=f4_.generation||candidate_run!=f4_.run||!samples_ok(h.clock_ms())||!drive_gate()){
        disable(reason);if(!f4_.allow)reset_pid();return;
    }
    auto s=h.apply(true,bounded_duty);
    if(s!=Status::OK){disable(HAL);return;}
    f5_={f4_.generation,f4_.run,h.clock_ms(),bounded_duty,bounded_duty,true,true,s};
}
void Datapath::build_tx(){
    // Never enqueue an active-state frame after a newly discovered hard fault/late STOP.
    if(!f6_.boot||f6_.mode==Mode::BOOT||(active(f6_.mode)&&(late_reason||late_stop)))return;
    bool local_fault=(!f5_.known||(f6_.reason&(LOCAL|SENSOR|HAL|OVERFLOW|OVERRUN|CONFIG)));
    auto push=[&](mg1::Packet const& p){
        if(tx.size()>=4){++stats_.tx_drops;return;}
        tx.push_back({mg1::encode(p),p.type,p.seq,f6_.run,f6_.generation});
    };
    if(hb_due_init||age(now,last_hb)>=100){
        hb_due_init=false;last_hb=now;
        u8 flags=(boot_ok?1:0)|(local_fault?4:0)|(active(f6_.mode)?8:0);
        push(mg1::heartbeat(f6_.boot,send_seq++,now,2,flags,f6_.run));
    }
    if(tele_due_init||age(now,last_tele)>=50){
        tele_due_init=false;last_tele=now;
        u8 v=(f1_.rpm_ok?1:0)|(f1_.current_ok?2:0)|(f1_.supply_ok?4:0)|(local_fault?8:0);
        push(mg1::telemetry(f6_.boot,send_seq++,now,f6_.run,
            f1_.rpm_ok?static_cast<u16>(std::lround(f1_.rpm*10)):0,
            f1_.supply_ok?static_cast<u16>(std::lround(f1_.mv)):0,
            f1_.current_ok?static_cast<std::int16_t>(std::lround(f1_.ma)):0,
            f5_.duty,static_cast<u8>(f6_.mode),v));
    }
}
void Datapath::poll_tx(){
    // Mock pending means transmission has not begun; obsolete frames can be dropped.
    for(unsigned i=0;i<4&&!tx.empty();++i){
        auto const& t=tx.front();
        bool stale=t.generation!=f6_.generation||t.run!=f6_.run||(active(f6_.mode)&&(late_reason||late_stop));
        if(stale&&!h.tx_inflight()){
            ++stats_.tx_drops;tx.pop_front();continue;
        }
        auto status=h.transmit(t.frame);
        if(status==Status::PENDING)break;
        if(status==Status::OK&&!stale&&t.type==2){
            history[hist_next]={true,t.seq,t.run,h.clock_ms()};hist_next=(hist_next+1)%history.size();
        }else if(status!=Status::OK||stale)++stats_.tx_drops;
        tx.pop_front();
    }
}
void Datapath::enter(Step s,Guards& r){
    switch(s){
        case Step::X300: now=h.clock_ms();disable();initialization_fault=!h.initialized();boot_ok=h.initialized()&&f5_.known&&valid_config();boot_terminal=r.boot_terminal=true;break;
        case Step::X301: snapshot();r.snapshot_ready=true;break;
        case Step::X310: r.meas_context=true;break;
        case Step::X311: encoder=h.encoder();r.encoder_terminal=true;break;
        case Step::X312: read_rpm();r.rpm_terminal=true;break;
        case Step::X313: supply=h.supply();read_supply();r.supply_terminal=true;break;
        case Step::X314: publish_measurement();break;
        case Step::X340R: parse_rx();r.rx_poll_terminal=true;break;
        case Step::X341R: supervise();r.supervise_terminal=true;break;
        case Step::X330: r.protect_context=true;break;
        case Step::X331: local_reason=safety_reason(active(f6_.mode));local_ok=local_reason==0&&config_ok&&samples_ok(h.clock_ms())&&
                (h.is_mock()||!c.real_limits_verified||within_limits());r.local_terminal=true;break;
        case Step::X332: count_diag();r.count_terminal=true;break;
        case Step::X333: evaluate_policy();r.policy_terminal=true;break;
        case Step::X334: protection();break;
        case Step::X306: rebind();r.veto_bound=true;break;
        case Step::X320:
            calc_due=f4_.allow&&!f3b_.inhibit&&(!pid_valid||pid_run!=f4_.run||pid_generation!=f4_.generation||age(now,pid_at)>=c.pid_ms);
            if(pi_selected())
                calc_due=f4_.allow&&!f3b_.inhibit&&(!pid_valid||pid_run!=f4_.run||
                    pid_generation!=f4_.generation||!phase7_pi_.have_sample||
                    f1_.rpm_ms!=phase7_pi_.sample_ms);
            r.control_ready=true;r.calc_due=calc_due;break;
        case Step::X321: reference();r.reference_terminal=true;break;
        case Step::X322: pid();r.pid_terminal=true;break;
        case Step::X325: hold();r.hold_terminal=true;break;
        case Step::X323: bound();r.bounded_terminal=true;break;
        case Step::X324: actuate();r.actuate_terminal=true;break;
        case Step::X344T: build_tx();r.build_terminal=true;break;
        case Step::X345T: poll_tx();r.tx_poll_terminal=true;break;
        case Step::X346T: r.trace_terminal=true;break; // transition counters + lifecycle trace, host-only bounded capture
        case Step::X3431: commit(Mode::IDLE);break;
        case Step::X3432: commit(Mode::STARTUP);break;
        case Step::X3433: commit(Mode::NORMAL);break;
        case Step::X3434: commit(Mode::WARNING);break;
        case Step::X3435: commit(Mode::DERATING);break;
        case Step::X3436: commit(Mode::FAULT_LATCHED);break;
        default:break; // coordination/terminal steps have no private datapath mutation
    }
}
}
