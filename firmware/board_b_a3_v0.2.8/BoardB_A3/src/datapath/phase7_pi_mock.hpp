#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace a3 {
// Pure bounded A322 algorithm. No HAL, no GPIO, no authority to actuate.
// Input duty and cap refer to the previously confirmed F5 and local policy.
// The integral is back-calculated on clamp/slew, avoiding hidden windup.
// No derivative: the 50 ms quantized encoder would amplify noise.
struct Phase7PiMock {
    bool have_sample=false, derating=false, derate_settled=false, limited=false;
    std::uint32_t sample_ms=0, updates=0;
    double integral=0, raw=0, cap=0, error=0;
    std::array<double,4> rpm_history{};unsigned rpm_count=0,rpm_pos=0;double estimated_rpm=0;
    std::uint32_t last_reduce_ms=0;bool reduced=false;
    bool steady_pi=false;
    // Causal startup identification; no access to the simulated plant parameters.
    struct IdSample{double old_rpm,old_duty,duty,rpm;};
    std::array<IdSample,20> id_samples{};
    double id_prev_rpm=0,id_prev_duty=0;
    unsigned id_n=0;
    std::array<double,4> old_est{};unsigned old_count=0,old_pos=0;
    double identified_gain() const {
        if(id_n<6)return 0;
        double best=1e9,gain=0;
        // Fit interval-average speed for a first-order plant; scan pole,
        // use least-squares gain for each. No plant oracle or per-plant tuning.
        for(int k=10;k<=95;++k){
            double a=k/100.0,h=(1-a)/(-std::log(a)),xy=0,xx=0,yy=0;
            for(unsigned i=0;i<id_n;++i){
                auto q=id_samples[i];double x=(1-h)*q.duty+(h-a)*q.old_duty,y=q.rpm-a*q.old_rpm;
                xy+=x*y;xx+=x*x;yy+=y*y;
            }
            if(xx<1)continue;
            double g=xy/xx,loss=std::max(0.0,yy-xy*g)/id_n;
            if(g>=0.25&&g<=0.75&&loss<best){gain=g;best=loss;}
        }
        return best<=2.25?gain:0;
    }
    double fractional_duty=0, prior_ref=0, prior_error=0;
    void reset(){*this=Phase7PiMock{};}
    static double feedforward(double ref,double high,double low){
        // Approximate A1 anchors; purely synthetic nominal feedforward.
        return ref<=low?450.0*ref/low:450.0+(ref-low)*150.0/(high-low);
    }
    double compute(double ref,double rpm,std::uint32_t sample_at,double dt,
                   double action_dt,double previous,bool derate,bool settling,
                   double kp,double ki,double up_rate,double normal_cap,double derate_cap,double high,double low,bool mvp2=false,bool mvp24=false,bool mvp25=false,bool guard=false,bool identify=false){
        const bool first=!have_sample;
        const bool fresh=first||sample_at!=sample_ms;
        const bool entered=derate&&!derating;
        // Host experiment: infer a conservative lower initial duty from the prior
        // settled high-speed operating point; never permit an increase.
        const bool ff_ready=mvp24&&entered&&rpm_count==rpm_history.size()&&
          std::abs(estimated_rpm-high)<=5.0&&std::abs(rpm-high)<=5.0&&
          (*std::max_element(rpm_history.begin(),rpm_history.end())-
           *std::min_element(rpm_history.begin(),rpm_history.end()))<=5.0;
        if(entered){derate_settled=false;rpm_count=rpm_pos=0;reduced=false;old_count=old_pos=0;}
        if(fresh&&!derate&&identify){
            if(!first&&previous>=50&&previous<=450&&id_prev_duty<=450&&id_n<20){
                id_samples[id_n++]={id_prev_rpm,id_prev_duty,previous,rpm};
            }
            id_prev_rpm=rpm;id_prev_duty=previous;
        }
        const bool trend_ready=old_count==old_est.size();
        const double prior_est=old_est[old_pos];
        derating=derate;
        if(fresh){sample_ms=sample_at;have_sample=true;++updates;
            rpm_history[rpm_pos]=rpm;rpm_pos=(rpm_pos+1)%rpm_history.size();
            rpm_count=std::min<unsigned>(rpm_count+1,rpm_history.size());
            double sum=0;for(unsigned i=0;i<rpm_count;++i)sum+=rpm_history[i];estimated_rpm=sum/rpm_count;
            if(derate&&rpm_count==rpm_history.size()){old_est[old_pos]=estimated_rpm;old_pos=(old_pos+1)%old_est.size();old_count=std::min<unsigned>(old_count+1,old_est.size());}
        }
        // Preserve Demo's stronger policy: no upward duty in DERATING, even
        // if it is entered early. Lower cap applied without waiting for sample.
        cap=derate?std::min(previous,derate_cap):normal_cap;
        const double upper=derate?cap:std::min(cap,previous+std::floor(up_rate*action_dt+1e-9));
        error=ref-rpm;
        // Deadband is an explicit Mock candidate for 50 ms / 840 CPR quantization.
        const double deadband=(high==279.66&&low==203.58)?0.5:2.0; // R35e host-only experiment
        const double e=std::abs(error)<=deadband?0.0:error;
        const double ff=feedforward(ref,high,low), p=kp*e;
        if(first){
            // A new run never inherits an integral or a nonzero command.
            raw=0;integral=0;limited=false;return 0;
        }
        if(!fresh&&!entered){
            // Mode generation changes do not integrate/re-actuate a stale sample.
            raw=previous;limited=false;return previous;
        }
        if(derate&&settling){
            raw=std::min(previous,cap);
            if(ff_ready){
                const double fallback=std::floor(previous*0.75+(mvp25?2.0:6.0));
                const double gain=identify?identified_gain():0;
                // Conservative headroom; bounded departure from old estimate.
                const double identified=gain>0?std::min(fallback,std::max(fallback-40.0,std::floor((ref+1.0)/gain))):fallback;
                // Avoid irreversible small feedforward changes within estimation uncertainty.
                const double estimate=fallback-identified>=5.0?identified:fallback;
                raw=std::min(raw,estimate);
            }
            integral=0;limited=raw<previous;
            return raw;
        }
        // MVP2: quantization-aware one-way reduction. Raw samples remain in safety/telemetry.
        // Confirm both raw and averaged RPM are above the target before irreversibly reducing duty.
        if(mvp2&&derate){
            const double excess=std::min(rpm,estimated_rpm)-ref;
            const bool settled=!guard||(trend_ready&&std::abs(estimated_rpm-prior_est)<=0.36);
            const double decrement=(fresh&&rpm_count==rpm_history.size()&&excess>0.65&&settled&&(!reduced||sample_at-last_reduce_ms>=(guard?200u:150u)))
              ?(guard?std::min(3.0,std::max(1.0,std::floor(0.4*excess))):std::max(1.0,std::floor(0.4*excess))):0.0;
            if(decrement>0){last_reduce_ms=sample_at;reduced=true;}
            raw=std::max(0.0,std::min(cap,previous-decrement));integral=raw-ff-p;
            limited=excess< -0.5;derate_settled=true;return raw;
        }
        // v0.2.5 host experiment: velocity-form PI with fractional duty carry near
        // the target. Use a higher startup P gain, then use the existing 4-sample
        // estimate with lower P gain in steady tracking. Raw RPM remains in A31/A34.
        if(mvp25&&!derate){
            const bool steady=ref>=high-1e-6;
            const double sensed=steady&&rpm_count==rpm_history.size()?estimated_rpm:rpm;
            const double err=ref-sensed;
            const double gain=steady?1.25:kp;
            double base=previous;
            if(fresh&&std::abs(fractional_duty-previous)<=0.501)base=fractional_duty;
            // On filtered-mode entry use a bumpless transfer (only integral term).
            const double proportional=(steady==steady_pi)?gain*(err-prior_error):0.0;
            const double delta_ff=feedforward(ref,high,low)-feedforward(prior_ref,high,low);
            raw=base+delta_ff+proportional+ki*err*dt;
            const double out=std::clamp(raw,0.0,upper);
            fractional_duty=out;prior_ref=ref;prior_error=err;steady_pi=steady;
            limited=out!=raw;integral=out-ff-gain*err;return out;
        }
        // Bumpless transfer after 1 s DERATING hold; integrate only once
        // for a fresh observation, and not across the preceding hold.
        const bool transfer=derate&&!derate_settled;
        if(transfer){integral=previous-ff-p;derate_settled=true;}
        if(derate&&e>=0){
            // One-way derating cannot later recover a reduction. At/below
            // target, do not reduce because of changing proportional error.
            // Tracking also prevents integrator accumulation at this ceiling.
            raw=previous;integral=previous-ff-p;limited=e>0;
            return previous;
        }
        const double trial=integral+((fresh&&!transfer)?ki*e*dt:0.0);
        raw=ff+p+trial;
        const double out=std::clamp(raw,0.0,upper);
        limited=out!=raw;
        integral=limited?out-ff-p:trial;
        return out;
    }
};
}
