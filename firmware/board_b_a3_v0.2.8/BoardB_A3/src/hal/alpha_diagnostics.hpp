#pragma once
#include "sensor_math.hpp"
#include "commissioning.hpp"
namespace a3 {
// Independent local raw-count time window. NEVER feeds PID, MG/1 or a release gate.
struct AlphaEncoderReport {
    bool window_ok=false;
    u32 elapsed_ms=0,illegal=0;
    std::int64_t delta=0,total=0;
    double rpm840_raw=0;
};
class AlphaEncoderWindow {
    bool seeded=false;
    u32 previous_ms=0,previous_count=0,previous_illegal=0;
    AlphaEncoderReport report_{};
public:
    void observe(u32 now,std::int64_t total,u32 illegal) {
        const u32 dt=age(now,previous_ms);
        if(seeded && dt<1000)return;
        report_={};
        report_.total=total;report_.illegal=illegal;
        if(seeded){
            report_.elapsed_ms=dt;
            report_.delta=signed_delta(static_cast<u32>(total),previous_count);
            // Reject windows disrupted by illegal transitions or excessively late scan.
            // window_ok does NOT establish sensor presence, CPR, or physical speed.
            report_.window_ok=dt>=1000&&dt<=1500&&illegal==previous_illegal;
            if(report_.window_ok)
                report_.rpm840_raw=60000.0*double(report_.delta)/(commissioning::candidate_cpr*dt);
        }
        seeded=true;previous_ms=now;previous_count=static_cast<u32>(total);previous_illegal=illegal;
    }
    const AlphaEncoderReport& report()const{return report_;}
};
}
