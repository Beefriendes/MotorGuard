// No UART peer, motor control, MPU, or MG/1: deterministic fixture test only.
#include <Arduino.h>
#include <string.h>
extern "C" {
#include "src/hybrid50.h"
}
#include "fixtures.h"
static R4Engine engine;
static R4EngineResult rule;
static Ml49State ml;
static Hybrid50State hybrid;
static R4Input in;
static bool done=false;
static unsigned test_fixture() {
    unsigned match=0;
    uint32_t group=UINT32_MAX;
    for (const Fixture& f:kFixtures) {
        if(group!=f.group){group=f.group;r4_engine_init(&engine);ml49_reset(&ml);hybrid50_reset(&hybrid);}
        memset(&in,0,sizeof in);
        in.key_valid=true;in.key_boot=f.boot;in.key_run=f.run;in.window_id=f.window;in.motor_state=f.state;
        in.quality_flags=f.q;in.n_samples=512;in.n_valid_telemetry=f.n_valid;in.fs_hz=f.fs;in.max_gap_ms=f.gap;
        in.rpm_min_present=in.rpm_max_present=true;in.rpm_mean=f.rpm;in.rpm_min=f.rpm_min;in.rpm_max=f.rpm_max;
        in.feature_present_mask=f.mask;memcpy(in.features,f.f,sizeof in.features);
        r4_engine_apply(&engine,&in,&rule);
        Ml49Output m;Hybrid50Output h;
        ml49_step(&ml,&in,&rule.diagnosis[R4_MODEL_R35D],&m);
        hybrid50_step(&hybrid,&in,&rule,&m,&h);
        const R4Risk& r=rule.risk[R4_MODEL_R35D];
        const unsigned rs=(r.has_wire_fields && r.disposition==R4_DISP_VALID_ELIGIBLE && r.severity<=2)?r.severity:255;
        if(rs==f.rule && m.severity==f.ml && h.or_severity==f.or_sev && h.conditional_severity==f.conditional && unsigned(h.fallback)==f.fallback) ++match;
    }
    return match;
}
void setup() { Serial.begin(115200); }
void loop() {
    if(done){delay(100);return;} done=true;
    delay(1000);
    const unsigned total=sizeof kFixtures/sizeof kFixtures[0];
    const uint32_t t0=micros();
    const unsigned match=test_fixture();
    const uint32_t elapsed=micros()-t0;
    Serial.printf("COMPARE_SELFTEST,match=%u,total=%u,elapsed_us=%lu,verdict=%s,NO_MG1\n",match,total,(unsigned long)elapsed,match==total?"PASS":"FAIL");
}
