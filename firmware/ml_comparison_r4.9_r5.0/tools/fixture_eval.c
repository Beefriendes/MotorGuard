#include <stdio.h>
#include <assert.h>
#include <string.h>
#include <math.h>
#include "hybrid50.h"
static R4Engine eng;
static R4EngineResult rule;
static Ml49State ml;
static Hybrid50State hy;
static R4Input in;
static void reset(void) {r4_engine_init(&eng);ml49_reset(&ml);hybrid50_reset(&hy);}
static void eval(Ml49Output *m,Hybrid50Output *h) {
    r4_engine_apply(&eng,&in,&rule);
    ml49_step(&ml,&in,&rule.diagnosis[R4_MODEL_R35D],m);
    hybrid50_step(&hy,&in,&rule,m,h);
}
int main(void) {
    unsigned group, last=0, count=0; Ml49Output m; Hybrid50Output h;
    while (scanf("%u",&group)==1) {
        memset(&in,0,sizeof in); in.key_valid=true; in.n_samples=512; in.rpm_min_present=in.rpm_max_present=true;
        assert(scanf("%u %u %u %d %u %u %lf %lf %lf %lf %lf %u",&in.key_boot,&in.key_run,&in.window_id,&in.motor_state,&in.quality_flags,&in.n_valid_telemetry,&in.fs_hz,&in.max_gap_ms,&in.rpm_mean,&in.rpm_min,&in.rpm_max,&in.feature_present_mask)==12);
        for(int i=0;i<R4_FEATURE_COUNT;i++) assert(scanf("%lf",&in.features[i])==1);
        if (!count || last!=group) reset();
        last=group; ++count; eval(&m,&h);
        const R4Risk *r=&rule.risk[R4_MODEL_R35D];
        int rs=(r->has_wire_fields && r->disposition==R4_DISP_VALID_ELIGIBLE && r->severity<=2)?r->severity:255;
        printf("%u,%u,%d,%d,%d,%u,%u,%u,%d,%d,%u,%d\n",group,in.window_id,rs,(int)rule.temporal[R4_MODEL_R35D].effective,(int)m.candidate,(unsigned)m.severity,(unsigned)m.temporal.warning_streak,(unsigned)h.or_severity,(int)h.or_candidate,(int)h.conditional_candidate,(unsigned)h.conditional_severity,(int)h.fallback);
        if (rs<=2) {assert(h.or_severity>=rs); if(rs==2) assert(h.conditional_severity==2);}
        if (m.severity==255 || rs==255) assert(h.fallback && h.or_severity==rs && h.conditional_severity==rs);
    }
    return 0;
}
