#include "ml49.h"
#include "ml49_tree.h"
#include <math.h>

void ml49_reset(Ml49State *state) { r4_temporal_reset(&state->temporal); }
void ml49_step(Ml49State *state, const R4Input *in, const R4Diagnosis *gate, Ml49Output *out)
{
    /* The common operating gate is upstream of the rule/ML split; do not use rule labels. */
    R4Candidate c=R4_CAND_UNKNOWN;
    if (gate->operating_eligible && in->motor_state >= 2 && in->motor_state <= 3 &&
        isfinite(in->rpm_mean) && in->rpm_mean >= 274.66 && in->rpm_mean <= 284.66 &&
        isfinite(in->fs_hz) && in->fs_hz >= 950.0 && in->fs_hz <= 1050.0 &&
        (in->feature_present_mask & (1u << R4_F_RMS_Z)) && r4_feature_valid(R4_F_RMS_Z,in->features[R4_F_RMS_Z])) {
        c=((double)(float)in->features[R4_F_RMS_Z] > ML49_RMS_Z_THRESHOLD) ? R4_CAND_WARNING : R4_CAND_NORMAL;
    }
    r4_temporal_update(&state->temporal,in,c,&out->temporal);
    out->candidate=out->temporal.effective;
    const R4Decision d=out->temporal.demo_decision;
    out->severity=d==R4_DEC_NORMAL ? 0 : d==R4_DEC_PENDING_WARNING ? 1 : d==R4_DEC_WARNING ? 2 : 255;
}
