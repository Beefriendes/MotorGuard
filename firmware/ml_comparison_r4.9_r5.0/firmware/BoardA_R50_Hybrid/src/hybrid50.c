#include "hybrid50.h"
void hybrid50_reset(Hybrid50State *state) { r4_temporal_reset(&state->conditional); }
void hybrid50_step(Hybrid50State *state, const R4Input *in, const R4EngineResult *rule,
                   const Ml49Output *ml, Hybrid50Output *out)
{
    const R4Risk *risk=&rule->risk[R4_MODEL_R35D];
    const R4Diagnosis *diag=&rule->diagnosis[R4_MODEL_R35D];
    const R4TemporalResult *temp=&rule->temporal[R4_MODEL_R35D];
    const uint8_t rs=(risk->disposition==R4_DISP_VALID_ELIGIBLE && risk->has_wire_fields && risk->severity<=2) ? risk->severity : 255;
    /* No fake NORMAL on invalid or unsupported windows. Exact Rule fallback (no publish here). */
    out->fallback = ml->severity>2 || rs>2;
    out->or_candidate=out->conditional_candidate=temp->effective;
    out->or_severity=out->conditional_severity=rs;
    if (out->fallback) { hybrid50_reset(state); return; }
    const bool rw=temp->effective==R4_CAND_WARNING;
    const bool mw=ml->candidate==R4_CAND_WARNING;
    out->or_candidate=(rw||mw) ? R4_CAND_WARNING : R4_CAND_NORMAL;
    out->or_severity=rs>ml->severity ? rs : ml->severity; /* no alternating-evidence streak */
    /* Soft same-axis suspicion only: evaluate corroboration. Never suppress confirmed rule WARNING.
       This policy is an experimental diagnostic output, NOT authorized to change any TX. */
    const bool retain_rule=rw && (diag->best_path!=R4_PATH_INNER_SPECTRAL_MECHANICAL_SAME_AXIS || rs==2);
    R4TemporalResult t;
    r4_temporal_update(&state->conditional,in,(mw||retain_rule) ? R4_CAND_WARNING : R4_CAND_NORMAL,&t);
    out->conditional_candidate=t.effective;
    const R4Decision d=t.demo_decision;
    out->conditional_severity=d==R4_DEC_NORMAL ? 0 : d==R4_DEC_PENDING_WARNING ? 1 : d==R4_DEC_WARNING ? 2 : 255;
    if (rs==2) out->conditional_severity=2;
}
