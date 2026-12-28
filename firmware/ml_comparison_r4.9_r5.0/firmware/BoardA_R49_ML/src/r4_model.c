/* R4.1 C11 port. See r4_model.h for Python references. Thresholds are the
 * generated accepted constants; nothing here re-derives or relaxes a bound. */
#include "r4_model.h"

#include <math.h>
#include <string.h>

static const uint8_t AXIS_RMS[R4_AXIS_COUNT] = { R4_F_RMS_X, R4_F_RMS_Y, R4_F_RMS_Z };
static const uint8_t AXIS_IMPACT[R4_AXIS_COUNT][3] = {
    { R4_F_PEAK_X, R4_F_CF_X, R4_F_KURT_X },
    { R4_F_PEAK_Y, R4_F_CF_Y, R4_F_KURT_Y },
    { R4_F_PEAK_Z, R4_F_CF_Z, R4_F_KURT_Z } };
static const uint8_t AXIS_F1[R4_AXIS_COUNT] = { R4_F_F1_HIGH_X, R4_F_F1_HIGH_Y, R4_F_F1_HIGH_Z };
static const uint8_t AXIS_F2[R4_AXIS_COUNT] = { R4_F_F2_1X_X, R4_F_F2_1X_Y, R4_F_F2_1X_Z };

#define BIT(i) (1u << (i))

static bool is_fraction(unsigned f) { return f >= R4_F_F1_HIGH_X && f <= R4_F_F2_1X_Z; }

/* r35b.model.valid_feature */
bool r4_feature_valid(unsigned feature, double value)
{
    if (feature >= R4_FEATURE_COUNT || !isfinite(value) || value < 0.0) return false;
    return !is_fraction(feature) || value <= 1.0;
}

/* r35c.model.quality_valid */
bool r4_quality_valid(const R4Input *in)
{
    return in->quality_flags == 3u && in->n_samples == R4_SAMPLE_COUNT_REQUIRED &&
           isfinite(in->fs_hz) && in->fs_hz > 0.0 && in->n_valid_telemetry >= 8u &&
           isfinite(in->max_gap_ms) && in->max_gap_ms >= 0.0 && in->max_gap_ms <= 150.0;
}

static void clear_diagnosis(R4Diagnosis *out)
{
    memset(out, 0, sizeof *out);
    out->candidate = R4_CAND_UNKNOWN;
    out->best_profile_index = -1;
}

/* r36_compat.operating.qualify */
void r4_qualify(const R4Input *in, R4Diagnosis *out, uint16_t *applicable_mask)
{
    clear_diagnosis(out);
    *applicable_mask = 0;
    R4Reason r;
    if (!r4_quality_valid(in)) { r = R4_REASON_INSUFFICIENT_QUALITY; goto reject; }
    if (!isfinite(in->rpm_mean) || in->rpm_mean < 0.0) { r = R4_REASON_INVALID_RPM; goto reject; }
    if (in->motor_state == 0 && in->rpm_mean == 0.0) {
        out->candidate = R4_CAND_STOPPED;
        out->reason = out->operating_reason = R4_REASON_IDLE_ZERO_RPM;
        return;
    }
    if (in->motor_state < 1 || in->motor_state > 4 || in->rpm_mean <= 0.0) { r = R4_REASON_NOT_ACTIVE_OPERATING_STATE; goto reject; }
    if (!in->rpm_min_present || !in->rpm_max_present || !isfinite(in->rpm_min) || !isfinite(in->rpm_max)) {
        r = R4_REASON_MISSING_OR_NONFINITE_RPM_RANGE; goto reject;
    }
    if (!(0.0 <= in->rpm_min && in->rpm_min <= in->rpm_mean && in->rpm_mean <= in->rpm_max)) { r = R4_REASON_INVALID_RPM_RANGE; goto reject; }
    {
        const double floor_rpm = in->rpm_mean > R4_RPM_FLOOR ? in->rpm_mean : R4_RPM_FLOOR; /* Python max(rpm, 1.0) */
        out->rpm_spread = (in->rpm_max - in->rpm_min) / floor_rpm;
        out->spread_valid = true;
        if (!isfinite(out->rpm_spread) || out->rpm_spread > R4_SPREAD_LIMIT) { r = R4_REASON_UNSTABLE_RPM; goto reject; }
    }
    for (unsigned f = 0; f < R4_FEATURE_COUNT; ++f)
        if (!(in->feature_present_mask & BIT(f)) || !r4_feature_valid(f, in->features[f])) out->invalid_feature_mask |= BIT(f);
    if (out->invalid_feature_mask) { r = R4_REASON_INVALID_REQUIRED_FEATURE; goto reject; }
    for (unsigned p = 0; p < R4_PROFILE_COUNT; ++p)
        if (fabs(in->rpm_mean - r4_profiles[p].rpm_anchor) <= r4_rpm_half_width) *applicable_mask |= (uint16_t)BIT(p);
    if (!*applicable_mask) { r = R4_REASON_UNSUPPORTED_RPM; goto reject; }
    out->operating_eligible = true;
    out->reason = out->operating_reason = R4_REASON_STEADY_SUPPORTED_ACTIVE_RUN;
    return;
reject:
    out->candidate = R4_CAND_UNKNOWN;
    out->reason = out->operating_reason = r;
}

/* r35c.model.evaluate_profile on one set of bounds */
static void evaluate_layer(const R4Profile *p, const double *x, const double *z, bool inner, R4LayerEval *e)
{
    memset(e, 0, sizeof *e);
    for (unsigned f = 0; f < R4_FEATURE_COUNT; ++f) {
        const double lo = inner ? p->f[f].inner_lower : p->f[f].lower;
        const double hi = inner ? p->f[f].inner_upper : p->f[f].upper;
        e->direction[f] = x[f] < lo ? R4_LOW : x[f] > hi ? R4_HIGH : R4_IN_RANGE;
        if (e->direction[f] != R4_IN_RANGE) ++e->deviation_count;
        const double a = fabs(z[f]);
        if (f == 0 || a > e->robust_max_z) e->robust_max_z = a;
    }
    for (unsigned a = 0; a < R4_AXIS_COUNT; ++a) {
        /* R35e-Y1y variant: on the Y axis only an RMS ABOVE the bound is vibration evidence; X and Z unchanged. */
        if (a == 1 ? e->direction[AXIS_RMS[a]] == R4_HIGH : e->direction[AXIS_RMS[a]] != R4_IN_RANGE) e->evidence[R4_RULE_INDEX_VIBRATION] |= BIT(AXIS_RMS[a]);
        uint32_t high = 0; unsigned n = 0;
        for (unsigned k = 0; k < 3; ++k)
            if (e->direction[AXIS_IMPACT[a][k]] == R4_HIGH) { high |= BIT(AXIS_IMPACT[a][k]); ++n; }
        if (n >= 2) e->evidence[R4_RULE_INDEX_IMPACT] |= high;
        if (e->direction[AXIS_F1[a]] != R4_IN_RANGE && e->direction[AXIS_F2[a]] != R4_IN_RANGE)
            e->evidence[R4_RULE_INDEX_SPECTRAL] |= BIT(AXIS_F1[a]) | BIT(AXIS_F2[a]);
    }
    if (e->direction[R4_F_CURRENT_MEAN_MA] != R4_IN_RANGE) e->evidence[R4_RULE_INDEX_CURRENT] = BIT(R4_F_CURRENT_MEAN_MA);
    for (unsigned r = 0; r < R4_RULE_COUNT; ++r)
        if (e->evidence[r]) e->rules |= (uint8_t)BIT(r);
}

static unsigned popcount8(uint8_t v) { unsigned n = 0; while (v) { n += v & 1u; v >>= 1; } return n; }

/* r35d.model.evaluate_layers: decision path in fixed priority order */
static uint8_t decision_path(const R4LayerEval *outer, const R4LayerEval *inner)
{
    if (outer->rules) return R4_PATH_OUTER_RULE;
    const bool vibration = (inner->rules & (R4_RULE_VIBRATION | R4_RULE_IMPACT | R4_RULE_SPECTRAL)) != 0;
    if ((inner->rules & R4_RULE_CURRENT) && vibration) return R4_PATH_INNER_CURRENT_VIBRATION;
    for (unsigned a = 0; a < R4_AXIS_COUNT; ++a) {
        const bool spectral = (inner->evidence[R4_RULE_INDEX_SPECTRAL] & (BIT(AXIS_F1[a]) | BIT(AXIS_F2[a]))) != 0;
        const bool rms = (inner->evidence[R4_RULE_INDEX_VIBRATION] & BIT(AXIS_RMS[a])) != 0;
        const uint32_t axis_impact = BIT(AXIS_IMPACT[a][0]) | BIT(AXIS_IMPACT[a][1]) | BIT(AXIS_IMPACT[a][2]);
        const bool impact = (inner->evidence[R4_RULE_INDEX_IMPACT] & axis_impact) != 0;
        if (spectral && (rms || impact)) return R4_PATH_INNER_SPECTRAL_MECHANICAL_SAME_AXIS;
    }
    return R4_PATH_ACCEPTED;
}

/* Shared by both models: all applicable profiles in index (== Python list) order. */
static bool evaluate_profiles(const R4Input *in, uint16_t applicable, R4Diagnosis *out)
{
    out->n_evals = 0;
    for (unsigned p = 0; p < R4_PROFILE_COUNT; ++p) {
        if (!(applicable & BIT(p))) continue;
        R4ProfileEval *e = &out->evals[out->n_evals++];
        e->profile_index = (uint8_t)p;
        for (unsigned f = 0; f < R4_FEATURE_COUNT; ++f) {
            e->signed_z[f] = (in->features[f] - r4_profiles[p].f[f].median) / r4_profiles[p].f[f].robust_scale;
            if (!isfinite(e->signed_z[f])) return false;   /* Python ValueError -> NONFINITE_EXPLANATION */
        }
        evaluate_layer(&r4_profiles[p], in->features, e->signed_z, false, &e->outer);
        evaluate_layer(&r4_profiles[p], in->features, e->signed_z, true, &e->inner);
        e->path = decision_path(&e->outer, &e->inner);
    }
    return true;
}

/* true when a ranks strictly before b (Python min() tuple order, index == string order) */
static bool r35c_before(const R4ProfileEval *a, const R4ProfileEval *b)
{
    const unsigned ra = popcount8(a->outer.rules), rb = popcount8(b->outer.rules);
    if (ra != rb) return ra < rb;
    if (a->outer.deviation_count != b->outer.deviation_count) return a->outer.deviation_count < b->outer.deviation_count;
    if (a->outer.robust_max_z != b->outer.robust_max_z) return a->outer.robust_max_z < b->outer.robust_max_z;
    return a->profile_index < b->profile_index;
}

static bool r35d_before(const R4ProfileEval *a, const R4ProfileEval *b)
{
    const bool aa = a->path == R4_PATH_ACCEPTED, ab = b->path == R4_PATH_ACCEPTED;
    if (aa != ab) return aa;
    const unsigned oa = popcount8(a->outer.rules), ob = popcount8(b->outer.rules);
    if (oa != ob) return oa < ob;
    const unsigned ia = popcount8(a->inner.rules), ib = popcount8(b->inner.rules);
    if (ia != ib) return ia < ib;
    if (a->inner.deviation_count != b->inner.deviation_count) return a->inner.deviation_count < b->inner.deviation_count;
    if (a->inner.robust_max_z != b->inner.robust_max_z) return a->inner.robust_max_z < b->inner.robust_max_z;
    return a->profile_index < b->profile_index;
}

static void select_model(R4ModelId model, R4Diagnosis *out)
{
    unsigned best = 0;
    for (unsigned i = 0; i < out->n_evals; ++i) {
        const R4ProfileEval *e = &out->evals[i];
        const bool match = model == R4_MODEL_R35C ? e->outer.rules == 0 : e->path == R4_PATH_ACCEPTED;
        if (match) out->matched_mask |= (uint16_t)BIT(e->profile_index);
        if (i && (model == R4_MODEL_R35C ? r35c_before(e, &out->evals[best]) : r35d_before(e, &out->evals[best]))) best = i;
    }
    const R4ProfileEval *b = &out->evals[best];
    out->best_profile_index = (int8_t)b->profile_index;
    out->candidate = out->matched_mask ? R4_CAND_NORMAL : R4_CAND_WARNING;
    if (model == R4_MODEL_R35C) {
        out->best_rules = b->outer.rules;
        out->reason = out->matched_mask ? R4_REASON_MATCHED_WHOLE_PROFILE : R4_REASON_RULES;
    } else {
        out->best_path = b->path;
        out->reason = R4_REASON_PATH;
    }
}

/* r36_compat.operating.diagnose (single model, standalone) */
void r4_diagnose(R4ModelId model, const R4Input *in, R4Diagnosis *out)
{
    uint16_t applicable;
    r4_qualify(in, out, &applicable);
    if (!out->operating_eligible) return;
    if (!evaluate_profiles(in, applicable, out)) {
        out->candidate = R4_CAND_UNKNOWN; out->reason = R4_REASON_NONFINITE_EXPLANATION; out->n_evals = 0;
        return;
    }
    select_model(model, out);
}

/* ---- r35c.model.Temporal ---- */
void r4_temporal_reset(R4Temporal *t) { memset(t, 0, sizeof *t); }

static R4Decision as_decision(R4Candidate c)
{
    return c == R4_CAND_STOPPED ? R4_DEC_STOPPED : c == R4_CAND_NORMAL ? R4_DEC_NORMAL :
           c == R4_CAND_WARNING ? R4_DEC_WARNING : R4_DEC_UNKNOWN;
}

void r4_temporal_update(R4Temporal *t, const R4Input *in, R4Candidate candidate, R4TemporalResult *out)
{
    R4Candidate state;
    if (!in->key_valid) {
        r4_temporal_reset(t);
        state = R4_CAND_UNKNOWN; out->sequence = R4_SEQ_INVALID_ID;
    } else if (t->has_run && t->run_boot == in->key_boot && t->run_run == in->key_run &&
               t->has_last && in->window_id <= t->last_window) {
        t->streak = 0;
        state = R4_CAND_UNKNOWN; out->sequence = R4_SEQ_DUPLICATE_OR_BACKWARD;
    } else {
        const bool same = t->has_run && t->run_boot == in->key_boot && t->run_run == in->key_run;
        /* last_window < window_id here, so last_window + 1 cannot wrap */
        out->sequence = !same ? R4_SEQ_NEW_RUN : (!t->has_last || in->window_id != t->last_window + 1u) ? R4_SEQ_GAP : R4_SEQ_CONTIGUOUS;
        if (out->sequence != R4_SEQ_CONTIGUOUS) t->streak = 0;
        t->has_run = true; t->run_boot = in->key_boot; t->run_run = in->key_run;
        t->has_last = true; t->last_window = in->window_id;
        state = candidate;
        if (state == R4_CAND_WARNING) { if (t->streak < UINT32_MAX) ++t->streak; }   /* saturating */
        else t->streak = 0;
    }
    out->effective = state;
    out->warning_streak = t->streak;
    for (unsigned n = 1; n <= 3; ++n)
        out->decision[n - 1] = state == R4_CAND_WARNING ? (t->streak >= n ? R4_DEC_WARNING : R4_DEC_PENDING_WARNING) : as_decision(state);
    out->demo_decision = out->decision[R4_CONFIRMATION_WINDOWS - 1u];
}

/* ---- r36.risk ---- */
uint8_t r4_observed_reason_flags(const R4Input *in, R4Decision demo_decision)
{
    if (in->motor_state < 1 || in->motor_state > 4) return 0;   /* IntegratedModel.apply: RUNNING_STATES only */
    if (demo_decision != R4_DEC_UNKNOWN) return 0;
    const uint32_t f = in->quality_flags;
    if (f & ~0xFu) return 0;
    uint8_t reasons = 0;
    if (!(f & 1u) || (f & 4u) || in->n_samples != R4_SAMPLE_COUNT_REQUIRED || !isfinite(in->fs_hz) || in->fs_hz <= 0.0)
        reasons |= R4_FLAG_SENSOR_INVALID;
    if (!(f & 2u) || in->n_valid_telemetry < 8u || !isfinite(in->max_gap_ms) || in->max_gap_ms < 0.0 ||
        in->max_gap_ms > 150.0 || !isfinite(in->rpm_mean) || in->rpm_mean < 0.0)
        reasons |= R4_FLAG_TELEMETRY_INVALID;
    if (f & 8u) reasons |= R4_FLAG_OVERFLOW;
    return reasons;
}

R4Status r4_assess(R4Decision state, uint32_t streak, uint8_t reason_flags, R4Risk *out)
{
    const uint8_t legal = R4_FLAG_SENSOR_INVALID | R4_FLAG_TELEMETRY_INVALID | R4_FLAG_OVERFLOW | R4_FLAG_MODEL_NOT_READY;
    memset(out, 0, sizeof *out);
    out->state = state;
    if (reason_flags & ~legal) return R4_ERR_CONTRACT;
    if (state == R4_DEC_PENDING_WARNING && streak != 1u && streak != 2u) return R4_ERR_CONTRACT;
    if (state == R4_DEC_WARNING && streak < 3u) return R4_ERR_CONTRACT;
    if ((state == R4_DEC_NORMAL || state == R4_DEC_UNKNOWN || state == R4_DEC_STOPPED) && streak != 0u) return R4_ERR_CONTRACT;
    if (state == R4_DEC_UNKNOWN) {
        out->has_wire_fields = true;
        out->severity = 255; out->score_permille = 65535; out->label = 255; out->flags = reason_flags;
        out->disposition = reason_flags ? R4_DISP_INVALID_ELIGIBLE : R4_DISP_SKIP;
        out->reason = reason_flags ? R4_RISK_VERIFIED_INVALID_REASON : R4_RISK_NO_LEGAL_REASON;
        return R4_OK;
    }
    if (state == R4_DEC_STOPPED) {
        if (reason_flags) return R4_ERR_CONTRACT;
        out->disposition = R4_DISP_SKIP; out->reason = R4_RISK_STOPPED_INTERNAL;
        return R4_OK;
    }
    if (reason_flags) return R4_ERR_CONTRACT;
    out->has_wire_fields = true;
    out->flags = R4_FLAG_VALID; out->disposition = R4_DISP_VALID_ELIGIBLE; out->reason = R4_RISK_DISCRETE_RISK_MAP;
    switch (state) {
    case R4_DEC_NORMAL:          out->severity = 0; out->score_permille = 0;   out->label = 0; break;
    case R4_DEC_PENDING_WARNING: out->severity = 1; out->score_permille = 300; out->label = 1; break;
    case R4_DEC_WARNING:         out->severity = 2; out->score_permille = 600; out->label = 1; break;
    default: return R4_ERR_CONTRACT;
    }
    return R4_OK;
}

/* ---- dual-model engine (r36_compat.operating.IntegratedModel x 2) ---- */
void r4_engine_init(R4Engine *e)
{
    for (unsigned m = 0; m < R4_MODEL_COUNT; ++m) r4_temporal_reset(&e->temporal[m]);
}

void r4_engine_apply(R4Engine *e, const R4Input *in, R4EngineResult *out)
{
    uint16_t applicable;
    R4Diagnosis *shared = &out->diagnosis[R4_MODEL_R35C];
    out->primary = R4_PRIMARY_MODEL;
    r4_qualify(in, shared, &applicable);
    bool finite_ok = true;
    if (shared->operating_eligible) finite_ok = evaluate_profiles(in, applicable, shared);  /* features evaluated once */
    out->diagnosis[R4_MODEL_R35D] = *shared;
    for (unsigned m = 0; m < R4_MODEL_COUNT; ++m) {
        R4Diagnosis *d = &out->diagnosis[m];
        if (d->operating_eligible) {
            if (!finite_ok) { d->candidate = R4_CAND_UNKNOWN; d->reason = R4_REASON_NONFINITE_EXPLANATION; d->n_evals = 0; }
            else select_model((R4ModelId)m, d);
        }
        r4_temporal_update(&e->temporal[m], in, d->candidate, &out->temporal[m]);
        const uint8_t flags = r4_observed_reason_flags(in, out->temporal[m].demo_decision);
        out->status[m] = r4_assess(out->temporal[m].demo_decision, out->temporal[m].warning_streak, flags, &out->risk[m]);
    }
}
