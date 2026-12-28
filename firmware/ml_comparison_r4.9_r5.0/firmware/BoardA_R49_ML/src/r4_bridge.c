#include "r4_bridge.h"
#include "r4_pipeline.h"

static R4FeatureWorkspace workspace;   /* static: ~20 KiB, never on the task stack */

int r4b_process(const SensorFrame *frame, double current_mean_ma, R4Input *in, R4Engine *engine, R4EngineResult *out)
{
    const Status s = r4_extract_features(frame, in->rpm_mean, current_mean_ma, &workspace, in);
    r4_engine_apply(engine, in, out);   /* gate turns any missing feature / bad quality into UNKNOWN */
    return (int)s;
}

const char *r4b_decision_name(int d)
{
    static const char *n[] = { "UNKNOWN", "STOPPED", "NORMAL", "PENDING_WARNING", "WARNING" };
    return d >= 0 && d < 5 ? n[d] : "?";
}
const char *r4b_candidate_name(int c)
{
    static const char *n[] = { "UNKNOWN", "STOPPED", "NORMAL", "WARNING" };
    return c >= 0 && c < 4 ? n[c] : "?";
}
const char *r4b_reason_name(int r)
{
    static const char *n[] = { "-", "INSUFFICIENT_QUALITY", "INVALID_RPM", "IDLE_ZERO_RPM", "NOT_ACTIVE_OPERATING_STATE",
        "MISSING_OR_NONFINITE_RPM_RANGE", "INVALID_RPM_RANGE", "UNSTABLE_RPM", "INVALID_REQUIRED_FEATURE",
        "UNSUPPORTED_RPM", "STEADY_SUPPORTED_ACTIVE_RUN", "NONFINITE_EXPLANATION", "MATCHED_WHOLE_PROFILE", "RULES", "PATH" };
    return r >= 0 && r < 15 ? n[r] : "?";
}
const char *r4b_path_name(int p)
{
    static const char *n[] = { "OUTER_RULE", "INNER_CURRENT_VIBRATION", "INNER_SPECTRAL_MECHANICAL_SAME_AXIS", "ACCEPTED" };
    return p >= 0 && p < 4 ? n[p] : "?";
}
const char *r4b_profile_id(int i)
{
    return i >= 0 && i < R4_PROFILE_COUNT ? r4_profiles[i].profile_id : "-";
}
