/* R4.1 C11 port of the accepted R35c/R35d models, R36_Compat operating gate,
 * R35c Temporal and R36 A24 risk mapping. No allocation, no I/O, caller-owned state.
 * Python references: r35c/model.py, r35d/model.py, r36_compat/operating.py, r36/risk.py. */
#ifndef R4_MODEL_H
#define R4_MODEL_H

#include <stdbool.h>
#include <stdint.h>
#include "r4_profiles.h"

/* ---- constants frozen from accepted sources ---- */
#define R4_SPREAD_LIMIT 0.05          /* r36_compat.operating.SPREAD_LIMIT */
#define R4_RPM_FLOOR 1.0              /* r36_compat.operating.RPM_FLOOR */
#define R4_CONFIRMATION_WINDOWS 3u    /* rule_config.json confirmation_windows */
#define R4_SAMPLE_COUNT_REQUIRED 512u /* r35c.model.quality_valid */

typedef enum { R4_MODEL_R35C = 0, R4_MODEL_R35D = 1, R4_MODEL_COUNT = 2 } R4ModelId;
/* Approved 2026-12-21: R35d publishes; R35c is computed and logged only. */
#define R4_PRIMARY_MODEL R4_MODEL_R35D

typedef enum { R4_IN_RANGE = 0, R4_LOW = 1, R4_HIGH = 2 } R4Direction;

enum { R4_RULE_VIBRATION = 1u << 0, R4_RULE_IMPACT = 1u << 1,
       R4_RULE_SPECTRAL = 1u << 2, R4_RULE_CURRENT = 1u << 3 };
enum { R4_RULE_INDEX_VIBRATION, R4_RULE_INDEX_IMPACT, R4_RULE_INDEX_SPECTRAL, R4_RULE_INDEX_CURRENT, R4_RULE_COUNT };

typedef enum { R4_CAND_UNKNOWN, R4_CAND_STOPPED, R4_CAND_NORMAL, R4_CAND_WARNING } R4Candidate;
typedef enum { R4_DEC_UNKNOWN, R4_DEC_STOPPED, R4_DEC_NORMAL, R4_DEC_PENDING_WARNING, R4_DEC_WARNING } R4Decision;

typedef enum {
    R4_REASON_NONE = 0,
    /* operating gate (r36_compat.operating.qualify) */
    R4_REASON_INSUFFICIENT_QUALITY, R4_REASON_INVALID_RPM, R4_REASON_IDLE_ZERO_RPM,
    R4_REASON_NOT_ACTIVE_OPERATING_STATE, R4_REASON_MISSING_OR_NONFINITE_RPM_RANGE,
    R4_REASON_INVALID_RPM_RANGE, R4_REASON_UNSTABLE_RPM, R4_REASON_INVALID_REQUIRED_FEATURE,
    R4_REASON_UNSUPPORTED_RPM, R4_REASON_STEADY_SUPPORTED_ACTIVE_RUN,
    /* diagnosis */
    R4_REASON_NONFINITE_EXPLANATION,
    R4_REASON_MATCHED_WHOLE_PROFILE,   /* R35c NORMAL */
    R4_REASON_RULES,                   /* R35c WARNING; see best rule mask */
    R4_REASON_PATH                     /* R35d; see best decision path */
} R4Reason;

typedef enum { R4_PATH_OUTER_RULE, R4_PATH_INNER_CURRENT_VIBRATION,
               R4_PATH_INNER_SPECTRAL_MECHANICAL_SAME_AXIS, R4_PATH_ACCEPTED } R4Path;

typedef enum { R4_SEQ_INVALID_ID, R4_SEQ_DUPLICATE_OR_BACKWARD, R4_SEQ_NEW_RUN, R4_SEQ_GAP, R4_SEQ_CONTIGUOUS } R4Sequence;

/* MG/1 DiagnosisResult flag bits (Baseline; identical to r36.risk). */
enum { R4_FLAG_VALID = 1u, R4_FLAG_SENSOR_INVALID = 2u, R4_FLAG_TELEMETRY_INVALID = 4u,
       R4_FLAG_OVERFLOW = 8u, R4_FLAG_MODEL_NOT_READY = 16u };
typedef enum { R4_DISP_VALID_ELIGIBLE, R4_DISP_INVALID_ELIGIBLE, R4_DISP_SKIP } R4Disposition;
typedef enum { R4_RISK_DISCRETE_RISK_MAP, R4_RISK_VERIFIED_INVALID_REASON,
               R4_RISK_NO_LEGAL_REASON, R4_RISK_STOPPED_INTERNAL } R4RiskReason;

typedef enum { R4_OK = 0, R4_ERR_ARGUMENT, R4_ERR_CONTRACT } R4Status;

/* ---- input: one window's context and 19 features ---- */
typedef struct {
    bool key_valid;              /* false == Python empty collection_id */
    uint32_t key_boot, key_run;  /* run identity (MCU: motor_boot_id, run_id) */
    uint32_t window_id;
    int32_t motor_state;
    uint32_t quality_flags, n_samples, n_valid_telemetry;
    double fs_hz, max_gap_ms, rpm_mean;
    bool rpm_min_present, rpm_max_present;
    double rpm_min, rpm_max;
    uint32_t feature_present_mask;   /* bit i: features[i] supplied */
    double features[R4_FEATURE_COUNT];
} R4Input;

/* ---- evaluation evidence ---- */
typedef struct {
    uint8_t direction[R4_FEATURE_COUNT];
    uint8_t rules;                          /* R4_RULE_* bits */
    uint8_t deviation_count;
    uint32_t evidence[R4_RULE_COUNT];       /* feature bit masks per rule */
    double robust_max_z;
} R4LayerEval;

typedef struct {
    uint8_t profile_index;
    double signed_z[R4_FEATURE_COUNT];      /* identical for both layers */
    R4LayerEval outer, inner;               /* inner only meaningful for R35d */
    uint8_t path;                           /* R4Path, R35d only */
} R4ProfileEval;

typedef struct {
    R4Candidate candidate;
    R4Reason reason;
    uint8_t best_rules;          /* R35c: best outer rules; R35d: unused (see path) */
    uint8_t best_path;           /* R35d: best decision path */
    uint32_t invalid_feature_mask;
    int8_t best_profile_index;   /* -1 none */
    uint16_t matched_mask;       /* profile index bits */
    uint8_t n_evals;
    R4ProfileEval evals[R4_PROFILE_COUNT];
    bool operating_eligible;
    R4Reason operating_reason;
    bool spread_valid;
    double rpm_spread;
} R4Diagnosis;

typedef struct {
    bool has_run, has_last;
    uint32_t run_boot, run_run, last_window;
    uint32_t streak;
} R4Temporal;

typedef struct {
    R4Sequence sequence;
    R4Candidate effective;
    uint32_t warning_streak;
    R4Decision decision[3];      /* N = 1, 2, 3 */
    R4Decision demo_decision;    /* N = R4_CONFIRMATION_WINDOWS */
} R4TemporalResult;

typedef struct {
    R4Decision state;
    uint8_t severity, label, flags;   /* 255/255/0 when not applicable */
    uint16_t score_permille;
    bool has_wire_fields;
    R4Disposition disposition;
    R4RiskReason reason;
} R4Risk;

/* ---- API ---- */
bool r4_feature_valid(unsigned feature, double value);
bool r4_quality_valid(const R4Input *in);
/* Operating gate; fills candidate/reason/eligibility/spread and the applicable profile list. */
void r4_qualify(const R4Input *in, R4Diagnosis *out, uint16_t *applicable_mask);
/* Model evaluation after a successful gate. */
void r4_diagnose(R4ModelId model, const R4Input *in, R4Diagnosis *out);

void r4_temporal_reset(R4Temporal *t);
void r4_temporal_update(R4Temporal *t, const R4Input *in, R4Candidate candidate, R4TemporalResult *out);

uint8_t r4_observed_reason_flags(const R4Input *in, R4Decision demo_decision);
R4Status r4_assess(R4Decision state, uint32_t streak, uint8_t reason_flags, R4Risk *out);

/* Dual-model engine: one shared gate/feature set, one Temporal per model. */
typedef struct {
    R4Temporal temporal[R4_MODEL_COUNT];
} R4Engine;

typedef struct {
    R4Diagnosis diagnosis[R4_MODEL_COUNT];
    R4TemporalResult temporal[R4_MODEL_COUNT];
    R4Risk risk[R4_MODEL_COUNT];
    R4Status status[R4_MODEL_COUNT];
    R4ModelId primary;           /* only this model's risk may be published */
} R4EngineResult;

void r4_engine_init(R4Engine *e);
void r4_engine_apply(R4Engine *e, const R4Input *in, R4EngineResult *out);

#endif
