#ifndef A2_CONFIG_H
#define A2_CONFIG_H

#include "a2_types.h"

typedef enum { A2_RULE_FIXED = 0, A2_RULE_MOCK_SPEED } RuleProfile;
enum { A2_RULE_SPEED_BIN_COUNT = 3 };

typedef struct { float low_lo, low_hi, high_lo, high_hi; } FrequencyConfig;
typedef struct { InferenceMode mode; RuleProfile rule_profile; float rule_cutoff; } DiagnosisConfig;
typedef struct { float rms_lo, rms_hi; } RmsThresholds;
typedef struct {
    float rms_lo, rms_hi;
    /* Ordered by the specified RPM bins: [0,200), [200,400), [400,+inf). */
    RmsThresholds speed_bins[A2_RULE_SPEED_BIN_COUNT];
} RuleConfig;
typedef struct { float current_lo, current_hi, spread_lo, spread_hi, rpm_floor; } ContextConfig;
typedef struct { float vibration, current, rpm, label_cutoff; } FusionConfig;
typedef struct { float warning, derate, severe; } RiskConfig;
typedef struct { uint32_t a21, a22, a23, a24, publish, total; } RuntimeConfig; /* ms */

typedef struct {
    FrequencyConfig frequency;
    DiagnosisConfig diagnosis;
    RuleConfig rule;
    ContextConfig context;
    FusionConfig fusion;
    RiskConfig risk;
    RuntimeConfig runtime;
} A2Config;

Status a2_config_init(A2Config *config);
/* Static validation. The frequency stage checks the actual window Nyquist. */
Status a2_config_validate(const A2Config *config);

#endif
