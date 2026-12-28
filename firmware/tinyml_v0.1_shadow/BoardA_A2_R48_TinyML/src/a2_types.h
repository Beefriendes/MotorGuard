#ifndef A2_TYPES_H
#define A2_TYPES_H

#include <float.h>
#include <limits.h>
#include <stdbool.h>
#include "a2_mock_shared.h"

_Static_assert(CHAR_BIT * sizeof(float) == 32 && FLT_RADIX == 2 &&
               FLT_MANT_DIG == 24 && FLT_MIN_EXP == -125 && FLT_MAX_EXP == 128,
               "A2 requires binary32 float");

enum {
    A2_BIN_COUNT = A2_SAMPLE_COUNT / 2 + 1,
    A2_FEATURE_COUNT = 27,
    A2_MAX_INPUT = 32,
    A2_MAX_OUTPUT = 32
};

#define A2_EPS 1e-8f

typedef enum {
    STATUS_OK = 0, STATUS_INVALID_INPUT, STATUS_INVALID_TELEMETRY,
    STATUS_INVALID_CONFIG, STATUS_NUMERIC_ERROR, STATUS_MODEL_NOT_READY,
    STATUS_OVERFLOW, STATUS_TIMEOUT, STATUS_INTERNAL_ERROR
} Status;

typedef enum { MODE_RULE = 0, MODE_ML = 1 } InferenceMode;
typedef enum { LABEL_NORMAL = 0, LABEL_ANOMALY = 1, LABEL_UNKNOWN = 255 } AnomalyLabel;
typedef enum { NORMAL = 0, WARNING = 1, DERATE_CANDIDATE = 2, SEVERE = 3, UNKNOWN = 255 } Severity;
typedef struct { Status status; uint16_t function_id, detail_code; } A2Error;
typedef struct { bool ready; } ModelContext;

typedef struct {
    float centered_signal[A2_SAMPLE_COUNT][A2_AXIS_COUNT];
    float hann_signal[A2_SAMPLE_COUNT][A2_AXIS_COUNT];
} PreprocessedFrame;

typedef struct {
    float rms[A2_AXIS_COUNT], peak[A2_AXIS_COUNT], peak_to_peak[A2_AXIS_COUNT];
    float crest_factor[A2_AXIS_COUNT], kurtosis[A2_AXIS_COUNT];
} TimeFeatures;

typedef struct {
    float power[A2_BIN_COUNT][A2_AXIS_COUNT];
    float bin_width_hz;
} Spectrum;

typedef struct {
    float dominant_freq_hz[A2_AXIS_COUNT], low_band_energy[A2_AXIS_COUNT];
    float high_band_energy[A2_AXIS_COUNT], high_freq_ratio[A2_AXIS_COUNT];
} FrequencyFeatures;

typedef struct { float values[A2_FEATURE_COUNT]; } FeatureVector;
typedef struct { float values[A2_MAX_INPUT]; uint16_t n_features; float rpm_mean; } DiagnosisInput;
typedef struct { InferenceMode mode; float values[A2_MAX_OUTPUT]; uint16_t n_outputs; } RawInferenceResult;
typedef struct { AnomalyLabel label; float anomaly_score; uint32_t evidence_flags; InferenceMode mode; } InferenceResult;
typedef struct { float rpm_deviation, current_deviation; uint32_t context_flags; } OperatingContext;
typedef struct { float fused_score; AnomalyLabel label; uint32_t evidence_flags, context_flags; } FusionResult;

#endif
