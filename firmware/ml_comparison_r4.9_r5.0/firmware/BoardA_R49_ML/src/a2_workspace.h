#ifndef A2_WORKSPACE_H
#define A2_WORKSPACE_H

#include "a2_types.h"

enum {
    A2_VALID_CENTERED = 1u << 0,
    A2_VALID_HANN = 1u << 1,
    A2_VALID_TIME = 1u << 2,
    A2_VALID_SPECTRUM = 1u << 3,
    A2_VALID_FREQ = 1u << 4,
    A2_VALID_FEATURES = 1u << 5,
    A2_VALID_DIAGNOSIS_INPUT = 1u << 6,
    A2_VALID_RAW = 1u << 7,
    A2_VALID_INFERENCE = 1u << 8,
    A2_VALID_CONTEXT = 1u << 9,
    A2_VALID_FUSION = 1u << 10,
    A2_VALID_SEVERITY = 1u << 11,
    A2_VALID_RESULT = 1u << 12
};

typedef enum {
    A2_PUBLISH_PENDING = 0, A2_PUBLISH_RESULT, A2_PUBLISH_SKIP
} A2PublishDisposition;

typedef struct {
    PreprocessedFrame preprocessed;
    TimeFeatures time_features;
    Spectrum spectrum;
    FrequencyFeatures freq_features;
    FeatureVector features;
    float fft_real[A2_SAMPLE_COUNT], fft_imag[A2_SAMPLE_COUNT];
    DiagnosisInput diagnosis_input;
    RawInferenceResult raw_inference;
    InferenceResult inference;
    OperatingContext context;
    FusionResult fusion;
    Severity severity;
    DiagnosisResult result;
    A2Error error;
    uint16_t valid_mask;
    A2PublishDisposition publish_disposition;
} A2Workspace;

/* Caller provides reusable storage. Only validity, error and disposition
 * are initialized/reset. Read payloads only after their validity bits set. */
Status a2_workspace_init(A2Workspace *workspace);
Status a2_workspace_reset(A2Workspace *workspace);

#endif
