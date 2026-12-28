#ifndef A2_DATAPATH_H
#define A2_DATAPATH_H

#include "a2_config.h"

/* A212 and A213 take separate input and output storage. */
Status validate_input(const SensorFrame *in);
Status remove_dc(const SensorFrame *in, float out[A2_SAMPLE_COUNT][A2_AXIS_COUNT]);
Status apply_hann(const float in[A2_SAMPLE_COUNT][A2_AXIS_COUNT],
                  float out[A2_SAMPLE_COUNT][A2_AXIS_COUNT]);

/* FeatureVector group offsets. Add the axis index (X=0, Y=1, Z=2). */
enum {
    A2_FEATURE_RMS = 0, A2_FEATURE_PEAK = 3, A2_FEATURE_PEAK_TO_PEAK = 6,
    A2_FEATURE_CREST_FACTOR = 9, A2_FEATURE_KURTOSIS = 12,
    A2_FEATURE_DOMINANT_FREQ = 15, A2_FEATURE_LOW_BAND = 18,
    A2_FEATURE_HIGH_BAND = 21, A2_FEATURE_HIGH_FREQ_RATIO = 24
};

Status extract_time_features(const float in[A2_SAMPLE_COUNT][A2_AXIS_COUNT], TimeFeatures *out);
/* Input is already windowed. Use distinct caller-owned input, output and scratch. */
Status compute_fft(const float in[A2_SAMPLE_COUNT][A2_AXIS_COUNT], float fs,
                   Spectrum *out, float real[A2_SAMPLE_COUNT], float imag[A2_SAMPLE_COUNT]);
Status extract_freq_features(const Spectrum *in, const FrequencyConfig *cfg, FrequencyFeatures *out);
Status assemble_features(const TimeFeatures *t, const FrequencyFeatures *f, FeatureVector *out);

Status prepare_diagnosis_input(const FeatureVector *f, float rpm, const DiagnosisConfig *cfg,
                               DiagnosisInput *out);
Status infer_rule_based(const DiagnosisInput *in, const RuleConfig *cfg, RuleProfile profile,
                        RawInferenceResult *out);
Status infer_tinyml(const DiagnosisInput *in, const ModelContext *model, RawInferenceResult *out);
Status unify_inference_result(const RawInferenceResult *in, const DiagnosisConfig *cfg,
                              InferenceResult *out);

Status evaluate_context(const SensorFrame *in, const ContextConfig *cfg, OperatingContext *out);
Status fuse_evidence(const InferenceResult *in, const OperatingContext *ctx,
                     const FusionConfig *cfg, FusionResult *out);
Status evaluate_risk(const FusionResult *in, const RiskConfig *cfg, Severity *out);
/* Valid path only. Use the same validated frame, fusion label and severity
 * produced by A21/A242/A243 for the current window. */
Status build_diagnosis_result(const SensorFrame *in, const FusionResult *f, Severity severity,
                              DiagnosisResult *out);

#endif
