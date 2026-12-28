/* R4.2 feature pipeline: 512-point SensorFrame -> 19 R35c/R35d features.
 * Uses the accepted A2 v0.1 datapath byte-for-byte, staged with A2_SAMPLE_COUNT = 512
 * (the R2-accepted profile), then r4_spectral for F1/F2. Requires the staged
 * A2 headers on the include path (see r4/tools/stage_a2_512.py). */
#ifndef R4_PIPELINE_H
#define R4_PIPELINE_H

#include "a2_datapath.h"
#include "r4_model.h"
#include "r4_spectral.h"

_Static_assert(A2_SAMPLE_COUNT == 512, "R4 profiles require the 512-point A2 profile");

typedef struct {
    PreprocessedFrame pre;
    TimeFeatures time;
    Spectrum spectrum;
    float real[A2_SAMPLE_COUNT], imag[A2_SAMPLE_COUNT];
    R4Spectral spectral;
    Status datapath_status;
} R4FeatureWorkspace;

/* Writes features[] and feature_present_mask of *out; context fields are not touched.
 * rpm_mean drives the F2 centre; current_mean_ma is passed through (NaN = absent).
 * Returns the A2 datapath Status (STATUS_OK when time features and spectrum exist). */
Status r4_extract_features(const SensorFrame *frame, double rpm_mean, double current_mean_ma,
                           R4FeatureWorkspace *ws, R4Input *out);

#endif
