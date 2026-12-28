#include "r4_pipeline.h"

#include <math.h>

Status r4_extract_features(const SensorFrame *frame, double rpm_mean, double current_mean_ma,
                           R4FeatureWorkspace *ws, R4Input *out)
{
    out->feature_present_mask = 0;
    for (unsigned f = 0; f < R4_FEATURE_COUNT; ++f) out->features[f] = 0.0;
    if (isfinite(current_mean_ma)) {
        out->features[R4_F_CURRENT_MEAN_MA] = current_mean_ma;
        out->feature_present_mask |= 1u << R4_F_CURRENT_MEAN_MA;
    }
    /* Same order as the accepted R2 extractor (r2/extract.c). */
    Status s = validate_input(frame);
    if (s == STATUS_OK) s = remove_dc(frame, ws->pre.centered_signal);
    if (s == STATUS_OK) s = apply_hann((const float (*)[A2_AXIS_COUNT])ws->pre.centered_signal, ws->pre.hann_signal);
    if (s == STATUS_OK) s = extract_time_features((const float (*)[A2_AXIS_COUNT])ws->pre.centered_signal, &ws->time);
    if (s == STATUS_OK) s = compute_fft((const float (*)[A2_AXIS_COUNT])ws->pre.hann_signal, frame->fs_hz, &ws->spectrum, ws->real, ws->imag);
    ws->datapath_status = s;
    if (s != STATUS_OK) return s;
    for (unsigned a = 0; a < 3; ++a) {
        out->features[R4_F_RMS_X + a] = (double)ws->time.rms[a];
        out->features[R4_F_PEAK_X + a] = (double)ws->time.peak[a];
        out->features[R4_F_CF_X + a] = (double)ws->time.crest_factor[a];
        out->features[R4_F_KURT_X + a] = (double)ws->time.kurtosis[a];
        out->feature_present_mask |= (1u << (R4_F_RMS_X + a)) | (1u << (R4_F_PEAK_X + a)) |
                                     (1u << (R4_F_CF_X + a)) | (1u << (R4_F_KURT_X + a));
    }
    r4_spectral_features((const float (*)[3])ws->spectrum.power, A2_BIN_COUNT, ws->spectrum.bin_width_hz,
                         (double)frame->fs_hz, rpm_mean, &ws->spectral);
    for (unsigned a = 0; a < 3; ++a) {
        if (ws->spectral.f1_valid & (1u << a)) {
            out->features[R4_F_F1_HIGH_X + a] = ws->spectral.f1_high[a];
            out->feature_present_mask |= 1u << (R4_F_F1_HIGH_X + a);
        }
        if (ws->spectral.f2_valid & (1u << a)) {
            out->features[R4_F_F2_1X_X + a] = ws->spectral.f2_1x[a];
            out->feature_present_mask |= 1u << (R4_F_F2_1X_X + a);
        }
    }
    return STATUS_OK;
}
