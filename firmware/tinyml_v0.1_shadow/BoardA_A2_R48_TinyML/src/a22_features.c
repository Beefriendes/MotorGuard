#include "a2_datapath.h"

#include <math.h>
#include <stddef.h>

Status extract_time_features(const float in[A2_SAMPLE_COUNT][A2_AXIS_COUNT], TimeFeatures *out)
{
    if (in == NULL || out == NULL) {
        return STATUS_INTERNAL_ERROR;
    }
    for (size_t axis = 0; axis < A2_AXIS_COUNT; ++axis) {
        double minimum = DBL_MAX, maximum = -DBL_MAX;
        double sum_square = 0.0, sum_fourth = 0.0;
        for (size_t sample = 0; sample < A2_SAMPLE_COUNT; ++sample) {
            const double value = in[sample][axis];
            if (!isfinite(value)) {
                return STATUS_NUMERIC_ERROR;
            }
            if (value < minimum) {
                minimum = value;
            }
            if (value > maximum) {
                maximum = value;
            }
            const double square = value * value;
            sum_square += square;
            sum_fourth += square * square;
        }
        const double mean_square = sum_square / A2_SAMPLE_COUNT;
        const double rms = sqrt(mean_square);
        const double peak = fmax(fabs(minimum), fabs(maximum));
        const double range = maximum - minimum;
        if (!isfinite(rms) || rms > FLT_MAX || range > FLT_MAX) {
            return STATUS_NUMERIC_ERROR;
        }
        double crest = 0.0, kurtosis = 0.0;
        if (rms > A2_EPS) {
            crest = peak / rms;
            kurtosis = (sum_fourth / A2_SAMPLE_COUNT) / (mean_square * mean_square);
            if (!isfinite(crest) || !isfinite(kurtosis) || crest > FLT_MAX || kurtosis > FLT_MAX) {
                return STATUS_NUMERIC_ERROR;
            }
        }
        out->rms[axis] = (float)rms;
        out->peak[axis] = (float)peak;
        out->peak_to_peak[axis] = (float)range;
        out->crest_factor[axis] = (float)crest;
        out->kurtosis[axis] = (float)kurtosis;
    }
    return STATUS_OK;
}

Status extract_freq_features(const Spectrum *in, const FrequencyConfig *cfg, FrequencyFeatures *out)
{
    if (in == NULL || cfg == NULL || out == NULL) {
        return STATUS_INTERNAL_ERROR;
    }
    const double width = in->bin_width_hz;
    if (!isfinite(width) || width <= 0.0) {
        return STATUS_NUMERIC_ERROR;
    }
    if (!isfinite(cfg->low_lo) || !isfinite(cfg->low_hi) ||
        !isfinite(cfg->high_lo) || !isfinite(cfg->high_hi) ||
        cfg->low_lo < 0.0f || cfg->low_lo >= cfg->low_hi ||
        cfg->low_hi > cfg->high_lo || cfg->high_lo >= cfg->high_hi ||
        cfg->high_hi > width * (A2_BIN_COUNT - 1)) {
        return STATUS_INVALID_CONFIG;
    }

    for (size_t axis = 0; axis < A2_AXIS_COUNT; ++axis) {
        double low = 0.0, high = 0.0;
        float max_power = 0.0f;
        size_t dominant_bin = 0;
        for (size_t bin = 0; bin < A2_BIN_COUNT; ++bin) {
            const float power = in->power[bin][axis];
            if (!isfinite(power) || power < 0.0f) {
                return STATUS_NUMERIC_ERROR;
            }
            const double hz = width * (double)bin;
            if (bin != 0 && power > max_power) {
                max_power = power;
                dominant_bin = bin;
            }
            if (hz >= cfg->low_lo && hz < cfg->low_hi) {
                low += power;
            } else if (hz >= cfg->high_lo && hz < cfg->high_hi) {
                high += power;
            }
        }
        const double dominant_hz = width * (double)dominant_bin;
        if (dominant_hz > FLT_MAX || low > FLT_MAX || high > FLT_MAX) {
            return STATUS_NUMERIC_ERROR;
        }
        const double total = low + high;
        out->dominant_freq_hz[axis] = (float)dominant_hz;
        out->low_band_energy[axis] = (float)low;
        out->high_band_energy[axis] = (float)high;
        out->high_freq_ratio[axis] = total == 0.0 ? 0.0f : (float)(high / total);
    }
    return STATUS_OK;
}

Status assemble_features(const TimeFeatures *t, const FrequencyFeatures *f, FeatureVector *out)
{
    if (t == NULL || f == NULL || out == NULL) {
        return STATUS_INTERNAL_ERROR;
    }
    const float *const groups[A2_FEATURE_COUNT / A2_AXIS_COUNT] = {
        [A2_FEATURE_RMS / A2_AXIS_COUNT] = t->rms,
        [A2_FEATURE_PEAK / A2_AXIS_COUNT] = t->peak,
        [A2_FEATURE_PEAK_TO_PEAK / A2_AXIS_COUNT] = t->peak_to_peak,
        [A2_FEATURE_CREST_FACTOR / A2_AXIS_COUNT] = t->crest_factor,
        [A2_FEATURE_KURTOSIS / A2_AXIS_COUNT] = t->kurtosis,
        [A2_FEATURE_DOMINANT_FREQ / A2_AXIS_COUNT] = f->dominant_freq_hz,
        [A2_FEATURE_LOW_BAND / A2_AXIS_COUNT] = f->low_band_energy,
        [A2_FEATURE_HIGH_BAND / A2_AXIS_COUNT] = f->high_band_energy,
        [A2_FEATURE_HIGH_FREQ_RATIO / A2_AXIS_COUNT] = f->high_freq_ratio
    };
    for (size_t group = 0; group < sizeof groups / sizeof groups[0]; ++group) {
        for (size_t axis = 0; axis < A2_AXIS_COUNT; ++axis) {
            const float value = groups[group][axis];
            if (!isfinite(value)) {
                return STATUS_NUMERIC_ERROR;
            }
            out->values[group * A2_AXIS_COUNT + axis] = value;
        }
    }
    return STATUS_OK;
}
