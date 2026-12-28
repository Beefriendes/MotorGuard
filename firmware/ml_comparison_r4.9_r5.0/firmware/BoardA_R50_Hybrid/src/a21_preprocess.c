#include "a2_datapath.h"

#include <math.h>
#include <stddef.h>

Status validate_input(const SensorFrame *in)
{
    if (in == NULL) {
        return STATUS_INTERNAL_ERROR;
    }

    const uint16_t known_flags = A2_QUALITY_SAMPLES_VALID | A2_QUALITY_TELEMETRY_VALID |
                                 A2_QUALITY_GAP | A2_QUALITY_OVERFLOW;
    if ((in->quality_flags & ~known_flags) != 0) {
        return STATUS_INVALID_INPUT;
    }
    if ((in->quality_flags & A2_QUALITY_OVERFLOW) != 0) {
        return STATUS_OVERFLOW;
    }
    if (in->n_samples != A2_SAMPLE_COUNT || !isfinite(in->fs_hz) || in->fs_hz <= 0.0f ||
        in->t_end_us <= in->t_start_us || (in->quality_flags & A2_QUALITY_SAMPLES_VALID) == 0 ||
        (in->quality_flags & A2_QUALITY_GAP) != 0) {
        return STATUS_INVALID_INPUT;
    }
    for (size_t sample = 0; sample < A2_SAMPLE_COUNT; ++sample) {
        for (size_t axis = 0; axis < A2_AXIS_COUNT; ++axis) {
            if (!isfinite(in->acc_mps2[sample][axis])) {
                return STATUS_INVALID_INPUT;
            }
        }
    }
    return STATUS_OK;
}

Status remove_dc(const SensorFrame *in, float out[A2_SAMPLE_COUNT][A2_AXIS_COUNT])
{
    if (in == NULL || out == NULL || (const void *)out == (const void *)in->acc_mps2) {
        return STATUS_INTERNAL_ERROR;
    }
    if (in->n_samples != A2_SAMPLE_COUNT) {
        return STATUS_INVALID_INPUT;
    }

    double mean[A2_AXIS_COUNT] = {0};
    for (size_t sample = 0; sample < A2_SAMPLE_COUNT; ++sample) {
        for (size_t axis = 0; axis < A2_AXIS_COUNT; ++axis) {
            const float value = in->acc_mps2[sample][axis];
            if (!isfinite(value)) {
                return STATUS_INVALID_INPUT;
            }
            mean[axis] += value;
        }
    }
    for (size_t axis = 0; axis < A2_AXIS_COUNT; ++axis) {
        mean[axis] /= A2_SAMPLE_COUNT;
    }
    for (size_t sample = 0; sample < A2_SAMPLE_COUNT; ++sample) {
        for (size_t axis = 0; axis < A2_AXIS_COUNT; ++axis) {
            const double centered = (double)in->acc_mps2[sample][axis] - mean[axis];
            if (!isfinite(centered) || centered < -FLT_MAX || centered > FLT_MAX) {
                return STATUS_NUMERIC_ERROR;
            }
            out[sample][axis] = (float)centered;
        }
    }
    return STATUS_OK;
}

Status apply_hann(const float in[A2_SAMPLE_COUNT][A2_AXIS_COUNT],
                  float out[A2_SAMPLE_COUNT][A2_AXIS_COUNT])
{
    if (in == NULL || out == NULL || (const void *)out == (const void *)in) {
        return STATUS_INTERNAL_ERROR;
    }

    const double two_pi = 6.28318530717958647693;
    const size_t last = A2_SAMPLE_COUNT - 1;
    for (size_t sample = 0; sample < A2_SAMPLE_COUNT; ++sample) {
        const double weight = (sample == 0 || sample == last)
                            ? 0.0 : 0.5 * (1.0 - cos(two_pi * (double)sample / (double)last));
        for (size_t axis = 0; axis < A2_AXIS_COUNT; ++axis) {
            const float value = in[sample][axis];
            if (!isfinite(value)) {
                return STATUS_NUMERIC_ERROR;
            }
            const double weighted = (double)value * weight;
            if (!isfinite(weighted) || weighted < -FLT_MAX || weighted > FLT_MAX) {
                return STATUS_NUMERIC_ERROR;
            }
            out[sample][axis] = (float)weighted;
        }
    }
    return STATUS_OK;
}
