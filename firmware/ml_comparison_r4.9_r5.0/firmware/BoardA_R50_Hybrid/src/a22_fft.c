#include "a2_datapath.h"

#include <math.h>
#include <stddef.h>

static bool fits_float(double value)
{
    return isfinite(value) && fabs(value) <= FLT_MAX;
}

static Status fft_axis(const float in[A2_SAMPLE_COUNT][A2_AXIS_COUNT], size_t axis,
                       float real[A2_SAMPLE_COUNT], float imag[A2_SAMPLE_COUNT])
{
    size_t reversed = 0;
    for (size_t sample = 0; sample < A2_SAMPLE_COUNT; ++sample) {
        const float value = in[sample][axis];
        if (!isfinite(value)) {
            return STATUS_NUMERIC_ERROR;
        }
        real[reversed] = value;
        imag[reversed] = 0.0f;
        size_t bit = A2_SAMPLE_COUNT / 2;
        while ((reversed & bit) != 0) {
            reversed ^= bit;
            bit >>= 1;
        }
        reversed ^= bit;
    }

    const double two_pi = 6.28318530717958647693;
    for (size_t length = 2; length <= A2_SAMPLE_COUNT; length *= 2) {
        const size_t half = length / 2;
        for (size_t offset = 0; offset < half; ++offset) {
            const double angle = -two_pi * (double)offset / (double)length;
            const double cosine = cos(angle), sine = sin(angle);
            for (size_t even = offset; even < A2_SAMPLE_COUNT; even += length) {
                const size_t odd = even + half;
                const double tr = cosine * real[odd] - sine * imag[odd];
                const double ti = sine * real[odd] + cosine * imag[odd];
                const double er = real[even] + tr, ei = imag[even] + ti;
                const double odd_real = real[even] - tr, odd_imag = imag[even] - ti;
                if (!fits_float(er) || !fits_float(ei) || !fits_float(odd_real) || !fits_float(odd_imag)) {
                    return STATUS_NUMERIC_ERROR;
                }
                real[even] = (float)er;
                imag[even] = (float)ei;
                real[odd] = (float)odd_real;
                imag[odd] = (float)odd_imag;
            }
        }
    }
    return STATUS_OK;
}

Status compute_fft(const float in[A2_SAMPLE_COUNT][A2_AXIS_COUNT], float fs,
                   Spectrum *out, float real[A2_SAMPLE_COUNT], float imag[A2_SAMPLE_COUNT])
{
    if (in == NULL || out == NULL || real == NULL || imag == NULL || real == imag ||
        (const void *)real == (const void *)in || (const void *)imag == (const void *)in ||
        (const void *)real == (const void *)out || (const void *)imag == (const void *)out ||
        (const void *)in == (const void *)out) {
        return STATUS_INTERNAL_ERROR;
    }
    if (!isfinite(fs) || fs <= 0.0f) {
        return STATUS_INVALID_INPUT;
    }
    const float width = (float)((double)fs / A2_SAMPLE_COUNT);
    if (width <= 0.0f) {
        return STATUS_NUMERIC_ERROR;
    }

    /* Exact sum of squared weights for the symmetric Hann of length N > 3. */
    const double window_square_sum = 3.0 * (A2_SAMPLE_COUNT - 1) / 8.0;
    const double normalization = A2_SAMPLE_COUNT * window_square_sum;
    for (size_t axis = 0; axis < A2_AXIS_COUNT; ++axis) {
        const Status status = fft_axis(in, axis, real, imag);
        if (status != STATUS_OK) {
            return status;
        }
        for (size_t bin = 0; bin < A2_BIN_COUNT; ++bin) {
            const double r = real[bin], i = imag[bin];
            const double factor = (bin == 0 || bin == A2_BIN_COUNT - 1) ? 1.0 : 2.0;
            const double power = factor * (r * r + i * i) / normalization;
            if (!fits_float(power)) {
                return STATUS_NUMERIC_ERROR;
            }
            out->power[bin][axis] = (float)power;
        }
    }
    out->bin_width_hz = width;
    return STATUS_OK;
}
