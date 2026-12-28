#include "r4_spectral.h"

#include <math.h>
#include <string.h>

/* Neumaier compensated sum: close to Python math.fsum on the same binary32 inputs. */
typedef struct { double sum, c; } Acc;
static void acc_add(Acc *a, double x)
{
    const double t = a->sum + x;
    if (fabs(a->sum) >= fabs(x)) a->c += (a->sum - t) + x;
    else a->c += (x - t) + a->sum;
    a->sum = t;
}
static double acc_value(const Acc *a) { return a->sum + a->c; }

void r4_spectral_features(const float (*power)[3], unsigned bins, float bin_width_hz,
                          double fs_hz, double rpm_mean, R4Spectral *out)
{
    memset(out, 0, sizeof *out);
    if (power == NULL || bins < 2 || !isfinite(fs_hz) || fs_hz <= 0.0 || !isfinite(bin_width_hz) || bin_width_hz <= 0.0f)
        return;
    const double width = (double)bin_width_hz;
    const double nyquist = fs_hz / 2.0;
    const bool f2_applicable = isfinite(rpm_mean) && rpm_mean > 0.0;
    const double center = rpm_mean * R4_GEAR_RATIO / 60.0;   /* same operation order as rpm*30/60 */
    const double lo = center - R4_F2_HALF_WIDTH_HZ, hi = center + R4_F2_HALF_WIDTH_HZ;
    const bool f2_inside = f2_applicable && lo >= 0.0 && hi <= nyquist;

    for (unsigned axis = 0; axis < 3; ++axis) {
        Acc total = {0, 0}, high = {0, 0}, band = {0, 0};
        unsigned band_bins = 0;
        bool finite_ok = true;
        for (unsigned k = 0; k < bins; ++k) {
            const double p = (double)power[k][axis];
            if (!isfinite(p) || p < 0.0) { finite_ok = false; break; }
            const double hz = (double)k * width;
            const double harmonic_hz = (k == bins - 1u) ? nyquist : hz;   /* exact Nyquist endpoint */
            acc_add(&total, p);
            if (hz >= R4_F1_HIGH_LO_HZ) acc_add(&high, p);
            if (f2_inside && harmonic_hz >= lo && harmonic_hz <= hi) { acc_add(&band, p); ++band_bins; }
        }
        if (!finite_ok) continue;
        const double e_total = acc_value(&total);
        out->total_energy[axis] = e_total;
        if (!(e_total > 0.0)) continue;
        out->f1_high[axis] = acc_value(&high) / e_total;
        out->f1_valid |= (uint8_t)(1u << axis);
        if (f2_inside && band_bins > 0) {
            out->f2_1x[axis] = acc_value(&band) / e_total;
            out->f2_valid |= (uint8_t)(1u << axis);
        }
    }
}
