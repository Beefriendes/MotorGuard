/* R4.2 C11 port of the two R34b spectral features used by R35c/R35d
 * (r34b/spectral.py: F1 band "high" fraction, F2 1X +/-5 Hz fraction). */
#ifndef R4_SPECTRAL_H
#define R4_SPECTRAL_H

#include <stdbool.h>
#include <stdint.h>

#define R4_F1_HIGH_LO_HZ 200.0     /* F1 "high": [200 Hz, Nyquist] */
#define R4_F2_HALF_WIDTH_HZ 5.0    /* F2 1X: centre +/- 5 Hz, closed interval */
#define R4_GEAR_RATIO 30.0         /* f_motor = rpm_mean * 30 / 60 (r34b) */

typedef struct {
    double f1_high[3], f2_1x[3];
    double total_energy[3];
    uint8_t f1_valid, f2_valid;    /* bit per axis */
} R4Spectral;

/* power: single-sided bin power (A2 A222 output), bins = N/2+1, bin k at k*bin_width_hz.
 * fs_hz: window sample rate (Nyquist = fs/2 is used for the last bin, as R34b does).
 * Invalid (bit clear): zero total energy; F2 also for rpm <= 0 (NOT_APPLICABLE),
 * a band partly beyond [0, Nyquist] or containing no bin (NOT_OBSERVABLE). */
void r4_spectral_features(const float (*power)[3], unsigned bins, float bin_width_hz,
                          double fs_hz, double rpm_mean, R4Spectral *out);

#endif
