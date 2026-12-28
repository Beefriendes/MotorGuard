#include "tinyml_shadow.h"
#include "tinyml_tree.h"
#include <math.h>
int tinyml_shadow_eval(const R4Input *in) {
    if (!in || !r4_quality_valid(in) || in->fs_hz < 950.0 || in->fs_hz > 1050.0)
        return TML_ABSTAIN_QUALITY;
    if (in->motor_state < 1 || in->motor_state > 4)
        return TML_ABSTAIN_STATE;
    /* Old 12/20 PWM90 anchor only; not qualified for the present H6 600/450 duty. */
    if (!isfinite(in->rpm_mean) || in->rpm_mean < 431.57 || in->rpm_mean > 441.57 ||
        !in->rpm_min_present || !in->rpm_max_present ||
        !isfinite(in->rpm_min) || !isfinite(in->rpm_max) ||
        in->rpm_min < 0.0 || in->rpm_min > in->rpm_mean || in->rpm_mean > in->rpm_max ||
        (in->rpm_max-in->rpm_min)/in->rpm_mean > 0.05)
        return TML_ABSTAIN_DOMAIN;
    for (unsigned f=0; f<R4_FEATURE_COUNT; ++f)
        if (!(in->feature_present_mask & (1u<<f)) || !r4_feature_valid(f, in->features[f]))
            return TML_ABSTAIN_FEATURE;
    return tinyml_predict(in->features);
}
