/* R4 static normal-baseline tables (generated data in r4_profiles_data.c). C11. */
#ifndef R4_PROFILES_H
#define R4_PROFILES_H

#include <stdint.h>

enum { R4_FEATURE_COUNT = 19, R4_AXIS_COUNT = 3, R4_PROFILE_COUNT = 6, R4_ANCHOR_COUNT = 2 };

/* Frozen R35c feature order (rule_config.json feature_order). */
typedef enum {
    R4_F_RMS_X, R4_F_RMS_Y, R4_F_RMS_Z,
    R4_F_PEAK_X, R4_F_PEAK_Y, R4_F_PEAK_Z,
    R4_F_CF_X, R4_F_CF_Y, R4_F_CF_Z,
    R4_F_KURT_X, R4_F_KURT_Y, R4_F_KURT_Z,
    R4_F_F1_HIGH_X, R4_F_F1_HIGH_Y, R4_F_F1_HIGH_Z,
    R4_F_F2_1X_X, R4_F_F2_1X_Y, R4_F_F2_1X_Z,
    R4_F_CURRENT_MEAN_MA
} R4FeatureIndex;

typedef struct {
    double median, lower, upper, robust_scale;   /* R35c Outer (identical in R35d) */
    double inner_lower, inner_upper;              /* R35d Inner */
} R4FeatureBounds;

typedef struct {
    const char *profile_id;      /* original collection_id; index order == string order */
    uint8_t anchor_index;
    double rpm_anchor;
    R4FeatureBounds f[R4_FEATURE_COUNT];
} R4Profile;

typedef struct { const char *anchor_id; double rpm; } R4Anchor;

extern const R4Profile r4_profiles[R4_PROFILE_COUNT];
extern const R4Anchor r4_anchors[R4_ANCHOR_COUNT];
extern const double r4_rpm_half_width;
extern const char r4_source_sha256_r35c_profiles[];
extern const char r4_source_sha256_r35c_config[];
extern const char r4_source_sha256_r35d_profiles[];
extern const char r4_source_sha256_r35d_config[];

#endif
