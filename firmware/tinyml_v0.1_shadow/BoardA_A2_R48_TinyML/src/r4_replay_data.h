/* R4.4 on-board REPLAY data (generated r4_replay_data.c). Demo only, not acceptance evidence. */
#ifndef R4_REPLAY_DATA_H
#define R4_REPLAY_DATA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { R4_REPLAY_SEQUENCE_COUNT = 2, R4_REPLAY_SAMPLES = 512 };

typedef struct {
    uint32_t window_id;               /* original window id in the recording */
    float fs_hz;
    uint8_t motor_state;
    uint16_t quality_flags, n_valid_telemetry;
    double max_gap_ms, rpm_mean, rpm_min, rpm_max, current_mean_ma;   /* R2 strict context */
    uint8_t expected_demo_decision;   /* R4Decision computed on PC with the same C code */
    uint8_t expected_severity;        /* 254 = no wire result (SKIP) */
    double expected_features[19];
    int16_t raw[R4_REPLAY_SAMPLES][3];/* exact MPU6050 samples, +/-2 g, 16384 LSB/g */
} R4ReplayWindow;

typedef struct {
    const char *name, *source;
    const R4ReplayWindow *windows;
    uint32_t count;
} R4ReplaySequence;

extern const R4ReplaySequence r4_replay_sequences[R4_REPLAY_SEQUENCE_COUNT];

#ifdef __cplusplus
}
#endif
#endif
