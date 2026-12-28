#ifndef A2_MOCK_SHARED_H
#define A2_MOCK_SHARED_H

#include <stdint.h>

/* A2 PC mock only. When common headers are approved and available, replace
 * this adapter with includes of the canonical types. The local motor_state
 * type (uint8_t here) must be checked with A1 at integration. */
enum { A2_SAMPLE_COUNT = 512, A2_AXIS_COUNT = 3, A2_BUFFER_COUNT = 2 };

enum {
    A2_QUALITY_SAMPLES_VALID = 1u << 0,
    A2_QUALITY_TELEMETRY_VALID = 1u << 1,
    A2_QUALITY_GAP = 1u << 2,
    A2_QUALITY_OVERFLOW = 1u << 3
};

typedef struct {
    uint32_t window_id;
    uint64_t t_start_us, t_end_us;
    uint16_t n_samples;
    float fs_hz;
    float acc_mps2[A2_SAMPLE_COUNT][A2_AXIS_COUNT];
    uint16_t quality_flags;
    uint32_t motor_boot_id, run_id, telemetry_seq;
    float rpm_mean, rpm_min, rpm_max, current_mean_ma, current_peak_ma;
    uint32_t dropped_windows_total;
    uint8_t motor_state;
} SensorFrame;

enum {
    A2_RESULT_VALID = 1u << 0,
    A2_RESULT_SENSOR_INVALID = 1u << 1,
    A2_RESULT_TELEMETRY_INVALID = 1u << 2,
    A2_RESULT_OVERFLOW = 1u << 3,
    A2_RESULT_MODEL_NOT_READY = 1u << 4
};

/* Logical fields only. MG/1 defines byte offsets and explicit LE encoding. */
typedef struct {
    uint32_t motor_boot_id, run_id, window_id, telemetry_seq;
    uint16_t score_permille;
    uint8_t severity, flags, label, reserved0;
    uint16_t reserved1;
} DiagnosisResult;

#endif
