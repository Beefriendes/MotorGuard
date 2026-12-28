// CR-H6-01 offline equivalence: recompute features + R35d diagnosis from the logged raw window and context,
// with the same C pipeline/model sources as the board, and print #OF/#OG/#OP exactly in the board's format.
// Windows are processed in log order with ONE engine (as LIVE does after 'l'); temporal fields are only
// comparable while the logged windows are contiguous (no #OLOST / no epoch break).
#include <cstdio>
#include <cstdint>
#include <cmath>
#include <cstring>
#include <vector>
extern "C" {
#include "r4_bridge.h"
}
static const float kG = 9.80665f, kLsb = 16384.0f;
static SensorFrame frame; static R4Input input; static R4Engine engine; static R4EngineResult result;
static void dirs(const R4LayerEval& e, char* out) {
    for (unsigned f = 0; f < R4_FEATURE_COUNT; ++f) out[f] = e.direction[f] == R4_LOW ? 'L' : e.direction[f] == R4_HIGH ? 'H' : '.';
    out[R4_FEATURE_COUNT] = 0;
}
int main() {
    unsigned n; if (scanf("%u", &n) != 1) return 1;
    r4_engine_init(&engine);
    for (unsigned k = 0; k < n; ++k) {
        unsigned long win, epoch, ts, te, fsm, quality, temporal; double fs;
        unsigned long boot, run, ntel, nvalid; double rpm, rmin, rmax, cur, gap; int state, telv; unsigned long seq, t0, t1, now;
        if (scanf("%lu %lu %lu %lu %lu %lu %lu %lf %lu %lu %lu %lu %lf %lf %lf %lf %lf %d %d %lu %lu %lu %lu", &win, &epoch, &ts, &te,
                  &fsm, &quality, &temporal, &fs, &boot, &run, &ntel, &nvalid, &rpm, &rmin, &rmax, &cur, &gap, &state, &telv, &seq,
                  &t0, &t1, &now) != 23) return 2;
        memset(&frame, 0, sizeof frame);
        for (int i = 0; i < 512; ++i) for (int a = 0; a < 3; ++a) { int v; if (scanf("%d", &v) != 1) return 3;
            frame.acc_mps2[i][a] = static_cast<float>(int16_t(v)) / kLsb * kG; }        // r4::mpu_to_mps2
        frame.window_id = temporal; frame.n_samples = 512; frame.fs_hz = float(fs);
        frame.t_start_us = ts; frame.t_end_us = te;
        frame.quality_flags = uint16_t(quality | (telv ? 2u : 0u));
        memset(&input, 0, sizeof input);
        input.key_valid = true; input.key_boot = boot; input.key_run = run; input.window_id = temporal;
        input.motor_state = state; input.quality_flags = frame.quality_flags; input.n_samples = 512;
        input.n_valid_telemetry = nvalid; input.fs_hz = frame.fs_hz; input.max_gap_ms = gap;
        input.rpm_mean = nvalid ? rpm : NAN;
        input.rpm_min_present = input.rpm_max_present = nvalid > 0;
        input.rpm_min = rmin; input.rpm_max = rmax;
        r4b_process(&frame, nvalid ? cur : NAN, &input, &engine, &result);
        printf("#OF,%lu", win); for (unsigned f = 0; f < R4_FEATURE_COUNT; ++f) printf(",%.17g", input.features[f]); printf("\n");
        const R4Diagnosis& d = result.diagnosis[R4_MODEL_R35D]; const R4TemporalResult& t = result.temporal[R4_MODEL_R35D];
        const R4Risk& r = result.risk[R4_MODEL_R35D];
        printf("#OG,%lu,%d,%d,%.6g,%d,%d,%u,%d,0x%04x,%u,%d,%lu,%u,%u,%u,0x%02x,%d\n", win, int(d.operating_eligible), int(d.operating_reason),
               d.spread_valid ? d.rpm_spread : NAN, int(d.candidate), int(d.reason), unsigned(d.best_path), int(d.best_profile_index),
               unsigned(d.matched_mask), unsigned(d.n_evals), int(t.demo_decision), (unsigned long)t.warning_streak, unsigned(r.severity),
               unsigned(r.score_permille), unsigned(r.label), unsigned(r.flags), int(r.disposition));
        for (unsigned i = 0; i < d.n_evals && i < R4_PROFILE_COUNT; ++i) {
            const R4ProfileEval& e = d.evals[i]; char od[20], id[20]; dirs(e.outer, od); dirs(e.inner, id);
            printf("#OP,%lu,%u,%u,0x%x,0x%x,%u,%u,%s,%s,%lx/%lx/%lx/%lx,%lx/%lx/%lx/%lx,%.6g,%.6g\n", win, unsigned(e.profile_index), unsigned(e.path),
                   unsigned(e.outer.rules), unsigned(e.inner.rules), unsigned(e.outer.deviation_count), unsigned(e.inner.deviation_count), od, id,
                   (unsigned long)e.outer.evidence[0], (unsigned long)e.outer.evidence[1], (unsigned long)e.outer.evidence[2], (unsigned long)e.outer.evidence[3],
                   (unsigned long)e.inner.evidence[0], (unsigned long)e.inner.evidence[1], (unsigned long)e.inner.evidence[2], (unsigned long)e.inner.evidence[3],
                   e.outer.robust_max_z, e.inner.robust_max_z);
        }
    }
}
