// MotorGuard R4.8-candidate = R4.7-OBSf + R35e-Y1y (r4_model.c: Y-axis RMS counts as VIBRATION evidence only when HIGH; tables unchanged). Base R4.7-OBSf = R4.7-OBS + CR-H6-02. Base: R4.7-OBS-candidate (CR-H6-01 Observation Candidate; base R4.7-candidate = R4.5c3 A1 + R35e tables, R35d method;
// MG/1, A1 MPU driver, A2 code, R35e tables, thresholds UNCHANGED; FLASHING ON HOLD until A3 approves).
// Diagnosis path and MG/1 DIAGNOSIS_RESULT sending are byte-for-byte the R4.7 logic (no fixed severity script).
// Added (LIVE only, log only): per window the 512-sample raw XYZ, window identity, MPU quality, telemetry alignment,
// all 19 features, per-profile Inner/Outer directions and rule evidence, and what was actually sent to Board B.
// Observation output is written AFTER the diagnosis was published, into one bounded non-blocking USB byte ring
// (whole records only). When the ring is full a record is dropped and counted (#OLOST), never partially written and
// never waited for. USB Serial 500000 baud (the observation stream needs ~12 kB/s; 115200 is too slow).
// No PWM / actuation on Board A. MG/1 UART1 115200 8N1, RX GPIO18, TX GPIO17.
//
// Observation lines (LIVE; win = wire window_id, identical to TX,DIAGNOSIS window_id):
//   #OW,win,epoch,t_start_us,t_end_us,fs_mhz,quality,temporal_id,fs_hz(exact float)    then 8 lines
//   #OS,win,block,<base64>   64 samples each: x,y,z int16 little-endian (384 bytes -> 512 base64 chars)   then
//   #OE,win,sum              sum = 32-bit sum of all 1536 raw values (window complete check)
//   #OC,win,boot,run,n_tel,n_valid,rpm_mean,rpm_min,rpm_max,current_mean_ma,max_gap_ms,state,tel_valid,tel_seq,t0_ms,t1_ms,now_ms
//       (doubles %.17g: exactly the values given to the model)
//   #OF,win,f0..f18          the 19 features exactly as used by the model (%.17g)
//   #OG,win,eligible,op_reason,spread,candidate,reason,best_path,best_profile,matched_mask,n_evals,decision,streak,
//       severity,score,label,flags,disposition,proc_us
//   #OP,win,profile,path,outer_rules,inner_rules,outer_dev,inner_dev,outer_dirs,inner_dirs,outer_ev,inner_ev,outer_maxz,inner_maxz
//       dirs: 19 chars, '.' in range, 'L' low, 'H' high;  ev: 4 hex rule-evidence feature masks vib/impact/spectral/current
//   #OD,win,pub,severity,score,label,flags,telemetry_seq,peer_boot,peer_run,sent_ms
//       pub: 0 sent, 1 skip (disposition SKIP), 2 skip (no fresh Board B session), 3 skip (UART busy / link refused)
//   #OM,received_ms,boot,run,seq,rpm_x10,current_ma,supply_mv,duty_permille,state,valid_flags   every Board B telemetry
//   #OLOST,window,win,count  observation window dropped (whole) because the USB ring was full; diagnosis unaffected
//   (Priority: R4.7 diagnosis/status lines > observation windows: a window needs 4 kB spare beyond its own size.)
//
// USB commands:  l = LIVE (MPU6050 + B telemetry)   r = REPLAY normal_d900_r1 (loops)   a = REPLAY loose_d900_r3 then normal loop
//                x = IDLE (heartbeat only, no diagnosis)   i = status   v = verbose (per-window R35c line)
#include <Arduino.h>
#include <Wire.h>
#include <esp_system.h>
#include <cstdio>
#include <cstring>
#include "src/r4_link.hpp"
#include "src/r4_a1.hpp"
#include "src/r4_bridge.h"
#include "src/r4_replay_data.h"
#include "src/a1_capture_io.hpp"
#include "src/ml49.h"
#include "src/hybrid50.h"

using namespace a3::mg1;

static HardwareSerial& motor_uart = Serial1;
static const int PIN_SDA = 8, PIN_SCL = 9, PIN_UART_RX = 18, PIN_UART_TX = 17;

enum class Mode { Idle, Live, ReplayNormal, ReplayLoose };
static const char* mode_name(Mode m) {
    return m == Mode::Live ? "LIVE" : m == Mode::ReplayNormal ? "REPLAY_NORMAL" : m == Mode::ReplayLoose ? "REPLAY_LOOSE" : "IDLE";
}

// ---------------- one bounded, non-blocking USB byte ring for ALL output (whole lines only; A1 Capture pattern) ----
static constexpr size_t kOutSize = 49152;                 // ~4 s of observation output
static constexpr size_t kObsBytesMax = 8u * 560u + 4096u;  // one complete window record set (checked in host tests)
static constexpr size_t kLogReserve = 4096u;               // observation never takes the last 4 kB: diagnosis/status lines first
static uint8_t out_ring[kOutSize];
static size_t out_head = 0, out_count = 0, out_peak = 0;
static uint32_t lost_logs = 0, obs_lost_windows = 0, obs_lost_tel = 0, obs_windows = 0, obs_us_max = 0;
static size_t out_free() { return kOutSize - out_count; }
static void out_push(const char* p, size_t n) {          // caller checked out_free() >= n
    for (size_t i = 0; i < n; ++i) out_ring[(out_head + out_count + i) % kOutSize] = uint8_t(p[i]);
    out_count += n; if (out_count > out_peak) out_peak = out_count;
}
template<typename... Args> void log_line(const char* format, Args... args);
template<typename... Args> void log_line(const char* format, Args... args) {   // ordinary (R4.7) lines have priority
    char row[400];
    int n = snprintf(row, sizeof row, format, args...);
    if (n < 0 || size_t(n) >= sizeof row || out_free() < size_t(n)) { ++lost_logs; return; }
    out_push(row, size_t(n));
}
static void pump_log() {
    while (out_count) {
        const int capacity = Serial.availableForWrite();
        if (capacity <= 0) return;
        size_t n = out_count < size_t(capacity) ? out_count : size_t(capacity);
        const size_t until_wrap = kOutSize - out_head;
        if (n > until_wrap) n = until_wrap;
        const size_t w = Serial.write(out_ring + out_head, n);
        if (!w) return;
        out_head = (out_head + w) % kOutSize; out_count -= w;
    }
}

// ---------------- state (all large objects static, never on the loop task stack) ----------------
static r4::Link* mg_link = nullptr;
static r4::Mpu mpu;
static r4::RawWindow raw_window;
static SensorFrame frame;
static R4Input input;
static R4Engine engine;
static R4EngineResult result;
static Mode mode = Mode::Idle;
static bool verbose = false;
static uint32_t a2_window_id = 0;        // monotonic wire window id for every attempted window
static uint32_t live_window_id = 0;      // Temporal sequence for LIVE
// R4.5c2: when the MPU sample stream broke between two LIVE windows (FIFO reset, dropped/lost window), skip one
// Temporal id so A2's existing rule (window_id != last+1 -> GAP -> warning streak reset) sees the discontinuity.
// Wire window_id (a2_window_id) and A2 code are unchanged.
static uint32_t live_epoch = 0, live_gaps = 0;
static bool live_have_epoch = false;
static uint32_t replay_index = 0, replay_next_ms = 0;
static uint32_t replay_match = 0, replay_diff = 0;
static double replay_max_rel = 0;
static uint32_t last_status_ms = 0, proc_us_max = 0, published = 0, skipped = 0, tx_short = 0;
static uint32_t last_sent_ms = 0, last_proc_us = 0;   // OBS
static size_t obs_bytes_max_seen = 0;
static Ml49State ml_state;
static Hybrid50State hybrid_state;
static uint32_t compare_count=0, compare_lost=0;
static bool usb_tx_buffer = false;     // set by a1cap::try_tx_buffer() (src/a1_capture_io.hpp)

static void set_mode(Mode m) {
    mode = m;
    ml49_reset(&ml_state);
    hybrid50_reset(&hybrid_state);
    r4_engine_init(&engine);             // model streaks never carry over between modes
    replay_index = 0; replay_next_ms = millis(); replay_match = replay_diff = 0; replay_max_rel = 0;
    if (m == Mode::Live) { live_window_id = 0; live_have_epoch = false; if (mpu.ok()) mpu.restart(); }
    log_line("A2,MODE,%s,mpu=%s\n", mode_name(m), mpu.ok() ? "ok" : "absent");
}

static void send_packet(const Packet& p) {
    const auto f = encode(p);
    if (motor_uart.write(f.bytes.data(), f.size) != f.size) ++tx_short;
}

// Publish only the primary (R35d) result, only with a live Board B session; SKIP sends nothing.
static int publish(uint32_t telemetry_seq) {     // OBS: returns what happened (0 sent, 1/2/3 skipped); logic unchanged
    const R4Risk& r = result.risk[result.primary];
    const uint32_t now = millis();
    if (r.disposition == R4_DISP_SKIP) { ++skipped; return 1; }
    if (!mg_link->heartbeat_fresh(now) || !mg_link->peer_boot()) { ++skipped; return 2; }
    DiagnosisResult d{};
    d.motor_boot_id = mg_link->peer_boot(); d.run_id = mg_link->peer_run(); d.window_id = a2_window_id;
    d.telemetry_seq = telemetry_seq;
    d.score_permille = r.score_permille; d.severity = r.severity; d.flags = r.flags; d.label = r.label;
    Packet p{};
    if (motor_uart.availableForWrite() < 84 || !mg_link->diagnosis(d, now, p)) { ++skipped; return 3; }
    send_packet(p);
    ++published;
    last_sent_ms = now;
    log_line("TX,DIAGNOSIS,window_id=%lu,boot=%lu,run=%lu,telemetry_seq=%lu,severity=%u,score=%u,label=%u,flags=0x%02x\n",
             (unsigned long)d.window_id, (unsigned long)d.motor_boot_id, (unsigned long)d.run_id,
             (unsigned long)d.telemetry_seq, unsigned(d.severity), unsigned(d.score_permille), unsigned(d.label), unsigned(d.flags));
    return 0;
}

static void log_result(const char* source, uint32_t source_window, int datapath, uint32_t proc_us) {
    const R4Diagnosis& d = result.diagnosis[R4_MODEL_R35D];
    const R4TemporalResult& t = result.temporal[R4_MODEL_R35D];
    const R4Risk& r = result.risk[R4_MODEL_R35D];
    const char* why = d.reason == R4_REASON_PATH ? r4b_path_name(d.best_path) : r4b_reason_name(d.reason);
    char sev[8]; if (r.has_wire_fields) snprintf(sev, sizeof sev, "%u", unsigned(r.severity)); else strcpy(sev, "SKIP");
    log_line("A2,%s,src_window=%lu,a2_window=%lu,R35d=%s,decision=%s,streak=%lu,severity=%s,reason=%s,best=%s,"
             "rpm=%.1f,state=%d,q=%u,rms_z=%.4f,datapath=%d,proc_us=%lu\n",
             source, (unsigned long)source_window, (unsigned long)a2_window_id, r4b_candidate_name(d.candidate),
             r4b_decision_name(t.demo_decision), (unsigned long)t.warning_streak, sev, why, r4b_profile_id(d.best_profile_index),
             input.rpm_mean, int(input.motor_state), unsigned(input.quality_flags), input.features[R4_F_RMS_Z], datapath,
             (unsigned long)proc_us);
    if (verbose) {
        const R4Diagnosis& c = result.diagnosis[R4_MODEL_R35C];
        log_line("A2,R35c(log only),candidate=%s,decision=%s,streak=%lu,best=%s\n", r4b_candidate_name(c.candidate),
                 r4b_decision_name(result.temporal[R4_MODEL_R35C].demo_decision),
                 (unsigned long)result.temporal[R4_MODEL_R35C].warning_streak, r4b_profile_id(c.best_profile_index));
    }
}

static uint32_t run_window(double current_mean_ma, const char* source, uint32_t source_window) {
    const uint32_t t0 = micros();
    const int s = r4b_process(&frame, current_mean_ma, &input, &engine, &result);
    const uint32_t dt = micros() - t0;
    if (dt > proc_us_max) proc_us_max = dt;
    last_proc_us = dt;
    log_result(source, source_window, s, dt);
    return dt;
}


// ---------------- CR-H6-01 observation records (LIVE only, written after publish, whole set or nothing) ----------------
static int16_t to_raw(float a) {                 // exact inverse of r4::mpu_to_mps2 for all int16 (A1 Capture rt.cpp test)
    const long v = lroundf(a / r4::kG * r4::kLsbPerG);
    return int16_t(v < -32768 ? -32768 : v > 32767 ? 32767 : v);
}
static const char kB64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
static char obs_line[1024];
static size_t obs_put(int n) { if (n > 0 && size_t(n) < sizeof obs_line) { out_push(obs_line, size_t(n)); return size_t(n); } return 0; }
static void dirs(const R4LayerEval& e, char* out) {
    for (unsigned f = 0; f < R4_FEATURE_COUNT; ++f) out[f] = e.direction[f] == R4_LOW ? 'L' : e.direction[f] == R4_HIGH ? 'H' : '.';
    out[R4_FEATURE_COUNT] = 0;
}
static void emit_obs(uint32_t win, uint32_t temporal_id, const r4::AlignedContext& c, uint32_t t0, uint32_t t1, uint32_t now,
                     int pub, uint32_t telemetry_seq) {
    const uint32_t us0 = micros();
    if (out_free() < kObsBytesMax + kLogReserve) { ++obs_lost_windows; log_line("#OLOST,window,%lu,%lu\n", (unsigned long)win, (unsigned long)obs_lost_windows); return; }
    const size_t before = out_count;
    obs_put(snprintf(obs_line, sizeof obs_line, "#OW,%lu,%lu,%lu,%lu,%lu,%u,%lu,%.9g\n", (unsigned long)win,
                     (unsigned long)raw_window.epoch, (unsigned long)raw_window.t_start_us, (unsigned long)raw_window.t_end_us,
                     (unsigned long)lroundf(raw_window.fs_hz * 1000.0f), unsigned(raw_window.quality), (unsigned long)temporal_id,
                     double(raw_window.fs_hz)));
    uint32_t sum = 0;
    for (unsigned blk = 0; blk < 8; ++blk) {
        uint8_t bin[384];
        for (unsigned i = 0; i < 64; ++i)
            for (unsigned a = 0; a < 3; ++a) {
                const int16_t v = to_raw(raw_window.acc[blk * 64 + i][a]);
                sum += uint32_t(int32_t(v));
                bin[(i * 3 + a) * 2] = uint8_t(uint16_t(v)); bin[(i * 3 + a) * 2 + 1] = uint8_t(uint16_t(v) >> 8);
            }
        int n = snprintf(obs_line, sizeof obs_line, "#OS,%lu,%u,", (unsigned long)win, blk);
        for (unsigned i = 0; i < 384; i += 3) {
            const uint32_t t = (uint32_t(bin[i]) << 16) | (uint32_t(bin[i + 1]) << 8) | bin[i + 2];
            obs_line[n++] = kB64[(t >> 18) & 63]; obs_line[n++] = kB64[(t >> 12) & 63]; obs_line[n++] = kB64[(t >> 6) & 63]; obs_line[n++] = kB64[t & 63];
        }
        obs_line[n++] = '\n';
        obs_put(n);
    }
    obs_put(snprintf(obs_line, sizeof obs_line, "#OE,%lu,%lu\n", (unsigned long)win, (unsigned long)sum));
    obs_put(snprintf(obs_line, sizeof obs_line, "#OC,%lu,%lu,%lu,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%d,%d,%lu,%lu,%lu,%lu\n",
                     (unsigned long)win, (unsigned long)c.boot, (unsigned long)c.run, unsigned(c.n_telemetry), unsigned(c.n_valid),
                     c.rpm_mean, c.rpm_min, c.rpm_max, c.n_valid ? c.current_mean_ma : -1.0, c.max_gap_ms, c.motor_state,
                     int(c.telemetry_valid), (unsigned long)(c.n_valid ? c.telemetry_seq : UINT32_MAX),
                     (unsigned long)t0, (unsigned long)t1, (unsigned long)now));
    int n = snprintf(obs_line, sizeof obs_line, "#OF,%lu", (unsigned long)win);
    for (unsigned f = 0; f < R4_FEATURE_COUNT; ++f) n += snprintf(obs_line + n, sizeof obs_line - size_t(n), ",%.17g", input.features[f]);
    n += snprintf(obs_line + n, sizeof obs_line - size_t(n), "\n");
    obs_put(n);
    const R4Diagnosis& d = result.diagnosis[R4_MODEL_R35D];
    const R4TemporalResult& t = result.temporal[R4_MODEL_R35D];
    const R4Risk& r = result.risk[R4_MODEL_R35D];
    obs_put(snprintf(obs_line, sizeof obs_line, "#OG,%lu,%d,%d,%.6g,%d,%d,%u,%d,0x%04x,%u,%d,%lu,%u,%u,%u,0x%02x,%d,%lu\n",
                     (unsigned long)win, int(d.operating_eligible), int(d.operating_reason), d.spread_valid ? d.rpm_spread : NAN,
                     int(d.candidate), int(d.reason), unsigned(d.best_path), int(d.best_profile_index), unsigned(d.matched_mask),
                     unsigned(d.n_evals), int(t.demo_decision), (unsigned long)t.warning_streak, unsigned(r.severity),
                     unsigned(r.score_permille), unsigned(r.label), unsigned(r.flags), int(r.disposition), (unsigned long)last_proc_us));
    for (unsigned i = 0; i < d.n_evals && i < R4_PROFILE_COUNT; ++i) {
        const R4ProfileEval& e = d.evals[i];
        char od[R4_FEATURE_COUNT + 1], id[R4_FEATURE_COUNT + 1]; dirs(e.outer, od); dirs(e.inner, id);
        obs_put(snprintf(obs_line, sizeof obs_line, "#OP,%lu,%u,%u,0x%x,0x%x,%u,%u,%s,%s,%lx/%lx/%lx/%lx,%lx/%lx/%lx/%lx,%.6g,%.6g\n",
                         (unsigned long)win, unsigned(e.profile_index), unsigned(e.path), unsigned(e.outer.rules), unsigned(e.inner.rules),
                         unsigned(e.outer.deviation_count), unsigned(e.inner.deviation_count), od, id,
                         (unsigned long)e.outer.evidence[0], (unsigned long)e.outer.evidence[1], (unsigned long)e.outer.evidence[2], (unsigned long)e.outer.evidence[3],
                         (unsigned long)e.inner.evidence[0], (unsigned long)e.inner.evidence[1], (unsigned long)e.inner.evidence[2], (unsigned long)e.inner.evidence[3],
                         e.outer.robust_max_z, e.inner.robust_max_z));
    }
    obs_put(snprintf(obs_line, sizeof obs_line, "#OD,%lu,%d,%u,%u,%u,0x%02x,%lu,%lu,%lu,%lu\n", (unsigned long)win, pub,
                     unsigned(r.severity), unsigned(r.score_permille), unsigned(r.label), unsigned(r.flags),
                     (unsigned long)telemetry_seq, (unsigned long)mg_link->peer_boot(), (unsigned long)mg_link->peer_run(),
                     (unsigned long)(pub == 0 ? last_sent_ms : 0)));
    if (out_count - before > obs_bytes_max_seen) obs_bytes_max_seen = out_count - before;
    ++obs_windows;
#ifdef OBS_HOST_COST_MS
    delay(OBS_HOST_COST_MS);             // host stress test only (never defined in the Arduino build)
#endif
    const uint32_t us = micros() - us0; if (us > obs_us_max) obs_us_max = us;
}

// New experimental decisions: USB-only, called after original TX and OBS.
static void comparison_log(uint32_t win) {
    Ml49Output ml;
    const uint32_t t0=micros();
    ml49_step(&ml_state,&input,&result.diagnosis[R4_MODEL_R35D],&ml);
    Hybrid50Output h;
    hybrid50_step(&hybrid_state,&input,&result,&ml,&h);
    const uint32_t us=micros()-t0;
    const R4Risk& rule=result.risk[R4_MODEL_R35D];
    const unsigned rs=(rule.disposition==R4_DISP_VALID_ELIGIBLE && rule.has_wire_fields && rule.severity<=2) ? rule.severity : 255u;
    ++compare_count;
    char row[240];
    const int n=snprintf(row,sizeof row,"#HY50,%lu,%.3f,%u,%u,%u,%u,%u,%u,%u,%lu,%lu,%lu\n",
        (unsigned long)win,input.rpm_mean,rs,unsigned(ml.candidate),unsigned(ml.severity),
        unsigned(h.or_candidate),unsigned(h.or_severity),unsigned(h.conditional_candidate),unsigned(h.conditional_severity),
        (unsigned long)us,(unsigned long)compare_count,(unsigned long)compare_lost);
    if (n>0 && size_t(n)<sizeof row && out_free()>=kLogReserve+kObsBytesMax+size_t(n))
        out_push(row,size_t(n));
    else ++compare_lost;
}

// ---------------- LIVE: real MPU6050 window + Board B telemetry ----------------
static void live_window() {
    const uint32_t now = millis();
    const uint32_t t1 = raw_window.t_end_us / 1000u + 1u, t0 = raw_window.t_start_us / 1000u;
    const r4::AlignedContext c = r4::align(*mg_link, t0, t1, now);
    if (live_have_epoch && raw_window.epoch != live_epoch) { ++live_window_id; ++live_gaps; }   // R4.5c2
    live_epoch = raw_window.epoch; live_have_epoch = true;
    memset(&frame, 0, sizeof frame);
    memcpy(frame.acc_mps2, raw_window.acc, sizeof frame.acc_mps2);
    frame.window_id = live_window_id; frame.n_samples = A2_SAMPLE_COUNT; frame.fs_hz = raw_window.fs_hz;
    frame.t_start_us = raw_window.t_start_us; frame.t_end_us = raw_window.t_end_us;
    frame.quality_flags = uint16_t(raw_window.quality | (c.telemetry_valid ? 2u : 0u));
    memset(&input, 0, sizeof input);
    input.key_valid = true; input.key_boot = c.boot; input.key_run = c.run; input.window_id = live_window_id++;
    input.motor_state = c.motor_state; input.quality_flags = frame.quality_flags; input.n_samples = A2_SAMPLE_COUNT;
    input.n_valid_telemetry = c.n_valid; input.fs_hz = frame.fs_hz; input.max_gap_ms = c.max_gap_ms;
    input.rpm_mean = c.n_valid ? c.rpm_mean : NAN;
    input.rpm_min_present = input.rpm_max_present = c.n_valid > 0;
    input.rpm_min = c.rpm_min; input.rpm_max = c.rpm_max;
    const uint32_t temporal_id = input.window_id;
    run_window(c.current_mean_ma, "LIVE", input.window_id);
    const uint32_t telemetry_seq = c.n_valid ? c.telemetry_seq : UINT32_MAX;
    const int pub = publish(telemetry_seq);
    emit_obs(a2_window_id, temporal_id, c, t0, t1, now, pub, telemetry_seq);
    comparison_log(a2_window_id);   // CR-H6-01: only after the diagnosis went out
    ++a2_window_id;
}

// ---------------- REPLAY: recorded raw samples, recomputed on the board ----------------
static void replay_step(const R4ReplaySequence& seq) {
    const R4ReplayWindow& w = seq.windows[replay_index];
    memset(&frame, 0, sizeof frame);
    for (size_t i = 0; i < A2_SAMPLE_COUNT; ++i)
        for (int a = 0; a < 3; ++a) frame.acc_mps2[i][a] = r4::mpu_to_mps2(w.raw[i][a]);
    frame.window_id = w.window_id; frame.n_samples = A2_SAMPLE_COUNT; frame.fs_hz = w.fs_hz;
    frame.t_start_us = 1; frame.t_end_us = 512000; frame.quality_flags = w.quality_flags;
    memset(&input, 0, sizeof input);
    input.key_valid = true; input.key_boot = 0x52500000u + uint32_t(mode == Mode::ReplayLoose); input.key_run = 1;
    input.window_id = w.window_id; input.motor_state = w.motor_state; input.quality_flags = w.quality_flags;
    input.n_samples = A2_SAMPLE_COUNT; input.n_valid_telemetry = w.n_valid_telemetry; input.fs_hz = w.fs_hz;
    input.max_gap_ms = w.max_gap_ms; input.rpm_mean = w.rpm_mean;
    input.rpm_min_present = input.rpm_max_present = true; input.rpm_min = w.rpm_min; input.rpm_max = w.rpm_max;
    run_window(w.current_mean_ma, mode == Mode::ReplayLoose ? "REPLAY_LOOSE" : "REPLAY_NORMAL", w.window_id);
    // Board vs PC (same C code, same float conversion): features and R35d decision
    double rel = 0;
    for (int f = 0; f < R4_FEATURE_COUNT; ++f) {
        const double e = w.expected_features[f], v = input.features[f];
        const double d = fabs(v - e) / (fabs(e) > 1e-12 ? fabs(e) : 1.0);
        if (d > rel) rel = d;
    }
    if (rel > replay_max_rel) replay_max_rel = rel;
    const R4Risk& r = result.risk[R4_MODEL_R35D];
    const unsigned sev = r.has_wire_fields ? r.severity : 254u;
    const bool same = result.temporal[R4_MODEL_R35D].demo_decision == w.expected_demo_decision && sev == w.expected_severity;
    if (same) ++replay_match; else ++replay_diff;
    if (!same) log_line("A2,REPLAY_CHECK,DIFF,src_window=%lu,expected=%s/sev%u\n", (unsigned long)w.window_id,
                        r4b_decision_name(w.expected_demo_decision), unsigned(w.expected_severity));
    // Wire identity: the live Board B session; reference the newest telemetry if <= 1200 ms old.
    const r4::TelemetryRecord* t = mg_link->latest();
    publish(t && millis() - t->received_ms <= 1200u ? t->seq : UINT32_MAX);
    ++a2_window_id;
    if (++replay_index >= seq.count) {
        // Never go silent mid-demo (A3 diagnosis freshness 1500 ms): loose -> normal loop; normal loops.
        log_line("A2,REPLAY_DONE,%s,windows=%lu,board_vs_pc_decision_match=%lu,diff=%lu,max_feature_rel_diff=%.3g -> REPLAY_NORMAL loop\n",
                 seq.name, (unsigned long)seq.count, (unsigned long)replay_match, (unsigned long)replay_diff, replay_max_rel);
        const uint32_t next_ms = replay_next_ms;
        set_mode(Mode::ReplayNormal);   // fresh model streaks; recorded window ids restart
        replay_next_ms = next_ms;       // keep the 512 ms cadence (no burst, no gap)
    }
}

static void status_line() {
    const auto& c = mg_link->counters();
    log_line("A2,STATUS,mode=%s,peer=%s,boot=%lu,run=%lu,hb_rx=%lu,tele_rx=%lu,hb_tx=%lu,diag_tx=%lu,published=%lu,skipped=%lu\n",
             mode_name(mode), mg_link->heartbeat_fresh(millis()) ? "fresh" : "none", (unsigned long)mg_link->peer_boot(),
             (unsigned long)mg_link->peer_run(), (unsigned long)c.heartbeats, (unsigned long)c.telemetry,
             (unsigned long)c.hb_tx, (unsigned long)c.diag_tx, (unsigned long)published, (unsigned long)skipped);
    log_line("A2,STATUS2,crc_or_shape=%lu,oversize=%lu,direction=%lu,session=%lu,sequence=%lu,stale=%lu,run_rej=%lu,tx_short=%lu,"
             "mpu_ovf=%lu,mpu_discard=%lu,fs=%.2f,proc_us_max=%lu,usb_drop=%lu\n",
             (unsigned long)c.corrupt, (unsigned long)c.oversize, (unsigned long)c.direction, (unsigned long)c.session,
             (unsigned long)c.sequence, (unsigned long)c.stale, (unsigned long)c.run, (unsigned long)tx_short,
             (unsigned long)mpu.overflows(), (unsigned long)mpu.discarded_windows(), mpu.fs_estimate(),
             (unsigned long)proc_us_max, (unsigned long)lost_logs);
    // R4.5c: A1 acquisition integrity on its own line (STATUS2 keeps the R4.4 format)
    const r4::Mpu::Quality& q = mpu.quality();
    log_line("A1,MPUQ,i2c_hz=100000,i2c_err=%lu,count_mod=%lu,count_high=%lu,byte_slip=%lu,resync=%lu,stall=%lu,reinit=%lu,held_drop=%lu,blocks_ok=%lu,"
             "cfg_fail=%lu,who_bad=%lu,acquiring=%d,epoch=%lu,live_gaps=%lu\n",
             (unsigned long)q.i2c_err, (unsigned long)q.count_mod, (unsigned long)q.count_high,
             (unsigned long)q.byte_slip, (unsigned long)q.resync, (unsigned long)q.stall, (unsigned long)q.reinit,
             (unsigned long)q.held_drop, (unsigned long)q.blocks_ok,
             (unsigned long)q.cfg_fail, (unsigned long)q.who_bad, mpu.acquiring() ? 1 : 0, (unsigned long)q.epoch,
             (unsigned long)live_gaps);
    log_line("A1,OBSQ,obs_windows=%lu,obs_lost_windows=%lu,obs_lost_tel=%lu,lost_logs=%lu,ring=%lu,ring_peak=%lu,obs_bytes_max=%lu,obs_us_max=%lu,usb_tx_buffer=%d\n",
             (unsigned long)obs_windows, (unsigned long)obs_lost_windows, (unsigned long)obs_lost_tel, (unsigned long)lost_logs,
             (unsigned long)kOutSize, (unsigned long)out_peak, (unsigned long)obs_bytes_max_seen, (unsigned long)obs_us_max, int(usb_tx_buffer));
    char compare_status[100];
    const int cn=snprintf(compare_status,sizeof compare_status,"#COMPARESTAT,windows=%lu,lost=%lu\n",
        (unsigned long)compare_count,(unsigned long)compare_lost);
    if (cn>0 && size_t(cn)<sizeof compare_status && out_free()>=kLogReserve+size_t(cn))
        out_push(compare_status,size_t(cn));
}

void setup() {
    usb_tx_buffer = a1cap::try_tx_buffer(Serial);   // must be before begin()
    Serial.begin(500000);                // observation stream ~12 kB/s (115200 is too slow)
    motor_uart.setRxBufferSize(1024);
    motor_uart.begin(115200, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
    uint32_t boot = esp_random(); if (!boot) boot = 1;
    static r4::Link instance(boot, millis());
    mg_link = &instance;
    r4_engine_init(&engine);
    const bool have_mpu = mpu.begin(Wire, PIN_SDA, PIN_SCL);
    log_line("#COMPAREBOOT,BoardA_R50_Hybrid,SHADOW_ONLY,LIVE280,NO_MG1\n");
    log_line("A2,BOOT,Board A R5.0-Hybrid-SHADOW (R4.8 TX unchanged),boot=%lu,primary=R35d-method/R35e-Y1y,profiles=%d,commands: l LIVE / r REPLAY normal / a REPLAY loose / x IDLE / i status / v verbose\n",
             (unsigned long)boot, R4_PROFILE_COUNT);
    log_line("A1,OBSBOOT,usb_baud=500000,usb_tx_buffer=%d,out_ring=%lu,obs_bytes_max=%lu\n", int(usb_tx_buffer), (unsigned long)kOutSize, (unsigned long)kObsBytesMax);
    log_line("A2,BOOT,profile_sha=%.16s...,mpu=%s,replay_windows=%lu+%lu\n", r4_source_sha256_r35d_profiles,
             have_mpu ? "ok" : "absent", (unsigned long)r4_replay_sequences[0].count, (unsigned long)r4_replay_sequences[1].count);
    set_mode(have_mpu ? Mode::Live : Mode::Idle);
}

void loop() {
    // 1. MG/1 receive (bounded per loop)
    for (unsigned i = 0; i < 256 && motor_uart.available() > 0; ++i) {
        const int value = motor_uart.read(); if (value < 0) break;
        const uint32_t now = millis();
        const r4::Rx ev = mg_link->ingest(uint8_t(value), now);
        if (ev == r4::Rx::Heartbeat && mg_link->counters().heartbeats == 1)
            log_line("RX,HEARTBEAT,first,boot=%lu,run=%lu,health=0x%02x\n", (unsigned long)mg_link->peer_boot(),
                     (unsigned long)mg_link->peer_run(), unsigned(mg_link->peer_health()));
        else if (ev == r4::Rx::Telemetry && mode == Mode::Live) {   // CR-H6-01: every Board B telemetry record (observation)
            const r4::TelemetryRecord* t = mg_link->latest();
            if (t) {
                char row[160];
                const int n = snprintf(row, sizeof row, "#OM,%lu,%lu,%lu,%lu,%u,%ld,%u,%u,%u,%u\n", (unsigned long)t->received_ms,
                                       (unsigned long)t->boot, (unsigned long)t->run, (unsigned long)t->seq, unsigned(t->rpm_x10),
                                       long(t->current_ma), unsigned(t->supply_mv), unsigned(t->duty_permille), unsigned(t->motor_state),
                                       unsigned(t->valid_flags));
                if (n > 0 && size_t(n) < sizeof row && out_free() >= size_t(n) + kLogReserve) out_push(row, size_t(n));
                else ++obs_lost_tel;     // never displaces a window record; counted (A1,OBSQ obs_lost_tel)
            }
        }
        else if (ev != r4::Rx::None && ev != r4::Rx::Heartbeat && ev != r4::Rx::Telemetry)
            log_line("RX,REJECT,local_ms=%lu,reason=%u\n", (unsigned long)now, unsigned(ev));
    }
    // 2. USB commands
    for (unsigned i = 0; i < 16 && Serial.available() > 0; ++i) {
        const int c = Serial.read();
        if (c == 'l' || c == 'L') {
            if (!mpu.ok()) mpu.begin(Wire, PIN_SDA, PIN_SCL);   // R4.5c: retry once (e.g. after reseating a jumper)
            if (mpu.ok()) set_mode(Mode::Live); else log_line("A2,ERR,LIVE needs MPU6050 on GPIO8/9\n");
        }
        else if (c == 'r' || c == 'R') set_mode(Mode::ReplayNormal);
        else if (c == 'a' || c == 'A') set_mode(Mode::ReplayLoose);
        else if (c == 'x' || c == 'X') set_mode(Mode::Idle);
        else if (c == 'i' || c == 'I') status_line();
        else if (c == 'v' || c == 'V') { verbose = !verbose; log_line("A2,verbose=%d\n", int(verbose)); }
    }
    // 3. heartbeat every 100 ms (highest priority TX)
    const uint32_t now = millis();
    Packet hb{};
    if (mg_link->poll_heartbeat(now, motor_uart.availableForWrite() >= 84, hb)) send_packet(hb);
    // 4. diagnosis work
    static uint32_t last_mpu_poll = 0;
    if (mode == Mode::Live) {
        // Drain every 20 ms (~20 samples; FIFO holds 170): bounded I2C load, no overflow at 1 kHz.
        if (now - last_mpu_poll >= 20u) { last_mpu_poll = now; if (mpu.poll(raw_window)) live_window(); }
    } else if (mode == Mode::ReplayNormal || mode == Mode::ReplayLoose) {
        if (int32_t(now - replay_next_ms) >= 0) {
            replay_next_ms += 512u;
            replay_step(r4_replay_sequences[mode == Mode::ReplayLoose ? 1 : 0]);
        }
    }
    if (now - last_status_ms >= 5000u) { last_status_ms = now; status_line(); }
    pump_log();
}
