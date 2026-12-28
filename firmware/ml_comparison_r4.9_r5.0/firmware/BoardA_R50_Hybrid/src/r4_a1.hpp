// R4.5-candidate3 Board A on-board A1 (R4.4 + FIFO integrity checks + verified setup/reset + stream epoch, see README_R4.5_candidate3.md): MPU6050 FIFO -> 512-sample windows at 1 kHz with the exact
// training configuration (r MG_Bench_Rig: DLPF_CFG=1, SMPLRT_DIV=0, +/-2 g, accel-only FIFO),
// and alignment of Board B MOTOR_TELEMETRY into the window context (R2 strict rules).
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "r4_link.hpp"
#include <cmath>
#include <cstring>

namespace r4 {
constexpr std::size_t kSamples = 512;
constexpr float kLsbPerG = 16384.0f, kG = 9.80665f;
inline float mpu_to_mps2(std::int16_t raw) { return static_cast<float>(raw) / kLsbPerG * kG; }  // same as replay generator

struct RawWindow {
    float acc[kSamples][3];
    std::uint32_t t_start_us=0, t_end_us=0;
    float fs_hz=0;
    std::uint16_t quality=0;       // bit0 samples_valid, bit3 overflow (bit1 set by the aligner)
    std::uint32_t epoch=0;         // R4.5c2: sample-stream epoch; consecutive windows are contiguous only within one epoch
};

class Mpu {
public:
    bool begin(TwoWire& wire, int sda, int scl);
    // Drains the FIFO; returns true when a complete window was copied into out.
    bool poll(RawWindow& out);
    bool restart();                 // reset FIFO and discard the partial window; R4.5c2: true only if verified by read-back
    bool ok() const { return ok_; }
    std::uint32_t overflows() const { return overflows_; }
    float fs_estimate() const { return fs_; }
    std::uint32_t discarded_windows() const { return discarded_; }
    // R4.5-candidate A1 acquisition-integrity counters (reported on the separate A1,MPUQ log line)
    struct Quality {
        std::uint32_t i2c_err=0;        // failed I2C transactions (count, status or FIFO burst)
        std::uint32_t count_mod=0;      // FIFO_COUNT not a multiple of 6 twice in a row -> FIFO reset
        std::uint32_t count_high=0;     // FIFO_COUNT larger than time allows twice in a row -> FIFO reset
        std::uint32_t byte_slip=0;      // 64-sample block with odd-byte misalignment signature -> window rejected
        std::uint32_t resync=0;         // FIFO resets caused by any check above (not mode changes)
        std::uint32_t blocks_ok=0;      // 64-sample blocks that passed the slip check
        std::uint32_t stall=0;          // FIFO empty for >=50 ms -> FIFO reset (3 in a row -> MPU re-init)
        std::uint32_t reinit=0;
        std::uint32_t held_drop=0;      // completed windows dropped because the next FIFO check failed
        std::uint32_t cfg_fail=0;       // R4.5c2: reset/configuration not confirmed (write failed or read-back mismatch)
        std::uint32_t who_bad=0;        // R4.5c2: WHO_AM_I read back an unexpected value during re-init
        std::uint32_t epoch=0;          // R4.5c2: stream breaks (FIFO reset or window lost); see RawWindow::epoch
    };
    bool acquiring() const { return ok_ && !cfg_bad_; }   // R4.5c2: false while the configuration is unverified
    const Quality& quality() const { return q_; }
private:
    bool write8(std::uint8_t reg, std::uint8_t val);
    bool read(std::uint8_t reg, std::uint8_t* buf, std::size_t n);
    bool read_count(std::uint16_t& count);
    void drop_held();
    bool write8_retry(std::uint8_t reg, std::uint8_t val);
    bool reconfigure();             // R4.5c2 (was Wire_reinit): full register setup, verified; false keeps acquisition blocked
    bool verify8(std::uint8_t reg, std::uint8_t mask, std::uint8_t expect);
    bool configure_verified();      // R4.5c3: shared by begin() and reconfigure()
    void block_until_full_init();   // R4.5c3
    void resync();                  // integrity failure: reset FIFO, drop the partial window, count it
    TwoWire* wire_=nullptr;
    bool ok_=false;
    float cur_[kSamples][3];
    std::size_t fill_=0;
    std::uint32_t overflows_=0, discarded_=0;
    Quality q_;
    bool held_=false;               // a completed window waits in out until the next poll's FIFO check passes
    std::uint32_t drain_us_=0, data_us_=0;
    std::uint8_t stalls_=0;      // time of the last complete drain (FIFO left holding whole frames only)
    std::uint32_t low_seen_[3][8];  // 256-bit set of low bytes seen per axis in the current 64-sample block
    // fs estimate from sample count over time since the last FIFO reset
    std::uint32_t ref_us_=0, ref_samples_=0, samples_=0;
    float fs_=1000.0f;
    std::uint32_t win_first_us_=0;
    bool cfg_bad_=false;            // R4.5c2: no sample is accepted until a reset/configuration is verified
    bool need_full_=false;          // R4.5c2: set by a failed re-init (e.g. wrong WHO_AM_I); only a verified re-init clears it
    std::uint8_t cfg_tries_=0;
    std::uint32_t cfg_next_us_=0;
    std::uint32_t win_epoch_=0, held_us_=0;
};

struct AlignedContext {
    std::uint32_t boot=0, run=0, telemetry_seq=UINT32_MAX;
    std::uint16_t n_telemetry=0, n_valid=0;
    double rpm_mean=0, rpm_min=0, rpm_max=0, current_mean_ma=NAN, max_gap_ms=0;
    int motor_state=-1;
    bool telemetry_valid=false;
};
// Window [t0_ms, t1_ms): records received in it; valid = RPM+current valid and not FAULT (5).
AlignedContext align(const Link& link, std::uint32_t t0_ms, std::uint32_t t1_ms, std::uint32_t now_ms);
}
