#include "r4_a1.hpp"
#include <math.h>

namespace r4 {
static constexpr std::uint8_t MPU=0x68, REG_SMPLRT_DIV=0x19, REG_CONFIG=0x1A, REG_ACCEL_CONFIG=0x1C, REG_FIFO_EN=0x23,
    REG_INT_STATUS=0x3A, REG_USER_CTRL=0x6A, REG_PWR_MGMT_1=0x6B, REG_FIFO_COUNT_H=0x72, REG_FIFO_R_W=0x74, REG_WHO_AM_I=0x75;
static constexpr std::uint16_t FIFO_SIZE=1024;
static constexpr std::uint8_t BYTES=6, MAX_READ=20;
// R4.5c integrity check: in a 64-sample block, an aligned stream shows >=33 distinct low bytes on every axis
// (12/20 dataset: 7478/7478 blocks, idle..loose); an odd-byte slip turns each low byte into a slowly changing
// high byte (<=25 distinct on the best axis in 7475/7475 synthetic blocks). Threshold in between.
static constexpr std::uint16_t SLIP_BLOCK=64, SLIP_MIN_DISTINCT=32;
// R4.5c2: while the configuration is unverified, retry a FIFO reset every 100 ms and a full re-init every 5th try;
// a completed window may wait for the next FIFO check at most 300 ms (no stale windows after I2C trouble).
static constexpr std::uint32_t CFG_RETRY_US=100000u, HELD_MAX_US=300000u;
static constexpr std::uint8_t CFG_FULL_EVERY=5;
// Frames that can be in the FIFO now: everything written since the last complete drain, at 1 kHz,
// plus 5 % clock tolerance and 3 frames of timing jitter.
static std::uint32_t max_frames(std::uint32_t elapsed_us) {
    const std::uint32_t ms=elapsed_us/1000u;
    return ms+ms/20u+3u;
}
static bool who_ok(std::uint8_t w) { return w==0x68 || w==0x70 || w==0x72; }

bool Mpu::write8(std::uint8_t reg,std::uint8_t val) {
    wire_->beginTransmission(MPU); wire_->write(reg); wire_->write(val); return wire_->endTransmission()==0;
}
bool Mpu::read(std::uint8_t reg,std::uint8_t* buf,std::size_t n) {
    wire_->beginTransmission(MPU); wire_->write(reg);
    if (wire_->endTransmission(false)!=0) return false;
    if (wire_->requestFrom(static_cast<int>(MPU),static_cast<int>(n))!=static_cast<int>(n)) return false;
    for (std::size_t i=0;i<n;++i) buf[i]=static_cast<std::uint8_t>(wire_->read());
    return true;
}

// R4.5c3 (A3 review G1): ONE verified register setup for begin() and reconfigure(). Every value is written (3 tries)
// and read back: PWR_MGMT_1 0x01 (PLL X gyro clock, awake), CONFIG DLPF_CFG=1, SMPLRT_DIV 0 (1 kHz), ACCEL_CONFIG
// +/-2 g, FIFO_EN 0, USER_CTRL FIFO off. Data flows only after this AND the verified FIFO restart().
bool Mpu::configure_verified() {
    bool ok=write8_retry(REG_PWR_MGMT_1,0x80); delay(100);
    ok=ok && write8_retry(REG_PWR_MGMT_1,0x01); delay(10);
    ok=ok && write8_retry(REG_CONFIG,0x01)          // DLPF_CFG=1 (as recorded)
          && write8_retry(REG_SMPLRT_DIV,0x00)      // 1 kHz
          && write8_retry(REG_ACCEL_CONFIG,0x00)    // +/-2 g
          && write8_retry(REG_FIFO_EN,0x00) && write8_retry(REG_USER_CTRL,0x00)
          && verify8(REG_PWR_MGMT_1,0xFF,0x01) && verify8(REG_CONFIG,0x3F,0x01)
          && verify8(REG_SMPLRT_DIV,0xFF,0x00) && verify8(REG_ACCEL_CONFIG,0x18,0x00)
          && verify8(REG_FIFO_EN,0xFF,0x00) && verify8(REG_USER_CTRL,0x44,0x00);
    return ok;
}
void Mpu::block_until_full_init() {       // R4.5c3: unverified configuration -> no data until a verified full init
    if (held_) { held_=false; ++discarded_; }
    if (fill_) ++discarded_;
    fill_=0; ++q_.epoch;
    if (!cfg_bad_) ++q_.cfg_fail;
    cfg_bad_=true; need_full_=true; cfg_next_us_=micros()+CFG_RETRY_US;
}

bool Mpu::begin(TwoWire& wire,int sda,int scl) {
    wire_=&wire; wire.begin(sda,scl); wire.setClock(100000);   // R4.5c: 400 kHz -> 100 kHz (noise margin on long jumpers)
    std::uint8_t who=0;
    ok_=read(REG_WHO_AM_I,&who,1) && who_ok(who);
    if (!ok_) return false;               // no MPU6050 answering: LIVE/CAPTURE refuse to start (as R4.4)
    need_full_=false;
    if (!configure_verified()) { block_until_full_init(); return ok_; }   // present, unverified: poll() keeps retrying
    if (!restart()) cfg_next_us_=micros()+CFG_RETRY_US;
    return ok_;
}

bool Mpu::write8_retry(std::uint8_t reg,std::uint8_t val) {   // R4.5c: a lost FIFO_EN write would stop the FIFO for good
    for (int i=0;i<3;++i) { if (write8(reg,val)) return true; ++q_.i2c_err; }
    return false;
}

bool Mpu::verify8(std::uint8_t reg,std::uint8_t mask,std::uint8_t expect) {   // R4.5c2: read-back, 3 tries
    for (int i=0;i<3;++i) { std::uint8_t v=0; if (read(reg,&v,1)) return (v&mask)==expect; ++q_.i2c_err; }
    return false;
}

// R4.5c2: every step must succeed and the FIFO setup is read back; on any failure the driver stays blocked
// (cfg_bad_) and poll() retries. Stops at the first failed step so a dead bus costs at most 3 transactions.
bool Mpu::restart() {
    bool ok=write8_retry(REG_FIFO_EN,0x00) && write8_retry(REG_USER_CTRL,0x04);
    const std::uint32_t t_rst=micros();
    delay(2);
    ok=ok && write8_retry(REG_USER_CTRL,0x40) && write8_retry(REG_FIFO_EN,0x08)
          && verify8(REG_FIFO_EN,0xFF,0x08) && verify8(REG_USER_CTRL,0x44,0x40);   // FIFO on, FIFO_RESET bit cleared
    std::uint16_t c=0;                             // the FIFO must really have been emptied (registers alone cannot show
    ok=ok && read_count(c) && c%BYTES==0 && c<=max_frames(micros()-t_rst)*BYTES;   // a lost reset if they already held it)
    std::uint8_t st; if (ok) read(REG_INT_STATUS,&st,1);   // clears a stale overflow flag (as R4.4)
    if (fill_) ++discarded_;
    if (held_) { held_=false; ++discarded_; }      // R4.5c: a mode change never releases an old window
    ++q_.epoch;                                    // R4.5c2: samples after this point are not contiguous with earlier ones
    fill_=0; samples_=0; ref_samples_=0; ref_us_=micros();
    drain_us_=ref_us_; data_us_=ref_us_; std::memset(low_seen_,0,sizeof low_seen_);
    if (ok && !need_full_) { cfg_bad_=false; cfg_tries_=0; }   // R4.5c3 (A3 review G2): a plain FIFO restart (e.g. a mode
    else {                                                      // change) never lifts a block that needs a full init
        if (!cfg_bad_) ++q_.cfg_fail;
        cfg_bad_=true; cfg_next_us_=micros()+CFG_RETRY_US;
    }
    return ok && !need_full_;
}

void Mpu::resync() { ++q_.resync; restart(); }
bool Mpu::reconfigure() {                 // three stalls in a row, or 5th retry while blocked: configure the MPU again
    ++q_.reinit;
    std::uint8_t who=0;
    bool ok=read(REG_WHO_AM_I,&who,1);
    if (!ok) ++q_.i2c_err;
    else if (!who_ok(who)) { ++q_.who_bad; ok=false; }   // R4.5c2: wrong chip/garbage -> do not configure blindly
    ok=ok && configure_verified();                         // R4.5c3: same verified setup as begin()
    ++q_.resync;
    if (!ok) { block_until_full_init(); return false; }
    need_full_=false;                                      // only a verified full init (here or begin()) clears it
    return restart();                     // ok_ stays true so LIVE keeps retrying; data only after restart() verifies
}
void Mpu::drop_held() { if (held_) { held_=false; ++q_.held_drop; ++discarded_; ++q_.epoch; } }

bool Mpu::read_count(std::uint16_t& count) {
    std::uint8_t cnt[2];
    if (!read(REG_FIFO_COUNT_H,cnt,2)) { ++q_.i2c_err; return false; }
    count=(static_cast<std::uint16_t>(cnt[0])<<8)|cnt[1];
    return true;
}


bool Mpu::poll(RawWindow& out) {
    if (!ok_) return false;
    if (cfg_bad_) {                                          // R4.5c2: blocked until a reset/re-init is verified
        if (static_cast<std::int32_t>(micros()-cfg_next_us_)<0) return false;
        if (need_full_ || ++cfg_tries_%CFG_FULL_EVERY==0) reconfigure(); else restart();   // a failed re-init is only cleared by a full one
        return false;                                        // first data only on a later poll, after a clean FIFO check
    }
    if (held_ && micros()-held_us_>HELD_MAX_US) { drop_held(); resync(); return false; }   // R4.5c2: never release a stale window
    std::uint16_t count=0; std::uint8_t st=0;
    if (!read_count(count)) return false;                    // a held window stays held; retried next poll
    if (!read(REG_INT_STATUS,&st,1)) { ++q_.i2c_err; return false; }   // R4.5c2: no release without the overflow check
    if ((st&0x10) || count>=FIFO_SIZE) { drop_held(); ++overflows_; restart(); return false; }   // never fabricate samples
    std::uint32_t now=micros();
    // R4.5c: a FIFO that holds a partial frame, or more frames than time allows, means bytes were lost or the
    // count was misread. R4.4 would read count/6 frames and keep the stray bytes, shifting every later frame.
    if (count%BYTES || count>max_frames(now-drain_us_)*BYTES) {
        delayMicroseconds(300);                              // a frame being written while we read the count
        if (!read_count(count)) return false;
        now=micros();
        if (count>=FIFO_SIZE) { drop_held(); ++overflows_; restart(); return false; }
        if (count%BYTES) { drop_held(); ++q_.count_mod; resync(); return false; }
        if (count>max_frames(now-drain_us_)*BYTES) { drop_held(); ++q_.count_high; resync(); return false; }
    }
    // The FIFO is consistent, so every byte up to the previous drain was aligned: release the held window.
    const bool ready=held_;
    held_=false;
    std::uint16_t n=count/BYTES;
    // R4.5c stall watchdog: at 1 kHz an empty FIFO for 50 ms means it stopped (lost FIFO_EN write, MPU reset).
    if (n) { data_us_=now; stalls_=0; }
    else if (now-data_us_>=50000u) {
        ++q_.stall;
        if (++stalls_>=3) { stalls_=0; reconfigure(); } else resync();
        return ready;
    }
    std::uint8_t buf[MAX_READ*BYTES];
    while (n) {
        const std::uint8_t k=n>MAX_READ?MAX_READ:static_cast<std::uint8_t>(n);
        if (!read(REG_FIFO_R_W,buf,k*BYTES)) { ++q_.i2c_err; resync(); return ready; }
        for (std::uint8_t i=0;i<k;++i) {
            const std::uint8_t* p=buf+i*BYTES;
            if (fill_==0) { win_first_us_=now; win_epoch_=q_.epoch; }
            for (int a=0;a<3;++a) {
                cur_[fill_][a]=mpu_to_mps2(static_cast<std::int16_t>((p[2*a]<<8)|p[2*a+1]));
                const std::uint8_t lo=p[2*a+1];
                low_seen_[a][lo>>5]|=1u<<(lo&31u);
            }
            ++samples_;
            ++fill_;
            if (fill_%SLIP_BLOCK==0) {                       // R4.5c: odd-byte slip check per 64-sample block
                int best=0;
                for (int a=0;a<3;++a) {
                    int d=0; for (int w=0;w<8;++w) d+=__builtin_popcount(low_seen_[a][w]);
                    if (d>best) best=d;
                }
                std::memset(low_seen_,0,sizeof low_seen_);
                if (best<SLIP_MIN_DISTINCT) { ++q_.byte_slip; resync(); return ready; }   // the window never reaches A2
                ++q_.blocks_ok;
            }
            if (fill_==kSamples && !ready && !held_) {
                std::memcpy(out.acc,cur_,sizeof cur_);
                out.fs_hz=fs_;
                out.t_end_us=now;
                out.t_start_us=now-static_cast<std::uint32_t>(1e6f*(kSamples-1)/fs_);
                out.quality=1u;            // samples_valid
                out.epoch=win_epoch_;      // R4.5c2
                fill_=0; held_=true; held_us_=now;   // R4.5c: returned by the next poll, after its FIFO check
            } else if (fill_==kSamples) {  // second window in one drain (should not happen at 1 kHz)
                ++discarded_; fill_=0; ++q_.epoch;   // R4.5c2: the next window does not follow the released one
            }
        }
        n-=k;
    }
    drain_us_=now;                         // whole frames written after the count read stay in the FIFO
    const std::uint32_t dt=now-ref_us_;
    if (dt>=2000000u && samples_>ref_samples_) {          // refresh rate estimate every >= 2 s
        const float est=static_cast<float>(samples_-ref_samples_)*1e6f/static_cast<float>(dt);
        if (est>800.0f && est<1200.0f) fs_=est;
        ref_us_=now; ref_samples_=samples_;
    }
    return ready;
}

AlignedContext align(const Link& link,std::uint32_t t0,std::uint32_t t1,std::uint32_t now) {
    AlignedContext c;
    c.boot=link.peer_boot(); c.run=link.peer_run();
    std::uint64_t sum_rpm_x10=0; double sum_cur=0; std::uint32_t last=t0; bool any=false;   // CR-H6-02: exact integer RPM sum
    for (std::size_t i=0;i<link.history_size();++i) {
        const TelemetryRecord& r=link.history(i);
        if (r.received_ms-t0>=t1-t0) continue;              // outside [t0,t1) (wrap-safe)
        if (r.boot!=c.boot || r.run!=c.run) continue;
        ++c.n_telemetry;
        const double gap=static_cast<double>(r.received_ms-last);
        if (gap>c.max_gap_ms) c.max_gap_ms=gap;
        last=r.received_ms; any=true;
        c.motor_state=r.motor_state;
        if ((r.valid_flags&3u)==3u && r.motor_state!=5u) {
            const double rpm=r.rpm_x10/10.0;
            if (!c.n_valid || rpm<c.rpm_min) c.rpm_min=rpm;
            if (!c.n_valid || rpm>c.rpm_max) c.rpm_max=rpm;
            sum_rpm_x10+=r.rpm_x10; sum_cur+=r.current_ma; ++c.n_valid; c.telemetry_seq=r.seq;
        }
    }
    const double tail=static_cast<double>(t1-last);
    if (tail>c.max_gap_ms) c.max_gap_ms=tail;
    if (!any) c.max_gap_ms=static_cast<double>(t1-t0);
    // CR-H6-02: one correctly rounded division of exact integers, so rpm_min <= rpm_mean <= rpm_max always holds
    // (rounding is monotone) and a constant RPM gives rpm_mean == rpm_x10/10.0 bit-for-bit. Was: sum of rpm_x10/10.0 / n.
    if (c.n_valid) { c.rpm_mean=static_cast<double>(sum_rpm_x10)/(10.0*static_cast<double>(c.n_valid)); c.current_mean_ma=sum_cur/c.n_valid; }
    c.telemetry_valid=link.heartbeat_fresh(now) && c.n_valid>=8 && c.max_gap_ms<=150.0;
    return c;
}
}
