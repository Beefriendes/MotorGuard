// R4.4 Board A MG/1 link: U1 MockPeer receive/session rules (unchanged logic) + heartbeat TX
// + telemetry history for the A1 window aligner + DIAGNOSIS_RESULT TX through the U1 adapter.
#pragma once
#include "diagnosis_adapter.hpp"

namespace r4 {
enum class Rx { None, Heartbeat, Telemetry, Corrupt, Oversize, Direction, Session, Sequence, Stale, Run };
struct Counters {
    std::uint32_t heartbeats=0, telemetry=0, corrupt=0, oversize=0, direction=0, session=0,
                  sequence=0, stale=0, run=0, hb_tx=0, diag_tx=0;
};
struct TelemetryRecord {
    std::uint32_t received_ms=0, boot=0, run=0, seq=0;
    std::uint16_t rpm_x10=0, supply_mv=0, duty_permille=0;
    std::int32_t current_ma=0;
    std::uint8_t motor_state=0, valid_flags=0;
};
class Link {
public:
    static constexpr std::size_t kHistory = 64;   // ~3 s at 20 Hz
    explicit Link(std::uint32_t boot, std::uint32_t now);
    Rx ingest(std::uint8_t byte, std::uint32_t now);
    bool poll_heartbeat(std::uint32_t now, bool tx_ready, a3::mg1::Packet& packet);
    bool diagnosis(const DiagnosisResult& result, std::uint32_t now, a3::mg1::Packet& packet);
    bool heartbeat_fresh(std::uint32_t now) const { return have_peer_ && now-last_hb_rx_<500u; }
    bool have_peer() const { return have_peer_; }
    std::uint32_t peer_boot() const { return peer_boot_; }
    std::uint32_t peer_run() const { return peer_run_; }
    std::uint32_t peer_sequence() const { return peer_seq_; }
    std::uint8_t peer_health() const { return peer_health_; }
    const Counters& counters() const { return counters_; }
    std::size_t history_size() const { return count_; }
    const TelemetryRecord& history(std::size_t i) const { return ring_[(head_+i)%kHistory]; }  // 0 = oldest
    const TelemetryRecord* latest() const { return count_ ? &history(count_-1) : nullptr; }
private:
    Rx receive(const a3::mg1::Packet& p, std::uint32_t now);
    void clear_history() { head_=0; count_=0; }
    Counters counters_{};
    a3::mg1::Frame rx_{};
    bool dropping_=false, have_peer_=false;
    std::uint32_t boot_, seq_=0, last_hb_tx_, peer_boot_=0, retired_boot_=0, peer_run_=0, peer_seq_=0, last_hb_rx_=0;
    std::uint8_t peer_health_=0;
    std::array<TelemetryRecord,kHistory> ring_{};
    std::size_t head_=0, count_=0;
};
}
