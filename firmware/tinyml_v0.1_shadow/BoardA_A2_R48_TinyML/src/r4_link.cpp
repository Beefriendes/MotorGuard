#include "r4_link.hpp"

namespace r4 {
using namespace a3::mg1;
static bool newer(u32 value,u32 old) { const u32 delta=value-old; return delta!=0 && delta<UINT32_C(0x80000000); }

Link::Link(u32 boot,u32 now) : boot_(boot), last_hb_tx_(now-100u) {}

Rx Link::ingest(u8 byte,u32 now) {
    if (dropping_) { if (!byte) { dropping_=false; rx_.size=0; } return Rx::None; }
    if (byte && rx_.size>=rx_.bytes.size()-1) { dropping_=true; rx_.size=0; ++counters_.oversize; return Rx::Oversize; }
    rx_.bytes[rx_.size++]=byte;
    if (byte) return Rx::None;
    Packet packet{};
    const bool ok=decode(rx_,packet);
    rx_.size=0;
    if (!ok) { ++counters_.corrupt; return Rx::Corrupt; }
    return receive(packet,now);
}

// Same acceptance rules as u1::MockPeer::receive (role B heartbeat opens the session).
Rx Link::receive(const Packet& p,u32 now) {
    auto b=p.p.data();
    if ((p.type==1 && b[0]!=2) || (p.type!=1 && p.type!=2)) { ++counters_.direction; return Rx::Direction; }
    if (p.type==1) {
        if (!have_peer_ || p.boot!=peer_boot_) {
            if (have_peer_ && p.boot==retired_boot_) { ++counters_.session; return Rx::Session; }
            retired_boot_=peer_boot_; peer_boot_=p.boot; have_peer_=true; clear_history();
        } else if (!newer(p.seq,peer_seq_)) { ++counters_.sequence; return Rx::Sequence; }
        const u32 run=get32(b+4);
        if (run!=peer_run_) clear_history();
        peer_run_=run; peer_seq_=p.seq; peer_health_=b[1]; last_hb_rx_=now;
        ++counters_.heartbeats; return Rx::Heartbeat;
    }
    if (!have_peer_ || p.boot!=peer_boot_) { ++counters_.session; return Rx::Session; }
    if (!newer(p.seq,peer_seq_)) { ++counters_.sequence; return Rx::Sequence; }
    if (!heartbeat_fresh(now)) { ++counters_.stale; return Rx::Stale; }
    if (get32(b)!=peer_run_) { ++counters_.run; return Rx::Run; }
    const u16 current=get16(b+8);
    TelemetryRecord t;
    t.received_ms=now; t.boot=p.boot; t.run=peer_run_; t.seq=p.seq;
    t.rpm_x10=get16(b+4); t.supply_mv=get16(b+6); t.duty_permille=get16(b+10);
    t.current_ma=current<0x8000u ? static_cast<std::int32_t>(current) : static_cast<std::int32_t>(current)-65536;
    t.motor_state=b[12]; t.valid_flags=b[13];
    if (count_==kHistory) { head_=(head_+1)%kHistory; --count_; }
    ring_[(head_+count_)%kHistory]=t; ++count_;
    peer_seq_=p.seq;
    ++counters_.telemetry; return Rx::Telemetry;
}

bool Link::poll_heartbeat(u32 now,bool tx_ready,Packet& packet) {
    if (now-last_hb_tx_<100u || !tx_ready) return false;
    last_hb_tx_=now;
    packet=heartbeat(boot_,seq_++,now,1,1,have_peer_?peer_run_:0);   // role A, READY
    ++counters_.hb_tx; return true;
}

bool Link::diagnosis(const DiagnosisResult& result,u32 now,Packet& packet) {
    if (!u1::diagnosis_packet(result,{boot_,seq_,now},packet)) return false;
    ++seq_; ++counters_.diag_tx; return true;
}
}
