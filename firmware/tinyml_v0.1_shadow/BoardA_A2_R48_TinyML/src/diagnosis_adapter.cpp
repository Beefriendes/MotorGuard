#include "diagnosis_adapter.hpp"
#include <cmath>

namespace u1 {
using namespace a3::mg1;

bool score_to_permille(float score, u16& out) {
    if (!std::isfinite(score) || score < 0.0f || score > 1.0f) return false;
    out = static_cast<u16>(std::floor(static_cast<double>(score)*1000.0+0.5));
    return true;
}

bool diagnosis_packet(const DiagnosisResult& r, SourceHeader src, Packet& out) {
    constexpr u8 reasons = A2_RESULT_SENSOR_INVALID | A2_RESULT_TELEMETRY_INVALID |
                            A2_RESULT_OVERFLOW | A2_RESULT_MODEL_NOT_READY;
    if (!src.boot || r.reserved0 || r.reserved1) return false;
    if (r.flags == A2_RESULT_VALID) {
        if (r.score_permille > 1000 || r.severity > 3 || r.label > 1 || !r.motor_boot_id) return false;
    } else if (!r.flags || (r.flags & ~reasons) || r.score_permille != UINT16_MAX ||
               r.severity != 255 || r.label != 255) {
        return false;
    }
    Packet p{3,24,src.boot,src.seq,src.uptime_ms,{}};
    auto b = p.p.data();
    put32(b,r.motor_boot_id); put32(b+4,r.run_id); put32(b+8,r.window_id); put32(b+12,r.telemetry_seq);
    put16(b+16,r.score_permille); b[18]=r.severity; b[19]=r.flags; b[20]=r.label;
    // Reserved fields remain zero due to value initialization.
    if (!valid_shape(p)) return false;
    out=p;
    return true;
}
}
