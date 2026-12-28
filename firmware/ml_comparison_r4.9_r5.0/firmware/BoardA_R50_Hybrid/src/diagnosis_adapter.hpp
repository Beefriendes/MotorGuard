#pragma once
#include "a2_mock_shared.h"
#include "mg1.hpp"

namespace u1 {
struct SourceHeader { std::uint32_t boot, seq, uptime_ms; };
// Existing A2 result is already quantized. Returns false without modifying out.
bool diagnosis_packet(const DiagnosisResult& result, SourceHeader source, a3::mg1::Packet& out);
// For a caller that supplies an unquantized normalized score (e.g. a MOCK fixture).
bool score_to_permille(float score, std::uint16_t& out);
}
