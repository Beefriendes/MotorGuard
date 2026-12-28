#pragma once
#include <cstdint>
namespace a3::real_motor {
// Commissioning candidate for the single FIT0481, no external load.
// Not calibrated ratings, not an independent hardware current limiter.
constexpr unsigned pwm_hz=20000,pwm_bits=10,normal_duty=600,derate_duty=450;
constexpr double cpr=840.0,max_rpm=350.0,max_ma=100.0,min_ma=-10.0,min_mv=4800.0,max_mv=6100.0;
constexpr unsigned encoder_ms=50,max_age_ms=100,stall_duty=400,stall_ms=1000;
constexpr double stall_rpm=20.0;
constexpr unsigned arm_ms=10000,max_scan_ms=50,max_run_ms=45000;
constexpr unsigned trial_ms=24000; // one-shot normal PI trial, from accepted START
constexpr std::uint16_t ina_config=0x01eb; // A1 range/averaging, triggered shunt+bus (mode 3)
}
