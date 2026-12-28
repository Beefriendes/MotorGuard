#pragma once
namespace a3::commissioning {
// Non-actuating alpha. Changing these constants is NOT a release procedure.
// A reviewed later release requires a separate implementation and real protection.
constexpr bool physical_drive_released=false;
constexpr bool independent_protection_verified=false;
constexpr double output_counts_per_rev=0.0;
constexpr int encoder_forward_sign=0;
constexpr bool real_limits_verified=false;
constexpr unsigned pwm_hz=20000; // candidate reference ONLY, never configured
constexpr unsigned pwm_bits=10;
constexpr double candidate_cpr=840.0; // local diagnostic estimate ONLY
static_assert(!physical_drive_released && !independent_protection_verified &&
              !real_limits_verified && output_counts_per_rev==0.0 &&
              encoder_forward_sign==0,"Alpha must remain uncommissioned.");
}
