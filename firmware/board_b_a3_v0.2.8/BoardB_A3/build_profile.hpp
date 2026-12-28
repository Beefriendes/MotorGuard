#pragma once
// Compile-time profile only. Default is commissioning locked. Profile 5 is a conditional real commissioning candidate.
#define MG_PROFILE_SIMULATED 0
#define MG_PROFILE_REAL_READ_ONLY 1
#define MG_PROFILE_MOCK_MOTOR_REAL_UART 2
#define MG_PROFILE_REAL_COMMISSIONING_LOCKED 3
#define MG_PROFILE_FIXED_DUTY_MOCK_REAL_UART 4
#define MG_PROFILE_FIXED_DUTY_REAL 5
#define MG_PROFILE_REAL_PI_TRIAL 6
#define MG_PROFILE_REAL_PI_H6B 7
#ifndef MG_REAL_H6B_RELEASE
#define MG_REAL_H6B_RELEASE 0
#endif
#ifndef MG_HAL_PROFILE
#define MG_HAL_PROFILE MG_PROFILE_REAL_COMMISSIONING_LOCKED
#endif
#ifndef MG_REAL_PI_RELEASE
#define MG_REAL_PI_RELEASE 0
#endif
#if MG_HAL_PROFILE == MG_PROFILE_REAL_PI_H6B && MG_REAL_H6B_RELEASE != 1
#error "REAL PI H6b HOLD: separate release required."
#endif
#if MG_HAL_PROFILE == MG_PROFILE_REAL_PI_TRIAL && MG_REAL_PI_RELEASE != 1
#error "REAL PI trial HOLD: separate release required."
#endif
#if MG_HAL_PROFILE < 0 || MG_HAL_PROFILE > 7
#error "Invalid MotorGuard HAL profile."
#endif
static_assert(MG_HAL_PROFILE==0 || MG_HAL_PROFILE==1 || MG_HAL_PROFILE==2 || MG_HAL_PROFILE==3 || MG_HAL_PROFILE==4 || MG_HAL_PROFILE==5 || MG_HAL_PROFILE==6 || MG_HAL_PROFILE==7,"Invalid HAL profile");

// Candidate bounded transition policy exclusively for Mock profiles.
#define MG_A3_TRANSITION_GRACE 1
static_assert(MG_A3_TRANSITION_GRACE==0 || MG_A3_TRANSITION_GRACE==1,"Invalid timing policy");

// Profile 5 ONLY: 0 = strict Baseline (default); 1 = team-approved 4000 ms candidate.
// Do not change to 1 unless A1/A2/A3 have recorded explicit approval.
#define MG_REAL_TRANSITION_GRACE 0
#if (MG_HAL_PROFILE == MG_PROFILE_REAL_PI_TRIAL || MG_HAL_PROFILE == MG_PROFILE_REAL_PI_H6B) && MG_REAL_TRANSITION_GRACE != 0
#error "REAL PI requires Strict."
#endif
// Direction using A3 quadrature table, for prior A1 C1->4/C2->5/M1->AO1 wiring.
// A1 QDEC sign is opposite. Confirm via H2 and H3; if wrong stop and review.
#define MG_REAL_ENCODER_SIGN 1
static_assert(MG_REAL_TRANSITION_GRACE==0 || MG_REAL_TRANSITION_GRACE==1,"Invalid real grace policy");
static_assert(MG_REAL_ENCODER_SIGN==1 || MG_REAL_ENCODER_SIGN==-1,"Directional encoder required");
