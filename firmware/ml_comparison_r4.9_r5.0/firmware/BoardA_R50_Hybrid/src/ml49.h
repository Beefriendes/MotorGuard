/* R4.9-ML: independent experimental diagnosis, never published to MG/1. */
#ifndef ML49_H
#define ML49_H
#include "r4_model.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct { R4Temporal temporal; } Ml49State;
typedef struct { R4Candidate candidate; R4TemporalResult temporal; uint8_t severity; } Ml49Output;
void ml49_reset(Ml49State *state);
void ml49_step(Ml49State *state, const R4Input *in, const R4Diagnosis *shared_gate, Ml49Output *out);
#ifdef __cplusplus
}
#endif
#endif
