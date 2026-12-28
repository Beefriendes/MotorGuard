/* R5.0: two hypothetical decision policies, USB SHADOW only. */
#ifndef HYBRID50_H
#define HYBRID50_H
#include "ml49.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct { R4Temporal conditional; } Hybrid50State;
typedef struct { uint8_t or_severity, conditional_severity; R4Candidate or_candidate, conditional_candidate; bool fallback; } Hybrid50Output;
void hybrid50_reset(Hybrid50State *state);
void hybrid50_step(Hybrid50State *state, const R4Input *in, const R4EngineResult *rule, const Ml49Output *ml, Hybrid50Output *out);
#ifdef __cplusplus
}
#endif
#endif
