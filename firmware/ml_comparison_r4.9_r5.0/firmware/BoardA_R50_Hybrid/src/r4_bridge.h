/* R4.4 C bridge so the C++ sketch never includes the C11-only pipeline header. */
#ifndef R4_BRIDGE_H
#define R4_BRIDGE_H
#ifdef __cplusplus
extern "C" {
#endif
#include "a2_mock_shared.h"
#include "r4_model.h"

/* Extracts the 19 features from frame into in->features and runs both models.
 * Context fields of *in must be filled by the caller. Returns the A2 datapath Status (0 = OK). */
int r4b_process(const SensorFrame *frame, double current_mean_ma, R4Input *in, R4Engine *engine, R4EngineResult *out);
const char *r4b_decision_name(int decision);
const char *r4b_candidate_name(int candidate);
const char *r4b_reason_name(int reason);
const char *r4b_path_name(int path);
const char *r4b_profile_id(int index);
#ifdef __cplusplus
}
#endif
#endif
