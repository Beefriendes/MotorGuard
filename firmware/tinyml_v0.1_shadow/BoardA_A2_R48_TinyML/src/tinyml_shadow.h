#pragma once
#include "r4_model.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Only for shadow logging. Never convert these values to MG/1 severity. */
enum { TML_NORMAL=0, TML_LOOSE=1, TML_ABSTAIN_QUALITY=2,
       TML_ABSTAIN_STATE=3, TML_ABSTAIN_DOMAIN=4, TML_ABSTAIN_FEATURE=5 };
int tinyml_shadow_eval(const R4Input *in);
#ifdef __cplusplus
}
#endif
