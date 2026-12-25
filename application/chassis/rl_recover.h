#ifndef RL_RECOVER_H
#define RL_RECOVER_H

#include "rl_motion31.h"

typedef struct {
    uint32_t stable_since;
    uint8_t timing;
} RLRecoverHandoff;

int RLRecoverReady(RLRecoverHandoff *state, uint32_t now_ms,
                   int feedback_valid, float theta_l, float theta_r);
int RLRecoverObservation(const RLMotion31Snapshot *sample, float observation[31]);
int RLRecoverDecode(const float action[6], float target[6]);
int RLRecoverPd(const RLMotion31Snapshot *sample, const float target[6],
                float requested[6], float limited[6]);

#endif
