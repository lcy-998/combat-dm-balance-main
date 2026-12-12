#ifndef RL_JUMP_H
#define RL_JUMP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Policy reference. No driver writes, adoption, actuator enable or contact. */
#define RL_JUMP_REFERENCE_ABI 1u
#define RL_JUMP_OBS 27u
#define RL_JUMP_OUT 6u
#define RL_JUMP_POLICY_MS 10u
#define RL_JUMP_HANDOFF_MS 850u
#define RL_JUMP_BLEND_MS 30u

enum { RL_JUMP_MOTION = 0, RL_JUMP_JUMP = 1 };
enum { RL_JUMP_IDLE = 0, RL_JUMP_ACTIVE = 1, RL_JUMP_RETURN = 2, RL_JUMP_STOPPED = 4 };

typedef struct {
    /* Latest delivered preprocessed packet, not raw IMU/encoder wiring.
       Use CAD/model axes and rad/rad/s, four q entries model-left hip/active,
       model-right hip/active. Model left is geometric right. See INTERFACE.md. */
    float gyro[3], gravity[3], q[4], dq[6];
    float adopted[6];                   /* actual locally adopted targets at this tick */
    float command[3];                    /* forward m/s, yaw rad/s, root height m */
    uint32_t sensed_valid, adopted_valid;/* freshness and actual adoption certified by caller */
} RLJumpSample;

typedef struct {
    uint32_t abi, last_tick_ms, phase_tick_ms, consecutive_samples, last_key, phase;
    float anchor[6];
} RLJumpHandoff;

typedef struct {
    uint32_t tick_ms, owner, jump_elapsed_ms, blend_numerator_ms;
    float forward_command;
    float motion_observation[31]; /* valid every successful observation */
    float jump_observation[27];   /* valid only when owner == RL_JUMP_JUMP */
} RLJumpSlot;

/* Call at startup or complete control reset, never at a normal handoff. */
int RLJumpReset(RLJumpHandoff *state);
/* Run exactly once per 10 ms. Return 0 / -1, never changes state or slot on error.
   The validated envelope in this package is 0..2 m/s, zero yaw, 0.34 m.
   Boot-held keys and busy edges are never queued; wait for five fresh packets. */
int RLJumpUpdate(RLJumpHandoff *state, uint32_t now_ms, uint32_t key_down,
                 const RLJumpSample *sample, RLJumpSlot *slot);
/* Pass the selected policy's six Tanh means, once. No write to state or cache.
   Use only the latest slot: asynchronous completions must be matched to the
   observation ID, role, and control epoch in the caller. */
int RLJumpRequest(const RLJumpHandoff *state, const RLJumpSlot *slot,
                  const float mean[6], float requested[6]);

/* Single-task inference only; no scheduling, adoption or motor writes. */
int RLJumpInfer(const float observation[RL_JUMP_OBS], float mean[RL_JUMP_OUT]);
/* Decode the Jump network output; the control owner performs the handoff blend. */
int RLJumpDecode(float forward_command, const float mean[6], float target[6]);
/* Control-owner handoff; return completes after Motion is actually adopted. */
void RLJumpStart(RLJumpHandoff *state, uint32_t now_ms);
void RLJumpAdvance(RLJumpHandoff *state, uint32_t now_ms);
void RLJumpOnAdopt(RLJumpHandoff *state, uint8_t actor);
static inline int RLJumpEngaged(const RLJumpHandoff *state)
{
    return state->phase == RL_JUMP_ACTIVE || state->phase == RL_JUMP_RETURN;
}

#ifdef __cplusplus
}
#endif
#endif
