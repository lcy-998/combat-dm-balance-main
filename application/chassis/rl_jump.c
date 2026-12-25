#include "rl_jump.h"
#include "rl_policy_core.h"
#include "rl_motion31.h"
#include "jump_network.h"
#include "jump_network_data.h"
#include <math.h>
#include <string.h>

#define BOOT_SAMPLES 5u
#define HEIGHT_M 0.34f

_Static_assert(AI_JUMP_NETWORK_IN_1_SIZE == RL_JUMP_OBS &&
               AI_JUMP_NETWORK_OUT_1_SIZE == RL_JUMP_OUT,
               "Jump network size mismatch");

AI_ALIGNED(32) static uint8_t jump_activations[AI_JUMP_NETWORK_DATA_ACTIVATION_1_SIZE];
static ai_handle jump_handle = AI_HANDLE_NULL;
static ai_buffer *jump_input, *jump_output;

int RLJumpInfer(const float observation[RL_JUMP_OBS], float mean[RL_JUMP_OUT])
{
    if (!observation || !mean) return -1;
    for (unsigned i = 0; i < RL_JUMP_OBS; ++i)
        if (!isfinite(observation[i])) return -1;
    if (jump_handle == AI_HANDLE_NULL) {
        ai_handle activations[] = {jump_activations};
        ai_error error = ai_jump_network_create_and_init(&jump_handle, activations, NULL);
        if (error.type != AI_ERROR_NONE) { jump_handle = AI_HANDLE_NULL; return -1; }
        jump_input = ai_jump_network_inputs_get(jump_handle, NULL);
        jump_output = ai_jump_network_outputs_get(jump_handle, NULL);
        if (!jump_input || !jump_output || !jump_input[0].data || !jump_output[0].data) {
            ai_jump_network_destroy(jump_handle); jump_handle = AI_HANDLE_NULL; return -1;
        }
    }
    memcpy(jump_input[0].data, observation, AI_JUMP_NETWORK_IN_1_SIZE_BYTES);
    if (ai_jump_network_run(jump_handle, jump_input, jump_output) != 1) return -1;
    const float *out = (const float *)jump_output[0].data;
    for (unsigned i = 0; i < RL_JUMP_OUT; ++i)
        if (!isfinite(out[i])) return -1;
    memcpy(mean, out, AI_JUMP_NETWORK_OUT_1_SIZE_BYTES);
    return 0;
}

static uint32_t owner(const RLJumpHandoff *s)
{
    return s->phase == RL_JUMP_ACTIVE ? RL_JUMP_JUMP : RL_JUMP_MOTION;
}

static uint32_t alpha_ms(const RLJumpHandoff *s, uint32_t now)
{
    const uint32_t elapsed = now - s->phase_tick_ms;
    if (s->phase != RL_JUMP_IDLE && elapsed < RL_JUMP_BLEND_MS)
        return elapsed + RL_JUMP_POLICY_MS;
    return RL_JUMP_BLEND_MS;
}

int RLJumpReset(RLJumpHandoff *s)
{
    if (!s) return -1;
    memset(s, 0, sizeof(*s));
    s->abi = RL_JUMP_REFERENCE_ABI;
    return 0;
}

void RLJumpStart(RLJumpHandoff *s, uint32_t now)
{
    if (!s) return;
    s->phase=RL_JUMP_ACTIVE;
    s->phase_tick_ms=now;
}

void RLJumpAdvance(RLJumpHandoff *s, uint32_t now)
{
    if (s && s->phase==RL_JUMP_ACTIVE && (uint32_t)(now-s->phase_tick_ms)>=RL_JUMP_HANDOFF_MS) {
        s->phase=RL_JUMP_RETURN;
        s->phase_tick_ms=now;
    }
}

void RLJumpOnAdopt(RLJumpHandoff *s, uint8_t actor)
{
    if (s && s->phase==RL_JUMP_RETURN && actor==0u) s->phase=RL_JUMP_IDLE;
}

int RLJumpUpdate(RLJumpHandoff *s, uint32_t now, uint32_t key,
                 const RLJumpSample *sample, RLJumpSlot *slot)
{
    if (!s || !sample || !slot || s->abi != RL_JUMP_REFERENCE_ABI || key > 1u ||
        sample->sensed_valid != 1u || sample->adopted_valid != 1u ||
        (s->consecutive_samples && now - s->last_tick_ms != RL_JUMP_POLICY_MS) ||
        fabsf(sample->adopted[2]) > 80.f || fabsf(sample->adopted[5]) > 80.f ||
        !isfinite(sample->command[0]) || sample->command[0] < 0.0f ||
        sample->command[0] > 2.0f || sample->command[1] != 0.0f ||
        !isfinite(sample->command[2]) || fabsf(sample->command[2] - HEIGHT_M) > 1e-6f)
        return -1;

    float motion[31];
    if (RLPolicyEncode(sample->gyro, sample->gravity, sample->q, sample->dq,
                       sample->adopted, sample->command, 0u, 0u, motion))
        return -1;

    const uint32_t rising = s->consecutive_samples && key && !s->last_key;
    s->last_key = key;
    s->last_tick_ms = now;
    if (s->consecutive_samples < BOOT_SAMPLES) ++s->consecutive_samples;
    if (s->phase == RL_JUMP_RETURN && now - s->phase_tick_ms >= RL_JUMP_BLEND_MS)
        s->phase = RL_JUMP_IDLE;
    if (s->phase == RL_JUMP_ACTIVE) {
        if (now - s->phase_tick_ms == RL_JUMP_HANDOFF_MS) {
            s->phase = RL_JUMP_RETURN;
            s->phase_tick_ms = now;
            memcpy(s->anchor, sample->adopted, sizeof(s->anchor));
        }
    } else if (s->phase == RL_JUMP_IDLE && rising && s->consecutive_samples == BOOT_SAMPLES) {
        s->phase = RL_JUMP_ACTIVE;
        s->phase_tick_ms = now;
        memcpy(s->anchor, sample->adopted, sizeof(s->anchor));
    }

    memset(slot, 0, sizeof(*slot));
    slot->tick_ms = now;
    slot->owner = owner(s);
    slot->forward_command = sample->command[0];
    slot->blend_numerator_ms = alpha_ms(s, now);
    memcpy(slot->motion_observation, motion, sizeof(motion));
    if (slot->owner == RL_JUMP_JUMP) {
        slot->jump_elapsed_ms = now - s->phase_tick_ms;
        /* Motion31 columns 0..24 are exactly current 22D + current command.
           The last six Motion one-hots are excluded. No historical storage. */
        memcpy(slot->jump_observation, motion, 25u * sizeof(float));
        slot->jump_observation[25] = (float)slot->jump_elapsed_ms * .001f;
        slot->jump_observation[26] = slot->jump_observation[25] * (float)(1000.0 / 850.0);
    }
    return 0;
}

static float clamp(float v, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, v));
}

int RLJumpDecode(float forward, const float mean[6], float target[6])
{
    double center[4];
    if (!mean || !target || !isfinite(forward) || forward < 0.f || forward > 2.f ||
        RLMotion31SupportCenter(0.34, center)) return -1;
    for (unsigned i=0; i<6; ++i) {
        if (!isfinite(mean[i])) return -1;
        const float u=clamp(mean[i],-1.f,1.f);
        target[i]=(i==2u || i==5u)
            ? clamp(forward * (float)(-1.0/0.06) + 80.f*u,-80.f,80.f)
            : clamp((float)center[i<2u?i:i-1u]+1.5f*u,-1.5f,1.5f);
    }
    return 0;
}

int RLJumpRequest(const RLJumpHandoff *s, const RLJumpSlot *slot,
                  const float mean[6], float requested[6])
{
    if (!s || !slot || !mean || !requested || s->abi != RL_JUMP_REFERENCE_ABI ||
        !s->consecutive_samples || slot->tick_ms != s->last_tick_ms ||
        slot->owner != owner(s) || slot->blend_numerator_ms != alpha_ms(s, slot->tick_ms) ||
        !isfinite(slot->forward_command) || slot->forward_command < 0.f || slot->forward_command > 2.f)
        return -1;

    double center[4];
    if (RLMotion31SupportCenter(0.34, center)) return -1;
    float target[6];
    const uint32_t is_jump = slot->owner == RL_JUMP_JUMP;
    const float w = (float)slot->blend_numerator_ms / (float)RL_JUMP_BLEND_MS;
    for (unsigned i = 0; i < 6; ++i) {
        if (!isfinite(mean[i])) return -1;
        const float u = clamp(mean[i], -1.0f, 1.0f);
        const unsigned wheel = (i == 2 || i == 5);
        if (wheel) {
            float v = 80.f * u;
            if (is_jump) v = clamp(slot->forward_command * (float)(-1.0 / 0.06) + v, -80.f, 80.f);
            target[i] = v;
        } else {
            target[i] = (float)center[i<2 ? i : i-1] + (is_jump ? 1.5f : .5f) * u;
        }
        if (slot->blend_numerator_ms < RL_JUMP_BLEND_MS) {
            const float a = s->anchor[i], d = target[i] - a;
            target[i] = w < .5f ? a + w*d : target[i] - (1.f-w)*d;
        }
        if (!isfinite(target[i])) return -1;
        /* Execution.submit clamps the final absolute leg request after the
           relay blends it. With valid +/-80 wheel targets both blend ends
           are in range; the deployed reference also guards that envelope. */
        const float request_limit = wheel ? 80.f : 1.5f;
        target[i] = clamp(target[i], -request_limit, request_limit);
    }
    memcpy(requested, target, sizeof(target));
    return 0;
}
