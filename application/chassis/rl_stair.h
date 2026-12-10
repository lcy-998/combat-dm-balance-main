#ifndef RL_STAIR_H
#define RL_STAIR_H

#include "rl_shadow.h"

/* External detection and handoff gates for the 20 cm Stair Actor. */
#define RL_STAIR_APPROACH_M 0.40f
#define RL_STAIR_APPROACH_TOL_M 0.04f
#define RL_STAIR_APPROACH_MIN_VX_MPS 1.20f
#define RL_STAIR_APPROACH_MAX_YAW_RAD_S 1.0f
#define RL_STAIR_GOAL_M 0.25f
#define RL_STAIR_LINK_MAX_AGE_MS 50u
#define RL_STAIR_IMPACT_MS 20u
#define RL_STAIR_SUPPORT_WINDOW_MS 160u /* history limit, not a minimum wait */
#define RL_STAIR_SUPPORT_MIN_MS 150u
#define RL_STAIR_RETURN_MIN_BODY_M 0.20f
/* 100 spans at the nominal 5 ms PD period, with room for scheduler jitter. */
#define RL_STAIR_SUPPORT_SPANS 128u
#define RL_STAIR_TIMEOUT_MS 3000u
#define RL_STAIR_BLEND_PACKETS 3u /* 3 x 10 ms; begin with the first valid packet */

typedef enum {
    RL_STAIR_IDLE, RL_STAIR_ACTIVE, RL_STAIR_RETURN, RL_STAIR_STOPPED=4 /* preserve debug phase IDs */
} RLStairPhase;

typedef enum {
    RL_STAIR_OK, RL_STAIR_STALE, RL_STAIR_POSE, RL_STAIR_TIMEOUT, RL_STAIR_POLICY
} RLStairFault;

typedef struct {
    uint32_t tick_ms, imu_sequence;
    int link_fresh, feedback_fresh, can_enter;
    float vx_cmd, vx_estimate, pitch, roll, pitch_rate, roll_rate, omega_squared, accel_up;
    float accel_forward; /* gravity removed, along chassis forward in the body frame */
    float swing[2], wheel_to_root_m[2], wheel_up_estimate_n[2], wheel_forward_mps[2]; /* physical L/R */
} RLStairSample;

typedef struct {
    uint8_t duration_ms, loaded;
} RLStairSupportSpan;

typedef struct {
    uint16_t duration_ms, loaded_ms, gap_ms;
    uint8_t head, count, started, last_loaded;
    RLStairSupportSpan spans[RL_STAIR_SUPPORT_SPANS];
} RLStairSupportWindow;

typedef struct {
    RLStairPhase phase;
    RLStairFault fault;
    uint32_t impact_start_tick, impact_tick, stair_adopted_tick, supported_tick, motion_adopted_tick;
    uint32_t last_sample_tick, imu_sequence, anchor_tick, condition_tick;
    uint32_t support_shock_tick;
    float root_m, root_vz, bias, accel_last, height_last;
    float wheel_speed_last[2], swing_last[2], swing_at_shock[2];
    uint32_t shock_tick[2];
    uint32_t approach_brake_tick;
    uint8_t have_approach_brake;
    uint8_t have_sample, have_anchor, condition, stair_adopted, wheel_shock_mask, last_bilateral;
    uint8_t support_suspended;
    uint8_t rolling_floor_ms;
    float tread_estimate_m[2];
    RLStairSupportWindow support;
} RLStairHandoff;

typedef struct {
    uint32_t tick_ms, phase, fault, owner, requested_actor;
    uint32_t impact_start_tick, impact_tick, stair_adopted_tick, supported_tick, motion_adopted_tick;
    float wheel_up_estimate_n[2], tread_estimate_m[2], wheel_to_root_m[2];
    float pitch, roll, vx_estimate;
    uint32_t support_window_ms, support_loaded_ms, support_gap_ms;
    float body_above_wheels_m;
    uint32_t support_shock_tick, support_suspended;
    float accel_up_mps2, accel_forward_mps2;
} RLStairDebug;

extern volatile RLStairDebug g_rl_stair_debug;

static inline int RLStairEngaged(const RLStairHandoff *state)
{
    return state->phase == RL_STAIR_ACTIVE || state->phase == RL_STAIR_RETURN;
}

/* The detector does not write targets. Actual adoption is reported separately. */
void RLStairUpdate(RLStairHandoff *state, const RLStairSample *sample);
void RLStairOnAdopt(RLStairHandoff *state, uint8_t actor, uint32_t now_ms);
void RLStairStop(RLStairHandoff *state, RLStairFault fault);
void RLStairReset(RLStairHandoff *state);

int RLStairBuildObservation(const RLMotion31Snapshot *sample, float observation[31]);
/* INS body axes, [w,x,y,z] body-to-world quaternion and specific force in m/s².
 * Writes linear world-up and chassis-forward acceleration, or NaN on an invalid input. */
void RLStairProjectAcceleration(const float quaternion[4], const float imu_accel[3],
                                float *up, float *forward);
/* Quasi-static five-bar estimate. Torques use the two kinematic angle signs
 * with the 050 spring compensation removed. NaN means unobservable. */
float RLStairWheelLoad(float phi1, float phi4, float phi2, float phi3,
                       float tau1, float tau4, float pitch, float roll);

#endif
