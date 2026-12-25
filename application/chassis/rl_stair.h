#ifndef RL_STAIR_H
#define RL_STAIR_H

#include "rl_shadow.h"

/* External detection and handoff gates for the 20 cm Stair Actor. */
#define RL_STAIR_APPROACH_M 0.40f
#define RL_STAIR_APPROACH_TOL_M 0.04f
#define RL_STAIR_APPROACH_MIN_VX_MPS 0.80f
#define RL_STAIR_APPROACH_MAX_YAW_RAD_S 1.0f
#define RL_STAIR_GOAL_M 0.25f
#define RL_STAIR_LINK_MAX_AGE_MS 50u
#define RL_STAIR_IMPACT_MS 20u
#define RL_STAIR_SUPPORT_WINDOW_MS 160u /* history limit, not a minimum wait */
#define RL_STAIR_SUPPORT_MIN_MS 120u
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

/* Latched only on RL_STAIR_STALE; multiple causes may be present. */
enum {
    RL_STAIR_STALE_LINK=1u<<0, RL_STAIR_STALE_FEEDBACK=1u<<1,
    RL_STAIR_STALE_POSE=1u<<2, RL_STAIR_STALE_SAMPLE_GAP=1u<<3,
    RL_STAIR_STALE_LEG_OFFLINE=1u<<4, RL_STAIR_STALE_FEEDBACK_AGE=1u<<5,
    RL_STAIR_STALE_MOTION_INVALID=1u<<6
};

typedef struct {
    uint32_t tick_ms, imu_sequence;
    int link_fresh, feedback_fresh, can_enter;
    uint32_t feedback_unmet; /* RL_STAIR_STALE_LEG_OFFLINE/FEEDBACK_AGE/MOTION_INVALID */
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

/* Diagnostic masks: a set bit is an unmet condition, not a fault.
 * Entry is evaluated every task. Detection masks are valid only when
 * detect_valid is nonzero, and describe the last IDLE detection sample.
 * ANCHOR and HOLDOVER detection bits are reserved and always clear: ground
 * reference is diagnostic only and is not a handoff condition. */
enum {
    RL_STAIR_ENTRY_LINK=1u<<0, RL_STAIR_ENTRY_MODE=1u<<1,
    RL_STAIR_ENTRY_PHASE=1u<<2, RL_STAIR_ENTRY_JUMP=1u<<3,
    RL_STAIR_ENTRY_CHASSIS=1u<<4, RL_STAIR_ENTRY_OWNER=1u<<5,
    RL_STAIR_ENTRY_HEIGHT=1u<<6, RL_STAIR_ENTRY_SPEED=1u<<7,
    RL_STAIR_ENTRY_YAW=1u<<8, RL_STAIR_ENTRY_FEEDBACK=1u<<9,
    RL_STAIR_ENTRY_POSE=1u<<10, RL_STAIR_ENTRY_IMU_NEW=1u<<11
};
enum {
    RL_STAIR_DETECT_ANCHOR=1u<<0, RL_STAIR_DETECT_ANCHOR_FRESH=1u<<1,
    RL_STAIR_DETECT_BRAKE=1u<<2, RL_STAIR_DETECT_PITCH=1u<<3,
    RL_STAIR_DETECT_REAR_SWING=1u<<4, RL_STAIR_DETECT_IMPACT_EVIDENCE=1u<<5,
    RL_STAIR_DETECT_IMPACT_HOLD=1u<<6, RL_STAIR_DETECT_SAMPLE_INTERVAL=1u<<7,
    RL_STAIR_DETECT_HOLDOVER_STRONG=1u<<8, RL_STAIR_DETECT_HOLDOVER_ANCHOR=1u<<9,
    RL_STAIR_DETECT_HOLDOVER_LEFT=1u<<10, RL_STAIR_DETECT_HOLDOVER_RIGHT=1u<<11
};
enum {
    RL_STAIR_QUICK_ALIGNMENT=1u<<0, RL_STAIR_QUICK_WHEEL_FINITE=1u<<1,
    RL_STAIR_QUICK_SHOCK=1u<<2, RL_STAIR_QUICK_LATCH=1u<<3,
    RL_STAIR_QUICK_CORROBORATION=1u<<4, RL_STAIR_QUICK_PITCH_RATE=1u<<5,
    RL_STAIR_QUICK_ROLL=1u<<6, RL_STAIR_QUICK_PITCH=1u<<7,
    RL_STAIR_QUICK_SPEED=1u<<8, RL_STAIR_QUICK_SWING=1u<<9,
    RL_STAIR_QUICK_SWING_DELTA=1u<<10
};
/* Per-wheel shock alternatives: speed/drop thresholds differ by path.
 * Flags not applicable to a path are zero. */
enum {
    RL_STAIR_SHOCK_PREVIOUS_SPEED=1u<<0, RL_STAIR_SHOCK_DROP=1u<<1,
    RL_STAIR_SHOCK_BRAKE=1u<<2, RL_STAIR_SHOCK_ASYMMETRY=1u<<3,
    RL_STAIR_SHOCK_OTHER_SPEED=1u<<4, RL_STAIR_SHOCK_COMMAND=1u<<5
};
/* Floor masks share these bit positions; inapplicable bits are zero. */
enum {
    RL_STAIR_FLOOR_BRAKE=1u<<0, RL_STAIR_FLOOR_SHOCK=1u<<1,
    RL_STAIR_FLOOR_LEFT_LOAD=1u<<2, RL_STAIR_FLOOR_RIGHT_LOAD=1u<<3,
    RL_STAIR_FLOOR_TOTAL_LOAD=1u<<4, RL_STAIR_FLOOR_PITCH=1u<<5,
    RL_STAIR_FLOOR_ROLL=1u<<6, RL_STAIR_FLOOR_RATE=1u<<7,
    RL_STAIR_FLOOR_HEIGHT_MIN=1u<<8, RL_STAIR_FLOOR_HEIGHT_MAX=1u<<9,
    RL_STAIR_FLOOR_HEIGHT_DIFF=1u<<10, RL_STAIR_FLOOR_ACCEL_UP=1u<<11,
    RL_STAIR_FLOOR_ACCEL_FORWARD=1u<<12, RL_STAIR_FLOOR_SPEED=1u<<13,
    RL_STAIR_FLOOR_LEFT_SPEED=1u<<14, RL_STAIR_FLOOR_RIGHT_SPEED=1u<<15,
    RL_STAIR_FLOOR_SPEED_DIFF=1u<<16, RL_STAIR_FLOOR_SPEED_AGREEMENT=1u<<17,
    RL_STAIR_FLOOR_DURATION=1u<<18
};
enum { RL_STAIR_HOLDOVER_RESIDUAL=1u<<0, RL_STAIR_HOLDOVER_HEIGHT=1u<<1,
       RL_STAIR_HOLDOVER_SWING=1u<<2 };
enum { RL_STAIR_BRAKE_INTERVAL=1u<<0, RL_STAIR_BRAKE_ACCEL=1u<<1,
       RL_STAIR_BRAKE_LEFT_SPEED=1u<<2, RL_STAIR_BRAKE_RIGHT_SPEED=1u<<3,
       RL_STAIR_BRAKE_RECENT=1u<<4 };
enum { RL_STAIR_IMPACT_RATE=1u<<0, RL_STAIR_IMPACT_SPEED_GAP=1u<<1,
       RL_STAIR_IMPACT_PITCH=1u<<2, RL_STAIR_IMPACT_SWING=1u<<3 };

typedef struct {
    RLStairPhase phase;
    RLStairFault fault;
    uint32_t impact_start_tick, impact_tick, stair_adopted_tick, supported_tick, motion_adopted_tick;
    uint32_t last_sample_tick, imu_sequence, anchor_tick, condition_tick;
    uint32_t support_shock_tick;
    uint32_t stale_reason, stale_sample_gap_ms;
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
    uint32_t detect_valid, detect_tick_ms, detect_unmet, brake_unmet, impact_evidence_unmet, quick_unmet[2];
    uint32_t floor_quiet_unmet, floor_rolling_unmet, holdover_unmet[2];
    uint32_t shock_normal_unmet[2], shock_braked_unmet[2], shock_staged_unmet[2], shock_strong_unmet[2];
} RLStairHandoff;

/* First unmet return condition, in the order listed. */
typedef enum {
    RL_STAIR_RETURN_READY = 0, RL_STAIR_RETURN_INACTIVE = 1,
    RL_STAIR_RETURN_NO_ADOPTION = 2, RL_STAIR_RETURN_NO_ANCHOR = 3, /* reserved */
    /* Codes 4 and 5 were the removed tread-height conditions. */
    RL_STAIR_RETURN_LOAD_INVALID = 6, RL_STAIR_RETURN_LEFT_LOAD = 7,
    RL_STAIR_RETURN_RIGHT_LOAD = 8, RL_STAIR_RETURN_TOTAL_LOAD = 9,
    RL_STAIR_RETURN_BODY_HEIGHT = 10, RL_STAIR_RETURN_LEFT_SWING = 11,
    RL_STAIR_RETURN_RIGHT_SWING = 12, RL_STAIR_RETURN_SUPPORT_SUSPENDED = 13,
    RL_STAIR_RETURN_SUPPORT_TIME = 14
} RLStairReturnCode;

typedef struct {
    uint32_t tick_ms, phase, fault, owner, requested_actor;
    uint32_t impact_start_tick, impact_tick, stair_adopted_tick, supported_tick, motion_adopted_tick;
    float wheel_up_estimate_n[2], tread_estimate_m[2], wheel_to_root_m[2];
    float pitch, roll, vx_estimate;
    uint32_t support_window_ms, support_loaded_ms, support_gap_ms;
    float body_above_wheels_m;
    uint32_t support_shock_tick, support_suspended;
    float accel_up_mps2, accel_forward_mps2;
    uint32_t return_code;
    uint32_t entry_unmet, entry_sample_valid, detect_valid, detect_tick_ms, detect_unmet, brake_unmet, impact_evidence_unmet, quick_unmet[2];
    uint32_t floor_quiet_unmet, floor_rolling_unmet, holdover_unmet[2];
    uint32_t shock_normal_unmet[2], shock_braked_unmet[2], shock_staged_unmet[2], shock_strong_unmet[2];
    uint32_t stale_reason, stale_sample_gap_ms;
} RLStairDebug;

extern volatile RLStairDebug g_rl_stair_debug;

static inline int RLStairEngaged(const RLStairHandoff *state)
{
    return state->phase == RL_STAIR_ACTIVE || state->phase == RL_STAIR_RETURN;
}

/* The detector does not write targets. Actual adoption is reported separately. */
void RLStairUpdate(RLStairHandoff *state, const RLStairSample *sample);
uint32_t RLStairEntrySampleUnmet(const RLStairHandoff *state, const RLStairSample *sample);
void RLStairOnAdopt(RLStairHandoff *state, uint8_t actor, uint32_t now_ms);
void RLStairStop(RLStairHandoff *state, RLStairFault fault);
void RLStairReset(RLStairHandoff *state);
RLStairReturnCode RLStairGetReturnCode(const RLStairHandoff *state, const RLStairSample *sample);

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
