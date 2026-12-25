#ifndef RL_CAPTURE_H
#define RL_CAPTURE_H
#include "rl_control.h"
#include "rl_stair.h"

#define RL_CAPTURE_VERSION 4u
#define RL_CAPTURE_STATUS_VERSION 2u
#define RL_CAPTURE_STATUS_CAPACITY 128u
#define RL_CAPTURE_STATUS_PERIOD_MS 50u
#ifndef RL_CAPTURE_CAPACITY
#define RL_CAPTURE_CAPACITY 128u
#endif

/* Plain 32-bit fields for a reproducible binary export. No packing/unaligned floats.
   Float arrays use model ch0..5 except the explicitly named motor-order arrays.
   Driver commands are not measured motor torque/current. */
typedef struct {
    uint32_t frame_begin, sequence, tick_ms, owner, fault, stair_fault, control_epoch;
    uint32_t policy_sequence, policy_snapshot_tick_ms, policy_output_tick_ms;
    uint32_t adopted_sequence, adopted_tick_ms, previous_source, previous_sequence;
    uint32_t valid_mask; /* bit0=policy candidate, bit1=RL PD/compensation, bit2=local final commands */
    uint32_t feedback_valid_mask, feedback_receive_tick_ms[6], imu_update_tick_ms;
    float observation[31], mean_action[6], requested_target[6], adopted_target[6];
    float pd_q[4], pd_dq[6], pd_request_nm[6], pd_limited_nm[6];
    float spring_motor_nm[4], final_motor_command_nm[4], wheel_command_raw[2];
    float driver_reported_leg_torque_motor_nm[4], driver_reported_wheel_current_raw[2];
    uint32_t stair_entry_unmet, stair_entry_sample_valid;
    uint32_t stair_detect_valid, stair_detect_tick_ms, stair_detect_unmet;
    uint32_t stair_brake_unmet, stair_impact_evidence_unmet, stair_quick_unmet[2];
    uint32_t stair_floor_quiet_unmet, stair_floor_rolling_unmet, stair_holdover_unmet[2];
    uint32_t stair_shock_normal_unmet[2], stair_shock_braked_unmet[2];
    uint32_t stair_shock_staged_unmet[2], stair_shock_strong_unmet[2];
    uint32_t stair_stale_reason, stair_stale_sample_gap_ms;
    uint32_t frame_end;
} RLCaptureRecord;

typedef struct {
    uint32_t schema_version, record_bytes, capacity, count, write_index;
    uint32_t armed, triggered, frozen, remaining, post_records;
    uint32_t records_written, owner_previous;
    RLCaptureRecord records[RL_CAPTURE_CAPACITY];
} RLCaptureBuffer;

/* A separate 20 Hz history keeps all Stair masks for over five seconds. */
typedef struct {
    uint32_t frame_begin, sequence, tick_ms, owner, fault, stair_fault;
    uint32_t stair_phase, jump_phase, requested_actor, control_epoch;
    uint32_t entry_unmet, entry_sample_valid, detect_valid, detect_tick_ms, detect_unmet;
    uint32_t brake_unmet, impact_evidence_unmet, quick_unmet[2];
    uint32_t floor_quiet_unmet, floor_rolling_unmet, holdover_unmet[2];
    uint32_t shock_normal_unmet[2], shock_braked_unmet[2];
    uint32_t shock_staged_unmet[2], shock_strong_unmet[2];
    uint32_t stair_stale_reason, stair_stale_sample_gap_ms;
    uint32_t frame_end;
} RLCaptureStatusRecord;

typedef struct {
    uint32_t schema_version, record_bytes, capacity, count, write_index;
    uint32_t records_written, last_tick_ms, frozen;
    RLCaptureStatusRecord records[RL_CAPTURE_STATUS_CAPACITY];
} RLCaptureStatusBuffer;

extern volatile RLCaptureBuffer g_rl_capture;
extern volatile RLCaptureStatusBuffer g_rl_capture_status;
/* Control owner is sole producer. Arm only from its setup/safe configuration. */
void RLCaptureArm(void);
void RLCapturePush(const RLShadowSnapshot *feedback, const RLShadowCommand *command,
                    const RLControlFrame *control, uint32_t stair_fault, int zero_force,
                    uint32_t entry_unmet, int entry_sample_valid, const RLStairHandoff *stair,
                    uint32_t jump_phase, uint32_t stale_reason, uint32_t stale_sample_gap_ms);
#endif
