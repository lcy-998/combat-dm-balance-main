#include "rl_capture.h"
#include <stddef.h>
#include <string.h>
#if defined(STM32H723xx)
#include "stm32h7xx.h"
#endif

volatile RLCaptureBuffer g_rl_capture;
__attribute__((section(".capture_status"), aligned(32)))
volatile RLCaptureStatusBuffer g_rl_capture_status;
_Static_assert(sizeof(RLCaptureRecord)%4u==0u,"capture must be 32-bit aligned");

static void status_publish(const volatile void *address, size_t size)
{
#if defined(STM32H723xx)
    const uintptr_t start=(uintptr_t)address & ~(uintptr_t)31u;
    const uintptr_t end=((uintptr_t)address+size+31u) & ~(uintptr_t)31u;
    SCB_CleanDCache_by_Addr((uint32_t *)start,(int32_t)(end-start));
#else
    (void)address;(void)size;
#endif
}

void RLCaptureArm(void)
{
    /* count/write_index delimit valid records; don't erase 50 KiB on the PD path. */
    memset((void *)&g_rl_capture,0,offsetof(RLCaptureBuffer, records));
    g_rl_capture.schema_version=RL_CAPTURE_VERSION;
    g_rl_capture.record_bytes=sizeof(RLCaptureRecord);
    g_rl_capture.capacity=RL_CAPTURE_CAPACITY;
    g_rl_capture.armed=1u;
    memset((void *)&g_rl_capture_status,0,offsetof(RLCaptureStatusBuffer, records));
    g_rl_capture_status.schema_version=RL_CAPTURE_STATUS_VERSION;
    g_rl_capture_status.record_bytes=sizeof(RLCaptureStatusRecord);
    g_rl_capture_status.capacity=RL_CAPTURE_STATUS_CAPACITY;
    status_publish(&g_rl_capture_status,offsetof(RLCaptureStatusBuffer, records));
}

static void capture_status(const RLCaptureRecord *r, const RLShadowSnapshot *feedback,
                           const RLStairHandoff *stair, uint32_t jump_phase, int stop)
{
    if (!stop && g_rl_capture_status.count &&
        (uint32_t)(r->tick_ms-g_rl_capture_status.last_tick_ms)<RL_CAPTURE_STATUS_PERIOD_MS) return;
    RLCaptureStatusRecord s={0};
    s.sequence=g_rl_capture_status.records_written+1u;
    s.frame_begin=s.frame_end=s.sequence*2u;
    s.tick_ms=r->tick_ms;s.owner=r->owner;s.fault=r->fault;s.stair_fault=r->stair_fault;
    s.stair_stale_reason=r->stair_stale_reason;s.stair_stale_sample_gap_ms=r->stair_stale_sample_gap_ms;
    s.stair_phase=stair ? (uint32_t)stair->phase : 0u;
    s.jump_phase=jump_phase;
    s.requested_actor=feedback->requested_actor;s.control_epoch=r->control_epoch;
    s.entry_unmet=r->stair_entry_unmet;s.entry_sample_valid=r->stair_entry_sample_valid;
    s.detect_valid=r->stair_detect_valid;s.detect_tick_ms=r->stair_detect_tick_ms;
    s.detect_unmet=r->stair_detect_unmet;s.brake_unmet=r->stair_brake_unmet;
    s.impact_evidence_unmet=r->stair_impact_evidence_unmet;
    s.floor_quiet_unmet=r->stair_floor_quiet_unmet;s.floor_rolling_unmet=r->stair_floor_rolling_unmet;
    memcpy(s.quick_unmet,r->stair_quick_unmet,sizeof(s.quick_unmet));
    memcpy(s.holdover_unmet,r->stair_holdover_unmet,sizeof(s.holdover_unmet));
    memcpy(s.shock_normal_unmet,r->stair_shock_normal_unmet,sizeof(s.shock_normal_unmet));
    memcpy(s.shock_braked_unmet,r->stair_shock_braked_unmet,sizeof(s.shock_braked_unmet));
    memcpy(s.shock_staged_unmet,r->stair_shock_staged_unmet,sizeof(s.shock_staged_unmet));
    memcpy(s.shock_strong_unmet,r->stair_shock_strong_unmet,sizeof(s.shock_strong_unmet));
    volatile RLCaptureStatusRecord *slot=&g_rl_capture_status.records[g_rl_capture_status.write_index];
    slot->frame_begin=s.frame_begin|1u;
    status_publish(slot,sizeof(*slot));
    s.frame_begin|=1u;*slot=s;
    status_publish(slot,sizeof(*slot));
    slot->frame_begin=s.frame_end;
    status_publish(slot,sizeof(*slot));
    g_rl_capture_status.records_written=s.sequence;
    g_rl_capture_status.last_tick_ms=s.tick_ms;
    g_rl_capture_status.write_index=(g_rl_capture_status.write_index+1u)%RL_CAPTURE_STATUS_CAPACITY;
    if (g_rl_capture_status.count<RL_CAPTURE_STATUS_CAPACITY) ++g_rl_capture_status.count;
    if (stop) g_rl_capture_status.frozen=1u;
    status_publish(&g_rl_capture_status,offsetof(RLCaptureStatusBuffer, records));
}

void RLCapturePush(const RLShadowSnapshot *feedback, const RLShadowCommand *command,
                    const RLControlFrame *control, uint32_t stair_fault, int zero_force,
                    uint32_t entry_unmet, int entry_sample_valid, const RLStairHandoff *stair,
                    uint32_t jump_phase, uint32_t stale_reason, uint32_t stale_sample_gap_ms)
{
    if (!g_rl_capture.armed || g_rl_capture.frozen || feedback==NULL || control==NULL) return;
    RLCaptureRecord r={0};
    r.sequence=++g_rl_capture.records_written;
    r.frame_begin=r.sequence*2u;r.frame_end=r.frame_begin;
    r.tick_ms=control->tick_ms;r.owner=control->owner;r.fault=control->fault;r.stair_fault=stair_fault;
    r.stair_stale_reason=stale_reason;r.stair_stale_sample_gap_ms=stale_sample_gap_ms;
    r.control_epoch=control->control_epoch;r.adopted_sequence=control->adopted_sequence;
    r.adopted_tick_ms=control->adopted_tick_ms;r.previous_source=feedback->previous_source;
    r.valid_mask=4u|((control->owner==RL_OWNER_RL || control->owner==RL_OWNER_STAIR || control->owner==RL_OWNER_JUMP)?2u:0u);
    r.feedback_valid_mask=feedback->feedback_valid_mask;
    memcpy(r.feedback_receive_tick_ms,feedback->feedback_receive_tick_ms,sizeof(r.feedback_receive_tick_ms));
    r.imu_update_tick_ms=feedback->imu_update_tick_ms;
    memcpy(r.pd_q,feedback->motion.joint_position_rad,sizeof(r.pd_q));
    memcpy(r.pd_dq,feedback->motion.joint_velocity_rad_s,sizeof(r.pd_dq));
    memcpy(r.driver_reported_leg_torque_motor_nm,feedback->driver_reported_leg_torque_motor_nm,sizeof(r.driver_reported_leg_torque_motor_nm));
    memcpy(r.driver_reported_wheel_current_raw,feedback->driver_reported_wheel_current_raw,sizeof(r.driver_reported_wheel_current_raw));
    if (command!=NULL && command->valid) {
        r.valid_mask|=1u;r.previous_source=command->previous_source;r.previous_sequence=command->previous_sequence;
        r.policy_sequence=command->snapshot_sequence;
        r.policy_snapshot_tick_ms=command->snapshot_tick_ms;r.policy_output_tick_ms=command->output_tick_ms;
        memcpy(r.observation,command->preview.observation,sizeof(r.observation));
        memcpy(r.mean_action,command->action,sizeof(r.mean_action));
        memcpy(r.requested_target,command->preview.target,sizeof(r.requested_target));
    }
    memcpy(r.adopted_target,control->adopted_target,sizeof(r.adopted_target));
    memcpy(r.pd_request_nm,control->tau_pd_nm,sizeof(r.pd_request_nm));
    memcpy(r.pd_limited_nm,control->tau_limited_nm,sizeof(r.pd_limited_nm));
    memcpy(r.spring_motor_nm,control->spring_motor_nm,sizeof(r.spring_motor_nm));
    memcpy(r.final_motor_command_nm,control->final_motor_nm,sizeof(r.final_motor_command_nm));
    memcpy(r.wheel_command_raw,control->wheel_current_raw,sizeof(r.wheel_command_raw));
    r.stair_entry_unmet=entry_unmet;r.stair_entry_sample_valid=(uint32_t)(entry_sample_valid!=0);
    if (stair!=NULL) {
        r.stair_detect_valid=stair->detect_valid;r.stair_detect_tick_ms=stair->detect_tick_ms;
        r.stair_detect_unmet=stair->detect_unmet;r.stair_brake_unmet=stair->brake_unmet;
        r.stair_impact_evidence_unmet=stair->impact_evidence_unmet;
        r.stair_floor_quiet_unmet=stair->floor_quiet_unmet;r.stair_floor_rolling_unmet=stair->floor_rolling_unmet;
        memcpy(r.stair_quick_unmet,stair->quick_unmet,sizeof(r.stair_quick_unmet));
        memcpy(r.stair_holdover_unmet,stair->holdover_unmet,sizeof(r.stair_holdover_unmet));
        memcpy(r.stair_shock_normal_unmet,stair->shock_normal_unmet,sizeof(r.stair_shock_normal_unmet));
        memcpy(r.stair_shock_braked_unmet,stair->shock_braked_unmet,sizeof(r.stair_shock_braked_unmet));
        memcpy(r.stair_shock_staged_unmet,stair->shock_staged_unmet,sizeof(r.stair_shock_staged_unmet));
        memcpy(r.stair_shock_strong_unmet,stair->shock_strong_unmet,sizeof(r.stair_shock_strong_unmet));
    }
    volatile RLCaptureRecord *slot=&g_rl_capture.records[g_rl_capture.write_index];
    slot->frame_begin=r.frame_begin|1u;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    r.frame_begin|=1u;*slot=r;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    slot->frame_begin=r.frame_end;
    g_rl_capture.write_index=(g_rl_capture.write_index+1u)%RL_CAPTURE_CAPACITY;
    if (g_rl_capture.count<RL_CAPTURE_CAPACITY) g_rl_capture.count++;
    capture_status(&r,feedback,stair,jump_phase,zero_force);
    if (zero_force) {
        g_rl_capture.triggered=1u;
        g_rl_capture.frozen=1u;
    }
    g_rl_capture.owner_previous=control->owner;
}
