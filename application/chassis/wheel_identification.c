#include "wheel_identification.h"

#include "general_def.h"
#include "main.h"
#include "math.h"

#define WHEEL_ID_CURRENT_LIMIT       8192.0f
#define WHEEL_ID_MOTOR_TORQUE_NM_A   0.00036f
#define WHEEL_ID_MOTOR_REDUCTION     (268.0f / 17.0f)
#define WHEEL_ID_CURRENT_PER_NM \
    (19.0f / (WHEEL_ID_MOTOR_TORQUE_NM_A * WHEEL_ID_MOTOR_REDUCTION))
#define WHEEL_ID_TWO_PI 6.28318530718f

volatile WheelIdentificationLive_s g_wheel_id_live;

static uint8_t capture_initialized;
static uint32_t last_sample_tick;

static float SweepTorque(float elapsed_s, float start_hz, float end_hz)
{
    const float duration_s = WHEEL_ID_DURATION_MS * 0.001f;
    const float log_ratio = logf(end_hz / start_hz);
    const float phase_scale = WHEEL_ID_TWO_PI * start_hz * duration_s / log_ratio;
    const float phase = phase_scale * (expf(log_ratio * elapsed_s / duration_s) - 1.0f);
    return WHEEL_ID_SWEEP_AMPLITUDE_NM * sinf(phase);
}

static float ClipCurrent(float current)
{
    if (current > WHEEL_ID_CURRENT_LIMIT)
        return WHEEL_ID_CURRENT_LIMIT;
    if (current < -WHEEL_ID_CURRENT_LIMIT)
        return -WHEEL_ID_CURRENT_LIMIT;
    return current;
}

static void StopWheels(DJIMotorInstance *left_wheel,
                       DJIMotorInstance *right_wheel,
                       float *lwt, float *rwt, float *lwi, float *rwi)
{
    *lwt = 0.0f;
    *rwt = 0.0f;
    *lwi = 0.0f;
    *rwi = 0.0f;
    DJIMotorStop(left_wheel);
    DJIMotorStop(right_wheel);
}

uint8_t WheelIdentificationTask(DJIMotorInstance *left_wheel,
                                DJIMotorInstance *right_wheel,
                                DMMotorInstance *hip_motors[4],
                                float *lwt, float *rwt,
                                float *lwi, float *rwi)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed_ms;
    float elapsed_s;
    float left_torque;
    float right_torque;
    float left_current_command;
    float right_current_command;
    float left_applied_torque;
    float right_applied_torque;

    if (!capture_initialized)
    {
        g_wheel_id_live.state = WHEEL_ID_WAITING;
        g_wheel_id_live.sample_count = 0U;
        g_wheel_id_live.start_tick_ms = 0U;
        g_wheel_id_live.time_ms = 0U;
        g_wheel_id_live.overrun_count = 0U;
        capture_initialized = 1U;
    }

    for (uint32_t i = 0; i < 4U; ++i)
        DMMotorStop(hip_motors[i]);

    left_wheel->motor_controller.current_feedforward_ptr = lwi;
    right_wheel->motor_controller.current_feedforward_ptr = rwi;

    if (g_wheel_id_live.state == WHEEL_ID_WAITING)
    {
        StopWheels(left_wheel, right_wheel, lwt, rwt, lwi, rwi);
        if (now < WHEEL_ID_START_DELAY_MS)
            return 1U;

        g_wheel_id_live.start_tick_ms = now;
        g_wheel_id_live.sample_count = 0U;
        g_wheel_id_live.overrun_count = 0U;
        last_sample_tick = now - WHEEL_ID_SAMPLE_PERIOD_MS;
        g_wheel_id_live.state = WHEEL_ID_RUNNING;
    }

    if (g_wheel_id_live.state != WHEEL_ID_RUNNING)
    {
        StopWheels(left_wheel, right_wheel, lwt, rwt, lwi, rwi);
        return 1U;
    }

    if (g_wheel_id_live.sample_count > 0U &&
        (now - last_sample_tick) > WHEEL_ID_SAMPLE_PERIOD_MS)
        g_wheel_id_live.overrun_count +=
            (now - last_sample_tick) - WHEEL_ID_SAMPLE_PERIOD_MS;
    last_sample_tick = now;

    elapsed_ms = now - g_wheel_id_live.start_tick_ms;
    if (elapsed_ms >= WHEEL_ID_DURATION_MS)
    {
        g_wheel_id_live.state = WHEEL_ID_COMPLETE;
        StopWheels(left_wheel, right_wheel, lwt, rwt, lwi, rwi);
        return 1U;
    }

    elapsed_s = elapsed_ms * 0.001f;
    left_torque = SweepTorque(elapsed_s, WHEEL_ID_SWEEP_LOW_HZ,
                              WHEEL_ID_SWEEP_HIGH_HZ);
    right_torque = SweepTorque(elapsed_s, WHEEL_ID_SWEEP_HIGH_HZ,
                               WHEEL_ID_SWEEP_LOW_HZ);
    *lwt = left_torque;
    *rwt = right_torque;
    left_current_command = ClipCurrent(-left_torque * WHEEL_ID_CURRENT_PER_NM);
    right_current_command = ClipCurrent(right_torque * WHEEL_ID_CURRENT_PER_NM);
    *lwi = left_current_command;
    *rwi = right_current_command;
    DJIMotorEnable(left_wheel);
    DJIMotorEnable(right_wheel);

    left_applied_torque = -left_current_command / WHEEL_ID_CURRENT_PER_NM;
    right_applied_torque = right_current_command / WHEEL_ID_CURRENT_PER_NM;

    g_wheel_id_live.time_ms = elapsed_ms;
    g_wheel_id_live.lwt_command_nm = left_torque;
    g_wheel_id_live.rwt_command_nm = right_torque;
    g_wheel_id_live.lwt_applied_nm = left_applied_torque;
    g_wheel_id_live.rwt_applied_nm = right_applied_torque;
    g_wheel_id_live.left_omega_rad_s =
        -left_wheel->measure.speed_aps / WHEEL_ID_MOTOR_REDUCTION * DEGREE_2_RAD;
    g_wheel_id_live.right_omega_rad_s =
        right_wheel->measure.speed_aps / WHEEL_ID_MOTOR_REDUCTION * DEGREE_2_RAD;
    g_wheel_id_live.sample_count++;

    if (elapsed_ms + WHEEL_ID_SAMPLE_PERIOD_MS >= WHEEL_ID_DURATION_MS)
    {
        g_wheel_id_live.state = WHEEL_ID_COMPLETE;
        StopWheels(left_wheel, right_wheel, lwt, rwt, lwi, rwi);
    }

    return 1U;
}
