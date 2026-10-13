#ifndef WHEEL_IDENTIFICATION_H
#define WHEEL_IDENTIFICATION_H

#include "stdint.h"
#include "dji_motor.h"
#include "DMmotor.h"

#define WHEEL_ID_START_DELAY_MS     3000U
#define WHEEL_ID_DURATION_MS        10000U
#define WHEEL_ID_SAMPLE_PERIOD_MS   1U
#define WHEEL_ID_SWEEP_AMPLITUDE_NM 1.0f
#define WHEEL_ID_SWEEP_LOW_HZ       1.0f
#define WHEEL_ID_SWEEP_HIGH_HZ      20.0f

typedef enum
{
    WHEEL_ID_WAITING = 0U,
    WHEEL_ID_RUNNING = 1U,
    WHEEL_ID_COMPLETE = 2U
} WheelIdentificationState_e;

typedef struct
{
    volatile uint32_t state;
    volatile uint32_t sample_count;
    volatile uint32_t start_tick_ms;
    volatile uint32_t time_ms;
    volatile uint32_t overrun_count;
    volatile float lwt_command_nm;
    volatile float rwt_command_nm;
    volatile float lwt_applied_nm;
    volatile float rwt_applied_nm;
    volatile float left_omega_rad_s;
    volatile float right_omega_rad_s;
} WheelIdentificationLive_s;

/* Ozone samples these live fields directly; the firmware stores no sample array. */
extern volatile WheelIdentificationLive_s g_wheel_id_live;

/* Returns nonzero because this firmware branch runs only the wheel test. */
uint8_t WheelIdentificationTask(DJIMotorInstance *left_wheel,
                                DJIMotorInstance *right_wheel,
                                DMMotorInstance *hip_motors[4],
                                float *lwt, float *rwt,
                                float *lwi, float *rwi);

#endif
