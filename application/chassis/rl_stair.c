#include "rl_stair.h"
#include "rl_control.h"
#include "rl_policy_core.h"
#include "leg_const.hpp"

#include <math.h>
#include <string.h>

#define SAMPLE_MAX_GAP_MS 10u
#define ANCHOR_MAX_AGE_MS 250u
/* Keep the normal datum age. Only a strong one-wheel event, with braking
 * on the edge and a still-consistent lower-floor estimate, gets holdover. */
#define IMPACT_ANCHOR_HOLDOVER_MS 800u
#define IMPACT_ANCHOR_RESIDUAL_M 0.035f
#define ANCHOR_HOLDOVER_DROP_MPS 1.0f
#define ROLLING_FLOOR_MS 30u
#define WHEEL_SHOCK_WINDOW_MS 25u
#define LOW_SPEED_CMD_MAX_MPS 1.50f
#define STAGED_IMPACT_MIN_DECEL_MPS2 2.0f
#define STAGED_IMPACT_MIN_ASYMMETRY_MPS 0.30f
#define APPROACH_BRAKE_WINDOW_MS 75u
#define APPROACH_BRAKE_MIN_WHEEL_MPS 0.60f
#define APPROACH_BRAKE_DECEL_MPS2 6.0f
#define ROBOT_WEIGHT_N ((M_B + 2.0f * (M_L + M_W)) * G)
/* After upper support starts, hard forward braking with fast body tilt can
 * load the legs through the riser or chassis without supporting both wheels. */
#define SUPPORT_SHOCK_DECEL_MPS2 (2.0f * G)
#define SUPPORT_SHOCK_TILT_RAD_S 0.60f
#define SUPPORT_RESUME_ACCEL_MPS2 (0.50f * G)

int RLStairBuildObservation(const RLMotion31Snapshot *s, float o[31])
{
    if (RLMotion31ValidateSnapshot(s) != 0) return -1;
    const float command[3] = {0.0f, 0.0f, RL_STAIR_GOAL_M};
    return RLPolicyEncode(s->gyro_model_rad_s, s->gravity_model, s->joint_position_rad,
                          s->joint_velocity_rad_s, s->previous_target, command, 1u, 0u, o);
}

void RLStairProjectAcceleration(const float q[4], const float a[3], float *up, float *forward)
{
    const float ww=q[0]*q[0], xx=q[1]*q[1], yy=q[2]*q[2], zz=q[3]*q[3];
    const float norm2=ww+xx+yy+zz;
    if (!isfinite(norm2) || fabsf(norm2-1.0f)>0.02f ||
        !isfinite(a[0]) || !isfinite(a[1]) || !isfinite(a[2])) {
        *up=*forward=NAN;
        return;
    }
    /* World up expressed in INS axes: row Z of BodyFrameToEarthFrame.
       INS -Y is chassis forward; use the same up vector to remove gravity. */
    const float inv=1.0f/norm2;
    const float ux=2.0f*(q[1]*q[3]-q[0]*q[2])*inv;
    const float uy=2.0f*(q[2]*q[3]+q[0]*q[1])*inv;
    const float uz=(ww-xx-yy+zz)*inv;
    *up=ux*a[0]+uy*a[1]+uz*a[2]-G;
    *forward=G*uy-a[1];
}

float RLStairWheelLoad(float phi1, float phi4, float phi2, float phi3,
                       float tau1, float tau4, float pitch, float roll)
{
    /* Implicitly differentiate the two fixed lower-link lengths at the hub.
       The Jacobian maps joint rates to (rearward, downward) hub velocity. */
    const float det_link = sinf(phi3 - phi2);
    if (!isfinite(det_link) || fabsf(det_link) < 0.08f) return NAN;
    const float k1 = L_1 * sinf(phi2 - phi1) / det_link;
    const float k4 = L_4 * sinf(phi3 - phi4) / det_link;
    const float jx1 = sinf(phi3) * k1, jy1 = -cosf(phi3) * k1;
    const float jx4 = -sinf(phi2) * k4, jy4 = cosf(phi2) * k4;
    const float det = jx1 * jy4 - jx4 * jy1;
    if (!isfinite(det) || fabsf(det) < 0.001f) return NAN;
    /* J^T f = tau; projection of downwards push estimates upwards reaction. */
    const float fx = (jy4 * tau1 - jy1 * tau4) / det;
    const float fy = (jx1 * tau4 - jx4 * tau1) / det;
    return (-sinf(pitch) * fx + cosf(pitch) * fy) * cosf(roll);
}

static int known_pose(const RLStairSample *s)
{
    return isfinite(s->pitch) && isfinite(s->roll) && isfinite(s->pitch_rate) &&
           isfinite(s->roll_rate) && isfinite(s->omega_squared) && isfinite(s->accel_up) &&
           isfinite(s->accel_forward) &&
           isfinite(s->swing[0]) && isfinite(s->swing[1]) &&
           isfinite(s->wheel_to_root_m[0]) && isfinite(s->wheel_to_root_m[1]);
}

uint32_t RLStairEntrySampleUnmet(const RLStairHandoff *h, const RLStairSample *s)
{
    uint32_t unmet = 0u;
    if (!s->feedback_fresh) unmet |= RL_STAIR_ENTRY_FEEDBACK;
    if (!known_pose(s)) unmet |= RL_STAIR_ENTRY_POSE;
    if (h->have_sample && s->imu_sequence == h->imu_sequence) unmet |= RL_STAIR_ENTRY_IMU_NEW;
    return unmet;
}

static int load_known(const RLStairSample *s)
{
    return isfinite(s->wheel_up_estimate_n[0]) && isfinite(s->wheel_up_estimate_n[1]);
}

static int loaded(const RLStairSample *s)
{
    return load_known(s) &&
           s->wheel_up_estimate_n[0] >= 2.0f && s->wheel_up_estimate_n[1] >= 2.0f &&
           s->wheel_up_estimate_n[0] + s->wheel_up_estimate_n[1] >= 0.60f * ROBOT_WEIGHT_N;
}

/* The return handoff may tolerate a lower total load than the floor datum. */
static int return_loaded(const RLStairSample *s)
{
    return load_known(s) &&
           s->wheel_up_estimate_n[0] >= 2.0f && s->wheel_up_estimate_n[1] >= 2.0f &&
           s->wheel_up_estimate_n[0] + s->wheel_up_estimate_n[1] >= 0.50f * ROBOT_WEIGHT_N;
}

static int upright(const RLStairSample *s)
{
    return fabsf(s->pitch) <= 5.0f * DEG_2_RAD && fabsf(s->roll) <= 5.0f * DEG_2_RAD;
}

static int level(const RLStairSample *s)
{
    return upright(s) && s->omega_squared <= 0.35f * 0.35f;
}

static int approach_upright(const RLStairSample *s)
{
    /* Turning about vertical does not disturb an upright support datum. */
    return upright(s) &&
           s->pitch_rate*s->pitch_rate + s->roll_rate*s->roll_rate <= 0.35f*0.35f;
}

static int rolling_floor(const RLStairSample *s, const RLStairHandoff *h, float height)
{
    const float a=s->wheel_forward_mps[0], b=s->wheel_forward_mps[1];
    /* Wheel-to-root heights are already projected using pitch and roll.
       A small steady lean can still give a valid horizontal floor datum.
       Never learn the datum from a braking or one-sided contact transient. */
    return !h->have_approach_brake && !h->wheel_shock_mask && loaded(s) &&
           fabsf(s->pitch) <= .16f && fabsf(s->roll) <= .13f &&
           s->pitch_rate*s->pitch_rate + s->roll_rate*s->roll_rate <= .75f*.75f &&
           height > .30f && height < .46f &&
           fabsf(s->wheel_to_root_m[0] - s->wheel_to_root_m[1]) <= .045f &&
           fabsf(s->accel_up) <= 1.50f && fabsf(s->accel_forward) <= 3.0f &&
           s->vx_estimate >= .60f && a >= .55f && b >= .55f && fabsf(a-b) <= .60f &&
           fabsf(.5f*(a+b) - s->vx_estimate) <= .60f;
}

static int impact(const RLStairSample *s)
{
    const float rear = fmaxf(s->swing[0], s->swing[1]);
    return s->pitch > 6.0f * DEG_2_RAD && rear > 14.0f * DEG_2_RAD &&
           (s->pitch_rate > 10.0f * DEG_2_RAD ||
            (isfinite(s->vx_estimate) && s->vx_cmd - s->vx_estimate > 0.20f) ||
            s->pitch > 12.0f * DEG_2_RAD || rear > 20.0f * DEG_2_RAD);
}

static int forward_brake_recent(RLStairHandoff *h, const RLStairSample *s)
{
    const uint32_t dt_ms = s->tick_ms - h->last_sample_tick;
    if (!h->have_sample || !dt_ms || dt_ms > SAMPLE_MAX_GAP_MS) {
        h->have_approach_brake = 0u;
        return 0;
    }
    /* Pitch and rear swing alone also occur while rocking forward at launch.
       Require evidence that an already forward-moving wheel was braked. */
    if (s->accel_forward <= -APPROACH_BRAKE_DECEL_MPS2 &&
        h->wheel_speed_last[0] >= APPROACH_BRAKE_MIN_WHEEL_MPS &&
        h->wheel_speed_last[1] >= APPROACH_BRAKE_MIN_WHEEL_MPS) {
        h->approach_brake_tick = s->tick_ms;
        h->have_approach_brake = 1u;
    }
    if ((uint32_t)(s->tick_ms - h->approach_brake_tick) > APPROACH_BRAKE_WINDOW_MS)
        h->have_approach_brake = 0u;
    return h->have_approach_brake;
}

enum { QUICK_IMPACT = 1u, QUICK_IMPACT_STRONG = 2u };

static int quick_impact(RLStairHandoff *h, const RLStairSample *s, int braked,
                        uint32_t *first, uint32_t *first_strong)
{
    const uint32_t now = s->tick_ms;
    const uint32_t dt_ms = now-h->last_sample_tick;
    if (!h->have_sample || dt_ms == 0u || dt_ms > SAMPLE_MAX_GAP_MS) {
        h->wheel_shock_mask = 0u;
        h->quick_unmet[0] = h->quick_unmet[1] = 0u;
        memset(h->shock_normal_unmet,0,sizeof(h->shock_normal_unmet));
        memset(h->shock_braked_unmet,0,sizeof(h->shock_braked_unmet));
        memset(h->shock_staged_unmet,0,sizeof(h->shock_staged_unmet));
        memset(h->shock_strong_unmet,0,sizeof(h->shock_strong_unmet));
        return 0;
    }
    /* A wheel's circumferential speed collapses before large body tilt. Use
       it only on an established straight approach, with independent pitch
       rate and rearward movement of that same leg as corroboration. */
    const int aligned = fabsf(h->wheel_speed_last[0] - h->wheel_speed_last[1]) <= 0.45f;
    int found = 0;
    for (unsigned i=0; i<2; ++i) {
        const unsigned bit = 1u << i;
        /* Bits 2–3 await IMU corroboration; bits 4–5 witness strong unilateral braking. */
        const unsigned staged_bit = bit << 2u, strong_bit = bit << 4u;
        const float drop = h->wheel_speed_last[i] - s->wheel_forward_mps[i];
        const int coincident_brake = s->accel_forward <= -APPROACH_BRAKE_DECEL_MPS2;
        const int shock = (h->wheel_speed_last[i] >= 1.0f && drop >= 0.60f) ||
                          (coincident_brake && h->wheel_speed_last[i] >= 0.85f && drop >= 0.40f);
        const unsigned other = 1u-i;
        const float other_drop = h->wheel_speed_last[other] - s->wheel_forward_mps[other];
        const int one_wheel = drop-other_drop >= STAGED_IMPACT_MIN_ASYMMETRY_MPS &&
                              s->wheel_forward_mps[other] >= APPROACH_BRAKE_MIN_WHEEL_MPS;
        const int strong = h->wheel_speed_last[i] >= 1.0f &&
                           drop >= ANCHOR_HOLDOVER_DROP_MPS && coincident_brake && one_wheel;
        /* At low speed the wheel can edge first, then the IMU crosses the
           braking gate one packet later, after that wheel is already slow. */
        const int staged = s->vx_cmd <= LOW_SPEED_CMD_MAX_MPS &&
            h->wheel_speed_last[i] >= 1.0f && drop >= 0.40f &&
            one_wheel && s->accel_forward <= -STAGED_IMPACT_MIN_DECEL_MPS2;
        const uint32_t asym = (!(drop-other_drop >= STAGED_IMPACT_MIN_ASYMMETRY_MPS) ? RL_STAIR_SHOCK_ASYMMETRY : 0u) |
            (!(s->wheel_forward_mps[other] >= APPROACH_BRAKE_MIN_WHEEL_MPS) ? RL_STAIR_SHOCK_OTHER_SPEED : 0u);
        h->shock_normal_unmet[i] = (!(h->wheel_speed_last[i] >= 1.0f) ? RL_STAIR_SHOCK_PREVIOUS_SPEED : 0u) |
            (!(drop >= 0.60f) ? RL_STAIR_SHOCK_DROP : 0u);
        h->shock_braked_unmet[i] = (!(h->wheel_speed_last[i] >= 0.85f) ? RL_STAIR_SHOCK_PREVIOUS_SPEED : 0u) |
            (!(drop >= 0.40f) ? RL_STAIR_SHOCK_DROP : 0u) | (!coincident_brake ? RL_STAIR_SHOCK_BRAKE : 0u);
        h->shock_staged_unmet[i] = (!(h->wheel_speed_last[i] >= 1.0f) ? RL_STAIR_SHOCK_PREVIOUS_SPEED : 0u) |
            (!(drop >= 0.40f) ? RL_STAIR_SHOCK_DROP : 0u) | asym |
            (!(s->accel_forward <= -STAGED_IMPACT_MIN_DECEL_MPS2) ? RL_STAIR_SHOCK_BRAKE : 0u) |
            (!(s->vx_cmd <= LOW_SPEED_CMD_MAX_MPS) ? RL_STAIR_SHOCK_COMMAND : 0u);
        h->shock_strong_unmet[i] = (!(h->wheel_speed_last[i] >= 1.0f) ? RL_STAIR_SHOCK_PREVIOUS_SPEED : 0u) |
            (!(drop >= ANCHOR_HOLDOVER_DROP_MPS) ? RL_STAIR_SHOCK_DROP : 0u) | asym |
            (!coincident_brake ? RL_STAIR_SHOCK_BRAKE : 0u);
        if ((uint32_t)(now-h->shock_tick[i]) > WHEEL_SHOCK_WINDOW_MS)
            h->wheel_shock_mask &= (uint8_t)~(bit|staged_bit|strong_bit);
        const int can_latch = !(h->wheel_shock_mask & bit) ||
                              (shock && (h->wheel_shock_mask & staged_bit));
        if (can_latch && aligned && isfinite(s->wheel_forward_mps[i]) && (shock || staged)) {
            h->wheel_shock_mask &= (uint8_t)~(staged_bit|strong_bit);
            h->wheel_shock_mask |= (uint8_t)(bit | (shock ? 0u : staged_bit) | (strong ? strong_bit : 0u));
            h->shock_tick[i] = now;
            h->swing_at_shock[i] = h->swing_last[i];
        }
        const float rear_delta = braked && s->pitch_rate >= 0.50f ? 0.012f : 0.018f;
        const int corroborated = !(h->wheel_shock_mask & staged_bit) ||
            (braked && (uint32_t)(h->approach_brake_tick-h->shock_tick[i]) <= WHEEL_SHOCK_WINDOW_MS);
        uint32_t unmet = 0u;
        if (!aligned) unmet |= RL_STAIR_QUICK_ALIGNMENT;
        if (!isfinite(s->wheel_forward_mps[i])) unmet |= RL_STAIR_QUICK_WHEEL_FINITE;
        if (!(shock || staged)) unmet |= RL_STAIR_QUICK_SHOCK;
        if (!(h->wheel_shock_mask & bit)) unmet |= RL_STAIR_QUICK_LATCH;
        if (!corroborated) unmet |= RL_STAIR_QUICK_CORROBORATION;
        if (!(s->pitch_rate >= 0.30f)) unmet |= RL_STAIR_QUICK_PITCH_RATE;
        if (!(fabsf(s->roll) <= 0.12f)) unmet |= RL_STAIR_QUICK_ROLL;
        if (!(s->pitch >= -0.14f)) unmet |= RL_STAIR_QUICK_PITCH;
        if (!(s->vx_estimate >= 0.60f)) unmet |= RL_STAIR_QUICK_SPEED;
        if (!(s->swing[i] >= 0.04f)) unmet |= RL_STAIR_QUICK_SWING;
        if (!(s->swing[i] - h->swing_at_shock[i] >= rear_delta)) unmet |= RL_STAIR_QUICK_SWING_DELTA;
        h->quick_unmet[i] = unmet;
        if ((h->wheel_shock_mask & bit) && corroborated && s->pitch_rate >= 0.30f &&
            fabsf(s->roll) <= 0.12f && s->pitch >= -0.14f &&
            s->vx_estimate >= 0.60f && s->swing[i] >= 0.04f &&
            s->swing[i] - h->swing_at_shock[i] >= rear_delta) {
            if (!(found & QUICK_IMPACT) || (uint32_t)(now-h->shock_tick[i]) > (uint32_t)(now-*first))
                *first = h->shock_tick[i];
            found |= QUICK_IMPACT;
            if ((h->wheel_shock_mask & strong_bit) && braked &&
                (uint32_t)(h->approach_brake_tick-h->shock_tick[i]) <= WHEEL_SHOCK_WINDOW_MS) {
                if (!(found & QUICK_IMPACT_STRONG) ||
                    (uint32_t)(now-h->shock_tick[i]) > (uint32_t)(now-*first_strong))
                    *first_strong = h->shock_tick[i];
                found |= QUICK_IMPACT_STRONG;
            }
        }
    }
    return found;
}

static int credible_approach_holdover(const RLStairHandoff *h, const RLStairSample *s)
{
    /* Do not re-anchor from an impact or relax Motion's virtual-leg gate.
       Retain a recent prior datum only if both projected wheel heights
       still agree with its lower floor and both legs are admissible. */
    if (!h->have_anchor || (uint32_t)(s->tick_ms-h->anchor_tick) > IMPACT_ANCHOR_HOLDOVER_MS)
        return 0;
    for (unsigned i=0;i<2;++i)
        if (!(fabsf(h->tread_estimate_m[i]) <= IMPACT_ANCHOR_RESIDUAL_M &&
              fabsf(s->wheel_to_root_m[i]-RL_STAIR_APPROACH_M) <= RL_STAIR_APPROACH_TOL_M &&
              fabsf(s->swing[i]) <= RL_CONTROL_MOTION_SWING_LIMIT_RAD))
            return 0;
    return 1;
}

static int on_tread(const RLStairHandoff *h)
{
    return h->have_anchor;
}

static int raised_for_motion(const RLStairSample *s)
{
    /* Motion can recover residual body motion once it has two loaded wheels
       and usable standing height. Keep its existing virtual-leg eligibility
       so a transfer will not immediately fall out of RL into LQR. */
    const float body_m = 0.5f*(s->wheel_to_root_m[0]+s->wheel_to_root_m[1]);
    return body_m >= RL_STAIR_RETURN_MIN_BODY_M &&
           fabsf(s->swing[0]) <= RL_CONTROL_MOTION_SWING_LIMIT_RAD &&
           fabsf(s->swing[1]) <= RL_CONTROL_MOTION_SWING_LIMIT_RAD;
}

RLStairReturnCode RLStairGetReturnCode(const RLStairHandoff *h, const RLStairSample *s)
{
    if (!h || !s || !RLStairEngaged(h)) return RL_STAIR_RETURN_INACTIVE;
    if (!h->stair_adopted) return RL_STAIR_RETURN_NO_ADOPTION;
    if (!h->have_anchor) return RL_STAIR_RETURN_NO_ANCHOR;
    if (!load_known(s)) return RL_STAIR_RETURN_LOAD_INVALID;
    if (s->wheel_up_estimate_n[0] < 2.0f) return RL_STAIR_RETURN_LEFT_LOAD;
    if (s->wheel_up_estimate_n[1] < 2.0f) return RL_STAIR_RETURN_RIGHT_LOAD;
    if (s->wheel_up_estimate_n[0] + s->wheel_up_estimate_n[1] < 0.50f * ROBOT_WEIGHT_N) return RL_STAIR_RETURN_TOTAL_LOAD;
    if (!(0.5f * (s->wheel_to_root_m[0] + s->wheel_to_root_m[1]) >= RL_STAIR_RETURN_MIN_BODY_M)) return RL_STAIR_RETURN_BODY_HEIGHT;
    if (!(fabsf(s->swing[0]) <= RL_CONTROL_MOTION_SWING_LIMIT_RAD)) return RL_STAIR_RETURN_LEFT_SWING;
    if (!(fabsf(s->swing[1]) <= RL_CONTROL_MOTION_SWING_LIMIT_RAD)) return RL_STAIR_RETURN_RIGHT_SWING;
    if (h->support_suspended) return RL_STAIR_RETURN_SUPPORT_SUSPENDED;
    if (h->support.loaded_ms < RL_STAIR_SUPPORT_MIN_MS) return RL_STAIR_RETURN_SUPPORT_TIME;
    return RL_STAIR_RETURN_READY;
}

static void clear_support(RLStairSupportWindow *w)
{
    /* Only the live spans are read. Avoid touching the whole ring on reset. */
    w->duration_ms = w->loaded_ms = w->gap_ms = 0u;
    w->head = w->count = w->started = w->last_loaded = 0u;
}

static int support_feedback_usable(RLStairHandoff *h, const RLStairSample *s)
{
    const float tilt_squared=s->pitch_rate*s->pitch_rate+s->roll_rate*s->roll_rate;
    const float tilt_limit=SUPPORT_SHOCK_TILT_RAD_S*SUPPORT_SHOCK_TILT_RAD_S;
    if (h->stair_adopted && (h->support.started || on_tread(h) || h->support_suspended) &&
        s->accel_forward <= -SUPPORT_SHOCK_DECEL_MPS2 && tilt_squared >= tilt_limit) {
        if (!h->support_suspended) h->support_shock_tick=s->tick_ms;
        h->support_suspended=1u;
        clear_support(&h->support);
    } else if (h->support_suspended && tilt_squared < tilt_limit &&
               fabsf(s->accel_forward) <= SUPPORT_RESUME_ACCEL_MPS2) {
        /* The next usable sample starts a new history; never reuse pre-impact load. */
        h->support_suspended=0u;
    }
    return !h->support_suspended;
}

static void trim_support(RLStairSupportWindow *w, unsigned excess_ms)
{
    while (excess_ms) {
        RLStairSupportSpan *span = &w->spans[w->head];
        const unsigned drop = excess_ms < span->duration_ms ? excess_ms : span->duration_ms;
        w->duration_ms -= drop;
        if (span->loaded) w->loaded_ms -= drop;
        excess_ms -= drop;
        span->duration_ms -= drop;
        if (!span->duration_ms) {
            w->head = (w->head+1u) % RL_STAIR_SUPPORT_SPANS;
            --w->count;
        }
    }
}

static int support_confirmed(RLStairHandoff *h, const RLStairSample *s, unsigned dt_ms)
{
    RLStairSupportWindow *w = &h->support;
    if (!h->stair_adopted || !load_known(s)) {
        clear_support(w);
        return 0;
    }
    /* Only a tread/load estimate in a Motion-receivable pose opens a
       credited span. This is causal feedback, not true wheel contact. */
    const int load_now = on_tread(h) && return_loaded(s) && raised_for_motion(s);
    if (!dt_ms || dt_ms > SAMPLE_MAX_GAP_MS) clear_support(w);
    if (!w->started) {
        w->started = w->last_loaded = (uint8_t)load_now;
        return 0;
    }

    w->gap_ms = load_now || w->last_loaded ? 0u : w->gap_ms+dt_ms;
    const unsigned duration = w->duration_ms+dt_ms;
    if (duration > RL_STAIR_SUPPORT_WINDOW_MS)
        trim_support(w,duration-RL_STAIR_SUPPORT_WINDOW_MS);
    if (w->count == RL_STAIR_SUPPORT_SPANS) {
        /* A schedule without capacity for the full history cannot certify it. */
        clear_support(w);
        w->started = w->last_loaded = (uint8_t)load_now;
        return 0;
    }
    /* Credit time from the sample that opened the interval. A recovered
       wheel must not retroactively earn the preceding unloaded interval. */
    const unsigned tail = (w->head+w->count) % RL_STAIR_SUPPORT_SPANS;
    w->spans[tail] = (RLStairSupportSpan){.duration_ms=(uint8_t)dt_ms,.loaded=w->last_loaded};
    ++w->count;
    w->duration_ms += dt_ms;
    if (w->last_loaded) w->loaded_ms += dt_ms;
    w->last_loaded = (uint8_t)load_now;
    return load_now && w->loaded_ms >= RL_STAIR_SUPPORT_MIN_MS;
}

static void sample_height(RLStairHandoff *h, const RLStairSample *s, int support_usable)
{
    const uint32_t dt_ms = s->tick_ms - h->last_sample_tick;
    const int contiguous = h->have_sample && dt_ms > 0u && dt_ms <= SAMPLE_MAX_GAP_MS;
    const float dt = (float)dt_ms * 0.001f;
    if (!contiguous) {
        h->condition = 0u;
        if (!RLStairEngaged(h)) h->have_anchor = 0u;
    }
    const float height = 0.5f * (s->wheel_to_root_m[0] + s->wheel_to_root_m[1]);
    const int bilateral = support_usable && RLStairEngaged(h) && level(s) && loaded(s) &&
        fabsf(s->accel_up-h->bias) <= 1.0f && fabsf(height-RL_STAIR_GOAL_M) <= 0.04f &&
        fabsf(s->wheel_to_root_m[0]-s->wheel_to_root_m[1]) <= 0.04f;
    if (contiguous && !RLStairEngaged(h) && rolling_floor(s,h,height)) {
        const unsigned dwell = h->rolling_floor_ms + dt_ms;
        h->rolling_floor_ms = (uint8_t)(dwell < ROLLING_FLOOR_MS ? dwell : ROLLING_FLOOR_MS);
    } else {
        h->rolling_floor_ms = 0u;
    }
    const int quiet = approach_upright(s) && loaded(s) && height > .30f &&
                      fabsf(s->accel_up) <= 1.0f;
    if (!RLStairEngaged(h) && !h->have_approach_brake && !h->wheel_shock_mask &&
        (quiet || h->rolling_floor_ms >= ROLLING_FLOOR_MS)) {
        const float innovation = height - h->height_last;
        const float sample_vz = (contiguous && h->have_anchor &&
                                 h->anchor_tick == h->last_sample_tick)
            ? innovation/dt : 0.0f;
        h->root_vz = 0.85f*h->root_vz + 0.15f*fminf(0.35f, fmaxf(-0.35f, sample_vz));
        h->root_m = height;
        /* A moving body can have real vertical acceleration. Learn IMU
           bias only from the original quiet posture. */
        if (quiet)
            h->bias = fminf(0.25f, fmaxf(-0.25f, 0.98f*h->bias + 0.02f*s->accel_up));
        h->anchor_tick = s->tick_ms;
        h->have_anchor = 1u;
    } else if (contiguous && h->have_anchor && bilateral && h->last_bilateral) {
        /* When both loaded hubs constrain the same plane, track changes in
           relative height without integrating IMU bias for the entire dwell. */
        const float dh = height-h->height_last;
        h->root_m += dh;
        h->root_vz = fminf(0.35f, fmaxf(-0.35f, dh/dt));
    } else if (contiguous && h->have_anchor) {
        const float a = 0.5f * (s->accel_up + h->accel_last) - h->bias;
        h->root_m += dt * (h->root_vz + 0.5f * dt * a);
        h->root_vz += dt * a;
    }
    h->accel_last = s->accel_up;
    h->height_last = height;
    h->last_bilateral = (uint8_t)bilateral;
    memcpy(h->wheel_speed_last,s->wheel_forward_mps,sizeof(h->wheel_speed_last));
    memcpy(h->swing_last,s->swing,sizeof(h->swing_last));
    h->last_sample_tick = s->tick_ms;
    h->imu_sequence = s->imu_sequence;
    h->have_sample = 1u;
    for (unsigned i=0; i<2; ++i) h->tread_estimate_m[i] = h->root_m - s->wheel_to_root_m[i];
}

static void diagnose_floor(RLStairHandoff *h, const RLStairSample *s)
{
    uint32_t common=0u, quiet=0u, rolling=0u;
    const float height=.5f*(s->wheel_to_root_m[0]+s->wheel_to_root_m[1]);
    const float rate=s->pitch_rate*s->pitch_rate+s->roll_rate*s->roll_rate;
    if (h->have_approach_brake) common|=RL_STAIR_FLOOR_BRAKE;
    if (h->wheel_shock_mask) common|=RL_STAIR_FLOOR_SHOCK;
    if (!(s->wheel_up_estimate_n[0]>=2.f)) common|=RL_STAIR_FLOOR_LEFT_LOAD;
    if (!(s->wheel_up_estimate_n[1]>=2.f)) common|=RL_STAIR_FLOOR_RIGHT_LOAD;
    if (!load_known(s) || !(s->wheel_up_estimate_n[0]+s->wheel_up_estimate_n[1]>=.60f*ROBOT_WEIGHT_N)) common|=RL_STAIR_FLOOR_TOTAL_LOAD;
    if (!(height>.30f)) common|=RL_STAIR_FLOOR_HEIGHT_MIN;
    quiet=rolling=common;
    if (!(fabsf(s->pitch)<=5.f*DEG_2_RAD)) quiet|=RL_STAIR_FLOOR_PITCH;
    if (!(fabsf(s->roll)<=5.f*DEG_2_RAD)) quiet|=RL_STAIR_FLOOR_ROLL;
    if (!(rate<=.35f*.35f)) quiet|=RL_STAIR_FLOOR_RATE;
    if (!(fabsf(s->accel_up)<=1.f)) quiet|=RL_STAIR_FLOOR_ACCEL_UP;
    if (!(fabsf(s->pitch)<=.16f)) rolling|=RL_STAIR_FLOOR_PITCH;
    if (!(fabsf(s->roll)<=.13f)) rolling|=RL_STAIR_FLOOR_ROLL;
    if (!(rate<=.75f*.75f)) rolling|=RL_STAIR_FLOOR_RATE;
    if (!(height<.46f)) rolling|=RL_STAIR_FLOOR_HEIGHT_MAX;
    if (!(fabsf(s->wheel_to_root_m[0]-s->wheel_to_root_m[1])<=.045f)) rolling|=RL_STAIR_FLOOR_HEIGHT_DIFF;
    if (!(fabsf(s->accel_up)<=1.50f)) rolling|=RL_STAIR_FLOOR_ACCEL_UP;
    if (!(fabsf(s->accel_forward)<=3.f)) rolling|=RL_STAIR_FLOOR_ACCEL_FORWARD;
    if (!(s->vx_estimate>=.60f)) rolling|=RL_STAIR_FLOOR_SPEED;
    if (!(s->wheel_forward_mps[0]>=.55f)) rolling|=RL_STAIR_FLOOR_LEFT_SPEED;
    if (!(s->wheel_forward_mps[1]>=.55f)) rolling|=RL_STAIR_FLOOR_RIGHT_SPEED;
    if (!(fabsf(s->wheel_forward_mps[0]-s->wheel_forward_mps[1])<=.60f)) rolling|=RL_STAIR_FLOOR_SPEED_DIFF;
    if (!(fabsf(.5f*(s->wheel_forward_mps[0]+s->wheel_forward_mps[1])-s->vx_estimate)<=.60f)) rolling|=RL_STAIR_FLOOR_SPEED_AGREEMENT;
    h->floor_quiet_unmet=quiet;
    h->floor_rolling_unmet=rolling;
}

static int condition_for(RLStairHandoff *h, uint32_t now, int value, uint32_t hold)
{
    if (!value) {
        h->condition = 0u;
        return 0;
    }
    if (!h->condition) {
        h->condition_tick = now;
        h->condition = 1u;
    }
    return (uint32_t)(now - h->condition_tick) >= hold;
}

void RLStairStop(RLStairHandoff *h, RLStairFault fault)
{
    h->fault = fault;
    h->phase = RL_STAIR_STOPPED;
}

void RLStairReset(RLStairHandoff *h)
{
    memset(h, 0, sizeof(*h));
}

static void forget_approach(RLStairHandoff *h)
{
    h->condition = h->have_sample = h->have_anchor = h->wheel_shock_mask = h->last_bilateral = 0u;
    h->support_suspended=0u;
    h->have_approach_brake=0u;
    h->rolling_floor_ms=0u;
    h->root_vz = h->bias = 0.0f;
}

void RLStairUpdate(RLStairHandoff *h, const RLStairSample *s)
{
    if (h->phase == RL_STAIR_STOPPED) return;

    const uint32_t now = s->tick_ms;
    if (RLStairEngaged(h)) {
        if ((uint32_t)(now - h->impact_tick) >= RL_STAIR_TIMEOUT_MS) {
            RLStairStop(h, RL_STAIR_TIMEOUT);
            return;
        }
        if (!s->link_fresh || !s->feedback_fresh || !known_pose(s) ||
            (uint32_t)(now - h->last_sample_tick) > SAMPLE_MAX_GAP_MS) {
            RLStairStop(h, RL_STAIR_STALE);
            return;
        }
        /* Wider than the transient poses in the Stair contract. */
        if (fabsf(s->pitch) > 0.90f || fabsf(s->roll) > 0.52f ||
            fabsf(s->swing[0]) > PI/2.0f || fabsf(s->swing[1]) > PI/2.0f) {
            RLStairStop(h, RL_STAIR_POSE);
            return;
        }
    } else if (!s->can_enter || !s->link_fresh || !s->feedback_fresh || !known_pose(s)) {
        h->detect_valid = 0u;
        forget_approach(h);
        return;
    }

    if (h->have_sample && s->imu_sequence == h->imu_sequence) {
        if (h->phase == RL_STAIR_IDLE) h->detect_valid = 0u;
        h->condition = h->wheel_shock_mask = 0u;
        h->have_approach_brake = 0u;
        h->rolling_floor_ms = 0u;
        clear_support(&h->support);
        if (h->phase == RL_STAIR_RETURN) {
            h->phase = RL_STAIR_ACTIVE;
            h->supported_tick = 0;
        }
        return;
    }

    const uint32_t sample_dt_ms = now-h->last_sample_tick;
    const int sample_contiguous = h->have_sample && sample_dt_ms > 0u && sample_dt_ms <= SAMPLE_MAX_GAP_MS;
    if (h->phase == RL_STAIR_IDLE) {
        h->brake_unmet = (!sample_contiguous ? RL_STAIR_BRAKE_INTERVAL : 0u) |
            (!(s->accel_forward <= -APPROACH_BRAKE_DECEL_MPS2) ? RL_STAIR_BRAKE_ACCEL : 0u) |
            (!(h->wheel_speed_last[0] >= APPROACH_BRAKE_MIN_WHEEL_MPS) ? RL_STAIR_BRAKE_LEFT_SPEED : 0u) |
            (!(h->wheel_speed_last[1] >= APPROACH_BRAKE_MIN_WHEEL_MPS) ? RL_STAIR_BRAKE_RIGHT_SPEED : 0u);
    }
    const int braked = h->phase == RL_STAIR_IDLE && forward_brake_recent(h, s);
    if (h->phase == RL_STAIR_IDLE && !braked) h->brake_unmet |= RL_STAIR_BRAKE_RECENT;
    uint32_t first_shock = now, first_strong = now;
    const int quick = h->phase == RL_STAIR_IDLE ? quick_impact(h,s,braked,&first_shock,&first_strong) : 0;
    const int support_usable=!RLStairEngaged(h) || support_feedback_usable(h,s);
    if (h->phase == RL_STAIR_IDLE) diagnose_floor(h,s);
    sample_height(h,s,support_usable);
    if (h->phase == RL_STAIR_IDLE) {
        if (h->rolling_floor_ms < ROLLING_FLOOR_MS) h->floor_rolling_unmet |= RL_STAIR_FLOOR_DURATION;
        const int arrived = h->have_anchor && (uint32_t)(now-h->anchor_tick) <= ANCHOR_MAX_AGE_MS;
        const int holdover = !arrived && (quick & QUICK_IMPACT_STRONG) &&
                             credible_approach_holdover(h,s);
        const int triggered = (arrived && quick) || holdover ||
            condition_for(h, now, arrived && braked && impact(s), RL_STAIR_IMPACT_MS);
        uint32_t unmet = 0u;
        const float rear = fmaxf(s->swing[0], s->swing[1]);
        h->impact_evidence_unmet =
            (!(s->pitch_rate > 10.0f * DEG_2_RAD) ? RL_STAIR_IMPACT_RATE : 0u) |
            (!(isfinite(s->vx_estimate) && s->vx_cmd-s->vx_estimate > 0.20f) ? RL_STAIR_IMPACT_SPEED_GAP : 0u) |
            (!(s->pitch > 12.0f * DEG_2_RAD) ? RL_STAIR_IMPACT_PITCH : 0u) |
            (!(rear > 20.0f * DEG_2_RAD) ? RL_STAIR_IMPACT_SWING : 0u);
        if (!h->have_anchor) unmet |= RL_STAIR_DETECT_ANCHOR;
        if (!arrived) unmet |= RL_STAIR_DETECT_ANCHOR_FRESH;
        if (!braked) unmet |= RL_STAIR_DETECT_BRAKE;
        if (!(s->pitch > 6.0f * DEG_2_RAD)) unmet |= RL_STAIR_DETECT_PITCH;
        if (!(rear > 14.0f * DEG_2_RAD)) unmet |= RL_STAIR_DETECT_REAR_SWING;
        if (!(s->pitch_rate > 10.0f * DEG_2_RAD ||
              (isfinite(s->vx_estimate) && s->vx_cmd-s->vx_estimate > 0.20f) ||
              s->pitch > 12.0f * DEG_2_RAD || rear > 20.0f * DEG_2_RAD))
            unmet |= RL_STAIR_DETECT_IMPACT_EVIDENCE;
        if (!h->condition || (uint32_t)(now-h->condition_tick) < RL_STAIR_IMPACT_MS)
            unmet |= RL_STAIR_DETECT_IMPACT_HOLD;
        if (!sample_contiguous) unmet |= RL_STAIR_DETECT_SAMPLE_INTERVAL;
        if (!(quick & QUICK_IMPACT_STRONG)) unmet |= RL_STAIR_DETECT_HOLDOVER_STRONG;
        if (!h->have_anchor || (uint32_t)(now-h->anchor_tick) > IMPACT_ANCHOR_HOLDOVER_MS)
            unmet |= RL_STAIR_DETECT_HOLDOVER_ANCHOR;
        for (unsigned i=0;i<2;++i) {
            h->holdover_unmet[i] =
                (!(fabsf(h->tread_estimate_m[i]) <= IMPACT_ANCHOR_RESIDUAL_M) ? RL_STAIR_HOLDOVER_RESIDUAL : 0u) |
                (!(fabsf(s->wheel_to_root_m[i]-RL_STAIR_APPROACH_M) <= RL_STAIR_APPROACH_TOL_M) ? RL_STAIR_HOLDOVER_HEIGHT : 0u) |
                (!(fabsf(s->swing[i]) <= RL_CONTROL_MOTION_SWING_LIMIT_RAD) ? RL_STAIR_HOLDOVER_SWING : 0u);
            if (h->holdover_unmet[i])
                unmet |= i ? RL_STAIR_DETECT_HOLDOVER_RIGHT : RL_STAIR_DETECT_HOLDOVER_LEFT;
        }
        h->detect_unmet = unmet;
        h->detect_tick_ms = now;
        h->detect_valid = 1u;
        if (triggered) {
            h->impact_start_tick = holdover ? first_strong : quick ? first_shock : h->condition_tick;
            h->impact_tick = now;
            h->stair_adopted_tick = h->supported_tick = h->motion_adopted_tick = 0u;
            h->support_shock_tick=0u;
            h->phase = RL_STAIR_ACTIVE;
            h->condition = 0u;
            clear_support(&h->support);
        }
    } else if (support_usable && support_confirmed(h,s,sample_dt_ms)) {
        if (h->phase == RL_STAIR_ACTIVE) {
            h->supported_tick = now;
            h->phase = RL_STAIR_RETURN;
        }
    } else if (h->phase == RL_STAIR_RETURN) {
        /* Recheck support and receiver eligibility before applying Motion.
           Recent load history stays available if the pose recovers. */
        h->phase = RL_STAIR_ACTIVE;
        h->supported_tick = 0u;
    }
}

void RLStairOnAdopt(RLStairHandoff *h, uint8_t actor, uint32_t now)
{
    if (h->phase == RL_STAIR_ACTIVE && actor == RL_ACTOR_STAIR && !h->stair_adopted) {
        h->stair_adopted_tick = now;
        h->stair_adopted = 1u;
    } else if (h->phase == RL_STAIR_RETURN && actor == RL_ACTOR_MOTION) {
        h->motion_adopted_tick = now;
        h->phase = RL_STAIR_IDLE;
        h->stair_adopted = 0u;
        /* The next step needs a new level, loaded datum on its approach.
           Keep this step's timestamps and support history for the debugger. */
        forget_approach(h);
    }
}
