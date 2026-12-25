#include "rl_recover.h"
#include <math.h>

static float clamp(float v, float lo, float hi) { return fminf(fmaxf(v, lo), hi); }

int RLRecoverReady(RLRecoverHandoff *s, uint32_t now, int valid, float left, float right)
{
    if (!s) return 0;
    if (!valid || !isfinite(left) || !isfinite(right) ||
        fabsf(left) >= .5f || fabsf(right) >= .5f) {
        s->timing = 0u;
        return 0;
    }
    if (!s->timing) { s->timing = 1u; s->stable_since = now; return 0; }
    return (uint32_t)(now - s->stable_since) >= 100u;
}

int RLRecoverObservation(const RLMotion31Snapshot *s, float o[31])
{
    if (!s || !o) return -1;
    for (unsigned i=0;i<3u;++i) {
        if (!isfinite(s->gyro_model_rad_s[i]) || !isfinite(s->gravity_model[i])) return -1;
        o[i]=.25f*s->gyro_model_rad_s[i]; o[3u+i]=s->gravity_model[i];
    }
    for (unsigned i=0;i<4u;++i) {
        if (!isfinite(s->joint_position_rad[i])) return -1;
        const float limit=(i==0u || i==2u)?3.1f:2.6f;
        o[6u+i]=clamp(s->joint_position_rad[i],-limit,limit)/1.5f;
    }
    for (unsigned i=0;i<6u;++i) {
        if (!isfinite(s->joint_velocity_rad_s[i]) || !isfinite(s->previous_target[i])) return -1;
        o[10u+i]=.05f*s->joint_velocity_rad_s[i];
    }
    o[16]=s->previous_target[0]/1.5f; o[17]=s->previous_target[1]/1.5f;
    o[18]=s->previous_target[3]/1.5f; o[19]=s->previous_target[4]/1.5f;
    o[20]=s->previous_target[2]/100.f; o[21]=s->previous_target[5]/100.f;
    o[22]=0.f; o[23]=0.f; o[24]=.34f/.5f;
    o[25]=0.f; o[26]=1.f; o[27]=0.f; o[28]=1.f; o[29]=0.f; o[30]=0.f;
    return 0;
}

int RLRecoverDecode(const float action[6], float target[6])
{
    if (!action || !target) return -1;
    for (unsigned i=0;i<6u;++i) {
        if (!isfinite(action[i])) return -1;
        target[i]=clamp(action[i],-1.f,1.f)*((i==2u || i==5u)?100.f:1.5f);
    }
    return 0;
}

int RLRecoverPd(const RLMotion31Snapshot *s, const float target[6], float requested[6], float limited[6])
{
    if (!s || !target || !requested || !limited) return -1;
    for (unsigned i=0;i<6u;++i) {
        if (!isfinite(target[i]) || !isfinite(s->joint_velocity_rad_s[i])) return -1;
        const int wheel=(i==2u || i==5u);
        const unsigned j=i<2u?i:i-1u;
        if (!wheel && !isfinite(s->joint_position_rad[j])) return -1;
        requested[i]=wheel ? target[i]-s->joint_velocity_rad_s[i] :
            60.f*(target[i]-s->joint_position_rad[j])-2.f*s->joint_velocity_rad_s[i];
        if (!isfinite(requested[i])) return -1;
        const float limit=wheel?5.5f:40.f;
        limited[i]=clamp(requested[i],-limit,limit);
    }
    return 0;
}
