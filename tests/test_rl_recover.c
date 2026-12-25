#include "rl_recover.h"
#include "rl_control.h"
#include <assert.h>
#include <math.h>
#include <string.h>
int main(void)
{
    RLRecoverHandoff h={0};
    assert(!RLRecoverReady(&h,100,1,.49f,-.49f));
    assert(!RLRecoverReady(&h,199,1,.49f,-.49f));
    assert(RLRecoverReady(&h,200,1,.49f,-.49f));
    assert(!RLRecoverReady(&h,201,1,.5f,0.f));
    assert(!RLRecoverReady(&h,202,0,0.f,0.f));
    assert(!RLRecoverReady(&h,203,1,0.f,0.f));
    assert(!RLRecoverReady(&h,302,1,0.f,0.f));
    assert(RLRecoverReady(&h,303,1,0.f,0.f));
    RLMotion31Snapshot s={0}; float o[31],a[6]={2,-2,.5f,0,0,-.5f},t[6],p[6],l[6];
    assert(!RLRecoverObservation(&s,o));
    assert(o[25]==0 && o[26]==1 && o[22]==0 && o[23]==0);
    assert(!RLRecoverDecode(a,t));
    assert(t[0]==1.5f && t[1]==-1.5f && t[2]==50.f && t[5]==-50.f);
    assert(!RLRecoverPd(&s,t,p,l));
    assert(p[0]==90.f && l[0]==40.f && l[2]==5.5f);
    s.joint_position_rad[0]=NAN;
    assert(RLRecoverObservation(&s,o)!=0);
    s.joint_position_rad[0]=0.f;
    s.gravity_model[1]=-1.f; s.previous_target_valid=1; s.command_height_m=.28f;
    RLControlState state={.ramp_completed=1,.timing=1,.ready=1,
                          .requested_actor=RL_ACTOR_RECOVER,.epoch=4};
    RLShadowSnapshot current={.tick_ms=100,.feedback_valid_mask=0x3f,.imu_update_sequence=1};
    current.motion=s;
    current.leg_length_m[0]=current.leg_length_m[1]=.2f;
    RLShadowCommand cmd={.valid=1,.actor=RL_ACTOR_RECOVER,.control_epoch=4,
                         .snapshot_sequence=1,.snapshot_tick_ms=100,.output_tick_ms=100,
                         .previous_source=RL_PREVIOUS_INIT_PROXY};
    assert(!RLRecoverObservation(&s,cmd.preview.observation));
    assert(!RLRecoverDecode(cmd.action,cmd.preview.target));
    RLControlFrame frame;
    assert(!RLControlExecute(&state,100,1,&current,&cmd,&frame));
    assert(state.active && state.actor==RL_ACTOR_RECOVER);
    assert(RLControlSelectActor(&state,RL_ACTOR_MOTION));
    current.tick_ms=105;
    assert(!RLControlExecute(&state,105,1,&current,&cmd,&frame));
    assert(state.actor==RL_ACTOR_RECOVER); /* Old packet cannot cause handoff. */
    cmd.actor=RL_ACTOR_MOTION; cmd.control_epoch=state.epoch;
    cmd.snapshot_sequence=2; cmd.snapshot_tick_ms=105; cmd.output_tick_ms=105;
    cmd.previous_source=RL_PREVIOUS_ADOPTED; cmd.previous_sequence=1;
    assert(!RLMotion31BuildObservation(&s,cmd.preview.observation));
    assert(!RLMotion31DecodeOutput(cmd.action,s.command_height_m,cmd.preview.target));
    assert(!RLControlExecute(&state,105,1,&current,&cmd,&frame));
    assert(state.actor==RL_ACTOR_MOTION && state.adopted_sequence==2);
    return 0;
}
