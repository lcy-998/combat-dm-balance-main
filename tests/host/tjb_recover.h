#ifndef RL_HOST_RECOVER_H
#define RL_HOST_RECOVER_H
#include "tjb_network.h"
#define AI_TJB_RECOVER_DATA_ACTIVATION_1_SIZE 32u
#define AI_TJB_RECOVER_IN_1_SIZE 31u
#define AI_TJB_RECOVER_OUT_1_SIZE 6u
ai_error ai_tjb_recover_create_and_init(ai_handle *,ai_handle *,void *);
ai_buffer *ai_tjb_recover_inputs_get(ai_handle,void *);
ai_buffer *ai_tjb_recover_outputs_get(ai_handle,void *);
int ai_tjb_recover_run(ai_handle,ai_buffer *,ai_buffer *);
ai_handle ai_tjb_recover_destroy(ai_handle);
#endif
