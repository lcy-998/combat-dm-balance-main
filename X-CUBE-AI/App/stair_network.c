/**
  ******************************************************************************
  * @file    stair_network.c
  * @author  AST Embedded Analytics Research Platform
  * @date    2026-12-10T20:01:25+0800
  * @brief   AI Tool Automatic Code Generator for Embedded NN computing
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  ******************************************************************************
  */


#include "stair_network.h"
#include "stair_network_data.h"

#include "ai_platform.h"
#include "ai_platform_interface.h"
#include "ai_math_helpers.h"

#include "core_common.h"
#include "core_convert.h"

#include "layers.h"



#undef AI_NET_OBJ_INSTANCE
#define AI_NET_OBJ_INSTANCE g_stair_network
 
#undef AI_STAIR_NETWORK_MODEL_SIGNATURE
#define AI_STAIR_NETWORK_MODEL_SIGNATURE     "0x77de23eb19625d018f3c54756efdbcb8"

#ifndef AI_TOOLS_REVISION_ID
#define AI_TOOLS_REVISION_ID     ""
#endif

#undef AI_TOOLS_DATE_TIME
#define AI_TOOLS_DATE_TIME   "2026-12-10T20:01:25+0800"

#undef AI_TOOLS_COMPILE_TIME
#define AI_TOOLS_COMPILE_TIME    __DATE__ " " __TIME__

#undef AI_STAIR_NETWORK_N_BATCHES
#define AI_STAIR_NETWORK_N_BATCHES         (1)

static ai_ptr g_stair_network_activations_map[1] = AI_C_ARRAY_INIT;
static ai_ptr g_stair_network_weights_map[1] = AI_C_ARRAY_INIT;



/**  Array declarations section  **********************************************/
/* Array#0 */
AI_ARRAY_OBJ_DECLARE(
  observation_output_array, AI_ARRAY_FORMAT_FLOAT|AI_FMT_FLAG_IS_IO,
  NULL, NULL, 31, AI_STATIC)

/* Array#1 */
AI_ARRAY_OBJ_DECLARE(
  v8_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 96, AI_STATIC)

/* Array#2 */
AI_ARRAY_OBJ_DECLARE(
  va_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 96, AI_STATIC)

/* Array#3 */
AI_ARRAY_OBJ_DECLARE(
  vb_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#4 */
AI_ARRAY_OBJ_DECLARE(
  vc_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#5 */
AI_ARRAY_OBJ_DECLARE(
  vd_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 32, AI_STATIC)

/* Array#6 */
AI_ARRAY_OBJ_DECLARE(
  ve_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 32, AI_STATIC)

/* Array#7 */
AI_ARRAY_OBJ_DECLARE(
  vf_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#8 */
AI_ARRAY_OBJ_DECLARE(
  v10_output_array, AI_ARRAY_FORMAT_FLOAT|AI_FMT_FLAG_IS_IO,
  NULL, NULL, 6, AI_STATIC)

/* Array#9 */
AI_ARRAY_OBJ_DECLARE(
  v8_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 2976, AI_STATIC)

/* Array#10 */
AI_ARRAY_OBJ_DECLARE(
  v8_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 96, AI_STATIC)

/* Array#11 */
AI_ARRAY_OBJ_DECLARE(
  vb_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6144, AI_STATIC)

/* Array#12 */
AI_ARRAY_OBJ_DECLARE(
  vb_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#13 */
AI_ARRAY_OBJ_DECLARE(
  vd_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 2048, AI_STATIC)

/* Array#14 */
AI_ARRAY_OBJ_DECLARE(
  vd_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 32, AI_STATIC)

/* Array#15 */
AI_ARRAY_OBJ_DECLARE(
  vf_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 192, AI_STATIC)

/* Array#16 */
AI_ARRAY_OBJ_DECLARE(
  vf_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/**  Tensor declarations section  *********************************************/
/* Tensor #0 */
AI_TENSOR_OBJ_DECLARE(
  observation_output, AI_STATIC,
  0, 0x0,
  AI_SHAPE_INIT(4, 1, 31, 1, 1), AI_STRIDE_INIT(4, 4, 4, 124, 124),
  1, &observation_output_array, NULL)

/* Tensor #1 */
AI_TENSOR_OBJ_DECLARE(
  v10_output, AI_STATIC,
  1, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &v10_output_array, NULL)

/* Tensor #2 */
AI_TENSOR_OBJ_DECLARE(
  v8_bias, AI_STATIC,
  2, 0x0,
  AI_SHAPE_INIT(4, 1, 96, 1, 1), AI_STRIDE_INIT(4, 4, 4, 384, 384),
  1, &v8_bias_array, NULL)

/* Tensor #3 */
AI_TENSOR_OBJ_DECLARE(
  v8_output, AI_STATIC,
  3, 0x0,
  AI_SHAPE_INIT(4, 1, 96, 1, 1), AI_STRIDE_INIT(4, 4, 4, 384, 384),
  1, &v8_output_array, NULL)

/* Tensor #4 */
AI_TENSOR_OBJ_DECLARE(
  v8_weights, AI_STATIC,
  4, 0x0,
  AI_SHAPE_INIT(4, 31, 96, 1, 1), AI_STRIDE_INIT(4, 4, 124, 11904, 11904),
  1, &v8_weights_array, NULL)

/* Tensor #5 */
AI_TENSOR_OBJ_DECLARE(
  va_output, AI_STATIC,
  5, 0x0,
  AI_SHAPE_INIT(4, 1, 96, 1, 1), AI_STRIDE_INIT(4, 4, 4, 384, 384),
  1, &va_output_array, NULL)

/* Tensor #6 */
AI_TENSOR_OBJ_DECLARE(
  vb_bias, AI_STATIC,
  6, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &vb_bias_array, NULL)

/* Tensor #7 */
AI_TENSOR_OBJ_DECLARE(
  vb_output, AI_STATIC,
  7, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &vb_output_array, NULL)

/* Tensor #8 */
AI_TENSOR_OBJ_DECLARE(
  vb_weights, AI_STATIC,
  8, 0x0,
  AI_SHAPE_INIT(4, 96, 64, 1, 1), AI_STRIDE_INIT(4, 4, 384, 24576, 24576),
  1, &vb_weights_array, NULL)

/* Tensor #9 */
AI_TENSOR_OBJ_DECLARE(
  vc_output, AI_STATIC,
  9, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &vc_output_array, NULL)

/* Tensor #10 */
AI_TENSOR_OBJ_DECLARE(
  vd_bias, AI_STATIC,
  10, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &vd_bias_array, NULL)

/* Tensor #11 */
AI_TENSOR_OBJ_DECLARE(
  vd_output, AI_STATIC,
  11, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &vd_output_array, NULL)

/* Tensor #12 */
AI_TENSOR_OBJ_DECLARE(
  vd_weights, AI_STATIC,
  12, 0x0,
  AI_SHAPE_INIT(4, 64, 32, 1, 1), AI_STRIDE_INIT(4, 4, 256, 8192, 8192),
  1, &vd_weights_array, NULL)

/* Tensor #13 */
AI_TENSOR_OBJ_DECLARE(
  ve_output, AI_STATIC,
  13, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &ve_output_array, NULL)

/* Tensor #14 */
AI_TENSOR_OBJ_DECLARE(
  vf_bias, AI_STATIC,
  14, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &vf_bias_array, NULL)

/* Tensor #15 */
AI_TENSOR_OBJ_DECLARE(
  vf_output, AI_STATIC,
  15, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &vf_output_array, NULL)

/* Tensor #16 */
AI_TENSOR_OBJ_DECLARE(
  vf_weights, AI_STATIC,
  16, 0x0,
  AI_SHAPE_INIT(4, 32, 6, 1, 1), AI_STRIDE_INIT(4, 4, 128, 768, 768),
  1, &vf_weights_array, NULL)



/**  Layer declarations section  **********************************************/


AI_TENSOR_CHAIN_OBJ_DECLARE(
  v10_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &vf_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &v10_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  v10_layer, 8,
  NL_TYPE, 0x0, NULL,
  nl, forward_tanh,
  &v10_chain,
  NULL, &v10_layer, AI_STATIC, 
  .nl_params = NULL, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  vf_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &ve_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &vf_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &vf_weights, &vf_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  vf_layer, 7,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &vf_chain,
  NULL, &v10_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float ve_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    ve_nl_params, AI_ARRAY_FORMAT_FLOAT,
    ve_nl_params_data, ve_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  ve_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &vd_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &ve_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  ve_layer, 6,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &ve_chain,
  NULL, &vf_layer, AI_STATIC, 
  .nl_params = &ve_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  vd_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &vc_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &vd_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &vd_weights, &vd_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  vd_layer, 5,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &vd_chain,
  NULL, &ve_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float vc_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    vc_nl_params, AI_ARRAY_FORMAT_FLOAT,
    vc_nl_params_data, vc_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  vc_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &vb_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &vc_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  vc_layer, 4,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &vc_chain,
  NULL, &vd_layer, AI_STATIC, 
  .nl_params = &vc_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  vb_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &va_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &vb_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &vb_weights, &vb_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  vb_layer, 3,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &vb_chain,
  NULL, &vc_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float va_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    va_nl_params, AI_ARRAY_FORMAT_FLOAT,
    va_nl_params_data, va_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  va_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &v8_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &va_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  va_layer, 2,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &va_chain,
  NULL, &vb_layer, AI_STATIC, 
  .nl_params = &va_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  v8_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &observation_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &v8_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &v8_weights, &v8_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  v8_layer, 1,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &v8_chain,
  NULL, &va_layer, AI_STATIC, 
)


#if (AI_TOOLS_API_VERSION < AI_TOOLS_API_VERSION_1_5)

AI_NETWORK_OBJ_DECLARE(
  AI_NET_OBJ_INSTANCE, AI_STATIC,
  AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 46232, 1, 1),
    46232, NULL, NULL),
  AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 640, 1, 1),
    640, NULL, NULL),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_STAIR_NETWORK_IN_NUM, &observation_output),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_STAIR_NETWORK_OUT_NUM, &v10_output),
  &v8_layer, 0x18a21b18, NULL)

#else

AI_NETWORK_OBJ_DECLARE(
  AI_NET_OBJ_INSTANCE, AI_STATIC,
  AI_BUFFER_ARRAY_OBJ_INIT_STATIC(
  	AI_FLAG_NONE, 1,
    AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
      AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 46232, 1, 1),
      46232, NULL, NULL)
  ),
  AI_BUFFER_ARRAY_OBJ_INIT_STATIC(
  	AI_FLAG_NONE, 1,
    AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
      AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 640, 1, 1),
      640, NULL, NULL)
  ),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_STAIR_NETWORK_IN_NUM, &observation_output),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_STAIR_NETWORK_OUT_NUM, &v10_output),
  &v8_layer, 0x18a21b18, NULL)

#endif	/*(AI_TOOLS_API_VERSION < AI_TOOLS_API_VERSION_1_5)*/



/******************************************************************************/
AI_DECLARE_STATIC
ai_bool stair_network_configure_activations(
  ai_network* net_ctx, const ai_network_params* params)
{
  AI_ASSERT(net_ctx)

  if (ai_platform_get_activations_map(g_stair_network_activations_map, 1, params)) {
    /* Updating activations (byte) offsets */
    
    observation_output_array.data = AI_PTR(g_stair_network_activations_map[0] + 132);
    observation_output_array.data_start = AI_PTR(g_stair_network_activations_map[0] + 132);
    v8_output_array.data = AI_PTR(g_stair_network_activations_map[0] + 256);
    v8_output_array.data_start = AI_PTR(g_stair_network_activations_map[0] + 256);
    va_output_array.data = AI_PTR(g_stair_network_activations_map[0] + 256);
    va_output_array.data_start = AI_PTR(g_stair_network_activations_map[0] + 256);
    vb_output_array.data = AI_PTR(g_stair_network_activations_map[0] + 0);
    vb_output_array.data_start = AI_PTR(g_stair_network_activations_map[0] + 0);
    vc_output_array.data = AI_PTR(g_stair_network_activations_map[0] + 256);
    vc_output_array.data_start = AI_PTR(g_stair_network_activations_map[0] + 256);
    vd_output_array.data = AI_PTR(g_stair_network_activations_map[0] + 0);
    vd_output_array.data_start = AI_PTR(g_stair_network_activations_map[0] + 0);
    ve_output_array.data = AI_PTR(g_stair_network_activations_map[0] + 128);
    ve_output_array.data_start = AI_PTR(g_stair_network_activations_map[0] + 128);
    vf_output_array.data = AI_PTR(g_stair_network_activations_map[0] + 0);
    vf_output_array.data_start = AI_PTR(g_stair_network_activations_map[0] + 0);
    v10_output_array.data = AI_PTR(g_stair_network_activations_map[0] + 24);
    v10_output_array.data_start = AI_PTR(g_stair_network_activations_map[0] + 24);
    return true;
  }
  AI_ERROR_TRAP(net_ctx, INIT_FAILED, NETWORK_ACTIVATIONS);
  return false;
}




/******************************************************************************/
AI_DECLARE_STATIC
ai_bool stair_network_configure_weights(
  ai_network* net_ctx, const ai_network_params* params)
{
  AI_ASSERT(net_ctx)

  if (ai_platform_get_weights_map(g_stair_network_weights_map, 1, params)) {
    /* Updating weights (byte) offsets */
    
    v8_weights_array.format |= AI_FMT_FLAG_CONST;
    v8_weights_array.data = AI_PTR(g_stair_network_weights_map[0] + 0);
    v8_weights_array.data_start = AI_PTR(g_stair_network_weights_map[0] + 0);
    v8_bias_array.format |= AI_FMT_FLAG_CONST;
    v8_bias_array.data = AI_PTR(g_stair_network_weights_map[0] + 11904);
    v8_bias_array.data_start = AI_PTR(g_stair_network_weights_map[0] + 11904);
    vb_weights_array.format |= AI_FMT_FLAG_CONST;
    vb_weights_array.data = AI_PTR(g_stair_network_weights_map[0] + 12288);
    vb_weights_array.data_start = AI_PTR(g_stair_network_weights_map[0] + 12288);
    vb_bias_array.format |= AI_FMT_FLAG_CONST;
    vb_bias_array.data = AI_PTR(g_stair_network_weights_map[0] + 36864);
    vb_bias_array.data_start = AI_PTR(g_stair_network_weights_map[0] + 36864);
    vd_weights_array.format |= AI_FMT_FLAG_CONST;
    vd_weights_array.data = AI_PTR(g_stair_network_weights_map[0] + 37120);
    vd_weights_array.data_start = AI_PTR(g_stair_network_weights_map[0] + 37120);
    vd_bias_array.format |= AI_FMT_FLAG_CONST;
    vd_bias_array.data = AI_PTR(g_stair_network_weights_map[0] + 45312);
    vd_bias_array.data_start = AI_PTR(g_stair_network_weights_map[0] + 45312);
    vf_weights_array.format |= AI_FMT_FLAG_CONST;
    vf_weights_array.data = AI_PTR(g_stair_network_weights_map[0] + 45440);
    vf_weights_array.data_start = AI_PTR(g_stair_network_weights_map[0] + 45440);
    vf_bias_array.format |= AI_FMT_FLAG_CONST;
    vf_bias_array.data = AI_PTR(g_stair_network_weights_map[0] + 46208);
    vf_bias_array.data_start = AI_PTR(g_stair_network_weights_map[0] + 46208);
    return true;
  }
  AI_ERROR_TRAP(net_ctx, INIT_FAILED, NETWORK_WEIGHTS);
  return false;
}


/**  PUBLIC APIs SECTION  *****************************************************/



AI_DEPRECATED
AI_API_ENTRY
ai_bool ai_stair_network_get_info(
  ai_handle network, ai_network_report* report)
{
  ai_network* net_ctx = AI_NETWORK_ACQUIRE_CTX(network);

  if (report && net_ctx)
  {
    ai_network_report r = {
      .model_name        = AI_STAIR_NETWORK_MODEL_NAME,
      .model_signature   = AI_STAIR_NETWORK_MODEL_SIGNATURE,
      .model_datetime    = AI_TOOLS_DATE_TIME,
      
      .compile_datetime  = AI_TOOLS_COMPILE_TIME,
      
      .runtime_revision  = ai_platform_runtime_get_revision(),
      .runtime_version   = ai_platform_runtime_get_version(),

      .tool_revision     = AI_TOOLS_REVISION_ID,
      .tool_version      = {AI_TOOLS_VERSION_MAJOR, AI_TOOLS_VERSION_MINOR,
                            AI_TOOLS_VERSION_MICRO, 0x0},
      .tool_api_version  = AI_STRUCT_INIT,

      .api_version            = ai_platform_api_get_version(),
      .interface_api_version  = ai_platform_interface_api_get_version(),
      
      .n_macc            = 13730,
      .n_inputs          = 0,
      .inputs            = NULL,
      .n_outputs         = 0,
      .outputs           = NULL,
      .params            = AI_STRUCT_INIT,
      .activations       = AI_STRUCT_INIT,
      .n_nodes           = 0,
      .signature         = 0x18a21b18,
    };

    if (!ai_platform_api_get_network_report(network, &r)) return false;

    *report = r;
    return true;
  }
  return false;
}



AI_API_ENTRY
ai_bool ai_stair_network_get_report(
  ai_handle network, ai_network_report* report)
{
  ai_network* net_ctx = AI_NETWORK_ACQUIRE_CTX(network);

  if (report && net_ctx)
  {
    ai_network_report r = {
      .model_name        = AI_STAIR_NETWORK_MODEL_NAME,
      .model_signature   = AI_STAIR_NETWORK_MODEL_SIGNATURE,
      .model_datetime    = AI_TOOLS_DATE_TIME,
      
      .compile_datetime  = AI_TOOLS_COMPILE_TIME,
      
      .runtime_revision  = ai_platform_runtime_get_revision(),
      .runtime_version   = ai_platform_runtime_get_version(),

      .tool_revision     = AI_TOOLS_REVISION_ID,
      .tool_version      = {AI_TOOLS_VERSION_MAJOR, AI_TOOLS_VERSION_MINOR,
                            AI_TOOLS_VERSION_MICRO, 0x0},
      .tool_api_version  = AI_STRUCT_INIT,

      .api_version            = ai_platform_api_get_version(),
      .interface_api_version  = ai_platform_interface_api_get_version(),
      
      .n_macc            = 13730,
      .n_inputs          = 0,
      .inputs            = NULL,
      .n_outputs         = 0,
      .outputs           = NULL,
      .map_signature     = AI_MAGIC_SIGNATURE,
      .map_weights       = AI_STRUCT_INIT,
      .map_activations   = AI_STRUCT_INIT,
      .n_nodes           = 0,
      .signature         = 0x18a21b18,
    };

    if (!ai_platform_api_get_network_report(network, &r)) return false;

    *report = r;
    return true;
  }
  return false;
}


AI_API_ENTRY
ai_error ai_stair_network_get_error(ai_handle network)
{
  return ai_platform_network_get_error(network);
}


AI_API_ENTRY
ai_error ai_stair_network_create(
  ai_handle* network, const ai_buffer* network_config)
{
  return ai_platform_network_create(
    network, network_config, 
    AI_CONTEXT_OBJ(&AI_NET_OBJ_INSTANCE),
    AI_TOOLS_API_VERSION_MAJOR, AI_TOOLS_API_VERSION_MINOR, AI_TOOLS_API_VERSION_MICRO);
}


AI_API_ENTRY
ai_error ai_stair_network_create_and_init(
  ai_handle* network, const ai_handle activations[], const ai_handle weights[])
{
  ai_error err;
  ai_network_params params;

  err = ai_stair_network_create(network, AI_STAIR_NETWORK_DATA_CONFIG);
  if (err.type != AI_ERROR_NONE) {
    return err;
  }
  
  if (ai_stair_network_data_params_get(&params) != true) {
    err = ai_stair_network_get_error(*network);
    return err;
  }
#if defined(AI_STAIR_NETWORK_DATA_ACTIVATIONS_COUNT)
  /* set the addresses of the activations buffers */
  for (ai_u16 idx=0; activations && idx<params.map_activations.size; idx++) {
    AI_BUFFER_ARRAY_ITEM_SET_ADDRESS(&params.map_activations, idx, activations[idx]);
  }
#endif
#if defined(AI_STAIR_NETWORK_DATA_WEIGHTS_COUNT)
  /* set the addresses of the weight buffers */
  for (ai_u16 idx=0; weights && idx<params.map_weights.size; idx++) {
    AI_BUFFER_ARRAY_ITEM_SET_ADDRESS(&params.map_weights, idx, weights[idx]);
  }
#endif
  if (ai_stair_network_init(*network, &params) != true) {
    err = ai_stair_network_get_error(*network);
  }
  return err;
}


AI_API_ENTRY
ai_buffer* ai_stair_network_inputs_get(ai_handle network, ai_u16 *n_buffer)
{
  if (network == AI_HANDLE_NULL) {
    network = (ai_handle)&AI_NET_OBJ_INSTANCE;
    AI_NETWORK_OBJ(network)->magic = AI_MAGIC_CONTEXT_TOKEN;
  }
  return ai_platform_inputs_get(network, n_buffer);
}


AI_API_ENTRY
ai_buffer* ai_stair_network_outputs_get(ai_handle network, ai_u16 *n_buffer)
{
  if (network == AI_HANDLE_NULL) {
    network = (ai_handle)&AI_NET_OBJ_INSTANCE;
    AI_NETWORK_OBJ(network)->magic = AI_MAGIC_CONTEXT_TOKEN;
  }
  return ai_platform_outputs_get(network, n_buffer);
}


AI_API_ENTRY
ai_handle ai_stair_network_destroy(ai_handle network)
{
  return ai_platform_network_destroy(network);
}


AI_API_ENTRY
ai_bool ai_stair_network_init(
  ai_handle network, const ai_network_params* params)
{
  ai_network* net_ctx = AI_NETWORK_OBJ(ai_platform_network_init(network, params));
  ai_bool ok = true;

  if (!net_ctx) return false;
  ok &= stair_network_configure_weights(net_ctx, params);
  ok &= stair_network_configure_activations(net_ctx, params);

  ok &= ai_platform_network_post_init(network);

  return ok;
}


AI_API_ENTRY
ai_i32 ai_stair_network_run(
  ai_handle network, const ai_buffer* input, ai_buffer* output)
{
  return ai_platform_network_process(network, input, output);
}


AI_API_ENTRY
ai_i32 ai_stair_network_forward(ai_handle network, const ai_buffer* input)
{
  return ai_platform_network_process(network, input, NULL);
}



#undef AI_STAIR_NETWORK_MODEL_SIGNATURE
#undef AI_NET_OBJ_INSTANCE
#undef AI_TOOLS_DATE_TIME
#undef AI_TOOLS_COMPILE_TIME

