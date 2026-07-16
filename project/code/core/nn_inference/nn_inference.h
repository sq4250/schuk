#pragma once

#include "zf_common_typedef.h"

typedef float f32;  /* nn_weights.h 兼容 */

/* MicroNet a1: 8→80→48→2 ReLU, ~4576 MACs, ~18KB 权重
   输入: [v,δ, dx1,dy1, dx2,dy2, dx3,dy3] (SI 单位)
   输出: [a_long(m/s²), omega(rad/s)]

   ⚠️  模型版本匹配:
   - 权重文件: nn_weights.h (NN_A_MAX=1.0, NN_O_MAX=14.0)
   - 车端 ver-3.0 用 a3.0 (A_MAX=3.0, V_MAX=3.5)
   - 如果要换模型版本: 替换 nn_weights.h + 修改 NN_A_MAX/NN_O_MAX 宏
   - 输入 8D 归一化已融合到 fc1 权重中, 更换权重时不需要改 car_world_to_body_8d
   - 训练与推理的 world_to_body_8d 变换必须一致: dx'=dx·cos+dy·sin, dy'=-dx·sin+dy·cos */

void car_nn_forward(float out[2], const float raw_8d[8]);
