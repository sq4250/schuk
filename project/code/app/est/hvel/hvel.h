#pragma once
#include "types.h"

/* hvel — TD 跟踪微分器: 视觉位置→机体速度 (cm/s). 不依赖 yaw. */

void hvel_init(void);
void hvel_tick(void);           /* 1kHz 丢帧计时 */
void hvel_update(float fwd_cm, float left_cm);
void hvel_sync_params(void);    /* GCS 参数: PID_AB_TD_R, PID_AB_TD_H0 */
const drone_world_state_t *hvel_get(void);
