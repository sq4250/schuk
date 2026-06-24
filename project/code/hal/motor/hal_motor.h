#pragma once

#include "common.h"

/* ── 电机通道 ── */
typedef enum {
    MOTOR_FR,       /* 前右 front-right  */
    MOTOR_BR,       /* 后右 back-right   */
    MOTOR_BL,       /* 后左 back-left    */
    MOTOR_FL,       /* 前左 front-left   */
    MOTOR_COUNT
} motor_t;

#ifdef __cplusplus
extern "C" {
#endif

void hal_motor_init(void);
void hal_motor_set(motor_t ch, float throttle);          /* throttle ∈ [0, 1] */
void hal_motor_set_all(float fr, float br, float bl, float fl);
void hal_motor_stop(void);
bool hal_motor_is_armed(void);

#ifdef __cplusplus
}
#endif
