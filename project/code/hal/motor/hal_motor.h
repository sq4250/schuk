#pragma once

#include "zf_common_typedef.h"

typedef enum {
    MOTOR_FR, MOTOR_BR, MOTOR_BL, MOTOR_FL,
    MOTOR_COUNT
} motor_t;

#ifdef __cplusplus
extern "C" {
#endif

void hal_motor_init(void);
void hal_motor_set(motor_t ch, float throttle);
void hal_motor_set_all(float fr, float br, float bl, float fl);
void hal_motor_stop(void);
bool hal_motor_is_armed(void);

#ifdef __cplusplus
}
#endif
