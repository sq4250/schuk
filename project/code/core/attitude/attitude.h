#ifndef _ATTITUDE_H_
#define _ATTITUDE_H_

#include "zf_common_typedef.h"

/* ── 姿态输出 ── */
typedef struct {
    float roll, pitch, yaw;   /* deg */
    float q[4];               /* 四元数 w,x,y,z */
} attitude_t;

#ifdef __cplusplus
extern "C" {
#endif

void        attitude_init(void);
void        attitude_update(void);
attitude_t *attitude_get(void);

#ifdef __cplusplus
}
#endif

#endif
