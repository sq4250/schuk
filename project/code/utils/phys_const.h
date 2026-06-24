#ifndef _SYS_PHYS_CONST_H_
#define _SYS_PHYS_CONST_H_

// 常用数学常量
#define PI_F         (3.14159265358979323846f)
#define DEG_TO_RAD_F (PI_F / 180.0f)
#define RAD_TO_DEG_F (180.0f / PI_F)

// 系统周期
#define LOOP_DT_1KHZ  0.001f
#define LOOP_DT_100HZ 0.01f

// 本项目统一重力常量
#define GRAVITY_MSS  (9.7936f)

#endif // _SYS_PHYS_CONST_H_
