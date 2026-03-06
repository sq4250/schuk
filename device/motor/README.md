# 电机驱动 (Motor Driver)

基于 PWM 的电机驱动封装，适配 AM32 等 PWM 信号控制的无刷电调（ESC）。  
自动将输出占空比限幅在 `[min_duty, max_duty]` 范围内。

---

## API 说明

```c
// 初始化电机，返回电机对象
// pwm_pin:  PWM 输出引脚
// freq:     PWM 频率 (Hz)，一般 50Hz（舵机）或 500Hz+（电调）
// min_duty: 最小占空比（对应电机静止/最低转速信号）
// max_duty: 最大占空比（对应最高转速信号）
motor_obj_t motor_init(pwm_channel_enum pwm_pin, uint32 freq, uint32 min_duty, uint32 max_duty);

// 设置占空比（自动限幅至 [min_duty, max_duty]）
void motor_set_pwm(motor_obj_t *motor, int32 duty);
```

---

## 使用示例

```c
#include "motor.h"

// 初始化：PWM_CH1_P01_0，500Hz，占空比范围 1000~2000
motor_obj_t motor = motor_init(PWM_CH1_P01_0, 500, 1000, 2000);

// 设置到中间油门
motor_set_pwm(&motor, 1500);

// 设置到最大（超出范围会被自动限幅）
motor_set_pwm(&motor, 9999); // 实际输出 max_duty = 2000
```

> **AM32 电调注意**：初始化时会先输出 `min_duty`，等待电调完成上电握手后，再调用 `motor_set_pwm` 设置目标转速。

---

## 关于占空比单位

`motor_set_pwm` 的 `duty` 单位与底层 `pwm_set_duty()` 一致（通常为微秒或千分比，取决于平台 PWM 驱动配置）。
