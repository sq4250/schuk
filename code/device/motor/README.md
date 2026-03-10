# 电机驱动 (Motor Driver)

基于 PWM 的电机驱动封装，同时支持两种模式：

- 无方向引脚：适配 AM32 等 PWM 信号控制的无刷电调（ESC）
- 带方向引脚：适配 `PWM + DIR` 的双向驱动电机

自动将输出占空比限幅在设定范围内。

当前项目若电机均无 `dir` 引脚，统一使用 `MOTOR_TYPE_PWM_ONLY`，并将 `dir_pin` 传 `NC`。

---

## API 说明

```c
typedef enum {
	MOTOR_TYPE_PWM_ONLY = 0,
	MOTOR_TYPE_PWM_DIR  = 1,
} motor_type_enum;

// 统一初始化接口：通过 type 选择电机类型
motor_obj_t motor_init(motor_type_enum type,
					   pwm_channel_enum pwm_pin,
					   gpio_pin_enum dir_pin,
					   uint32 freq,
					   uint32 min_duty,
					   uint32 max_duty,
					   uint8 dir_reverse);

// 统一设置接口：
// 1) PWM-only 模式：等同设置占空比，自动限幅到 [min_duty, max_duty]
// 2) PWM+DIR 模式：duty 可正可负，符号控制方向，绝对值控制占空比
// 说明：当 dir_pin = NC 时，会自动按 PWM-only 模式处理
void motor_set_duty(motor_obj_t *motor, int32 duty);

// 查询当前电机记录的 duty
// PWM-only 模式返回当前 PWM 输出值
// PWM+DIR 模式返回带符号 duty，符号表示方向
int32 motor_get_duty(const motor_obj_t *motor);
```

---

## 使用示例

```c
#include "motor.h"

// 1) 无方向引脚（ESC）
motor_obj_t motor = motor_init(MOTOR_TYPE_PWM_ONLY, PWM_CH1_P01_0, NC, 500, 1000, 2000, 0);

// 设置到中间油门
motor_set_duty(&motor, 1500);
int32 duty = motor_get_duty(&motor);

// 2) 带方向引脚（正反转）
motor_obj_t motor_bi = motor_init(MOTOR_TYPE_PWM_DIR, PWM_CH1_P01_0, P22_1, 2000, 0, 8000, 0);

// 正转
motor_set_duty(&motor_bi, 3000);

// 反转
motor_set_duty(&motor_bi, -3000);
int32 bidir_duty = motor_get_duty(&motor_bi);

// 设置到最大（超出范围会被自动限幅）
motor_set_duty(&motor, 9999); // 实际输出 max_duty = 2000
```

若你的工程全部是无 `dir` 电机，可只使用上面的 `MOTOR_TYPE_PWM_ONLY + NC` 初始化方式。

> **AM32 电调注意**：初始化时会先输出 `min_duty`，等待电调完成上电握手后，再调用 `motor_set_duty` 设置目标转速。

---

## 关于占空比单位

`motor_set_duty` 的 `duty` 单位与底层 `pwm_set_duty()` 一致（通常为微秒或千分比，取决于平台 PWM 驱动配置）。
