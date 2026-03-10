# 设备管理器 (Device Manager) 硬件抽象层

设备管理器（Device Manager）是本项目为了实现**硬件解耦**、**接口统一**以及**屏蔽底层寄存器细节**而设计的核心硬件抽象架构（HAL）。如果你需要控制电机、读取编码器或获取 IMU 姿态数据，请务必通过本管理器获取设备句柄并调用统一 API，告别混乱的底层调用！

---

## 为什么要使用设备管理器？

在传统的寄存器/库函数裸机开发中，控制硬件往往存在以下痛点：
1. **强耦合与碎片化**: 左电机可能叫 `Atom_SetPWM()`，右电机可能叫 `GTM_SetDuty(...)`，上层算法需要硬编码去记住这些奇奇怪怪的底层函数。
2. **重构噩梦**: 一旦更换主控芯片或修改了定时器通道，所有业务逻辑模块（如底盘控制、云台控制）里相关的代码要跟着全部大改。
3. **缺少防呆机制**: 直接操作底层容易产生越界、未初始化使用等危险情况。

**设备管理器完美解决了这些痛点。**
它通过面向对象（OOP）的思想，将所有外设统一抽象为 `device_handle_t`（设备句柄）。上层算法不再关心“这个电机是哪个 PWM 通道”，只关心“我要控制左电机”。

---

## 核心原理与优势

- **统一的句柄类型**：所有的设备（不管是电机 `motor_obj_t` 还是传感器 `imu_obj_t`）对外暴露的都是统一的 `device_handle_t *` 指针，实现了极佳的封装性。
- **面向对象的 API**：所有的操作函数（如 `motor_set_duty`、`encoder_get_data`）第一个参数强制要求传入设备句柄。
- **高安全性**：获取句柄以及所有操作函数内部，天然具备对 `NULL` 空指针和不合法 ID 的安全拦截。

---

## 快速上手教程

### 1. 注册与初始化设备 (在 `main.c` 或系统初始化中)

由于设备管理器接管了所有硬件，因此在系统启动的最早期，需要将所有底层外设实例化，并统一“挂载”到管理器上。

```c
#include "device_manager.h"
#include "motor.h"
#include "encoder.h"
#include "imu.h"

void system_init(void) {
    // 1. 初始化所有底层设备对象（此时传入了具体的芯片引脚、定时器通道等物理参数）
    device_manager_t manager = {
        .motor_left    = motor_init(MOTOR_TYPE_PWM_ONLY, ATOM0_CH1_P22_0, NC, 2000, 0, 8000, 0),
        .motor_right   = motor_init(MOTOR_TYPE_PWM_ONLY, ATOM1_CH3_P22_2, NC, 2000, 0, 8000, 0),
        .encoder_left  = encoder_init(TIM4_ENCODER, TIM4_ENCODER_CH1_P02_8, TIM4_ENCODER_CH2_P00_9, 0),
        .encoder_right = encoder_init(TIM5_ENCODER, TIM5_ENCODER_CH1_P21_7, TIM5_ENCODER_CH2_P21_6, 0),
        .imu           = imu_init(IMU_DEVICE_660RB, SPI_0, SPI0_SCLK_P20_11, ...),
    };

    // 2. 注册进设备管理器，使其在全局生效
    device_init(&manager);
}
```

### 2. 获取设备句柄 (在业务代码中)

在你的算法层（比如 `pilot.c` 姿态控制器、`chassis.c` 底盘运动学中），**再也看不到任何物理引脚**。你只需要向总管“索要”设备句柄：

```c
#include "device_manager.h"

// 获取句柄
device_handle_t *motor_l   = device_get(DEVICE_MOTOR_LEFT);
device_handle_t *motor_r   = device_get(DEVICE_MOTOR_RIGHT);
device_handle_t *encoder_l = device_get(DEVICE_ENCODER_LEFT);
device_handle_t *imu_dev   = device_get(DEVICE_IMU);
```

### 3. 使用标准 API 控制设备

拿到句柄后，直接调用专用的外设操作函数，把句柄作为第一个参数塞进去（类似 C++ 的 `this` 指针）：

#### 控制电机
```c
// 正传，占空比 2000/8000
motor_set_duty(motor_l, 2000);   
// 反转，占空比 1500/8000
motor_set_duty(motor_r, -1500);  
// 停止
motor_set_duty(motor_l, 0);      
```

#### 读取编码器
```c
// 读取编码器计数值 (通常代表速度)
vint16 speed_l = encoder_get_data(encoder_l);

// 清零内部累计
encoder_reset(encoder_l);
```

#### 读取 IMU 与校准
```c
// 获取处理完毕的物理姿态数据 (m/s², °/s)
imu_data_t posture = imu_get_data(imu_dev);
float pitch_rate = posture.gyro_y;

// [进阶] 开机校准（静止时计算零偏）
imu_init_offset(imu_dev);
```

---

## 完整业务示例：计算轮速并进行差速控制

感受一下这段在 `chassis.c` 中的代码有多么简洁（完全没有底层硬件痕迹）：

```c
#include "device_manager.h"
#include "motor.h"
#include "encoder.h"

void chassis_speed_control_loop(void) {
    // 1. 无脑向管理者要设备
    device_handle_t *enc_l = device_get(DEVICE_ENCODER_LEFT);
    device_handle_t *enc_r = device_get(DEVICE_ENCODER_RIGHT);
    device_handle_t *mot_l = device_get(DEVICE_MOTOR_LEFT);
    device_handle_t *mot_r = device_get(DEVICE_MOTOR_RIGHT);
    
    // 2. 健壮性检查（最佳实践）
    if (!enc_l || !mot_l) return; 

    // 3. 读取真实速度
    vint16 actual_vl = encoder_get_data(enc_l);
    vint16 actual_vr = encoder_get_data(enc_r);
    
    // 4. 计算 PID ... 获得控制输出计算结果 (此处省略)
    int32_t out_l = pid_compute(&pid_l, target_vl, actual_vl);
    int32_t out_r = pid_compute(&pid_r, target_vr, actual_vr);
    
    // 5. 将输出打给电机
    motor_set_duty(mot_l, out_l);
    motor_set_duty(mot_r, out_r);
}
```

---

## 核心 API 速查表

| 设备枚举 ID (`device_id_t`) | 含义 |
| :--- | :--- |
| `DEVICE_MOTOR_LEFT` | 左驱动电机 |
| `DEVICE_MOTOR_RIGHT` | 右驱动电机 |
| `DEVICE_ENCODER_LEFT` | 左轮测速编码器 |
| `DEVICE_ENCODER_RIGHT` | 右轮测速编码器 |
| `DEVICE_IMU` | 姿态传感器 |

| 基础管理 API | 功能描述 |
| :--- | :--- |
| `void device_init(...)` | 将包含物理实例的结构体注册为全局设备树 |
| `device_handle_t *device_get(id)` | 根据枚举 ID 安全获取设备句柄 |

---

## 写给架构师：内部实现原理
设备句柄的核心定义其实是个伪协议（多态）：
```c
struct device_handle_t {
    void *device;      // 真实的私有物理对象指针（如 motor_obj_t*）
    device_id_t type;  // 运行时类型识别（RTTI），用于强制防止传错类型
};
```
旧方式中，如果你不小心把 `Encoder` 指针强转成 `Motor` 传给函数，会导致灾难性的内存覆盖。而在本系统中，外接调用的 `motor_set_duty()` 内部会用 `type` 严格校验传进来的真的是个 Motor 才会放行操作，从而实现了 C 语言下极为优雅的“安全多态”。


