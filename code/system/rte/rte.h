#ifndef _SYS_RTE_H_
#define _SYS_RTE_H_

#include "stdint.h"
#include "stdbool.h"
#include "stddef.h"

// ==========================================
// 核心宏：自动生成安全读写接口
// 生成函数命名使用 snake_case
// ==========================================

// 声明信号接口（放在 rte.h）
// 使用 sequence + valid 实现快照读取，避免多次 getter 互相“吃掉”更新标志。
#define RTE_DECLARE_SIGNAL(type, name) \
    typedef struct { \
        volatile uint32_t sequence; \
        volatile bool valid; \
        volatile type data; \
    } rte_##name##_signal_t; \
    \
    extern rte_##name##_signal_t _rte_##name##_signal; \
    \
    static inline void rte_write_##name(const type *data) { \
        if (data == NULL) { \
            return; \
        } \
        _rte_##name##_signal.sequence++; \
        _rte_##name##_signal.data = *data; \
        _rte_##name##_signal.valid = true; \
        _rte_##name##_signal.sequence++; \
    } \
    \
    static inline bool rte_read_##name(type *out_data) { \
        uint32_t seq_start; \
        uint32_t seq_end; \
        type snapshot; \
        \
        if ((out_data == NULL) || (!_rte_##name##_signal.valid)) { \
            return false; \
        } \
        \
        do { \
            seq_start = _rte_##name##_signal.sequence; \
            if (seq_start & 1u) { \
                continue; \
            } \
            snapshot = _rte_##name##_signal.data; \
            seq_end = _rte_##name##_signal.sequence; \
        } while ((seq_start != seq_end) || (seq_end & 1u)); \
        \
        *out_data = snapshot; \
        return true; \
    }

// 定义信号存储（放在 rte.c）
#define RTE_DEFINE_SIGNAL(type, name) \
    rte_##name##_signal_t _rte_##name##_signal = {0u, false, {0}};

// ==========================================
// 业务数据类型
// ==========================================

// 多核通信数据类型

// IMU原始数据（CM7_0 -> CM7_1）
typedef struct {
    float accel_x;
    float accel_y;
    float accel_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    uint32_t timestamp_ms;
} rte_imu_raw_t;

// 姿态解算结果（CM7_1 -> CM7_0）
typedef struct {
    float roll;
    float pitch;
    float yaw;
    float gyro_x;      // 去零偏后的陀螺仪
    float gyro_y;
    float gyro_z;
    float accel_x;     // 去零偏后的加速度
    float accel_y;
    float accel_z;
    uint32_t timestamp_ms;
} rte_attitude_t;

// Z轴速度滤波结果（CM7_1 -> CM7_0）
typedef struct {
    float velocity;         // 融合速度
    float velocity_accel;   // 加速度估计
    float velocity_tof;     // TOF估计
    float bias;             // 零偏
    uint32_t timestamp_ms;
} rte_z_velocity_t;

// TOF传感器数据（CM7_0 -> CM7_1）
typedef struct {
    float distance_mm;
    uint8_t status;
    uint8_t updated;
    uint16_t reserved;
    uint32_t timestamp_ms;
} rte_tof_t;

// ==========================================
// 信号声明
// 会自动生成对应的读写接口函数
// ==========================================

// 多核通信信号
RTE_DECLARE_SIGNAL(rte_imu_raw_t, imu_raw)
RTE_DECLARE_SIGNAL(rte_attitude_t, attitude)
RTE_DECLARE_SIGNAL(rte_z_velocity_t, z_velocity)
RTE_DECLARE_SIGNAL(rte_tof_t, tof)

#endif // _SYS_RTE_H_
