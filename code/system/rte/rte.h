#ifndef _SYS_RTE_H_
#define _SYS_RTE_H_

#include "stdint.h"
#include "stdbool.h"

// ==========================================
// 核心宏：自动生成安全读写接口
// 生成函数命名使用 snake_case
// ==========================================

// 声明信号接口（放在 rte.h）
#define RTE_DECLARE_SIGNAL(type, name) \
    extern type _rte_##name##_data; \
    extern bool _rte_##name##_updated; \
    \
    /* 发布者接口：写入数据并标记为已更新 */ \
    static inline void rte_write_##name(const type *data) { \
        /* uint32_t ctx = IfxCpu_DisableInterrupts(); */ \
        _rte_##name##_data = *data; \
        _rte_##name##_updated = true; \
        /* IfxCpu_RestoreInterrupts(ctx); */ \
    } \
    \
    /* 订阅者接口：读取数据，有新数据时返回 true */ \
    static inline bool rte_read_##name(type *out_data) { \
        /* uint32_t ctx = IfxCpu_DisableInterrupts(); */ \
        bool is_new = _rte_##name##_updated; \
        *out_data = _rte_##name##_data; \
        _rte_##name##_updated = false; /* 读取后清除更新标志 */ \
        /* IfxCpu_RestoreInterrupts(ctx); */ \
        return is_new; \
    }

// 定义信号存储（放在 rte.c）
#define RTE_DEFINE_SIGNAL(type, name) \
    type _rte_##name##_data; \
    bool _rte_##name##_updated = false;

// ==========================================
// 业务数据类型
// ==========================================

// 主题：带 ID 的 PID 参数
typedef enum {
    PID_ID_PITCH_ANGLE = 0,
    PID_ID_PITCH_GYRO,
    PID_ID_ROLL_ANGLE,
    PID_ID_ROLL_GYRO,
    PID_ID_TURN_ANGLE,
    PID_ID_TURN_GYRO
} pid_id_e;

typedef struct {
    pid_id_e id;
    float p;
    float i;
    float d;
    
    float output_max;
    float integrate_max;
    float integrate_separation_err;
    float err_max;
    
    uint8_t output_limit_flag;
    uint8_t integrate_limit_flag;
    uint8_t integrate_separation_flag;
    uint8_t err_limit_flag;
    uint8_t loop_enabled;
    
    float polarity;
    int32_t period;
} rte_pid_tune_t;

// 主题：系统控制命令
typedef struct {
    uint8_t motor_enabled;
} rte_sys_cmd_t;

// ==========================================
// 信号声明
// 会自动生成对应的读写接口函数
// ==========================================
RTE_DECLARE_SIGNAL(rte_pid_tune_t, pid_tune)
RTE_DECLARE_SIGNAL(rte_sys_cmd_t, sys_cmd)

#endif // _SYS_RTE_H_
