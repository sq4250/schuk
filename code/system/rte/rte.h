#ifndef _SYS_RTE_H_
#define _SYS_RTE_H_

#include "stdint.h"
#include "stdbool.h"

// ==========================================
// Core Macros: Generate safe read/write interfaces automatically
// Using snake_case for the generated functions
// ==========================================

// Declare signal interfaces (put in rte.h)
#define RTE_DECLARE_SIGNAL(type, name) \
    extern type _rte_##name##_data; \
    extern bool _rte_##name##_updated; \
    \
    /* Publisher Interface: Write data and mark as updated */ \
    static inline void rte_write_##name(const type *data) { \
        /* uint32_t ctx = IfxCpu_DisableInterrupts(); */ \
        _rte_##name##_data = *data; \
        _rte_##name##_updated = true; \
        /* IfxCpu_RestoreInterrupts(ctx); */ \
    } \
    \
    /* Subscriber Interface: Read data, returns true if new data was available */ \
    static inline bool rte_read_##name(type *out_data) { \
        /* uint32_t ctx = IfxCpu_DisableInterrupts(); */ \
        bool is_new = _rte_##name##_updated; \
        *out_data = _rte_##name##_data; \
        _rte_##name##_updated = false; /* Clear flag after read */ \
        /* IfxCpu_RestoreInterrupts(ctx); */ \
        return is_new; \
    }

// Define signal storage (put in rte.c)
#define RTE_DEFINE_SIGNAL(type, name) \
    type _rte_##name##_data = {0}; \
    bool _rte_##name##_updated = false;

// ==========================================
// Business Data Types
// ==========================================

// Topic: PID parameters with ID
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
} rte_pid_tune_t;

// Topic: System control commands
typedef struct {
    uint8_t motor_enabled;
    uint8_t warning_beep;
} rte_sys_cmd_t;

// ==========================================
// Signal Declarations
// This automatically generates:
// rte_write_chassis_target(), rte_read_chassis_target()
// rte_write_chassis_pid(), rte_read_chassis_pid()
// rte_write_sys_cmd(), rte_read_sys_cmd()
// ==========================================
RTE_DECLARE_SIGNAL(rte_pid_tune_t, pid_tune)
RTE_DECLARE_SIGNAL(rte_sys_cmd_t, sys_cmd)

#endif // _SYS_RTE_H_
