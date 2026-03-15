#include "rte.h"

// ==========================================
// 信号定义
// 为信号分配全局存储。
// ==========================================

// 将 RTE 信号统一放到 linker 预留的共享 RAM 段，供双核共同访问。
#pragma location = ".global_ram_data"
rte_imu_raw_signal_t _rte_imu_raw_signal = {0u, false, {0}};

#pragma location = ".global_ram_data"
rte_attitude_signal_t _rte_attitude_signal = {0u, false, {0}};

#pragma location = ".global_ram_data"
rte_z_velocity_signal_t _rte_z_velocity_signal = {0u, false, {0}};

#pragma location = ".global_ram_data"
rte_tof_signal_t _rte_tof_signal = {0u, false, {0}};


