#ifndef _SYSTEM_DEVICE_MANAGER_H_
#define _SYSTEM_DEVICE_MANAGER_H_

#include "zf_common_typedef.h"
#include "device_types.h"

#include "motor.h"
#include "imu.h"
#include "data_link.h"
#include "vl53l0x.h"
#include "tfmini.h"
#include "spl06.h"
#include "pmw3901.h"
#include "stp23l.h"

typedef struct
{
    motor_obj_t motor_lf;
    motor_obj_t motor_lb;
    motor_obj_t motor_rf;
    motor_obj_t motor_rb;
    imu_obj_t imu;
    data_link_t comm;
    data_link_t log_link;
    vl53l0x_obj_t vl53l0x;
    tfmini_obj_t tfmini;
    spl06_obj_t spl06;
    pmw3901_obj_t pmw3901;
    stp23l_obj_t stp23l;
} device_manager_t;

void device_init(device_manager_t *manager);
device_handle_t *device_get(device_id_t id);

#endif
