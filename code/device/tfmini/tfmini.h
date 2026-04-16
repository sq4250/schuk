#ifndef _DEVICE_TFMINI_H_
#define _DEVICE_TFMINI_H_

#include "device_types.h"
#include "shared_memory.h"
#include "zf_common_typedef.h"
#include "zf_driver_soft_iic.h"

#define TFMINI_DEV_ADDR              (0x10U)
#define TFMINI_DEFAULT_IIC_DELAY     (100U)
#define TFMINI_IIC_RESPONSE_WAIT_MS  (100U)
#define TFMINI_FRAME_SIZE            (9U)
#define TFMINI_VERSION_FRAME_SIZE    (7U)
#define TFMINI_SIGNAL_STRENGTH_MIN   (100U)
#define TFMINI_SIGNAL_STRENGTH_OVEREXPOSE (0xFFFFU)

#define TFMINI_CMD_HEAD                    (0x5AU)

#define TFMINI_CMD_LEN_GET_VERSION         (0x04U)
#define TFMINI_CMD_ID_GET_VERSION          (0x01U)
#define TFMINI_CMD_CHECKSUM_GET_VERSION    (0x5FU)

#define TFMINI_CMD_LEN_GET_DISTANCE        (0x05U)
#define TFMINI_CMD_ID_GET_DISTANCE         (0x00U)
#define TFMINI_CMD_PAYLOAD_DISTANCE_MM     (0x06U)
#define TFMINI_CMD_CHECKSUM_DISTANCE_MM    (0x65U)

#define TFMINI_CMD_LEN_SET_ENABLE          (0x05U)
#define TFMINI_CMD_ID_SET_ENABLE           (0x07U)
#define TFMINI_CMD_PAYLOAD_DISABLE         (0x00U)
#define TFMINI_CMD_PAYLOAD_ENABLE          (0x01U)
#define TFMINI_CMD_CHECKSUM_DISABLE        (0x66U)
#define TFMINI_CMD_CHECKSUM_ENABLE         (0x67U)

#define TFMINI_ENABLE_SETTLE_MS            (1U)

typedef enum
{
    TFMINI_STATUS_VALID = 0,
    TFMINI_STATUS_NOT_READY,
    TFMINI_STATUS_SIGNAL_WEAK,
    TFMINI_STATUS_HW_ERROR,
} tfmini_status_enum;

typedef struct
{
    soft_iic_info_struct soft_iic_obj;

    volatile uint16 dis;
    volatile uint16 strength;
    volatile int16 temperature;
    volatile uint8 status;
    volatile uint8 updated;
    volatile uint8 enabled;
    volatile uint32 update_seq;
} tfmini_obj_t;

#ifdef __cplusplus
extern "C"
{
#endif

tfmini_obj_t tfmini_init(uint32 scl_pin, uint32 sda_pin, uint32 delay);
void tfmini_update(device_handle_t *handle);
uint16 tfmini_read(device_handle_t *handle, uint8 *updated);
uint32 tfmini_get_seq(device_handle_t *handle);
uint8 tfmini_set_enabled(device_handle_t *handle, uint8 enabled);
uint8 tfmini_measure_once(device_handle_t *handle, uint8 settle_ms, uint8 keep_enabled);

SHARED_MEMORY_DECLARE(tfmini_obj_t, tfmini);

#ifdef __cplusplus
}
#endif

#endif
