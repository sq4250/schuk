#include "tfmini.h"
#include "zf_driver_delay.h"
#include <string.h>

SHARED_MEMORY_DEFINE(tfmini_obj_t, tfmini);

static uint8 tfmini_calc_checksum(const uint8 *data, uint32 len)
{
    uint32 i = 0U;
    uint32 sum = 0U;

    for (i = 0U; i < len; ++i)
    {
        sum += data[i];
    }

    return (uint8)(sum & 0xFFU);
}

static uint8 tfmini_exchange(tfmini_obj_t *obj,
                             const uint8 *command,
                             uint32 command_len,
                             uint8 *response,
                             uint32 response_len,
                             uint32 wait_ms)
{
    if ((NULL == obj) || (NULL == command) || (0U == command_len))
    {
        return 0U;
    }

    soft_iic_write_8bit_array(&obj->soft_iic_obj, command, command_len);

    if (0U != wait_ms)
    {
        system_delay_ms(wait_ms);
    }

    if ((NULL != response) && (0U != response_len))
    {
        soft_iic_read_8bit_array(&obj->soft_iic_obj, response, response_len);
    }

    return 1U;
}

static uint8 tfmini_probe(tfmini_obj_t *obj)
{
    uint8 command[TFMINI_CMD_LEN_GET_VERSION] = {0};
    uint8 response[TFMINI_VERSION_FRAME_SIZE] = {0};

    command[0] = TFMINI_CMD_HEAD;
    command[1] = TFMINI_CMD_LEN_GET_VERSION;
    command[2] = TFMINI_CMD_ID_GET_VERSION;
    command[3] = TFMINI_CMD_CHECKSUM_GET_VERSION;

    if (!tfmini_exchange(obj,
                         command,
                         TFMINI_CMD_LEN_GET_VERSION,
                         response,
                         TFMINI_VERSION_FRAME_SIZE,
                         TFMINI_IIC_RESPONSE_WAIT_MS))
    {
        return 0U;
    }

    if ((0x5AU != response[0]) ||
        (0x07U != response[1]) ||
        (0x01U != response[2]) ||
        (tfmini_calc_checksum(response, TFMINI_VERSION_FRAME_SIZE - 1U) != response[TFMINI_VERSION_FRAME_SIZE - 1U]))
    {
        return 0U;
    }

    return 1U;
}

static tfmini_obj_t *tfmini_get_from_handle(device_handle_t *handle)
{
    if ((NULL == handle) || (NULL == handle->device) || (handle->type != DEVICE_TFMINI))
    {
        return NULL;
    }

    return (tfmini_obj_t *)handle->device;
}

static uint8 tfmini_send_enable_command(tfmini_obj_t *sensor, uint8 enabled)
{
    uint8 command[TFMINI_CMD_LEN_SET_ENABLE] = {0};

    if (NULL == sensor)
    {
        return 0U;
    }

    command[0] = TFMINI_CMD_HEAD;
    command[1] = TFMINI_CMD_LEN_SET_ENABLE;
    command[2] = TFMINI_CMD_ID_SET_ENABLE;
    command[3] = enabled ? TFMINI_CMD_PAYLOAD_ENABLE : TFMINI_CMD_PAYLOAD_DISABLE;
    command[4] = enabled ? TFMINI_CMD_CHECKSUM_ENABLE : TFMINI_CMD_CHECKSUM_DISABLE;

    return tfmini_exchange(sensor, command, TFMINI_CMD_LEN_SET_ENABLE, NULL, 0U, 0U);
}

static uint8 tfmini_update_measurement(tfmini_obj_t *sensor)
{
    uint8 command[TFMINI_CMD_LEN_GET_DISTANCE] = {0};
    uint8 frame[TFMINI_FRAME_SIZE] = {0};
    uint16 distance = 0U;
    uint16 strength = 0U;
    uint16 raw_temp = 0U;

    if (NULL == sensor)
    {
        return TFMINI_STATUS_HW_ERROR;
    }

    sensor->updated = 0U;
    sensor->status = TFMINI_STATUS_NOT_READY;

    command[0] = TFMINI_CMD_HEAD;
    command[1] = TFMINI_CMD_LEN_GET_DISTANCE;
    command[2] = TFMINI_CMD_ID_GET_DISTANCE;
    command[3] = TFMINI_CMD_PAYLOAD_DISTANCE_MM;
    command[4] = TFMINI_CMD_CHECKSUM_DISTANCE_MM;

    if (!tfmini_exchange(sensor,
                         command,
                         TFMINI_CMD_LEN_GET_DISTANCE,
                         frame,
                         TFMINI_FRAME_SIZE,
                         0U))
    {
        sensor->status = TFMINI_STATUS_HW_ERROR;
        sensor->dis = 0U;
        return sensor->status;
    }

    if ((0x59U != frame[0]) || (0x59U != frame[1]))
    {
        sensor->status = TFMINI_STATUS_HW_ERROR;
        sensor->dis = 0U;
        return sensor->status;
    }

    if (tfmini_calc_checksum(frame, TFMINI_FRAME_SIZE - 1U) != frame[TFMINI_FRAME_SIZE - 1U])
    {
        sensor->status = TFMINI_STATUS_HW_ERROR;
        sensor->dis = 0U;
        return sensor->status;
    }

    distance = (uint16)(((uint16)frame[3] << 8) | frame[2]);
    strength = (uint16)(((uint16)frame[5] << 8) | frame[4]);
    raw_temp = (uint16)(((uint16)frame[7] << 8) | frame[6]);

    sensor->strength = strength;
    sensor->temperature = (int16)((int16)(raw_temp / 8U) - 256);

    if ((strength < TFMINI_SIGNAL_STRENGTH_MIN) ||
        (TFMINI_SIGNAL_STRENGTH_OVEREXPOSE == strength))
    {
        sensor->dis = 0U;
        sensor->status = TFMINI_STATUS_SIGNAL_WEAK;
        return sensor->status;
    }

    sensor->dis = distance;
    sensor->status = TFMINI_STATUS_VALID;
    sensor->updated = 1U;
    sensor->update_seq++;
    return sensor->status;
}

tfmini_obj_t tfmini_init(uint32 scl_pin, uint32 sda_pin, uint32 delay)
{
    tfmini_obj_t sensor;
    uint32 iic_delay = (0U == delay) ? TFMINI_DEFAULT_IIC_DELAY : delay;

    memset(&sensor, 0, sizeof(sensor));
    soft_iic_init(&sensor.soft_iic_obj,
                  TFMINI_DEV_ADDR,
                  iic_delay,
                  (gpio_pin_enum)scl_pin,
                  (gpio_pin_enum)sda_pin);

    sensor.status = tfmini_probe(&sensor) ? TFMINI_STATUS_NOT_READY : TFMINI_STATUS_HW_ERROR;
    sensor.enabled = (sensor.status != TFMINI_STATUS_HW_ERROR) ? 1U : 0U;
    return sensor;
}

void tfmini_update(device_handle_t *handle)
{
    tfmini_obj_t *sensor = tfmini_get_from_handle(handle);

    if (NULL == sensor)
    {
        return;
    }

    (void)tfmini_update_measurement(sensor);
}

uint16 tfmini_read(device_handle_t *handle, uint8 *updated)
{
    tfmini_obj_t *sensor = tfmini_get_from_handle(handle);

    if (NULL == sensor)
    {
        if (NULL != updated)
        {
            *updated = 0U;
        }
        return 0U;
    }

    if (NULL != updated)
    {
        *updated = sensor->updated;
    }

    return sensor->dis;
}

uint32 tfmini_get_seq(device_handle_t *handle)
{
    tfmini_obj_t *sensor = tfmini_get_from_handle(handle);
    if (NULL == sensor)
    {
        return 0U;
    }
    return sensor->update_seq;
}

uint8 tfmini_set_enabled(device_handle_t *handle, uint8 enabled)
{
    tfmini_obj_t *sensor = tfmini_get_from_handle(handle);

    if (NULL == sensor)
    {
        return 0U;
    }

    if (!tfmini_send_enable_command(sensor, enabled))
    {
        return 0U;
    }

    sensor->enabled = enabled ? 1U : 0U;
    return 1U;
}

uint8 tfmini_measure_once(device_handle_t *handle, uint8 settle_ms, uint8 keep_enabled)
{
    tfmini_obj_t *sensor = tfmini_get_from_handle(handle);
    uint8 enabled_before = 0U;

    if (NULL == sensor)
    {
        return TFMINI_STATUS_HW_ERROR;
    }

    enabled_before = sensor->enabled;
    if (!enabled_before)
    {
        if (!tfmini_set_enabled(handle, 1U))
        {
            sensor->status = TFMINI_STATUS_HW_ERROR;
            return sensor->status;
        }

        system_delay_ms((0U == settle_ms) ? TFMINI_ENABLE_SETTLE_MS : settle_ms);
    }

    (void)tfmini_update_measurement(sensor);

    if ((!keep_enabled) && (!enabled_before))
    {
        (void)tfmini_set_enabled(handle, 0U);
    }

    return sensor->status;
}