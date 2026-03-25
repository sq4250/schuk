#include "flow_handler.h"

#include "device_manager.h"
#include "pmw3901.h"

void flow_handler_init(void)
{
    // No initialization needed
}

void flow_handler_callback(void)
{
    device_handle_t *flow_handle;
    pmw3901_data_t flow_data = {0};
    uint8 flow_updated = 0U;

    flow_handle = device_get(DEVICE_PMW3901);
    if ((NULL == flow_handle) || (NULL == flow_handle->device) || (flow_handle->type != DEVICE_PMW3901))
    {
        return;
    }

    flow_data = pmw3901_read(flow_handle, &flow_updated);
    if (!flow_updated)
    {
        return;
    }

    // Just read the sensor, no compensation
    // TODO: Add flow processing logic here if needed
}
