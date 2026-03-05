#include "data_link.h"
#include <string.h>

uint8_t data_link_init(data_link_t *link, const data_link_ops_t *ops)
{
    if (link == NULL || ops == NULL) return 1;

    memset(link->obj_data, 0, sizeof(link->obj_data));
    link->ops = ops;
    link->rx_cb = NULL;
    link->status = 0;

    // 多态调用具体驱动的 init
    if (link->ops->init)
    {
        link->status = link->ops->init(link->obj_data);
    }
    
    return link->status;
}

uint32_t data_link_send(data_link_t *link, const uint8_t *buff, uint32_t len)
{
    if (link && link->ops && link->ops->send)
    {
        return link->ops->send(link->obj_data, buff, len);
    }
    return 0;
}

uint32_t data_link_read(data_link_t *link, uint8_t *buff, uint32_t len)
{
    if (link && link->ops && link->ops->read)
    {
        return link->ops->read(link->obj_data, buff, len);
    }
    return 0;
}

void data_link_set_rx_callback(data_link_t *link, link_rx_callback_t cb)
{
    if (link)
    {
        link->rx_cb = cb;
        if (link->ops && link->ops->set_rx_cb)
        {
            link->ops->set_rx_cb(link->obj_data, cb);
        }
    }
}
