#include "data_link.h"
#include <string.h>

data_link_t data_link_init(const data_link_ops_t *ops, const void *cfg)
{
    data_link_t link;
    memset(&link, 0, sizeof(link));

    if (ops == NULL)
    {
        link.status = 1;
        return link;
    }

    link.ops = ops;
    if (link.ops->init)
    {
        link.status = link.ops->init(link.obj_data, cfg);
    }

    return link;
}

uint32 data_link_send(data_link_t *link, const uint8 *buff, uint32 len)
{
    if (link && link->ops && link->ops->send)
    {
        return link->ops->send(link->obj_data, buff, len);
    }
    return 0;
}

uint32 data_link_read(data_link_t *link, uint8 *buff, uint32 len)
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
