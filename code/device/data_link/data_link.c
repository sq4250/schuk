#include "data_link.h"
#include <string.h>

static data_link_t *s_uart_links[UART_MAX_NUM];

static void data_link_register_uart_link(data_link_t *link)
{
    int32 uart_index;

    if ((NULL == link) || (NULL == link->ops) || (NULL == link->ops->get_uart_index))
    {
        return;
    }

    uart_index = link->ops->get_uart_index(link->obj_data);
    if ((uart_index < 0) || (uart_index >= UART_MAX_NUM))
    {
        return;
    }

    s_uart_links[uart_index] = link;
}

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

void data_link_attach(data_link_t *link)
{
    data_link_register_uart_link(link);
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

void data_link_uart_isr(uart_index_enum uart_index)
{
    data_link_t *link = NULL;

    if ((uart_index < UART_0) || (uart_index >= UART_MAX_NUM))
    {
        return;
    }

    link = s_uart_links[uart_index];
    if ((NULL == link) || (NULL == link->ops) || (NULL == link->ops->rx_isr))
    {
        return;
    }

    link->ops->rx_isr(link->obj_data);
}
