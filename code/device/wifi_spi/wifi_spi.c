#include "wifi_spi.h"
#include <stdio.h>
#include <string.h>
#include "zf_common_clock.h"
#include "zf_common_debug.h"
#include "zf_driver_delay.h"

#define WIFI_CONNECT_TIME_OUT       10000       // 单位毫秒
#define SOCKET_CONNECT_TIME_OUT     50000       // 单位毫秒
#define OTHER_TIME_OUT              1000        // 单位毫秒

static uint8 wifi_spi_wait_idle (wifi_spi_obj_t *obj, uint32 wait_time)
{
    uint32 time = 0;
    
    wait_time = wait_time*100;
    while(0 == gpio_get_level(obj->int_pin))
    {
        system_delay_us(10);
        time++;
        if(wait_time <= time)
        {
            break;
        }
    }
    return (wait_time <= time);
}

static void wifi_spi_write (wifi_spi_obj_t *obj, const uint8 *buffer1, uint16 length1, const uint8 *buffer2, uint16 length2)
{
    gpio_low(obj->cs_pin);
    if(NULL != buffer1)
    {
        spi_write_8bit_array(obj->spi_index, buffer1, length1);
    }
    if(NULL != buffer2)
    {
        spi_write_8bit_array(obj->spi_index, buffer2, length2);
    }
    gpio_high(obj->cs_pin);
}

static void wifi_spi_transfer_command (wifi_spi_obj_t *obj, wifi_spi_packets_struct *packets, uint16 length)
{
    gpio_low(obj->cs_pin);
    
    spi_transfer_8bit(obj->spi_index, (uint8 *)&(packets->head), (uint8 *)&(packets->head), sizeof(wifi_spi_head_struct));
    
    if(length)
    {
        spi_transfer_8bit(obj->spi_index, (const uint8 *)(packets->buffer), packets->buffer, length);
    }
    
    gpio_high(obj->cs_pin);
}

static void wifi_spi_transfer_data (wifi_spi_obj_t *obj, const uint8 *write_data, wifi_spi_packets_struct *read_data, uint16 length)
{
    gpio_low(obj->cs_pin);
    
    read_data->head.command = WIFI_SPI_DATA;
    read_data->head.length  = length;
    
    spi_transfer_8bit(obj->spi_index, (uint8 *)&(read_data->head), (uint8 *)&(read_data->head), sizeof(wifi_spi_head_struct));
    
    if(WIFI_SPI_RECVIVE_SIZE < length)
    {
        spi_transfer_8bit(obj->spi_index, write_data, read_data->buffer, WIFI_SPI_RECVIVE_SIZE);
        spi_write_8bit_array(obj->spi_index, &write_data[WIFI_SPI_RECVIVE_SIZE], length - WIFI_SPI_RECVIVE_SIZE);
    }
    else
    {
        // 将需要发送的数据拷贝到读取缓冲区，避免出现write_data越界访问
        memcpy(read_data->buffer, write_data, length);
        spi_transfer_8bit(obj->spi_index, read_data->buffer, read_data->buffer, WIFI_SPI_RECVIVE_SIZE);
    }
    gpio_high(obj->cs_pin);
}

static uint8 wifi_spi_set_parameter (wifi_spi_obj_t *obj, wifi_spi_packets_command_enum command, uint8 *buffer, uint16 length, uint32 wait_time)
{
    uint8 return_state;
    wifi_spi_head_struct head;
    return_state = 1;
    do
    {
        head.command = command;
        head.length  = length;
        
        if(wifi_spi_wait_idle(obj, wait_time)) break;

        wifi_spi_write(obj, &head.command, sizeof(wifi_spi_head_struct), buffer, length);
        
        if(wifi_spi_wait_idle(obj, wait_time)) break;

        head.command = WIFI_SPI_DATA;
        head.length = 0;
        wifi_spi_transfer_command(obj, (wifi_spi_packets_struct *)&head, head.length);
        system_delay_us(20);
        if(WIFI_SPI_REPLY_OK == head.command)
        {
            return_state = 0;
        }
    }while(0);
    
    return return_state;
}

static uint8 wifi_spi_get_parameter (wifi_spi_obj_t *obj, wifi_spi_packets_command_enum command, wifi_spi_packets_struct *read_data, uint32 wait_time)
{
    uint8 return_state;
    return_state = 1;
    do
    {
        if(wifi_spi_wait_idle(obj, wait_time)) break;
        
        read_data->head.command = command;
        wifi_spi_write(obj, &(read_data->head.command), WIFI_SPI_RECVIVE_SIZE, NULL, 0);

        if(wifi_spi_wait_idle(obj, wait_time)) break;
        
        read_data->head.command = WIFI_SPI_DATA;
        read_data->head.length = 0;
        wifi_spi_transfer_command(obj, read_data, WIFI_SPI_RECVIVE_SIZE);
        return_state = 0;
    }while(0);
    return return_state;
}

static uint8 wifi_spi_get_version (wifi_spi_obj_t *obj)
{
    uint8 return_state;
    wifi_spi_packets_struct temp_packets;

    return_state = wifi_spi_get_parameter(obj, WIFI_SPI_GET_VERSION, &temp_packets, OTHER_TIME_OUT);
    if((0 == return_state) && (WIFI_SPI_REPLY_VERSION == temp_packets.head.command))
    {
        memcpy(obj->version, temp_packets.buffer, temp_packets.head.length);
    }
    return_state = (return_state == 0) ? (WIFI_SPI_REPLY_VERSION != temp_packets.head.command) : 1;

    return return_state;
}

static uint8 wifi_spi_get_mac_addr (wifi_spi_obj_t *obj)
{
    uint8 return_state;
    wifi_spi_packets_struct temp_packets;

    return_state = wifi_spi_get_parameter(obj, WIFI_SPI_GET_MAC_ADDR, &temp_packets, OTHER_TIME_OUT);
    if((0 == return_state) && (WIFI_SPI_REPLY_MAC_ADDR == temp_packets.head.command))
    {
        memcpy(obj->mac_addr, temp_packets.buffer, temp_packets.head.length);
    }
    return_state = (return_state == 0) ? (WIFI_SPI_REPLY_MAC_ADDR != temp_packets.head.command) : 1;

    return return_state;
}

static uint8 wifi_spi_get_ip_addr_port (wifi_spi_obj_t *obj)
{
    uint8 return_state;
    wifi_spi_packets_struct temp_packets;

    return_state = wifi_spi_get_parameter(obj, WIFI_SPI_GET_IP_ADDR, &temp_packets, OTHER_TIME_OUT);
    if((0 == return_state) && (WIFI_SPI_REPLY_IP_ADDR == temp_packets.head.command))
    {
        memcpy(obj->ip_addr_port, temp_packets.buffer, temp_packets.head.length);
    }
    return_state = (return_state == 0) ? (WIFI_SPI_REPLY_IP_ADDR != temp_packets.head.command) : 1;

    return return_state;
}

uint8 wifi_spi_wifi_connect (wifi_spi_obj_t *obj, char *wifi_ssid, char *pass_word)
{
    uint8 return_state;
    uint8 temp_buffer[64];
    uint16 length;
    
    if(NULL != pass_word)
        length = (uint16)sprintf((char *)temp_buffer, "%s\r\n%s\r\n", wifi_ssid, pass_word);
    else
        length = (uint16)sprintf((char *)temp_buffer, "%s\r\n", wifi_ssid);

    return_state = wifi_spi_set_parameter(obj, WIFI_SPI_SET_WIFI_INFORMATION, temp_buffer, length, WIFI_CONNECT_TIME_OUT);
    wifi_spi_get_ip_addr_port(obj);

    return return_state;
}

uint8 wifi_spi_socket_connect (wifi_spi_obj_t *obj, char *transport_type, char *ip_addr, char *port, char *local_port)
{
    uint8 return_state;
    uint8 temp_buffer[41];
    uint16 length;
    
    length = (uint16)sprintf((char *)temp_buffer, "%s\r\n%s\r\n%s\r\n%s\r\n", transport_type, ip_addr, port, local_port);

    return_state = wifi_spi_set_parameter(obj, WIFI_SPI_SET_SOCKET_INFORMATION, temp_buffer, length, SOCKET_CONNECT_TIME_OUT);
    wifi_spi_get_ip_addr_port(obj);

    return return_state;
}

uint8 wifi_spi_socket_disconnect (wifi_spi_obj_t *obj)
{
    wifi_spi_packets_struct temp_packets;
    return wifi_spi_get_parameter(obj, WIFI_SPI_CLOSE_SOCKET, &temp_packets, OTHER_TIME_OUT);
}

uint8 wifi_spi_reset (wifi_spi_obj_t *obj)
{
    uint8 return_state = 1;
    wifi_spi_head_struct head;
    do
    {
        head.command = WIFI_SPI_RESET;
        head.length  = 0xA5A5;
        return_state = wifi_spi_wait_idle(obj, OTHER_TIME_OUT);
        if(return_state) break;
        wifi_spi_write(obj, &head.command, sizeof(wifi_spi_head_struct), NULL, 0);
    }while(0);
    
    return return_state;
}

uint8 wifi_spi_udp_send_now (wifi_spi_obj_t *obj)
{
    uint8 return_state = 1;
    wifi_spi_packets_struct temp_packets;
    
    if(WIFI_SPI_IDLE == obj->mutex)
    {
        obj->mutex = WIFI_SPI_BUSY;
        do
        {
            if(wifi_spi_wait_idle(obj, OTHER_TIME_OUT)) break;

            temp_packets.head.command = WIFI_SPI_UDP_SEND;
            temp_packets.head.length = 0;
            wifi_spi_transfer_command(obj, &temp_packets, WIFI_SPI_RECVIVE_SIZE);
            
            if((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) || (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command))
            {
                if(temp_packets.head.length)
                    fifo_write_buffer(&obj->fifo, temp_packets.buffer, temp_packets.head.length);
            }
            
            if(wifi_spi_wait_idle(obj, OTHER_TIME_OUT)) break;
            
            temp_packets.head.command = WIFI_SPI_DATA;
            temp_packets.head.length = 0;
            wifi_spi_transfer_command(obj, &temp_packets, temp_packets.head.length);
            
            if(WIFI_SPI_REPLY_OK == temp_packets.head.command)
                return_state = 0;
            
        }while(0);
        
        obj->mutex = WIFI_SPI_IDLE;
    } 
    return return_state;
}

uint32 wifi_spi_send_buffer (wifi_spi_obj_t *obj, const uint8 *buffer, uint32 length)
{
    uint16 send_length;
    wifi_spi_packets_struct temp_packets;
    
    if(WIFI_SPI_IDLE == obj->mutex)
    {
        obj->mutex = WIFI_SPI_BUSY;
        
        while(length)
        {
            send_length = length > WIFI_SPI_TRANSFER_SIZE ? (uint16)WIFI_SPI_TRANSFER_SIZE : (uint16)length;
            
            if(wifi_spi_wait_idle(obj, OTHER_TIME_OUT)) break;
            
            wifi_spi_transfer_data(obj, buffer, &temp_packets, send_length);
            
            if((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) || (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command))
            {
                if(temp_packets.head.length)
                    fifo_write_buffer(&obj->fifo, temp_packets.buffer, temp_packets.head.length);
            }
            
            length -= send_length;
            buffer += send_length;
        }
        
        while(WIFI_SPI_REPLY_DATA_START == temp_packets.head.command)
        {
            if(wifi_spi_wait_idle(obj, OTHER_TIME_OUT)) break;
            
            temp_packets.head.command = WIFI_SPI_DATA;
            temp_packets.head.length  = 0;
            wifi_spi_transfer_command(obj, &temp_packets, WIFI_SPI_RECVIVE_SIZE);
            
            if((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) || (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command))
            {
                if(temp_packets.head.length)
                    fifo_write_buffer(&obj->fifo, temp_packets.buffer, temp_packets.head.length);
            }
        }
        obj->mutex = WIFI_SPI_IDLE;
    }
    return length;
}

uint32 wifi_spi_read_buffer (wifi_spi_obj_t *obj, uint8 *buffer, uint32 length)
{
    zf_assert(NULL != buffer);
    uint32 data_len = length;
    
#if(1 == WIFI_SPI_READ_TRANSFER)
    wifi_spi_packets_struct temp_packets;
    if(WIFI_SPI_IDLE == obj->mutex)
    {
        obj->mutex = WIFI_SPI_BUSY;
        
        do
        {
            if(wifi_spi_wait_idle(obj, OTHER_TIME_OUT)) break;
            
            temp_packets.head.command = WIFI_SPI_DATA;
            temp_packets.head.length  = 0;
            wifi_spi_transfer_command(obj, &temp_packets, WIFI_SPI_RECVIVE_SIZE);
            
            if((WIFI_SPI_REPLY_DATA_START == temp_packets.head.command) || (WIFI_SPI_REPLY_DATA_END == temp_packets.head.command))
            {
                if(temp_packets.head.length)
                    fifo_write_buffer(&obj->fifo, temp_packets.buffer, temp_packets.head.length);
            }
        }while(WIFI_SPI_REPLY_DATA_START == temp_packets.head.command);
        obj->mutex = WIFI_SPI_IDLE;
    }
#endif 
    
    fifo_read_buffer(&obj->fifo, buffer, &data_len, FIFO_READ_AND_CLEAN);
    return data_len;
}

wifi_spi_obj_t wifi_spi_init(spi_index_enum spi_index, spi_sck_pin_enum sck_pin, 
                     spi_mosi_pin_enum mosi_pin, spi_miso_pin_enum miso_pin,
                     gpio_pin_enum cs_pin, gpio_pin_enum int_pin, gpio_pin_enum rst_pin,
                     uint32 spi_speed,
                     char *wifi_ssid, char *pass_word)
{
    wifi_spi_obj_t obj = {0};
    uint8 return_state = 0;

    // Save configurations
    obj.spi_index = spi_index;
    obj.sck_pin = sck_pin;
    obj.mosi_pin = mosi_pin;
    obj.miso_pin = miso_pin;
    obj.cs_pin = cs_pin;
    obj.int_pin = int_pin;
    obj.rst_pin = rst_pin;
    obj.spi_speed = spi_speed;
    
    fifo_init(&obj.fifo, FIFO_DATA_8BIT, obj.fifo_buffer, WIFI_SPI_RECVIVE_FIFO_SIZE);
    
    spi_init(obj.spi_index, SPI_MODE0, obj.spi_speed, obj.sck_pin, obj.mosi_pin, obj.miso_pin, SPI_CS_NULL);
    gpio_init(obj.cs_pin,  GPO, 1, GPO_PUSH_PULL);
    gpio_init(obj.rst_pin, GPO, 1, GPO_PUSH_PULL);
    gpio_init(obj.int_pin, GPI, 0, GPI_PULL_DOWN);
    
    // 复位
    gpio_set_level(obj.rst_pin, 0);
    system_delay_ms(10);
    gpio_set_level(obj.rst_pin, 1);
    
    // 等待初始化
    system_delay_ms(100);
    obj.mutex = WIFI_SPI_IDLE;

    do
    {
        return_state = wifi_spi_get_version(&obj);
        if(return_state) break;

        wifi_spi_get_mac_addr(&obj);

        if(wifi_ssid != NULL)
        {
            return_state = wifi_spi_wifi_connect(&obj, wifi_ssid, pass_word);
            if(return_state) break;
        }
    }while(0);

    obj.status = return_state;
    return obj;
}
