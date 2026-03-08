#ifndef _DEVICE_BEEP_H_
#define _DEVICE_BEEP_H_

#include "zf_driver_gpio.h"

typedef struct
{
    gpio_pin_enum pin;
} beep_obj_t;

beep_obj_t beep_init(gpio_pin_enum pin);
void beep_on(beep_obj_t *beep);
void beep_off(beep_obj_t *beep);
void beep_keep(beep_obj_t *beep, vuint32 ms);
void beep_toggle(beep_obj_t *beep);

#endif